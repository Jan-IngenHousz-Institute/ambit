// Host regression for the UART command adapters. The generic command object
// (`{"command":"INFO"}`) that the openJII app's identifyDevice() sends as its
// second discovery probe must come back as ONE bare JSON line with a "status"
// key and no frame token, and must preserve the envelope shape. Exposure
// cases exercise text line boundaries and JSON argument framing.
//
// Build: see test/README ("openjii_proto"). ArduinoJson is compiled in its
// Arduino flavour (-DARDUINO) against tests/host_shim/Arduino.h, with PROGMEM
// support off since the shim has no flash-string types.
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include <string>
#include <vector>

#include "openjii_proto.h"
#include "serial.h"
#include "spec_exposure_args.h"

uint32_t g_host_millis = 0;

// A Stream whose RX side is fed by the test and whose TX side is captured.
struct FakeSerial : public Stream {
  std::string rx;
  std::string tx;
  size_t pos = 0;
  size_t pause_at = std::string::npos;
  unsigned pause_ms = 0;
  int available() override {
    if (pos == pause_at && pause_ms > 0) {
      --pause_ms;
      ++g_host_millis;
      return 0;
    }
    if (pos == rx.size()) ++g_host_millis;
    return (int)(rx.size() - pos);
  }
  int read() override { return available() ? (unsigned char)rx[pos++] : -1; }
  int peek() override { return available() ? (unsigned char)rx[pos] : -1; }
  void flush() override {}
  size_t write(uint8_t c) override { tx += (char)c; return 1; }
  void feed(const char* s) { rx = s; pos = 0; tx.clear(); pause_ms = 0; }
};

static FakeSerial io;
Stream& Serial = io;

static void info_handler(JsonString, JsonVariant root) {
  root["device_name"] = "AmbitV003";
  root["device_type"] = "ambit";
  root["device_id"] = "10:91:A8:4F:4F:C0";
  root["firmware_version"] = "1.2.0";
}

static void hello_handler(JsonString, JsonVariant root) {
  root["device"] = "Ambit";
}

static void failing_handler(JsonString, JsonVariant root) {
  root["error"] = "bad_arrun";
}

static void spectrum_handler(JsonString args, JsonVariant root) {
  ambit_calibration::SpecExposure exposure = ambit_calibration::SPEC_EXPOSURE_DEFAULT;
  root["request"] = static_cast<unsigned>(parse_spec_exposure_args(args.c_str(), args.size(), exposure));
  root["gain"] = exposure.gain;
}

static void stream_handler(const String& args, Print& out) {
  out.print("{\"schema\":\"ambit.trace/3\",\"args\":\"");
  out.print(args);
  out.print("\"}");
}

static std::vector<std::string> lines(const std::string& s) {
  std::vector<std::string> out;
  std::string cur;
  for (char c : s) {
    if (c == '\n') { out.push_back(cur); cur.clear(); }
    else cur += c;
  }
  if (!cur.empty()) out.push_back(cur);
  return out;
}

static void run(FakeSerial& io, const char* input) {
  io.feed(input);
  ojii::poll(io);
  assert(!ojii::busy());
}

static int read_verb(const char* expected) {
  char verb[50];
  int delimiter;
  Serial_Input_Chars(verb, ":,\n", 200, sizeof(verb) - 1, &delimiter);
  assert(strcmp(verb, expected) == 0);
  return delimiter;
}

static void test_text_exposure() {
  using namespace ambit_calibration;
  SpecExposure exposure = SPEC_EXPOSURE_DEFAULT;

  io.feed("get_spec_raw\r\nset_spec_exp,4,99,499\r\nhello\n");
  assert(read_spec_exposure_args(io, read_verb("get_spec_raw"), exposure) == SPEC_REQUEST_CONFIGURED);
  assert(read_spec_exposure_args(io, read_verb("set_spec_exp"), exposure) == SPEC_REQUEST_ONE_SHOT);
  assert(exposure.gain == 4 && exposure.atime == 99 && exposure.astep == 499);
  read_verb("hello");

  const char* invalid[] = {
    "", "   ", ",,", "4,99", "4,99,", "4,,499", "4,99,499,9",
    "4,99,499,", "4,99,0000000499x", "4,99,499                                      x",
  };
  for (const char* args : invalid) {
    io.feed((std::string("get_spec_raw,") + args + "\nhello\n").c_str());
    assert(read_spec_exposure_args(io, read_verb("get_spec_raw"), exposure) == SPEC_REQUEST_REFUSED);
    read_verb("hello");
  }

  io.feed("set_spec_exp,4,99,499\nhello\n");
  io.pause_at = strlen("set_spec_exp,4,99,49");
  io.pause_ms = 15;
  assert(read_spec_exposure_args(io, read_verb("set_spec_exp"), exposure) == SPEC_REQUEST_ONE_SHOT);
  assert(exposure.astep == 499);
  read_verb("hello");

  io.feed("set_spec_exp,4,99,49");
  assert(read_spec_exposure_args(io, read_verb("set_spec_exp"), exposure) == SPEC_REQUEST_REFUSED);
  assert(exposure.astep == 499);
  io.feed("get_spec_raw");
  assert(read_spec_exposure_args(io, read_verb("get_spec_raw"), exposure) == SPEC_REQUEST_CONFIGURED);

  io.feed("get_spec_raw,4,99,499\r\xAA\xAA");
  assert(read_spec_exposure_args(io, read_verb("get_spec_raw"), exposure) == SPEC_REQUEST_ONE_SHOT);
  assert(io.peek() == 0xAA);
  io.feed("set_spec_exp,4,99,49\xAA\xAA");
  assert(read_spec_exposure_args(io, read_verb("set_spec_exp"), exposure) == SPEC_REQUEST_REFUSED);
  assert(exposure.astep == 499 && io.peek() == 0xAA);
}

static void test_json_exposure() {
  using namespace ambit_calibration;
  run(io, "{\"command\":\"get_spec_raw\"}\n");
  {
    JsonDocument doc;
    assert(deserializeJson(doc, io.tx.c_str()) == DeserializationError::Ok);
    assert(doc["status"] == "success");
    assert(doc["data"]["request"] == static_cast<unsigned>(SPEC_REQUEST_CONFIGURED));
  }

  run(io, "{\"command\":\"get_spec_raw\",\"params\":\"10,99,499\"}\n");
  {
    JsonDocument doc;
    assert(deserializeJson(doc, io.tx.c_str()) == DeserializationError::Ok);
    assert(doc["status"] == "success");
    assert(doc["data"]["request"] == static_cast<unsigned>(SPEC_REQUEST_ONE_SHOT));
    assert(doc["data"]["gain"] == 10);
  }

  const char* invalid[] = {
    "null", "false", "0", "{}", "[4,99,499]", "\"\"", "\" \"", "\"4,99\"",
    "\"4,99,499,9\"", "\"4,99,499,\"", "\"4,99,0000000499x\"", "\"4,99,499\\u0000x\"",
  };
  for (const char* args : invalid) {
    run(io, (std::string("{\"command\":\"get_spec_raw\",\"params\":") + args + "}\n").c_str());
    JsonDocument doc;
    assert(deserializeJson(doc, io.tx.c_str()) == DeserializationError::Ok);
    assert(doc["status"] == "success");
    assert(doc["data"]["request"] == static_cast<unsigned>(SPEC_REQUEST_REFUSED));
  }

  run(io, "[{\"label\":\"get_spec_raw\"},{\"label\":\"get_spec_raw,0,99,499\"},"
          "{\"label\":\"get_spec_raw,\"},{\"label\":\"get_spec_raw,4,99,499,9\"},"
          "{\"label\":\"get_spec_raw,4,99,499\\u0000x\"}]\n");
  JsonDocument doc;
  assert(deserializeJson(doc, io.tx.c_str()) == DeserializationError::Ok);
  JsonArray reads = doc["sample"][0]["set"];
  assert(reads.size() == 5);
  assert(reads[0]["request"] == static_cast<unsigned>(SPEC_REQUEST_CONFIGURED));
  assert(reads[1]["request"] == static_cast<unsigned>(SPEC_REQUEST_ONE_SHOT));
  assert(reads[1]["gain"] == 0);
  assert(reads[2]["request"] == static_cast<unsigned>(SPEC_REQUEST_REFUSED));
  assert(reads[3]["request"] == static_cast<unsigned>(SPEC_REQUEST_REFUSED));
  assert(reads[4]["request"] == static_cast<unsigned>(SPEC_REQUEST_REFUSED));
}

int main() {
  ojii::identity({ "Ambit", "1.2.0", "1.2.0" });
  ojii::on("INFO", info_handler);
  ojii::on("hello", hello_handler);
  ojii::on("failing", failing_handler);
  ojii::on("get_spec_raw", spectrum_handler);
  ojii::on_stream("arrun", stream_handler);

  // 1. The identification probe: exactly one line, parseable, status + data.
  run(io, "{\"command\":\"INFO\"}\n");
  {
    std::vector<std::string> l = lines(io.tx);
    assert(l.size() == 1);
    assert(io.tx.back() == '\n');
    assert(io.tx.find("7A1E3AA1") == std::string::npos);
    JsonDocument doc;
    assert(deserializeJson(doc, l[0].c_str()) == DeserializationError::Ok);
    assert(doc["status"] == "success");
    assert(doc["data"]["device_type"] == "ambit");
    assert(doc["data"]["device_id"] == "10:91:A8:4F:4F:C0");
    assert(doc["data"]["firmware_version"] == "1.2.0");
  }

  // 2. Unknown command: one error line the host can parse.
  run(io, "{\"command\":\"nope\"}\n");
  {
    std::vector<std::string> l = lines(io.tx);
    assert(l.size() == 1);
    JsonDocument doc;
    assert(deserializeJson(doc, l[0].c_str()) == DeserializationError::Ok);
    assert(doc["status"] == "error");
    assert(doc["error"] == "unknown_command");
    assert(doc["command"] == "nope");
  }

  //    ... and a hostile name is escaped, not spliced.
  run(io, "{\"command\":\"no\\\"pe\"}\n");
  {
    std::vector<std::string> l = lines(io.tx);
    assert(l.size() == 1);
    JsonDocument doc;
    assert(deserializeJson(doc, l[0].c_str()) == DeserializationError::Ok);
    assert(doc["command"] == "no\"pe");
  }

  // 3. Handler-reported error surfaces as the contract's status.
  run(io, "{\"command\":\"failing\"}\n");
  {
    JsonDocument doc;
    assert(deserializeJson(doc, lines(io.tx)[0].c_str()) == DeserializationError::Ok);
    assert(doc["status"] == "error");
    assert(doc["error"] == "bad_arrun");
  }

  // 4. Stream handlers are wrapped too, params pass through as comma-args.
  run(io, "{\"command\":\"arrun\",\"params\":\"1,0\"}\n");
  {
    JsonDocument doc;
    assert(deserializeJson(doc, lines(io.tx)[0].c_str()) == DeserializationError::Ok);
    assert(doc["status"] == "success");
    assert(doc["data"]["schema"] == "ambit.trace/3");
    assert(doc["data"]["args"] == "1,0");
  }

  // 5. The envelope is untouched: bare array and {"set":[...]} object forms
  //    still get the header + frame token, even though the object form has
  //    an array-valued key (no collision with the command-object detection).
  run(io, "[{\"label\":\"hello\"}]\n");
  {
    assert(io.tx.find("\"device_name\":\"Ambit\"") != std::string::npos);
    assert(io.tx.find("\"set\":[{\"device\":\"Ambit\"}]") != std::string::npos);
    assert(io.tx.size() > 9);
    assert(io.tx.compare(io.tx.size() - 9, 9, "7A1E3AA1\n") == 0);
  }
  run(io, "{\"set\":[{\"label\":\"hello\"}]}\n");
  assert(io.tx.compare(io.tx.size() - 9, 9, "7A1E3AA1\n") == 0);

  // 6. A non-string "command" member is not the command contract; it falls
  //    through to the (lenient) envelope path rather than crashing.
  run(io, "{\"command\":7}\n");
  assert(io.tx.compare(io.tx.size() - 9, 9, "7A1E3AA1\n") == 0);

  // 7. A stray trailing '\n' (the probe's terminator) leaves the receiver idle.
  run(io, "\n{\"command\":\"INFO\"}\n\n");
  assert(lines(io.tx).size() == 1);
  assert(!ojii::busy());

  test_text_exposure();
  test_json_exposure();

  io.feed("get_spec_raw\n{\"command\":\"INFO\"}\nhello\n");
  ambit_calibration::SpecExposure exposure;
  assert(read_spec_exposure_args(io, read_verb("get_spec_raw"), exposure) ==
         ambit_calibration::SPEC_REQUEST_CONFIGURED);
  assert(io.peek() == '{');
  ojii::poll(io);
  assert(lines(io.tx).size() == 1);
  read_verb("");
  read_verb("hello");

  printf("openjii_proto host tests passed\n");
  return 0;
}
