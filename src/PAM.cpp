#include "PAM.h"
#include "nvs1.h"
#include "trace_v3.h"

#include <esp_rom_crc.h>
#include <Wire.h>
#include <new>
#include <stdio.h>
#include <string.h>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char* TAG = "PAM";
static bool measure_temp = true;
static bool PAM_interrupt(bool, bool);

uint8_t adpd_mode = 0;
adpd_current_config_t adpd_current_config;
adpd_gains_config_t adpd_gains_config;


int serial_read_until(uint8_t target1, uint8_t target2 = 0, uint8_t target3 = 0, uint16_t timeout = 20, bool remove = false);

// use pre-set values
int conf_slow_FR_1(void){
  
  if (adpd_gains_config.init == false) ESP_LOGE(TAG, "Gain preset not initized, use default!");
  if (adpd_current_config.init == false) ESP_LOGE(TAG, "Current preset not initized, use default!");
  return conf_slow_FR_1(adpd_current_config.I620, adpd_current_config.I720, adpd_current_config.IR, adpd_gains_config.Fluo, adpd_gains_config.FluoRef, adpd_gains_config.Sun, adpd_gains_config.Leaf, adpd_gains_config.IR, adpd_gains_config.IRRef);
}


// Slow measurements with 4 time slots
// @param I620 measuring light current (0 - 127)
// @param I730 IR reflection current (0 - 127)
// @param I_FR Far-red treatment current (0 - 127)
// @param G_Fluor fluorescence signal gain (0 - 5)
// @param G_FluorRef fluorescence rerefence gain (0 - 5)
// @param G_Sun Sun facing PD gain (0 - 5)
// @param G_IR Leaf facing PD gain (0 - 5)
// @param G_FR IR reflection signal gain (0 - 5)
// @param G_FRref IR reflection reference gain (0 - 5)
int conf_slow_FR_1(uint8_t I620, uint8_t I730, uint8_t I_FR, uint8_t G_Fluor, uint8_t G_FluorRef, uint8_t G_Sun, uint8_t G_IR, uint8_t G_FR, uint8_t G_FRref){

  int32_t config_result = 0;

  // Setup timeslot 1: two ambient light channels, 2 x 3 bytes
  adpd.led_config.driver1_current = 0;
  adpd.led_config.driver2_current = 0;
  adpd.SNR_config.TIA_gain_CH2 = G_IR;       // channel 2: leaf IR reflection
  adpd.SNR_config.TIA_gain_CH1 = G_Sun;      // channel 1: sun vis
  config_result = adpd.preset_config_1(0, 4);
  if (config_result != jii::adpd6000::kOk) return config_result;



  // Setup timeslot 2:  Fluor and Ref channels,  4 x 3 bytes
    // LED 1A = 620nm
  adpd.led_config.driver1_current = I620;
  adpd.led_config.led1_channel = LED_A;
    // LED 2A = 730nm
  adpd.led_config.driver2_current = 0;
  adpd.led_config.led2_channel = LED_A;
  adpd.SNR_config.TIA_gain_CH1 = G_Fluor;
  adpd.SNR_config.TIA_gain_CH2 = G_FluorRef;
  config_result = adpd.preset_config_2(1, 1);
  if (config_result != jii::adpd6000::kOk) return config_result;


  // Setup timeslot 3:  IR leave reflection, 2 x 3 bytes
     // LED 1A = 620nm
  adpd.led_config.driver1_current = 0;
  adpd.led_config.led1_channel = LED_A;
    // LED 2A = 730nm
  adpd.led_config.driver2_current = I730;
  adpd.led_config.led2_channel = LED_A;
  adpd.SNR_config.TIA_gain_CH1 = G_FR;
  adpd.SNR_config.TIA_gain_CH2 = G_FRref;

  config_result = adpd.preset_config_3(2, 4);
  if (config_result != jii::adpd6000::kOk) return config_result;

  // Setup timeslot 4-5-6:  Far-red illumination, 0 data
    // LED 1A = 620nm
  adpd.led_config.driver1_current = 0;
  adpd.led_config.led1_channel = LED_A;
    // LED 2A = 730nm
  adpd.led_config.driver2_current = I_FR;
  adpd.led_config.led2_channel = LED_A;

  //make 6 time slots, ~ 2 ms without repeats, can get 200 repeats ~ 400ms
  for (uint8_t slot = 3; slot <= 8; ++slot){
    config_result = adpd.preset_config_4(slot);
    if (config_result != jii::adpd6000::kOk) return config_result;
  }

  adpd_mode = ADPD_CONFIG_MODE::ARRAY_MODE1;

  return 0;
}


uint32_t arr_line_parse_type1(uint8_t* line, uint8_t* num1, uint16_t* num2, uint16_t* num3, uint8_t* num4, uint8_t* num5, uint16_t* data_count){
  // type 1: Must have measurements: Fluor/Ref
  // optional measurements: leaf IR, sun VIs, Reflect/Ref
  // 0 = no points, 1 = same freq, 2 = every 8
  // data_count 0: fluor, 1: ambient, 2: reflection
  uint8_t type = line[0];                 // run type 1 = steady state, 0 = skip, 2 = no ir
  *num1 = line[1];                        // FR on / off
  *num2 = line[3] + (line[2] << 8);       // sample number
  *num3 = line[5] + (line[4] << 8);       // frequency
  *num4 = line[6];                        // actinic
  *num5 = line[7];                        // sub-sampling factor

  if (data_count == NULL) return 0;

  if ((type == 1) || (type == 2)){
    data_count[0] = *num2;
    if (line[7] == 0){ // no ambient
      data_count[1] = 0;
      data_count[2] = 0;
    }else if (line[7] == 1){ // every
      data_count[1] = *num2;
      data_count[2] = *num2;
    }else if (line[7] == 2){ // every 8
      data_count[1] = (*num2) / 8;
      data_count[2] = (*num2) / 8;
    }else{
      data_count[1] = 0;
      data_count[2] = 0;
    }
    if (type == 2) data_count[2] = 0;

    return data_count[0] * 2 + data_count[1] * 2 + data_count[2] * 2;

  }
  return 0;  
}



// Shared output sink for a completed run. COMPUTER keeps its legacy ASCII
// channels; AMBYTE streams the frozen arrays 0..7 followed by additive env-time
// array 8 when supplied. Wire-touching: re-run HW_CONFORMANCE.md after changing
// this function.
static void pam_send_results(dataclass* d_env, dataclass* d_fluor, dataclass* d_fluoRef,
                             dataclass* d_sun, dataclass* d_leaf, dataclass* d_730,
                             dataclass* d_730Ref, dataclass* d_timing,
                             dataclass* d_env_time, uint8_t subsampling, bool has_730,
                             bool allow_interrupt, dataclass* d_edge_time = NULL){
  if (CONNECTION_TYPE == CONNECTION_TYPES::COMPUTER){
    d_env->send_serial("env");
    d_fluor->send_serial("s_630");
    d_fluoRef->send_serial("r_630");
    d_sun->send_serial("sun");
    d_leaf->send_serial("leaf");
    d_730->send_serial("s_730");
    d_730Ref->send_serial("r_730");
    if (d_timing != NULL) d_timing->send_serial("timing");

    Serial.println("Data sent");
  }else if(CONNECTION_TYPE == CONNECTION_TYPES::AMBYTE){
    // Change 4: one wake per run, then every array streams back-to-back as
    // (length header + data + trailer); run_esp.cpp's trailing ESP_CMD_END (240)
    // terminates the stream. If the ambyte never wakes, there is nothing to send.
    if (ambyte_wake(allow_interrupt) != 1) return;

    // Per-array element width / dtype (Change 1 self-describing header, Change 2 widths):
    //   ENV    -> int16  centi-degC          (elem_width 2, dtype 1)
    //   ADC ch -> uint16 (16-bit ADPD regs)  (elem_width 2, dtype 0, clamped to 0xFFFF)
    //   TIMING -> uint32 ticks               (elem_width 4, dtype 0)
    d_env->fsm_send_array(0, 2, 1);
    d_fluor->fsm_send_array(1, 2, 0);
    d_fluoRef->fsm_send_array(2, 2, 0);
    if (subsampling > 0){
      d_sun->fsm_send_array(3, 2, 0);
      d_leaf->fsm_send_array(4, 2, 0);
      if (has_730){
        d_730->fsm_send_array(5, 2, 0);
        d_730Ref->fsm_send_array(6, 2, 0);
      }
    }
    if (d_timing != NULL) d_timing->fsm_send_array(7, 4, 0);   // Change 3: TIMING block
    // Array 8 is deliberately appended after every frozen 0..7 array. Existing
    // hosts already ignore unknown indices, while v3 hosts gain device-recorded
    // env offsets without any byte changing in the shipped arrays.
    if (d_env_time != NULL) d_env_time->fsm_send_array(8, 4, 0);
    // Additive array 9: uint32 ESP trigger offsets in microseconds from run start.
    // Arrays 0..8 keep their layouts. Upgrade the gateway decoder before enabling
    // this firmware: old gateways reconstruct optical times from tick_factor.
    if (d_edge_time != NULL) d_edge_time->fsm_send_array(9, 4, 0);
  }
}

int run_arr_type1(uint8_t length, uint8_t* arr, bool led_persist){
  return run_arr_type1(length, arr, led_persist, false);
}

// ── Async result holder (parallel trigger/poll/fetch protocol) ──────────────
// Holds the nine legacy buffers plus optional recorded edge times and metadata
// pam_send_results() needs, until the host FETCHes them. One run at a time.
struct ambit_async_result_t {
  dataclass *d_env = NULL, *d_fluor = NULL, *d_fluoRef = NULL, *d_sun = NULL,
            *d_leaf = NULL, *d_730 = NULL, *d_730Ref = NULL, *d_timing = NULL,
            *d_env_time = NULL, *d_edge_time = NULL;
  uint8_t subsampling = 0;
  bool    has_730 = false;
  bool    allow_interrupt = false;
  uint8_t state = AMBIT_ASYNC_IDLE;
};
static ambit_async_result_t g_async;

// Every run owns these heap objects until a retained run explicitly transfers
// them to g_async. This guard covers object-allocation and dataclass::init()
// failures without duplicating pointer cleanup at each return. Edge times are
// optional for bench free-run comparisons and included in production runs.
struct pam_run_buffers_t {
  dataclass *d_env, *d_fluor, *d_fluoRef, *d_sun, *d_leaf, *d_730,
            *d_730Ref, *d_timing, *d_env_time, *d_edge_time;
  const bool record_edges;

  explicit pam_run_buffers_t(bool edges = false)
      : d_env(new (std::nothrow) dataclass),
        d_fluor(new (std::nothrow) dataclass),
        d_fluoRef(new (std::nothrow) dataclass),
        d_sun(new (std::nothrow) dataclass),
        d_leaf(new (std::nothrow) dataclass),
        d_730(new (std::nothrow) dataclass),
        d_730Ref(new (std::nothrow) dataclass),
        d_timing(new (std::nothrow) dataclass),
        d_env_time(new (std::nothrow) dataclass),
        d_edge_time(edges ? new (std::nothrow) dataclass : NULL),
        record_edges(edges) {}

  ~pam_run_buffers_t() {
    delete d_env;    delete d_fluor;  delete d_fluoRef;
    delete d_sun;    delete d_leaf;   delete d_730;
    delete d_730Ref; delete d_timing; delete d_env_time; delete d_edge_time;
  }

  bool allocated() const {
    return d_env != NULL && d_fluor != NULL && d_fluoRef != NULL &&
           d_sun != NULL && d_leaf != NULL && d_730 != NULL &&
           d_730Ref != NULL && d_timing != NULL && d_env_time != NULL &&
           (!record_edges || d_edge_time != NULL);
  }

  void release() {
    d_env = NULL;    d_fluor = NULL;  d_fluoRef = NULL;
    d_sun = NULL;    d_leaf = NULL;   d_730 = NULL;
    d_730Ref = NULL; d_timing = NULL; d_env_time = NULL; d_edge_time = NULL;
  }
};

void ambit_async_clear(void){
  delete g_async.d_env;    delete g_async.d_fluor;  delete g_async.d_fluoRef;
  delete g_async.d_sun;    delete g_async.d_leaf;   delete g_async.d_730;
  delete g_async.d_730Ref; delete g_async.d_timing; delete g_async.d_env_time;
  delete g_async.d_edge_time;
  g_async = ambit_async_result_t();   // re-init all pointers to NULL, state IDLE
}

uint8_t ambit_async_get_state(void){ return g_async.state; }


static void print_json_string(const char* value, size_t max_length){
  Serial.print('"');
  for (size_t i = 0; i < max_length && value[i] != '\0'; ++i){
    const uint8_t c = static_cast<uint8_t>(value[i]);
    if (c == '"' || c == '\\'){
      Serial.print('\\');
      Serial.print(static_cast<char>(c));
    }else if (c < 0x20){
      Serial.printf("\\u%04x", c);
    }else{
      Serial.print(static_cast<char>(c));
    }
  }
  Serial.print('"');
}

// Contract time numbers have at most 0.1 ms precision and never use exponent
// notation. Render four decimals, then remove only insignificant trailing zeros.
static void print_trace_time(double value){
  char text[32];
  ambit_trace_v3::format_time(value, text);
  Serial.print(text);
}

static void send_count_values(dataclass* data){
  Serial.print("\"v\":[");
  const uint16_t count = data->get_length();
  for (uint16_t i = 0; i < count; ++i){
    if (i > 0) Serial.print(',');
    Serial.print(ambit_trace_v3::clamp_count(data->pop()));
  }
  Serial.print(']');
}

static void send_series_clock(const uint8_t* protocol, uint8_t segment_count,
                              ambit_trace_v3::SeriesClock clock,
                              uint16_t value_count, dataclass* edge_time){
  if (edge_time != NULL){
    Serial.print("\"t\":[");
    ambit_trace_v3::for_each_recorded_time(
        protocol, segment_count, clock, edge_time->arr, edge_time->get_length(), value_count,
        [](uint16_t index, double value){
          if (index > 0) Serial.print(',');
          print_trace_time(value);
        });
    Serial.print(']');
    return;
  }
  const double tick_factor = static_cast<double>(ambit_calibration_local.tick_factor);
  const ambit_trace_v3::TimeModel model = ambit_trace_v3::analyze_time_model(
      protocol, segment_count, clock, tick_factor, value_count);
  if (model.regular){
    Serial.print("\"t0\":"); print_trace_time(model.t0);
    Serial.print(",\"dt\":"); print_trace_time(model.dt);
  }else{
    Serial.print("\"t\":[");
    ambit_trace_v3::for_each_time(
        protocol, segment_count, clock, tick_factor, value_count,
        [](uint16_t index, double value){
          if (index > 0) Serial.print(',');
          print_trace_time(value);
        });
    Serial.print(']');
  }
}

static void send_count_series(const char* name, dataclass* data,
                              const uint8_t* protocol, uint8_t segment_count,
                              ambit_trace_v3::SeriesClock clock, dataclass* edge_time){
  const uint16_t value_count = data->get_length();
  Serial.print('"'); Serial.print(name); Serial.print("\":{\"u\":\"count\",");
  send_series_clock(protocol, segment_count, clock, value_count, edge_time);
  Serial.print(',');
  send_count_values(data);
  Serial.print('}');
}

static void send_leaf_temp_series(dataclass* env, dataclass* env_time){
  uint16_t count = env->get_length();
  const uint16_t time_count = env_time->get_length();
  if (time_count < count) count = time_count;

  Serial.print("\"leaf_temp\":{\"u\":\"Cel\",\"t\":[");
  for (uint16_t i = 0; i < count; ++i){
    if (i > 0) Serial.print(',');
    print_trace_time(static_cast<double>(env_time->pop()) / 1000.0);
  }
  Serial.print("],\"v\":[");
  for (uint16_t i = 0; i < count; ++i){
    if (i > 0) Serial.print(',');
    const int16_t centi_c = static_cast<int16_t>(env->pop() & 0xFFFFU);
    char value[16];
    ambit_trace_v3::format_leaf_temp(centi_c, value);
    Serial.print(value);
  }
  Serial.print("]}");
}

static void send_protocol_segments(const uint8_t* protocol, uint8_t segment_count){
  Serial.print("\"segments\":[");
  for (uint8_t i = 0; i < segment_count; ++i){
    if (i > 0) Serial.print(',');
    const ambit_trace_v3::Segment segment =
        ambit_trace_v3::decode_segment(protocol + static_cast<uint16_t>(i) * 8U);
    Serial.printf("{\"pulses\":%u,\"freq\":%u,\"actinic\":%u}",
                  segment.pulses, segment.freq, segment.actinic);
  }
  Serial.print(']');
}

static void send_trace_v3_json(uint8_t segment_count, const uint8_t* protocol,
                               uint32_t duration_ms, dataclass* d_env,
                               dataclass* d_env_time, dataclass* d_fluor,
                               dataclass* d_fluoRef, dataclass* d_sun,
                               dataclass* d_leaf, dataclass* d_730,
                               dataclass* d_730Ref, dataclass* edge_time){
  static_assert(sizeof(ambit_calibration_info_t) == 140,
                "cal_version must hash the frozen 140-byte calibration struct");
  const uint32_t cal_version = esp_rom_crc32_le(
      0, reinterpret_cast<const uint8_t*>(&ambit_calibration_local),
      sizeof(ambit_calibration_local));
  char sensor_id[18];
  ambit_trace_v3::format_sensor_id(ESP.getEfuseMac(), sensor_id);

  Serial.print("{\"schema\":\"ambit.trace/3\",\"sensor_id\":");
  print_json_string(sensor_id, sizeof(sensor_id));
  Serial.print(",\"device\":");
  print_json_string(ambit_calibration_local.ambit_name,
                    sizeof(ambit_calibration_local.ambit_name));
  Serial.printf(",\"time\":{\"duration_ms\":%lu},\"protocol\":{",
                static_cast<unsigned long>(duration_ms));
  send_protocol_segments(protocol, segment_count);
  Serial.printf(",\"cal_version\":\"%08lx\",\"tick_factor\":",
                static_cast<unsigned long>(cal_version));
  print_trace_time(ambit_calibration_local.tick_factor);
  Serial.printf(",\"gains\":[%u,%u,%u,%u,%u,%u]},\"series\":{",
                adpd_gains_config.Fluo, adpd_gains_config.FluoRef,
                adpd_gains_config.IR, adpd_gains_config.IRRef,
                adpd_gains_config.Sun, adpd_gains_config.Leaf);

  send_count_series("fluo_630_signal", d_fluor, protocol, segment_count,
                    ambit_trace_v3::SeriesClock::MAIN, edge_time);
  Serial.print(',');
  send_count_series("fluo_630_ref", d_fluoRef, protocol, segment_count,
                    ambit_trace_v3::SeriesClock::MAIN, edge_time);
  if (d_sun->available){
    Serial.print(',');
    send_count_series("ambient_sun_vis", d_sun, protocol, segment_count,
                      ambit_trace_v3::SeriesClock::AMBIENT, edge_time);
  }
  if (d_leaf->available){
    Serial.print(',');
    send_count_series("ambient_leaf_ir", d_leaf, protocol, segment_count,
                      ambit_trace_v3::SeriesClock::AMBIENT, edge_time);
  }
  if (d_730->available){
    Serial.print(',');
    send_count_series("refl_730_signal", d_730, protocol, segment_count,
                      ambit_trace_v3::SeriesClock::REFLECTION, edge_time);
  }
  if (d_730Ref->available){
    Serial.print(',');
    send_count_series("refl_730_ref", d_730Ref, protocol, segment_count,
                      ambit_trace_v3::SeriesClock::REFLECTION, edge_time);
  }
  Serial.print(',');
  send_leaf_temp_series(d_env, d_env_time);
  Serial.print("}}");
}

// ── Shared per-sample store: free-run run_arr_type1 + triggered run_arr_trigger ──
// One readout `ret` (0 sun-vis, 1 leaf-ir, 2/3 fluo signal dark/lit, 4/5 fluo
// reference dark/lit, 6/7 730 signal/reference) -> calibration at the result
// boundary -> channel buffers (+ the every-8 subsampling accumulator `buf_opt`) ->
// optional PLOTTING line. `counter` is the 0-based index of this sample within its
// line. Extracted VERBATIM from run_arr_type1 so the two acquisition engines cannot
// drift apart (plans/DETERMINISTIC_ADPD.md §5 invariant 1). Wire-touching: what is
// stored here is what pam_send_results streams, so HW_CONFORMANCE.md covers it.
static void pam_store_type1_sample(const uint32_t* ret, uint8_t num_integration, uint8_t _type,
                                   uint8_t subsampling, uint32_t counter, float_t leaf_temp,
                                   uint32_t* buf_opt,
                                   dataclass* d_fluor, dataclass* d_fluoRef, dataclass* d_sun,
                                   dataclass* d_leaf, dataclass* d_730, dataclass* d_730Ref){
  uint32_t ploter1 = 0, ploter2 = 0;
  // 0: sun-vis; 1: leaf-ir; 2: fluoS_dark; 3: fluoS_lit; 4: fluoR_dark; 5: fluoR_lit; 6: Reflect_signal; 7: reflect_ref
  // Apply each stored baseline exactly once at the result boundary.
  const uint32_t calibrated_fluor = apply_adpd_calibration(
      ambit_calibration::S630, calc_signal(ret[2], ret[3], num_integration));
  const uint32_t calibrated_fluo_ref = apply_adpd_calibration(
      ambit_calibration::R630, calc_signal(ret[4], ret[5], num_integration));
  const uint32_t calibrated_sun = apply_adpd_calibration(ambit_calibration::SUN, ret[0]);
  const uint32_t calibrated_leaf = apply_adpd_calibration(ambit_calibration::LEAF, ret[1]);
  const uint32_t calibrated_730 = _type == 1
      ? apply_adpd_calibration(ambit_calibration::S730, ret[6]) : 0;
  const uint32_t calibrated_730_ref = _type == 1
      ? apply_adpd_calibration(ambit_calibration::R730, ret[7]) : 0;
  d_fluor->put(calibrated_fluor);
  d_fluoRef->put(calibrated_fluo_ref);


  // save option data
  if (subsampling > 0){
    if (subsampling == 1){ // every point
      d_sun->put(calibrated_sun);
      d_leaf->put(calibrated_leaf);
      if (_type == 1){d_730->put(calibrated_730);d_730Ref->put(calibrated_730_ref);} // ir enabled

    }else if (subsampling == 2){
      buf_opt[0] += calibrated_sun;
      buf_opt[1] += calibrated_leaf;
      if (_type == 1){
        buf_opt[2] += calibrated_730;
        buf_opt[3] += calibrated_730_ref;
      }

      if (counter % 8 == 7){
        d_sun->put(buf_opt[0]/8);
        d_leaf->put(buf_opt[1]/8);
        if(_type == 1){d_730->put(buf_opt[2]/8);d_730Ref->put(buf_opt[3]/8);}
        for (uint8_t i = 0; i < 4; i++) buf_opt[i] = 0;
      }
    }
  }

  if (CONNECTION_TYPE == CONNECTION_TYPES::PLOTTING){
    ploter1 = calibrated_fluor;
    ploter2 = calibrated_fluo_ref;
    if (ploter2 == 0){
      ploter2 = 1;
      ploter1 = 0;
    }
    if (_type == 1) {
      Serial.printf("T:%2.3f,F:%3.4f,S:%d,R:%d,7:%d,7R:%d,Sun:%d,L:%d\n", leaf_temp, (float)ploter1/(float)ploter2, ploter1, ploter2, calibrated_730, calibrated_730_ref, calibrated_sun, calibrated_leaf);
    }else if (_type == 2){
      Serial.printf("T:%2.3f,F:%3.4f,S:%d,R:%d,Sun:%d,L:%d\n", leaf_temp, (float)ploter1/(float)ploter2, ploter1, ploter2, calibrated_sun, calibrated_leaf);            }
    Serial.flush();
  }
}

// Shared end-of-run sink for the array engines. Three mutually exclusive outputs,
// json_output -> one canonical v3 object on Serial; retain -> hand the
// result buffers (including env/edge offsets) to the async holder for FETCH; otherwise stream
// them now via pam_send_results on the active CONNECTION_TYPE. Returns true when
// buffer ownership moved to g_async — the caller must then NOT delete them.
static bool pam_finish_results(dataclass* d_env, dataclass* d_fluor, dataclass* d_fluoRef,
                               dataclass* d_sun, dataclass* d_leaf, dataclass* d_730,
                               dataclass* d_730Ref, dataclass* d_timing, dataclass* d_env_time,
                               uint8_t length, const uint8_t* arr, uint8_t subsampling, bool has_730, bool allow_interrupt,
                               bool json_output, bool retain, int64_t run_tick_begin,
                               dataclass* edge_time = NULL){
  if (json_output) {
    // Capture before serialization: duration covers acquisition, not UART transfer.
    const int64_t run_tick_end = esp_timer_get_time();
    send_trace_v3_json(length, arr,
                       ambit_trace_v3::duration_ms(run_tick_begin, run_tick_end),
                       d_env, d_env_time, d_fluor, d_fluoRef, d_sun, d_leaf,
                       d_730, d_730Ref, edge_time);
    return false;
  }
  d_timing->put((uint32_t) run_tick_begin);          // Change 3: run start tick (us)
  d_timing->put((uint32_t) esp_timer_get_time());    //           run end tick (us)
  if (retain){
    // Parallel protocol: transfer ownership of the buffers to the async holder
    // instead of streaming + freeing. The host fetches them later (cmd 24).
    ambit_async_clear(); // a direct retained caller may replace an unfetched run
    g_async.d_env = d_env; g_async.d_fluor = d_fluor; g_async.d_fluoRef = d_fluoRef;
    g_async.d_sun = d_sun; g_async.d_leaf = d_leaf; g_async.d_730 = d_730;
    g_async.d_730Ref = d_730Ref; g_async.d_timing = d_timing;
    g_async.d_env_time = d_env_time;
    g_async.d_edge_time = edge_time;
    g_async.state = AMBIT_ASYNC_DONE;
    g_async.subsampling = subsampling; g_async.has_730 = has_730;
    g_async.allow_interrupt = allow_interrupt;
    return true;
  }
  pam_send_results(d_env, d_fluor, d_fluoRef, d_sun, d_leaf, d_730, d_730Ref,
                   d_timing, d_env_time, subsampling, has_730, allow_interrupt, edge_time);
  return false;
}

// Keep the existing entry point so text, JSON, cmd 21 and retained cmd 22 all
// select the same deterministic engine without changing their wire commands.
int run_arr_type1(uint8_t length, uint8_t* arr, bool led_persist, bool allow_interrupt, bool json_output, bool retain){
  return run_arr_trigger(length, arr, led_persist, allow_interrupt, json_output, retain);
}

// Preserved for explicit bench comparisons; production array commands use the
// entry point above. Calibration and legacy non-array measurements keep their
// own acquisition paths.
int run_arr_type1_freerun(uint8_t length, uint8_t* arr, bool led_persist, bool allow_interrupt, bool json_output, bool retain){
  ambit_trace_v3::RunCounts run_counts;
  if (!ambit_trace_v3::validate_run_protocol(
          arr, length, MAX_DATACLASS_SIZE - 1U, &run_counts)) return -1;

  if (adpd_mode != ADPD_CONFIG_MODE::ARRAY_MODE1){
    conf_slow_FR_1();
    ESP_LOGW(TAG, "Run array was not configured!");
  }
  // set to max possible bytes
  uint8_t expected_readout = 8;
  uint8_t expected_readout_bytes = expected_readout * 3;
  const uint8_t num_integration = 1;
  const unsigned int start_t0 = millis();
  const int64_t run_tick_begin = esp_timer_get_time();   // Change 3: TIMING - us at run start

  // Validation above computed in uint32_t and proved every value fits the
  // dataclass limit, so these narrowing conversions cannot wrap.
  uint16_t data_count[] = {
      static_cast<uint16_t>(run_counts.main),
      static_cast<uint16_t>(run_counts.ambient),
      static_cast<uint16_t>(run_counts.reflection),
      0,
  };
  ESP_LOGV(TAG, "Sample & Ref: %d, optionals: %d", data_count[0], data_count[1]);

  pam_run_buffers_t buffers;
  if (!buffers.allocated()) return -1;
  dataclass *d_env = buffers.d_env;
  dataclass *d_fluor = buffers.d_fluor;       // fluorescence signal
  dataclass *d_fluoRef = buffers.d_fluoRef;   // fluorescence reference
  dataclass *d_sun = buffers.d_sun;           // sun-side ambient
  dataclass *d_leaf = buffers.d_leaf;         // leaf-side ambient
  dataclass *d_730 = buffers.d_730;           // 730nm reflectance signal
  dataclass *d_730Ref = buffers.d_730Ref;     // 730nm reference
  dataclass *d_timing = buffers.d_timing;     // run begin/end ticks
  dataclass *d_env_time = buffers.d_env_time; // v3 env offsets from run start


  if (!(d_env->init(512))) return -1;
  if (!(d_env_time->init(512))) return -1;
  if (!(d_timing->init(2))) return -1;
  if (!( (d_fluor->init(data_count[0])) && (d_fluoRef->init(data_count[0])) )) return -1;
  if (data_count[1] > 0){
    if (!( (d_sun->init(data_count[1])) && (d_leaf->init(data_count[1])) )) return -1;}
  if (data_count[2] > 0){
    if (!( (d_730->init(data_count[2])) && (d_730Ref->init(data_count[2])) )) return -1;
  }


  ESP_LOGV(TAG, "Memory allocation completed");


  // variables for each trace
  uint8_t pc = 0;
  uint8_t _type = 0;
  uint8_t farred = 0, actinic = 0, subsampling = 0;
  uint16_t num_ptx = 0, freq = 0;

  // data counter and buffer
  // [sun-amb, leaf-ir, lit_leaf-ir, dark_leaf-ir, lit_leaf-ref, dark_leaf-ref]
  uint32_t ret[expected_readout] = {0};
  uint32_t counter = 0;
  uint16_t fifo_c = 0;
  uint8_t watch_dog_timer = 0;
  int32_t tmp_var = 0;
  uint32_t buf_opt[4] = {0};
  uint32_t _tmparr = 0;
  uint8_t _repeats = 1;
  uint32_t light_sleep_time = 1;
  float_t leaf_temp = 0.0;
  unsigned int env_timer1 = millis();
  bool measure_temperature = false;
  bool interrupt_run = false;

  _tmparr = PAM_get_env(4, start_t0);
  d_env->put(_tmparr);
  // The contract anchors the pre-loop sample to run start. Later samples use
  // the device clock directly, preserving their actual irregular cadence.
  d_env_time->put(0);
  leaf_temp = (int16_t) (_tmparr & 0xFFFF) / 100.0;


  adpd.STOP();
  while (pc < length){
    if (interrupt_run) break;
    _type = *(arr + pc * 8);   //get line type
    if ((_type == 1) || (_type == 2)){  // all channels
      arr_line_parse_type1((arr + pc * 8), &farred, &num_ptx, &freq, &actinic, &subsampling, NULL);
      adpd.run_freq(freq);
      adpd.clear_fifo();
      light_sleep_time = (1000/freq);
      // Direct/openJII and Ambyte runs deliberately share this cadence. Keeping
      // separate policies made path A report one temperature while the same
      // protocol over the FSM reported the run's irregular env series.
      measure_temperature = (light_sleep_time > 20) && measure_temp && actinic < 50;


      if (_type == 1){ // use IR reflect
        if (farred == 1){ // whether use actinic IR   
          adpd.num_ts(9);
          _repeats = int(400/freq);
          if (freq < 3) _repeats = 250;
          if (_repeats == 0) _repeats = 1;
          for (uint8_t i = 3; i < 9;i++) adpd.repeats_only(i, 1, _repeats);
        }
        else{
          adpd.num_ts(3);
        }
        expected_readout = 8;
        expected_readout_bytes = expected_readout * 3;
      }else{ // NO IR
        adpd.num_ts(2);
        expected_readout = 6;
        expected_readout_bytes = expected_readout * 3;
      }

      if (actinic > 3){
        AS_LED_Current(actinic);
        AS_LED_ON();
      }else{
        AS_LED_OFF();
        AS_LED_Current(0);
      }


      counter = 0;
      for (uint8_t i = 0; i < 4; i++) buf_opt[i] = 0;
      adpd.RUN();
      delay(2);
      while (counter < num_ptx){
        if (interrupt_run) break;
        fifo_c = adpd.fifo_count();
        while (fifo_c >= expected_readout_bytes){ // read all bytes from FIFO
          adpd.readfifo(expected_readout, 3, ret);
          fifo_c -= expected_readout_bytes;
          if (counter == num_ptx) break;
          pam_store_type1_sample(ret, num_integration, _type, subsampling, counter, leaf_temp, buf_opt,
                                 d_fluor, d_fluoRef, d_sun, d_leaf, d_730, d_730Ref);
          counter++;
          watch_dog_timer = 0;
        }

        // do light sleep
        //esp_sleep_enable_timer_wakeup(1000);
        if (counter + 10 < num_ptx){  // a lot of measurements
          // do temperature measurement?
          if (measure_temperature && (millis() - env_timer1 > 2000)){
            _tmparr = PAM_get_env(4, start_t0);
            d_env->put(_tmparr);
            d_env_time->put(millis() - start_t0);
            leaf_temp = (int16_t) (_tmparr & 0xFFFF) / 100.0;
            env_timer1 = millis();
            esp_sleep_enable_timer_wakeup(1000);
          }
          else esp_sleep_enable_timer_wakeup(light_sleep_time * 8000);

        }else if (counter + 2 < num_ptx){ // not many 
          esp_sleep_enable_timer_wakeup(light_sleep_time * 1000);
        }else{
          esp_sleep_enable_timer_wakeup(1000);
        }
        // run interrupted by serial input "S"
        interrupt_run = PAM_interrupt(allow_interrupt, false);
        if (!interrupt_run) esp_light_sleep_start();
        interrupt_run = PAM_interrupt(allow_interrupt, true);
      }
      
      adpd.STOP();
      if (!led_persist) AS_LED_OFF();
      digitalWrite(1, LOW);
    }
    pc += 1;
  }

  if (interrupt_run){
    digitalWrite(STF_FLASH_PIN, LOW);
    adpd.STOP();
    AS_LED_OFF();
  };


  if (pam_finish_results(d_env, d_fluor, d_fluoRef, d_sun, d_leaf, d_730, d_730Ref, d_timing, d_env_time,
                         length, arr, subsampling, data_count[2] > 0, allow_interrupt,
                         json_output, retain, run_tick_begin)){
    buffers.release();
    return 0;   // holder owns the buffers now — do NOT delete
  }

  return 0;

}

// ── Async run-start / fetch (parallel trigger/poll/fetch protocol) ──────────
// Blocks to completion (like the synchronous run) but retains the results, so
// the host can trigger every sensor back-to-back and collect them afterwards.
int ambit_async_run_start(uint8_t length, uint8_t* arr, bool led_persist, bool allow_interrupt){
  ambit_async_clear();          // drop any stale, un-fetched result first
  int rc = run_arr_type1(length, arr, led_persist, allow_interrupt, false, true /*retain*/);
  if (rc == 0 && g_async.d_env != NULL){
    g_async.state = AMBIT_ASYNC_DONE;
  } else {
    ambit_async_clear();        // partial/failed run — free whatever stuck
    g_async.state = AMBIT_ASYNC_ERROR;
  }
  return rc;
}

// Stream the retained arrays to the ambyte over the existing AMBYTE FSM, then
// free them. Caller (cmd 24) has already written ESP_CMD_DONE and will write
// ESP_CMD_END after this returns.
int ambit_async_fetch(void){
  if (g_async.state != AMBIT_ASYNC_DONE || g_async.d_env == NULL) return -1;
  uint8_t saved = CONNECTION_TYPE;
  CONNECTION_TYPE = CONNECTION_TYPES::AMBYTE;
  pam_send_results(g_async.d_env, g_async.d_fluor, g_async.d_fluoRef, g_async.d_sun,
                   g_async.d_leaf, g_async.d_730, g_async.d_730Ref, g_async.d_timing,
                   g_async.d_env_time, g_async.subsampling, g_async.has_730,
                   g_async.allow_interrupt, g_async.d_edge_time);
  CONNECTION_TYPE = saved;
  ambit_async_clear();
  return 0;
}


void adpd_trigger(void){
    digitalWrite(10, HIGH);
    delayMicroseconds(1);
    digitalWrite(10, LOW);
}



int run_trigger_spacer(uint16_t length, uint8_t interval, bool change_act, uint8_t act, bool interrrupt){

  if (length > 3000) return -1;
  adpd.STOP();

  if (adpd_mode != ADPD_CONFIG_MODE::ARRAY_MODE1) conf_slow_FR_1();

  digitalWrite(10, LOW);
  adpd.gpio_config.GPIO0_cfg = 1;
  adpd.gpio_config.SYNC_GPIO = 0;
  adpd.gpio_config.EXT_SYNC_EN = 1;
  adpd.gpio_setup(&(adpd.gpio_config));
  adpd_mode = ADPD_CONFIG_MODE::ARRAY_SLOW;

  gpio_sleep_set_direction(GPIO_NUM_10, GPIO_MODE_OUTPUT);
  gpio_sleep_set_pull_mode(GPIO_NUM_10, GPIO_PULLDOWN_ONLY);
  


  // set to max possible bytes
  uint8_t expected_readout = 8;
  uint8_t expected_readout_bytes = expected_readout * 3;
  const uint32_t _wait_time_ms = interval * 100;
  const uint8_t num_integration = 1;
  const unsigned int start_t0 = millis();
  const int64_t run_tick_begin = esp_timer_get_time();   // Change 3: TIMING - us at run start

    // data counter and buffer
  // [sun-amb, leaf-ir, lit_leaf-ir, dark_leaf-ir, lit_leaf-ref, dark_leaf-ref]
  uint32_t ret[expected_readout] = {0};
  uint16_t fifo_c = 0;
  uint8_t watch_dog_timer = 0;
  int32_t tmp_var = 0;
  uint32_t buf_opt[4] = {0};
  uint32_t _tmparr = 0;
  uint32_t read_fluor, read_fluoRef, read_sun, read_leaf, read_7, read_7Ref;
  float_t leaf_temp = 0.0;

  unsigned int env_timer1 = millis(), trigger_timer = 0, expected_millis = 0;
  int waiting_time = 0;
  bool measure_temperature = false;
  bool interrupt_run = false;
  esp_sleep_enable_timer_wakeup(90000);

  dataclass *d_env = new dataclass; //
  dataclass *d_fluor = new dataclass; // fluorescence signal
  dataclass *d_fluoRef = new dataclass; // fluorescence reference

  dataclass *d_sun = new dataclass; // sun-side ambient
  dataclass *d_leaf = new dataclass;  // leaf-side ambient
  dataclass *d_730 = new dataclass; // 730nm reflectance signal
  dataclass *d_730Ref = new dataclass;  // 730nm reference
  dataclass *d_timing = new dataclass;  // Change 3: [tick_begin, tick_end] controller ticks (us)

  int _func_ret = -1;
  if (!(d_env->init(512))) goto del_classes;
  if (!(d_timing->init(2))) goto del_classes;
  if (!( (d_fluor->init(length)) && (d_fluoRef->init(length)) )) goto del_classes;
  if (!( (d_sun->init(length)) && (d_leaf->init(length)) )) goto del_classes;
  if (!( (d_730->init(length)) && (d_730Ref->init(length)) )) goto del_classes;
  

  _tmparr = PAM_get_env(4, start_t0);
  d_env->put(_tmparr);
  leaf_temp = (int16_t) (_tmparr & 0xFFFF) / 100.0;
  env_timer1 = millis();


  adpd.clear_fifo();
  adpd.run_freq(10);
  adpd.num_ts(3);
  adpd.RUN();
  delay(5);

  if(change_act){
    if (act == 0) AS_LED_OFF();
    if (act > 0) {
      AS_LED_Current(act);
      AS_LED_ON();
      }
  }
  
  for (uint16_t n = 0; n < length; n++){
    fifo_c = 0;
    adpd_trigger();
    trigger_timer = millis();
    expected_millis = trigger_timer + _wait_time_ms;
    delay(1);
    while (fifo_c != expected_readout_bytes){
      fifo_c = adpd.fifo_count();
      if (fifo_c >= expected_readout_bytes) break;
      if (millis() - trigger_timer > 100) break;
    }
    if (fifo_c < expected_readout_bytes){
      ESP_LOGE(TAG, "NOT ENOUGH IN FIFO");
      break;
    }
    adpd.readfifo(expected_readout, 3, ret);
    if (fifo_c > expected_readout_bytes){
      adpd.clear_fifo();
      ESP_LOGE(TAG, "Extra %d byte in FIFO", fifo_c - expected_readout_bytes);
    }

    read_fluor = apply_adpd_calibration(ambit_calibration::S630, calc_signal(ret[2], ret[3], num_integration)); d_fluor->put(read_fluor);
    read_fluoRef = apply_adpd_calibration(ambit_calibration::R630, calc_signal(ret[4], ret[5], num_integration)); d_fluoRef->put(read_fluoRef);
    read_sun = apply_adpd_calibration(ambit_calibration::SUN, ret[0]); d_sun->put(read_sun);
    read_leaf = apply_adpd_calibration(ambit_calibration::LEAF, ret[1]); d_leaf->put(read_leaf);
    read_7 = apply_adpd_calibration(ambit_calibration::S730, ret[6]); d_730->put(read_7);
    read_7Ref = apply_adpd_calibration(ambit_calibration::R730, ret[7]); d_730Ref->put(read_7Ref);


    if (CONNECTION_TYPE == CONNECTION_TYPES::PLOTTING){
      Serial.printf("T:%2.3f,F:%3.4f,S:%d,R:%d,7:%d,7R:%d,Sun:%d,L:%d\n", leaf_temp, (float)read_fluor/(float)read_fluoRef, read_fluor, read_fluoRef, read_7, read_7Ref, read_sun, read_leaf);
      Serial.flush();
    }



    if (interrupt_run) break;
    if (millis() > expected_millis) continue; // overdue
    waiting_time = expected_millis - millis();

    if ((n % 8 == 7) && (waiting_time > 100)){
      if (millis() - env_timer1 > 2000){
        _tmparr = PAM_get_env(4, start_t0);
        d_env->put(_tmparr);
        leaf_temp = (int16_t) (_tmparr & 0xFFFF) / 100.0;
        env_timer1 = millis();
      }      
    }    

    

    
    waiting_time = expected_millis - millis();
    while (waiting_time > 250){
      esp_sleep_enable_timer_wakeup((waiting_time - 50) * 1000);
      interrupt_run = PAM_interrupt(interrrupt, false);
      if (!interrupt_run) esp_light_sleep_start();
      interrupt_run = PAM_interrupt(interrrupt, true);
      if (interrupt_run) break;
      waiting_time = expected_millis - millis();
    }
    if (interrupt_run) break;
    waiting_time = expected_millis - millis();
    if (waiting_time > 1) delay(waiting_time);     
  } /// End of Loop


  adpd.STOP();
  adpd.clear_fifo();

  // Trigger-spacer always produces the full 7-channel set (subsampling=1, has_730=true),
  // sent unconditionally. This path never runs as COMPUTER, so pam_send_results' COMPUTER
  // branch is inert here; the AMBYTE branch is identical to the former inline block.
  d_timing->put((uint32_t) run_tick_begin);          // Change 3: run start tick (us)
  d_timing->put((uint32_t) esp_timer_get_time());    //           run end tick (us)
  pam_send_results(d_env, d_fluor, d_fluoRef, d_sun, d_leaf, d_730, d_730Ref,
                   d_timing, NULL, 1, true, interrrupt);

  _func_ret = 0;
  del_classes:
    delete d_fluor;
    delete d_fluoRef;
    delete d_sun;
    delete d_leaf;
    delete d_730;
    delete d_730Ref;
    delete d_env;
    delete d_timing;
    
  adpd.gpio_config.GPIO0_cfg = 0;
  adpd.gpio_config.EXT_SYNC_EN = 0;
  adpd.gpio_setup(&(adpd.gpio_config));
  adpd_mode = ADPD_CONFIG_MODE::ARRAY_MODE1;        
  return _func_ret;
}


// ═════════════════════════════════════════════════════════════════════════════
// Exact-N triggered acquisition — plans/DETERMINISTIC_ADPD.md (Phase 1)
// ═════════════════════════════════════════════════════════════════════════════
// run_arr_type1 puts the ADPD6100 in free-run (GO=1, internal TIMESLOT_PERIOD =
// run_freq(freq)) and only STOP()s once num_ptx samples have been READ from the
// FIFO. num_ptx therefore bounds the samples stored, not the timeslot sequences
// executed: between the last useful FIFO read and STOP() the sequencer keeps
// firing LED pulses, and at high freq the light-sleep cadence lets many
// sequences run per wake. The leaf receives an unknown, rate-dependent number
// of extra 630 nm pulses and the emitted count is not reproducible.
//
// Here the same per-line protocol is acquired in EXT_SYNC: one rising edge on
// ESP32 GPIO10 -> ADPD GPIO0 launches exactly one full timeslot sequence and the
// internal period timer is gated off. A software-paced loop fires exactly
// num_ptx edges at period 1/freq, reads one sequence after each, and aborts —
// never stores a partial sample — if an edge is lost. Sequences == edges ==
// stored == N. Storage, calibration, subsampling and sinks are the helpers
// shared with run_arr_type1, so a given line yields the same bytes.

// Per-sample bound from the edge to a full readout. Well above every measured or
// computed sequence time (plan §4.7: ~0.7-2 ms at num_ts=3, ~3 ms far-red); a
// miss means the edge was lost (rate above the ceiling, or a chip fault), and
// the run aborts rather than desyncing (plan §4.5).
static constexpr uint32_t kTrigSampleTimeoutUs = 20000;
// Light-sleep only for gaps longer than this; below it the wake latency would
// overshoot the edge, so the loop busy-waits.
static constexpr int64_t kTrigSleepMinGapUs = 3000;
// Wake at least this early and busy-wait the remainder to the edge. The light-sleep
// timer runs on the ESP's 136 kHz RC slow clock (ESP8685 DS §4.1.3.3): calibrated at
// boot but percent-level over temperature, so the margin also scales with the gap
// (kTrigSleepMarginPct) — a fixed 1.5 ms would be overrun by a 1 s sleep at 1 % error.
static constexpr int64_t kTrigSleepMarginUs = 1500;
static constexpr int64_t kTrigSleepMarginPct = 2;
// EXT_SYNC pulse width. The ADPD's low-frequency state machine runs at 960 kHz
// (ADPD6000 DS "Low Frequency Oscillator"), a 1.04 µs tick; the legacy 1 µs
// adpd_trigger() pulse is one tick wide and can straddle a boundary. Five ticks costs
// nothing at any rate this path can reach (plan §5 invariant 8).
static constexpr uint32_t kTrigPulseUs = 5;

// ── Core-quiet window (plan §5 invariant 11, §8 sessions 8-9) ────────────────────
// A running ESP core couples into the ADPD's 730 nm slot: with the core busy-waiting
// through the sequence r_730 spread is 2.4x free-run and its mean 1.6 % low, s_730 2x,
// and the fluor dark level shifts ~12 counts. With the core light-sleeping through the
// sequence every one of those differences vanishes (free-run only ever looked clean
// because run_arr_type1 sleeps between FIFO drains). Neither SPI silence nor slot
// timing nor integration changes it. So after each edge the engine takes the core
// off the bus and off the clock for ~t_seq:
//   LIGHT_SLEEP  requested kTrigQuietSleepReqUs -> actual ~820-880 µs on the C3 (the
//                SDK refuses shorter requests and adds ~300 µs entry/exit). Full parity.
//   WFI          task blocked on a one-shot esp_timer, idle task halts the core clock.
//                ~half the improvement (r_730 sd 63-71 vs 88 busy vs 40 asleep), µs cost.
//   BUSY         only when even WFI does not fit; never chosen for freq <= 1 kHz.
// Chosen per line from the period: sleep if the period leaves room for the worst-case
// sleep plus the read-out, else WFI. The diag knobs (tsleepq/twfi/tquiet) override.
enum TrigQuietMode : uint8_t { TRIG_QUIET_BUSY = 0, TRIG_QUIET_WFI = 1, TRIG_QUIET_SLEEP = 2 };
static constexpr uint32_t kTrigQuietSleepReqUs   = 500;   // requested; actual ~820-880 µs
static constexpr int64_t  kTrigQuietSleepCostUs  = 950;   // worst observed actual + margin
static constexpr uint32_t kTrigQuietWfiUs        = 450;   // ~t_seq(410 µs) + margin
static constexpr int64_t  kTrigReadBudgetUs      = 150;   // poll + block read (46-55 us measured, V2) + store
static TrigQuietMode g_trig_quiet_mode = TRIG_QUIET_BUSY;  // set per line in run_arr_trigger
static int32_t g_trig_poll_rc = 0;   // driver code of the last FIFO_BYTE_COUNT poll in trig_fire_and_wait

static TrigQuietMode trig_pick_quiet_mode(int64_t period_us){
  if (period_us >= kTrigQuietSleepCostUs + kTrigReadBudgetUs) return TRIG_QUIET_SLEEP;   // <= ~750 Hz
  if (period_us >= (int64_t)kTrigQuietWfiUs + kTrigReadBudgetUs) return TRIG_QUIET_WFI;  // <= ~1.25 kHz
  return TRIG_QUIET_BUSY;
}
// Settle after RUN() in EXT_SYNC before the first edge. Measured (PHASE3_HANDOFF 1.3,
// unit AD88): 1 ms works, 0 ms loses the first edge every time (−4). Kept at 5 ms for
// unit-to-unit margin — it is paid once per line, not per sample.
static constexpr uint32_t kTrigArmSettleMs = 5;
// An edge counts as late only beyond this. The busy-wait exits at >= next_trigger
// and the timestamp is taken a call later, so every edge reads 8-9 µs "late" by
// construction (V1 bench: max_late_us 8-9 at every rate). Real overshoot — a sleep
// wake that missed the margin — is tens to thousands of µs.
static constexpr uint32_t kTrigLateThresholdUs = 50;
// Internal TIMESLOT_PERIOD parked while EXT_SYNC drives the sequencer (plan §4.3).
// Variable rather than constant so the `tpark` diagnostic can test whether the
// parked period influences anything in EXT_SYNC (V1 saw 3x more r_730 noise than
// free-run; the datasheet says the period counter is bypassed).
static uint32_t g_trig_park_hz = 10;
// Quiet interval after the edge before the first FIFO_BYTE_COUNT poll. 0 = poll from the
// edge (the V0/V1 behaviour). Experiment knob (`tquiet`): the raw dumps showed slot-C
// channel-2 noise tracks ESP SPI activity during the sequence — free-run with the ESP
// asleep gives r_730 sd ≈ 40, any engine that polls the count through the sequence
// gives ≈ 85–105 — so a blind wait of ≈ t_seq with the bus silent is the test.
static uint32_t g_trig_quiet_us = 0;
// Experiment knob (`tsleepq`): light-sleep the ESP for this long right after the edge,
// so the core is asleep while the ADPD sequence runs. SPI silence alone did not change
// the slot-C noise (quiet 0..400 µs: r_730 sd 78-96, free-run with a sleeping core 42),
// which leaves "core awake" as the remaining difference. 0 = off.
static uint32_t g_trig_sleepq_us = 0;
// Experiment knob (`twfi`): block the task on a one-shot esp_timer for this long after the
// edge, so the scheduler runs the idle task (wait-for-interrupt, core clock halted) instead
// of a busy-wait. Light sleep with the core asleep removed the slot-C noise entirely
// (r_730 sd 88 -> 40 = free-run) but is refused below ~1 ms of requested sleep, which
// caps the rate near 400 Hz; WFI has µs-level entry cost. 0 = off.
static uint32_t g_trig_wfi_us = 0;
// Phase 3 knobs (plans/PHASE3_HANDOFF.md 1.1 / 1.3). twarm: extra wait after arming and
// before the FIRST edge of each line, to test whether the post-idle transient is time-based.
// tarm: overrides kTrigArmSettleMs (5 ms after RUN()) to find the smallest that still works.
static uint32_t g_trig_warm_ms = 0;
static uint32_t g_trig_arm_ms  = kTrigArmSettleMs;

// ── Warm-up sequences (plan §4.10, PHASE3_HANDOFF 1.1) ──────────────────────────
// After minutes of idle the first two sequences of a run read off on every channel
// (r_630 −4.6 % then +5.2 %, leaf +17.8 %, bench 2026-09-03), in both engines, and a
// 100 ms wait before the first edge does NOT remove it — it is per-sequence, not
// time-based. Back-to-back runs and line boundaries inside a run never show it. So the
// run fires kTrigWarmupSequences extra edges after arming its first line, with the LED
// drivers at zero current (kTrigWarmupDark), reads and discards them, then starts
// storing. The leaf sees no light before its first stored sample; invariant 2 reads
// "lit sequences == stored". Cost ≈ 3 × (t_seq + read) + 2 arm cycles ≈ 12 ms per run.
static constexpr uint8_t kTrigWarmupSequences = 3;

// PLOTTING (arrunt1) prints one ~80-character line per sample and flushes it: ≈7 ms at
// 115200 baud, inside the pacing loop. Measured (PHASE3_HANDOFF 1.4): 200 Hz → every edge
// 1.4 ms late, 500 Hz → 4.4 ms late; 50 Hz → late=0. Live plotting above this rate cannot
// be exact, so the line is refused (−7) instead of silently mistimed; arrunt2 dumps after
// the run and has no cap.
static constexpr uint16_t kTrigPlotMaxHz = 50;

// Highest rate a line may ask for. Above it the loop would still count exactly but every
// edge fires late and the run silently completes at the ceiling (5 kHz request → 1.54 kHz
// measured, V1). User decision 2026-09-03: refuse (−8) rather than mistime. 2 kHz is the
// highest rate verified exact-count (gate V3: 100 k samples, worst lateness 67 µs); the chip
// itself tops out near 2.3 kHz (t_seq ≈ 410 µs).
static constexpr uint16_t kTrigMaxHz = 2000;
static uint8_t g_trig_warmup_n = kTrigWarmupSequences;   // `twarmn` knob for verification
// The warm-up sequences run with every LED driver at zero current, so the sample receives no
// light before its first stored sample (user requirement: never pulse the leaf without a
// measurement). Bench 2026-09-03 (`twarmdark`, unit AD88, 240 s idle): dark warm-up settles
// every channel exactly as well as lit warm-up (first samples within 1 % vs −3.5/+5 % r_630,
// +17.8 % leaf, +7 % r_730 without warm-up) — the settling is in the front end, not the LED
// drivers. Cost: two extra STOP/RUN cycles (≈2 × arm settle) at the start of a run.
static constexpr bool kTrigWarmupDark = true;
static uint8_t g_trig_warm_dark = kTrigWarmupDark ? 1 : 0;   // `twarmdark` knob for experiments

// LED power registers of the measuring slots: B (630, driver 1 = I620), C (730, driver 2 = I720),
// D..I (far-red, driver 2 = IR). Written in standby only.
static void trig_set_led_currents(bool on){
  using namespace jii::adpd6000;
  uint16_t v;
  v = on ? (uint16_t) adpd_current_config.I620 : 0;          // slot B: driver1 bits [6:0]
  adpd.write_reg(reg::for_slot(reg::kLedPower12A, Slot::B), &v);
  v = on ? (uint16_t)(adpd_current_config.I720 << 8) : 0;    // slot C: driver2 bits [14:8]
  adpd.write_reg(reg::for_slot(reg::kLedPower12A, Slot::C), &v);
  v = on ? (uint16_t)(adpd_current_config.IR << 8) : 0;      // far-red slots D..I: driver2
  for (uint8_t sl = (uint8_t) Slot::D; sl <= (uint8_t) Slot::I; sl++)
    adpd.write_reg(reg::for_slot(reg::kLedPower12A, static_cast<Slot>(sl)), &v);
}
static esp_timer_handle_t g_trig_wfi_timer = NULL;
static TaskHandle_t g_trig_wfi_task = NULL;
static void trig_wfi_timer_cb(void*){
  if (g_trig_wfi_task) xTaskNotifyGive(g_trig_wfi_task);
}

// Far-red lines run num_ts(9): the FIFO is complete after ts0..ts2, but the six
// illumination-only slots (ts3..ts8, `repeats` pulses each, 0 FIFO bytes) are
// STILL firing. An edge sent into that tail is swallowed, so the period is floored
// to the whole sequence and far-red runs at min(freq, ceiling) rather than aborting.
// MEASURED 2026-09-03 (`tseqfr`, PHASE3_HANDOFF 1.2, unit AD88): the whole sequence is
// 2.55 ms at repeats=1 and grows 2.47 ms per extra repeat (2: 4.9, 4: 9.4, 40: 99 ms).
// The earlier estimate 1000 + 2200·n was 25 % long at n=1 and 10 % SHORT at n=40,
// where a 10 Hz far-red line (n = 400/10 = 40) has ≈1 % of its 100 ms period spare.
// 10 % margin on the measurement: the slot timing runs on the ADPD's untrimmed RC
// clocks and varies unit to unit (plans/ADPD_OSC_TRIM.md). Far-red lines whose
// period is below this floor run slower than requested; TIMING shows it.
static inline int64_t trig_farred_sequence_us(uint8_t repeats){
  const int64_t measured = 2550 + 2470LL * ((int64_t)repeats - 1);
  return measured + measured / 10;
}

// ── EXT_SYNC arm / disarm, shared by the triggered run and the diagnostics ──────
// GPIO0_cfg=1 (input), SYNC_GPIO=0 (GPIO0 is the sync source), EXT_SYNC_EN=1: the
// sequencer runs one full timeslot sequence per rising edge and the internal
// period timer is gated off. GPIO10 (the edge source) is driven LOW first and
// held LOW as an output through light sleep — a floating pin across the
// sleep/wake transition can produce an edge the ADPD would count (plan §4.4).
static void trig_arm_ext_sync(void){
  digitalWrite(10, LOW);
  adpd.gpio_config.GPIO0_cfg = 1;
  adpd.gpio_config.SYNC_GPIO = 0;
  adpd.gpio_config.EXT_SYNC_EN = 1;
  adpd.gpio_setup(&(adpd.gpio_config));
  gpio_sleep_set_direction(GPIO_NUM_10, GPIO_MODE_OUTPUT);
  gpio_sleep_set_pull_mode(GPIO_NUM_10, GPIO_PULLDOWN_ONLY);
}

// Restore free-run: STOP, drain, EXT_SYNC off, GPIO0 tristate. A leftover
// EXT_SYNC_EN=1 silently breaks the next free-run arrun (it would wait for edges
// that never come), so every exit of every EXT_SYNC user passes through here
// (plan §5 invariant 3).
static void trig_disarm_ext_sync(void){
  adpd.STOP();
  adpd.clear_fifo();
  adpd.gpio_config.GPIO0_cfg = 0;
  adpd.gpio_config.EXT_SYNC_EN = 0;
  adpd.gpio_config.SYNC_GPIO = 0;
  adpd.gpio_setup(&(adpd.gpio_config));
  digitalWrite(10, LOW);
}

// Fire one edge and wait, µs-bounded, for `expected_bytes` in the FIFO. Returns
// true with *fifo_c set when the sequence landed; false on a lost edge.
static bool trig_edge_suppressed(void);   // AMBIT_DIAG_TRIGGER fault injection; false in release
static void trig_overflow_injection(void); // AMBIT_DIAG_TRIGGER fault injection; no-op in release
static void trig_quiet_sleep(uint32_t req_us);   // light-sleep the core through the sequence
static void trig_quiet_wfi(uint32_t us);         // block the task on a one-shot timer (idle -> WFI)
static void trig_sleep_through_sequence(void);   // tsleepq knob
static void trig_wfi_through_sequence(void);     // twfi knob
static bool trig_fire_and_wait(uint8_t expected_bytes, int64_t* t_trig, uint16_t* fifo_c){
  trig_overflow_injection();
  *t_trig = esp_timer_get_time();
  if (!trig_edge_suppressed()){
    digitalWrite(10, HIGH);
    delayMicroseconds(kTrigPulseUs);
    digitalWrite(10, LOW);
  }
  if (g_trig_sleepq_us || g_trig_wfi_us || g_trig_quiet_us){   // diag overrides
    if (g_trig_sleepq_us) trig_sleep_through_sequence();
    if (g_trig_wfi_us) trig_wfi_through_sequence();
    if (g_trig_quiet_us){
      while ((uint32_t)(esp_timer_get_time() - *t_trig) < g_trig_quiet_us) { }
    }
  }else if (g_trig_quiet_mode == TRIG_QUIET_SLEEP){
    trig_quiet_sleep(kTrigQuietSleepReqUs);
  }else if (g_trig_quiet_mode == TRIG_QUIET_WFI){
    trig_quiet_wfi(kTrigQuietWfiUs);
  }
  *fifo_c = 0;
  g_trig_poll_rc = jii::adpd6000::kOk;
  while ((uint32_t)(esp_timer_get_time() - *t_trig) < kTrigSampleTimeoutUs){
    uint16_t c = 0;
    const int32_t rc = adpd.fifo_count(&c);
    if (rc != jii::adpd6000::kOk){          // I/O error, or count > 640 (kOutOfRange): not a
      g_trig_poll_rc = rc;                  // silent zero any more — the caller aborts
      return false;
    }
    *fifo_c = c;
    if (c >= expected_bytes) return true;
  }
  return false;
}

// Non-blocking interrupt poll. PAM_interrupt() spins up to 15 ms when the input
// is idle — harmless in free-run, where the FIFO buffers the stall, fatal to edge
// pacing here. Only consult it once a byte is actually pending.
static bool trig_poll_interrupt(bool allow){
  if (!allow || Serial.available() <= 0) return false;
  return PAM_interrupt(allow, false);
}

// Pacing statistics of the last triggered run, for gate V1j (mean interval, drift,
// sleep-wake overshoot). Recorded on every run — a few integer ops per sample — and
// read back by the AMBIT_DIAG_TRIGGER-only `tstat` console verb.
struct trig_run_stats_t {
  uint32_t samples = 0;        // edges fired
  uint32_t late_count = 0;     // edges fired after their planned instant
  uint32_t max_late_us = 0;    // worst overshoot of the planned instant
  uint32_t residual_count = 0; // FIFO held more than one sequence after an edge (=> abort)
  uint32_t residual_bytes = 0; // the byte count that caused the abort
  uint32_t residual_sample = 0;// 1-based sample index at which it happened
  uint32_t count_glitches = 0; // FIFO_BYTE_COUNT read != expected once, == expected on re-read
  uint32_t glitch_bytes = 0;   // the value that first read (last glitch)
  uint32_t glitch_sample = 0;  // 1-based sample index of the last glitch
  uint8_t  quiet_mode = 0;     // TrigQuietMode used by the last line (0 busy, 1 wfi, 2 sleep)
  uint8_t  warmup_seqs = 0;    // discarded warm-up sequences fired at the start of the run
  int32_t  io_error = 0;       // driver code of the failing FIFO count / read (result -6)
  uint32_t fifo_status = 0;    // FIFO_STATUS register (0x0000) read at abort: bit13 OFLOW, bit14 UFLOW
  uint32_t read_max_us = 0;    // longest readfifo_block() (poll-exit to data in hand)
  uint32_t leftover_count = 0; // AMBIT_DIAG_TRIGGER only: FIFO_BYTE_COUNT != 0 right after a read
  uint32_t sleepq_rejects = 0; // esp_light_sleep_start() returned != ESP_OK (did not sleep)
  uint32_t sleepq_min_us = 0;  // shortest / longest measured sleep (0 = none attempted)
  uint32_t sleepq_max_us = 0;
  int      result = 0;         // ArrTriggerResult of the run
};
static trig_run_stats_t g_trig_stats;

#ifdef AMBIT_DIAG_TRIGGER
// Fault injection for gates V1g/V1h: `tdrop,<n>` makes the n-th edge (1-based) of the
// next run_arr_trigger() a no-op — the wait then times out exactly as a lost edge would
// — so the abort reply and the EXT_SYNC teardown can be exercised on the bench. An
// over-requested rate cannot provoke this: the loop simply runs at the ceiling.
// One-shot: cleared when it fires. 0 = disarmed.
static uint32_t g_diag_drop_edge = 0;
void diag_drop_edge(uint32_t n){
  g_diag_drop_edge = n;
  Serial.printf("tdrop: edge %u of the next arrunt will be skipped%s\n", n, n ? "" : " (disarmed)");
  Serial.flush();
}
#endif

static void trig_quiet_sleep(uint32_t req_us){
  const int64_t t0 = esp_timer_get_time();
  esp_sleep_enable_timer_wakeup(req_us);
  const esp_err_t rc = esp_light_sleep_start();       // GPIO10 is held LOW through sleep (arm)
  const uint32_t slept = (uint32_t)(esp_timer_get_time() - t0);
  if (rc != ESP_OK) g_trig_stats.sleepq_rejects++;
  if (g_trig_stats.sleepq_min_us == 0 || slept < g_trig_stats.sleepq_min_us) g_trig_stats.sleepq_min_us = slept;
  if (slept > g_trig_stats.sleepq_max_us) g_trig_stats.sleepq_max_us = slept;
}
static void trig_sleep_through_sequence(void){ trig_quiet_sleep(g_trig_sleepq_us); }

static void trig_wfi_through_sequence(void){ trig_quiet_wfi(g_trig_wfi_us); }
static void trig_quiet_wfi(uint32_t us){
  if (g_trig_wfi_timer == NULL){
    const esp_timer_create_args_t args = { .callback = trig_wfi_timer_cb, .arg = NULL,
                                           .dispatch_method = ESP_TIMER_TASK, .name = "trig_wfi" };
    if (esp_timer_create(&args, &g_trig_wfi_timer) != ESP_OK) return;
  }
  g_trig_wfi_task = xTaskGetCurrentTaskHandle();
  const int64_t t0 = esp_timer_get_time();
  esp_timer_start_once(g_trig_wfi_timer, us);
  ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));          // idle task runs WFI meanwhile
  const uint32_t waited = (uint32_t)(esp_timer_get_time() - t0);
  if (g_trig_stats.sleepq_min_us == 0 || waited < g_trig_stats.sleepq_min_us) g_trig_stats.sleepq_min_us = waited;
  if (waited > g_trig_stats.sleepq_max_us) g_trig_stats.sleepq_max_us = waited;
}

#ifdef AMBIT_DIAG_TRIGGER
static uint32_t g_diag_overflow_at = 0;
void diag_overflow_at(uint32_t n){
  g_diag_overflow_at = n;
  Serial.printf("tovf: FIFO will be overflowed before sample %u of the next arrunt%s\n", n, n ? "" : " (disarmed)");
  Serial.flush();
}
#endif
static void trig_overflow_injection(void){
#ifdef AMBIT_DIAG_TRIGGER
  if (g_diag_overflow_at != 0 && g_trig_stats.samples + 1 == g_diag_overflow_at){
    g_diag_overflow_at = 0;
    for (uint8_t i = 0; i < 31; i++){                 // 31 x 24 B = 744 B > 640 B FIFO
      digitalWrite(10, HIGH); delayMicroseconds(kTrigPulseUs); digitalWrite(10, LOW);
      delayMicroseconds(600);                          // let each sequence finish (~410 us)
    }
  }
#endif
}

// At an abort, capture FIFO_STATUS (0x0000) so tstat can show OFLOW/UFLOW and the count.
static void trig_record_fifo_status(void){
  const int32_t st = adpd.read_reg(jii::adpd6000::reg::kFifoStatus);
  g_trig_stats.fifo_status = st < 0 ? 0xFFFFFFFFu : (uint32_t)st;
}

static bool trig_edge_suppressed(void){
#ifdef AMBIT_DIAG_TRIGGER
  if (g_diag_drop_edge != 0 && g_trig_stats.samples + 1 == g_diag_drop_edge){
    g_diag_drop_edge = 0;
    return true;
  }
#endif
  return false;
}

// Share main's decoded protocol bounds with the triggered engine. In particular,
// reject zero-rate/zero-count active lines and wide totals before allocating or
// touching the chip; uint16 preprocessing alone could wrap an oversized trace.
static int validate_trigger_protocol(uint8_t length, uint8_t* arr,
                                     ambit_trace_v3::RunCounts* counts){
  if (!ambit_trace_v3::validate_run_protocol(arr, length, MAX_DATACLASS_SIZE - 1U, counts))
    return ARR_TRIG_BAD_LINE;
  for (uint8_t pc = 0; pc < length; pc++){
    const uint8_t* line = arr + pc * 8;
    if (line[0] != 1 && line[0] != 2) continue;
    const uint16_t num_ptx = line[3] + (line[2] << 8);
    const uint16_t freq    = line[5] + (line[4] << 8);
    if (num_ptx > 0 && freq == 0) return ARR_TRIG_BAD_LINE;
    if (num_ptx > 0 && freq > kTrigMaxHz) return ARR_TRIG_RATE_LIMIT;
    if (num_ptx > 0 && CONNECTION_TYPE == CONNECTION_TYPES::PLOTTING && freq > kTrigPlotMaxHz)
      return ARR_TRIG_PLOT_RATE;
  }
  return ARR_TRIG_OK;
}

int run_arr_trigger_validate(uint8_t length, uint8_t* arr){
  return validate_trigger_protocol(length, arr, NULL);
}

int run_arr_trigger(uint8_t length, uint8_t* arr, bool led_persist, bool allow_interrupt,
                    bool json_output, bool retain){
  ambit_trace_v3::RunCounts run_counts;
  const int validation = validate_trigger_protocol(length, arr, &run_counts);
  g_trig_stats = trig_run_stats_t();
  g_trig_stats.result = validation;
  if (validation != ARR_TRIG_OK) return validation;

  if (adpd_mode != ADPD_CONFIG_MODE::ARRAY_MODE1) conf_slow_FR_1();

  // Fluor slot on-chip integration is 1 (preset_config_2(1, 1) in conf_slow_FR_1);
  // the calc_signal divisor must stay equal to it (plan §5 invariant 5).
  const uint8_t num_integration = 1;
  const unsigned int start_t0 = millis();
  const int64_t run_tick_begin = esp_timer_get_time();

  // The boundary check above proved that these totals fit the buffers.
  uint16_t data_count[] = {
      static_cast<uint16_t>(run_counts.main),
      static_cast<uint16_t>(run_counts.ambient),
      static_cast<uint16_t>(run_counts.reflection),
      0,
  };

  // Every local is declared before the first goto (single-exit cleanup).
  uint8_t pc = 0, _type = 0, farred = 0, actinic = 0, subsampling = 0;
  uint16_t num_ptx = 0, freq = 0;
  uint8_t expected_readout = 8, expected_readout_bytes = 24;
  uint32_t ret[8] = {0};
  uint32_t counter = 0;
  uint16_t fifo_c = 0;
  uint32_t buf_opt[4] = {0};
  uint32_t _tmparr = 0;
  uint8_t _repeats = 1;
  uint32_t period_ms_int = 1;             // run_arr_type1's `light_sleep_time`: gates the env resample
  int64_t period_us = 1000000, next_trigger = 0, t_trig = 0, now_us = 0, farred_floor = 0;
  int64_t gap_us = 0, margin_us = 0;
  float_t leaf_temp = 0.0;
  unsigned int env_timer1 = millis();
  bool measure_temperature = false;
  bool interrupt_run = false;
  bool ext_sync_on = false;
  bool warmed_up = false;
  int _func_ret = ARR_TRIG_ABORT;

  // All triggered transports carry actual ESP edge times. The binary host gets
  // additive array 9; JSON uses the same buffer directly. RAII covers allocation
  // failures and transfers all ten buffers together for retained cmd 22/FETCH.
  pam_run_buffers_t buffers(true);
  dataclass *d_env = buffers.d_env;
  dataclass *d_fluor = buffers.d_fluor;
  dataclass *d_fluoRef = buffers.d_fluoRef;
  dataclass *d_sun = buffers.d_sun;
  dataclass *d_leaf = buffers.d_leaf;
  dataclass *d_730 = buffers.d_730;
  dataclass *d_730Ref = buffers.d_730Ref;
  dataclass *d_timing = buffers.d_timing;
  dataclass *d_env_time = buffers.d_env_time;
  dataclass *edge_time = buffers.d_edge_time;

  _func_ret = ARR_TRIG_NOMEM;
  if (!buffers.allocated()) goto cleanup;
  if (!edge_time->init(data_count[0])) goto cleanup;
  if (!(d_env->init(512))) goto cleanup;
  if (!(d_env_time->init(512))) goto cleanup;
  if (!(d_timing->init(2))) goto cleanup;
  if (!((d_fluor->init(data_count[0])) && (d_fluoRef->init(data_count[0])))) goto cleanup;
  if (data_count[1] > 0){
    if (!((d_sun->init(data_count[1])) && (d_leaf->init(data_count[1])))) goto cleanup;
  }
  if (data_count[2] > 0){
    if (!((d_730->init(data_count[2])) && (d_730Ref->init(data_count[2])))) goto cleanup;
  }
  _func_ret = ARR_TRIG_ABORT;

  _tmparr = PAM_get_env(4, start_t0);
  d_env->put(_tmparr);
  d_env_time->put(0);
  leaf_temp = (int16_t) (_tmparr & 0xFFFF) / 100.0;
  env_timer1 = millis();

  adpd.STOP();
  ambit_boot_gesture_pause();          // LED edges at ~100 Hz spoof the BOOT reset gesture (§8)
  trig_arm_ext_sync();
  ext_sync_on = true;
  adpd_mode = ADPD_CONFIG_MODE::ARRAY_SLOW;

  while (pc < length){
    if (interrupt_run) break;
    _type = *(arr + pc * 8);
    if ((_type == 1) || (_type == 2)){
      arr_line_parse_type1((arr + pc * 8), &farred, &num_ptx, &freq, &actinic, &subsampling, NULL);
      // Park the internal period at 100 ms. EXT_SYNC gates the timer (tidle shows
      // zero self-triggers), but if that ever failed the leak would be slow and
      // visible rather than a kHz pulse train (plan §4.3).
      adpd.run_freq(g_trig_park_hz);
      adpd.clear_fifo();
      period_us = 1000000LL / freq;        // freq > 0: validated above
      period_ms_int = (1000/freq);
      // Match run_arr_type1 across transports: sample temperature every 2 s on
      // slow, low-actinic lines. Any pacing delay is visible in recorded edge times.
      measure_temperature = (period_ms_int > 20) && measure_temp && actinic < 50;

      if (_type == 1){
        if (farred == 1){
          adpd.num_ts(9);
          _repeats = int(400/freq);
          if (freq < 3) _repeats = 250;
          if (_repeats == 0) _repeats = 1;
          for (uint8_t i = 3; i < 9;i++) adpd.repeats_only(i, 1, _repeats);
        }else{
          adpd.num_ts(3);
        }
        expected_readout = 8;
      }else{ // NO IR
        adpd.num_ts(2);
        expected_readout = 6;
      }
      expected_readout_bytes = expected_readout * 3;
      farred_floor = (farred == 1) ? trig_farred_sequence_us(_repeats) : 0;
      g_trig_quiet_mode = trig_pick_quiet_mode(period_us > farred_floor ? period_us : farred_floor);
      g_trig_stats.quiet_mode = g_trig_quiet_mode;

      if (actinic > 3){
        AS_LED_Current(actinic);
        AS_LED_ON();
      }else{
        AS_LED_OFF();
        AS_LED_Current(0);
      }

      counter = 0;
      for (uint8_t i = 0; i < 4; i++) buf_opt[i] = 0;
      adpd.RUN();                          // GO=1 in EXT_SYNC: armed, waits for the first edge
      delay(g_trig_arm_ms);
      if (g_trig_warm_ms) delay(g_trig_warm_ms);   // Phase 3 1.1 experiment (time-based: refuted)
      if (!warmed_up){                     // first active line of the run: discard the settling sequences
        if (g_trig_warm_dark && g_trig_warmup_n){   // experiment: warm up with the LEDs dark
          adpd.STOP(); trig_set_led_currents(false); adpd.RUN(); delay(g_trig_arm_ms);
        }
        for (uint8_t w = 0; w < g_trig_warmup_n; w++){
          if (!trig_fire_and_wait(expected_readout_bytes, &t_trig, &fifo_c)){
            _func_ret = (g_trig_poll_rc == jii::adpd6000::kOk) ? ARR_TRIG_LOST_TRIGGER : ARR_TRIG_IO_ERROR;
            goto cleanup;
          }
          if (adpd.readfifo_block(expected_readout, 3, ret) != jii::adpd6000::kOk){
            _func_ret = ARR_TRIG_IO_ERROR;
            goto cleanup;
          }
          g_trig_stats.warmup_seqs++;
          // far-red: do not re-trigger into the illumination tail
          if (farred_floor){ while (esp_timer_get_time() - t_trig < farred_floor) { } }
        }
        if (g_trig_warm_dark && g_trig_warmup_n){   // restore the currents, re-arm
          adpd.STOP(); trig_set_led_currents(true); adpd.RUN(); delay(g_trig_arm_ms);
        }
        warmed_up = true;
      }

      next_trigger = esp_timer_get_time();
      while (counter < num_ptx){
        // ── pace to the edge: light-sleep the long part of the gap, busy-wait the rest ──
        now_us = esp_timer_get_time();
        while ((gap_us = next_trigger - now_us) > kTrigSleepMinGapUs){
          margin_us = gap_us * kTrigSleepMarginPct / 100;
          if (margin_us < kTrigSleepMarginUs) margin_us = kTrigSleepMarginUs;
          esp_sleep_enable_timer_wakeup((uint64_t)(gap_us - margin_us));
          interrupt_run = trig_poll_interrupt(allow_interrupt);
          if (!interrupt_run) esp_light_sleep_start();
          interrupt_run = PAM_interrupt(allow_interrupt, true);   // cheap: only acts on a UART wake
          if (interrupt_run) break;
          now_us = esp_timer_get_time();
        }
        if (interrupt_run) break;
        while (esp_timer_get_time() < next_trigger) { /* fine busy-wait to the edge */ }

        // ── one edge, one sequence, one µs-bounded readout ──
        if (!trig_fire_and_wait(expected_readout_bytes, &t_trig, &fifo_c)){
          if (g_trig_poll_rc == jii::adpd6000::kOutOfRange){
            _func_ret = ARR_TRIG_FIFO_DESYNC;    // count > 640: the FIFO is not ours any more
            g_trig_stats.residual_count++;
            trig_record_fifo_status();
          }else if (g_trig_poll_rc != jii::adpd6000::kOk){
            _func_ret = ARR_TRIG_IO_ERROR;       // SPI fault on the count read
            g_trig_stats.io_error = g_trig_poll_rc;
          }else{
            _func_ret = ARR_TRIG_LOST_TRIGGER;   // never store a partial / desynced sample
          }
          goto cleanup;
        }
        g_trig_stats.samples++;
        if (t_trig > next_trigger){
          const uint32_t late_us = (uint32_t)(t_trig - next_trigger);
          if (late_us > kTrigLateThresholdUs) g_trig_stats.late_count++;
          if (late_us > g_trig_stats.max_late_us) g_trig_stats.max_late_us = late_us;
        }
        // Pace the next edge from THIS edge, not from the read, so the mean interval
        // is exactly 1/freq; the far-red floor keeps the edge out of the LED tail.
        next_trigger = t_trig + period_us;
        if (next_trigger < t_trig + farred_floor) next_trigger = t_trig + farred_floor;

        // One edge is one sequence is exactly expected_readout_bytes: the poll only
        // exits at >= expected, so anything above it is a sequence we did not ask for
        // (tidle rules out self-triggering) or a FIFO we did not own. That is a
        // desync, and the datasheet specifies CLEAR_FIFO "while not operating", so
        // the run aborts instead of clearing in GO mode (plan §4.1, §9).
        // FIFO_BYTE_COUNT is a register the chip updates while we read it over SPI;
        // one inconsistent value is a read glitch (V1: a single != at sample 1 of a
        // type-2 line), a persistent one is real extra data. Re-read once.
        if (fifo_c != expected_readout_bytes){
          delayMicroseconds(5);
          const uint16_t again = adpd.fifo_count();
          if (again == expected_readout_bytes){
            g_trig_stats.count_glitches++;
            g_trig_stats.glitch_bytes = fifo_c;
            g_trig_stats.glitch_sample = counter + 1;
            fifo_c = again;
          }else{
            g_trig_stats.residual_count++;
            g_trig_stats.residual_bytes = again;
            g_trig_stats.residual_sample = counter + 1;
            trig_record_fifo_status();
            _func_ret = ARR_TRIG_FIFO_DESYNC;
            goto cleanup;
          }
        }
        // One SPI transaction for the whole readout (Phase 2). The return code is checked:
        // a transport fault here would otherwise store zeros as data.
        {
          const int64_t t_read = esp_timer_get_time();
          const int32_t rc = adpd.readfifo_block(expected_readout, 3, ret);
          const uint32_t took = (uint32_t)(esp_timer_get_time() - t_read);
          if (took > g_trig_stats.read_max_us) g_trig_stats.read_max_us = took;
          if (rc != jii::adpd6000::kOk){
            g_trig_stats.io_error = rc;
            _func_ret = ARR_TRIG_IO_ERROR;
            goto cleanup;
          }
#ifdef AMBIT_DIAG_TRIGGER
          uint16_t left = 0;                        // gate V2: FIFO empty after every read
          if (adpd.fifo_count(&left) == jii::adpd6000::kOk && left != 0) g_trig_stats.leftover_count++;
#endif
        }

        {
          const int64_t offset_us = t_trig - run_tick_begin;
          // Valid protocols fit within ~34 min at 1 Hz; still fail explicitly
          // if a diagnostic delay or stalled run exceeds the 71-min us range.
          if (offset_us < 0 || offset_us > UINT32_MAX){
            _func_ret = ARR_TRIG_ABORT;
            goto cleanup;
          }
          edge_time->put(static_cast<uint32_t>(offset_us));
        }
        pam_store_type1_sample(ret, num_integration, _type, subsampling, counter, leaf_temp, buf_opt,
                               d_fluor, d_fluoRef, d_sun, d_leaf, d_730, d_730Ref);
        counter++;

        // In-run env resample: same cadence and guards as run_arr_type1. The MLX read
        // takes a few ms; it only runs on slow lines (period > 20 ms) so it fits the gap.
        if (counter + 10 < num_ptx && measure_temperature && (millis() - env_timer1 > 2000)){
          _tmparr = PAM_get_env(4, start_t0);
          d_env->put(_tmparr);
          d_env_time->put(millis() - start_t0);
          leaf_temp = (int16_t) (_tmparr & 0xFFFF) / 100.0;
          env_timer1 = millis();
        }
        interrupt_run = trig_poll_interrupt(allow_interrupt);
      }

      adpd.STOP();
      if (!led_persist) AS_LED_OFF();
      digitalWrite(STF_FLASH_PIN, LOW);
    }
    pc += 1;
  }

  // Interrupted (host sent AMBYTE_INTR): as in run_arr_type1, what was acquired is
  // still delivered — the binary host waits for a reply — and the return is OK.
  if (interrupt_run){
    digitalWrite(STF_FLASH_PIN, LOW);
    adpd.STOP();
    AS_LED_OFF();
  }

  if (pam_finish_results(d_env, d_fluor, d_fluoRef, d_sun, d_leaf, d_730, d_730Ref,
                                           d_timing, d_env_time, length, arr, subsampling, data_count[2] > 0, allow_interrupt,
                                           json_output, retain, run_tick_begin,
                                           edge_time)){
    buffers.release();
  }
  _func_ret = ARR_TRIG_OK;

cleanup:
  // Single exit for every path: bad alloc, lost edge, desync, interrupt, completion.
  g_trig_stats.result = _func_ret;
  g_trig_quiet_mode = TRIG_QUIET_BUSY;   // per-line state; tseq/tidle/tratio must not inherit it
  adpd.STOP();
  if (ext_sync_on){
    trig_disarm_ext_sync();
    adpd_mode = ADPD_CONFIG_MODE::ARRAY_MODE1;
    ambit_boot_gesture_resume();
  }
  if (_func_ret != ARR_TRIG_OK){
    if (!led_persist) AS_LED_OFF();
    digitalWrite(STF_FLASH_PIN, LOW);
  }
  return _func_ret;
}


// ═════════════════════════════════════════════════════════════════════════════
// Actinic modulation — frequency response of fluorescence (plans/FREQ_RESPONSE_BENCH.md)
// ═════════════════════════════════════════════════════════════════════════════
// FAST PATH (from feat/chop-gaps). Adafruit setLEDCurrent()/enableLED() cost ≈8 I2C
// transfers each (bank select, read-modify-writes, bank restore), ≈0.6 ms. Holding
// CFG0.REG_BANK=1 for the whole run makes a level change ONE write of the LED register
// (0x74: bit 7 LED_ACT, bits 6:0 drive, I = 4 + 2·drive mA), ≈70 µs at 400 kHz. With
// REG_BANK=1 the registers at 0x80+ (spectral data, status) are unreachable, so every
// exit restores CFG0. LED_ACT drives the LDR pin only while CONFIG(0x70).LED_SEL is set;
// act_fast_begin() sets it with a raw write after forcing the LED off, so arming never
// flashes the leaf. Nothing else may use the I2C bus while the bank is held (the in-run
// MLX resample of run_arr_trigger has no equivalent here).
// LEVELS follow the protocol actinic byte: 0..3 = off, 4..255 mA in 2 mA steps
// (255 -> drive 125 = 254 mA). The register reaches 258 mA; nothing here goes beyond what
// a protocol line can already command.
static constexpr uint8_t  kActAddr          = 0x39;     // ADDR_I2C_AS7341
static constexpr uint8_t  kActRegConfig     = 0x70;     // LED_SEL bit 3 (bank 1)
static constexpr uint8_t  kActRegLed        = 0x74;     // LED_ACT bit 7, LED_DRIVE bits 6:0 (bank 1)
static constexpr uint8_t  kActRegCfg0       = 0xA9;     // REG_BANK bit 4
static constexpr uint8_t  kActBankBit       = 0x10;
static constexpr uint8_t  kActLedSel        = 0x08;
static constexpr uint8_t  kActLedAct        = 0x80;
static constexpr uint16_t kActMaxMa         = 255;

struct act_fast_stats_t {
  uint32_t writes = 0;          // LED level writes (act_set)
  uint32_t errors = 0;          // first attempts that failed (NACK / bus error)
  uint32_t write_min_us = 0;    // one level write, start -> STOP done (a retry included)
  uint32_t write_max_us = 0;
};
static act_fast_stats_t g_act;
static bool    g_act_bank_held = false;
static uint8_t g_act_cfg0      = 0;     // CFG0 as found, REG_BANK cleared

static bool act_reg_write(uint8_t reg, uint8_t value){
  Wire.beginTransmission(kActAddr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

static bool act_reg_read(uint8_t reg, uint8_t* value){
  Wire.beginTransmission(kActAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t) kActAddr, (uint8_t) 1) != 1) return false;
  *value = (uint8_t) Wire.read();
  return true;
}

static inline uint8_t act_led_byte(uint16_t ma){
  if (ma <= 3) return 0;                                   // LED_ACT clear: off
  if (ma > kActMaxMa) ma = kActMaxMa;
  return (uint8_t)(kActLedAct | ((ma - 4) / 2));
}

static inline uint16_t act_actual_ma(uint16_t ma){
  const uint8_t b = act_led_byte(ma);
  return (b & kActLedAct) ? (uint16_t)(4 + 2 * (b & 0x7F)) : 0;
}

// One level change = one I2C transfer, with one retry on a bus error (never leave the LED
// at the wrong level for a whole period). *t_done = end of the transfer, i.e. when the
// register latched (the STOP condition).
static bool act_set(uint16_t ma, int64_t* t_done){
  const uint8_t v = act_led_byte(ma);
  const int64_t t0 = esp_timer_get_time();
  bool ok = act_reg_write(kActRegLed, v);
  if (!ok){ g_act.errors++; ok = act_reg_write(kActRegLed, v); }
  const int64_t t1 = esp_timer_get_time();
  const uint32_t took = (uint32_t)(t1 - t0);
  if (g_act.writes == 0 || took < g_act.write_min_us) g_act.write_min_us = took;
  if (took > g_act.write_max_us) g_act.write_max_us = took;
  g_act.writes++;
  if (t_done) *t_done = t1;
  return ok;
}

// LED off, CFG0 restored, then the Adafruit helpers, so LED_SEL / LED_ACT / drive end up
// exactly as AS_LED_OFF() + AS_LED_Current(0) leave them for the next protocol. Their
// setBank() is a read-modify-write of CFG0, so it also clears a REG_BANK the two raw
// restores failed to clear. Idempotent.
// leave_on: restore the bank only and keep the LED at its last level (consecutive runs of a
// frequency sweep must not put the leaf in the dark between frequency points). The Adafruit
// view then matches a protocol line with led_persist; the next run or line takes over.
static void act_fast_end(bool leave_on = false){
  if (g_act_bank_held){
    if (!leave_on) act_reg_write(kActRegLed, 0);
    if (!act_reg_write(kActRegCfg0, g_act_cfg0)) act_reg_write(kActRegCfg0, g_act_cfg0);
  }
  if (!leave_on){
    AS_LED_OFF();
    AS_LED_Current(0);
  }
  g_act_bank_held = false;
}

// REG_BANK=1, LED register set to `initial_ma` (0 = off), then LED_SEL=1: the LED never
// shows any level but the first one asked for, and a persisted sweep goes straight from the
// previous run's last level to this run's first. False (bus restored) if the AS7341 is absent.
static bool act_fast_begin(uint16_t initial_ma = 0){
  g_act = act_fast_stats_t();
  g_act_bank_held = false;
  if (!as7341_setup) check_AS7341();
  if (!as7341_setup) return false;
  uint8_t cfg0 = 0, config = 0;
  if (!act_reg_read(kActRegCfg0, &cfg0)) return false;
  g_act_cfg0 = (uint8_t)(cfg0 & ~kActBankBit);
  if (!act_reg_write(kActRegCfg0, (uint8_t)(cfg0 | kActBankBit))) return false;
  g_act_bank_held = true;
  if (!act_reg_write(kActRegLed, act_led_byte(initial_ma)) ||
      !act_reg_read(kActRegConfig, &config) ||
      !act_reg_write(kActRegConfig, (uint8_t)(config | kActLedSel))){
    act_fast_end();
    return false;
  }
  return true;
}

// Production optics (conf_slow_FR_1) with `num_ts` slots — 2 = a type-2 line (sun, leaf,
// s_dark, s_lit, r_dark, r_lit), 3 = type-1 (+ s730, r730) — EXT_SYNC armed, and
// kTrigWarmupSequences discarded sequences (the first readouts after arming settle,
// DETERMINISTIC_ADPD §8 item 1.1). The actinic stays at whatever the caller set.
static bool act_adpd_arm(uint8_t num_ts, uint8_t readout){
  adpd.STOP();
  conf_slow_FR_1();
  adpd.num_ts(num_ts);
  ambit_boot_gesture_pause();          // LED edges near 100 Hz spoof the BOOT reset gesture
  trig_arm_ext_sync();
  adpd.clear_fifo();
  adpd.run_freq(g_trig_park_hz);
  adpd.RUN();
  delay(kTrigArmSettleMs);
  g_trig_quiet_mode = TRIG_QUIET_BUSY;
  uint32_t ret[8];
  int64_t t = 0;
  uint16_t c = 0;
  for (uint8_t w = 0; w < kTrigWarmupSequences; w++){
    if (!trig_fire_and_wait((uint8_t)(readout * 3), &t, &c)) return false;
    if (adpd.readfifo_block(readout, 3, ret) != jii::adpd6000::kOk) return false;
    while (esp_timer_get_time() - t < 2000) { }
  }
  return true;
}

// Every exit after act_adpd_arm(): EXT_SYNC off (a leftover EXT_SYNC_EN breaks the next
// free-run arrun), gesture back, adpd_mode dirty so the next array run re-applies
// conf_slow_FR_1 instead of trusting this run's num_ts and parked period.
static void act_adpd_teardown(void){
  trig_disarm_ext_sync();
  adpd_mode = ADPD_CONFIG_MODE::MPF_MODE;
  ambit_boot_gesture_resume();
  g_trig_quiet_mode = TRIG_QUIET_BUSY;
}

// ── fmod: play a host table of actinic levels, one level per EXT_SYNC sample ──────────
// THE CARRIER IS THE TABLE. Sample k is acquired with the actinic at table[k]: a level only
// changes between sequences — ONE register write after sample k's read-out, completed
// kFmodGuardUs before sample k+1's edge — so the light is steady through every sequence and
// the ADPD's own dark/lit subtraction stays clean. Writes happen only where the LED
// register value changes: a square costs two per period, a sine about one per sample.
// FIXED GRID. Edge k is planned at t0 + k·period (not paced from the previous edge, as
// run_arr_trigger does), so lateness never accumulates and the table's frequency is the
// ESP crystal's; late_us records each edge's offset from its slot.
// MEMORY. Table (1 B per level) and, per output mode: STORE raw (6 or 8 words) + late + write
// time per sample, ≤ 82 KB at 1999 samples; AVERAGE one 64-bit sum per position and word,
// ≤ 128 KB at 1999 positions with slots 3; STREAM nothing. Held until the next run or table
// upload so the adapter can print it again.
// Bench B1 (AmbitV003, fluorescent paper, 2026-11-17): the light follows a write within the
// first sample after it (d >= 0 is clean), a write that completes 134-293 µs after an edge
// corrupts that sample's slot B by up to ±80 %, and one write takes 113-148 µs. A write
// issued after the read-out (≥ 410 µs) is therefore always outside the sensitive window.
static constexpr uint32_t kFmodMinPeriodUs   = 750;        // BUSY band: sequence + read-out + write + guard
static constexpr uint32_t kFmodMaxPeriodUs   = 60000000;   // 60 s per sample (mHz modulation)
static constexpr int64_t  kFmodGuardUs       = 100;        // write done this long before the next edge
static constexpr int64_t  kFmodWriteBudgetUs = 300;        // one write (≤ 150 µs measured) + guard + margin
static constexpr int64_t  kFmodStartUs       = 2000;       // first edge after the warm-up
// STREAM floor. After the edge the sequence (the core light-sleeps through it, or waits in WFI),
// the read-out, the write, then the sink's line, then the next edge. The line must be out before
// the core can sleep again (a light-sleeping UART loses what is still in its FIFO) and before the
// next sequence (the rows never go out while the ADPD measures), so its whole transmission time
// sits inside the period. The read-out is done kFmodReadyUs[mode] after the edge; a stream uses
// the quietest mode whose floor its period meets (light sleep at 115200 baud, where every stream
// period is ≥ 8 ms; WFI for the short periods a faster console baud allows). A floor that did not
// hold would show in late_us, never as a silent slip, but the rule is to refuse rather than
// mistime (kTrigPlotMaxHz: arrun's plot sink at 200 Hz made every edge 1.4 ms late).
static constexpr int64_t  kFmodReadySleepUs  = kTrigQuietSleepCostUs + kTrigReadBudgetUs;
static constexpr int64_t  kFmodReadyWfiUs    = (int64_t) kTrigQuietWfiUs + kTrigReadBudgetUs;
// FAR-RED treatment slots ts3..ts8 (conf_slow_FR_1 -> preset_config_4): one 200 µs LED pulse
// (LED_PULSE width register, 1 µs units) per repeat, `reps` repeats per slot, an 8-bit
// register. The whole sequence follows trig_farred_sequence_us() (bench model + 10 % for the
// untrimmed ADPD clocks): an edge fired into the train is swallowed (-4), so neither the next
// edge nor the actinic write may come before it ends. Writing after the train also keeps the
// write out of a window bench B1 never measured (a write during the far-red tail).
static constexpr uint8_t  kFmodFrSlots       = 6;
static constexpr uint32_t kFmodFrPulseUs     = 200;
static constexpr uint8_t  kFmodFrMaxReps     = 255;

struct fmod_state_t {
  uint8_t*  table  = NULL;     // levels, protocol mA
  uint16_t  total  = 0;        // length announced at offset 0
  uint16_t  filled = 0;        // levels received so far (uploads are sequential)
  uint32_t  crc    = 0;        // CRC-32 (zlib polynomial) of table[0..filled)
  uint32_t* raw    = NULL;     // STORE: info.total x info.values
  int32_t*  late   = NULL;     // STORE: edge − planned slot, µs
  int32_t*  w_done = NULL;     // STORE: write completion after this sample's edge, µs; -1 = none
  uint64_t* sums   = NULL;     // AVERAGE: table length x info.values
  fmod_info_t info;
};
static fmod_state_t g_fmod;

static void fmod_free_arrays(void){
  delete[] g_fmod.raw;    g_fmod.raw = NULL;
  delete[] g_fmod.late;   g_fmod.late = NULL;
  delete[] g_fmod.w_done; g_fmod.w_done = NULL;
  delete[] g_fmod.sums;   g_fmod.sums = NULL;
}

static void fmod_free_results(void){
  fmod_free_arrays();
  g_fmod.info = fmod_info_t();
}

int fmod_table_put(uint16_t total, uint16_t offset, const uint8_t* levels, uint16_t count){
  if (offset == 0){
    // A new table: the previous results describe a table that no longer exists.
    fmod_free_results();
    delete[] g_fmod.table;
    g_fmod.table = NULL;
    g_fmod.total = g_fmod.filled = 0;
    g_fmod.crc = 0;
    if (total == 0) return FMOD_OK;                    // fwav,0,0 just frees everything
    if (total > FMOD_MAX_SAMPLES) return FMOD_BAD_ARG;
    g_fmod.table = new (std::nothrow) uint8_t[total];
    if (g_fmod.table == NULL) return FMOD_NOMEM;
    memset(g_fmod.table, 0, total);
    g_fmod.total = total;
  }
  if (g_fmod.table == NULL || total != g_fmod.total || offset != g_fmod.filled ||
      (uint32_t) offset + count > g_fmod.total) return FMOD_BAD_ARG;
  if (count == 0) return FMOD_OK;
  memcpy(g_fmod.table + offset, levels, count);
  g_fmod.filled = (uint16_t)(offset + count);
  g_fmod.crc = esp_rom_crc32_le(g_fmod.crc, levels, count);
  return FMOD_OK;
}

uint16_t fmod_table_total(void){ return g_fmod.total; }
uint16_t fmod_table_filled(void){ return g_fmod.filled; }
uint32_t fmod_table_crc(void){ return g_fmod.crc; }
const fmod_info_t& fmod_info(void){ return g_fmod.info; }

bool fmod_sample(uint32_t k, uint16_t* act_ma, int32_t* late_us, int32_t* w_us, const uint32_t** raw){
  if (g_fmod.raw == NULL || g_fmod.total == 0 || k >= g_fmod.info.got) return false;
  *act_ma  = act_actual_ma(g_fmod.table[k % g_fmod.total]);
  *late_us = g_fmod.late[k];
  *w_us    = g_fmod.w_done[k];
  *raw     = g_fmod.raw + (size_t) k * g_fmod.info.values;
  return true;
}

bool fmod_average(uint16_t pos, uint16_t* act_ma, uint32_t* count, const uint64_t** sums){
  const uint16_t n = g_fmod.total;
  if (g_fmod.sums == NULL || n == 0 || pos >= n) return false;
  const uint32_t got = g_fmod.info.got;
  *act_ma = act_actual_ma(g_fmod.table[pos]);
  *count  = got / n + ((pos < got % n) ? 1U : 0U);
  *sums   = g_fmod.sums + (size_t) pos * g_fmod.info.values;
  return true;
}

// run_arr_trigger's quiet bands, each widened by one write: after the read-out the write
// must still fit before the guard of the next edge.
static TrigQuietMode fmod_pick_quiet_mode(int64_t period_us){
  if (period_us >= kTrigQuietSleepCostUs + kTrigReadBudgetUs + kFmodWriteBudgetUs) return TRIG_QUIET_SLEEP;
  if (period_us >= (int64_t) kTrigQuietWfiUs + kTrigReadBudgetUs + kFmodWriteBudgetUs) return TRIG_QUIET_WFI;
  return TRIG_QUIET_BUSY;
}

// Sleep the long part of a wait and busy-wait the rest, as run_arr_trigger paces its edges. A
// host byte arriving in light sleep wakes the core (setup enables UART wake) but is itself lost,
// so the wake cause IS the abort; otherwise a slow run (most of each period asleep) would only
// notice an abort that happened to land while awake. False: the host aborted.
static bool fmod_wait_until(int64_t t, bool allow_interrupt){
  int64_t now_us = esp_timer_get_time(), gap_us = 0, margin_us = 0;
  while ((gap_us = t - now_us) > kTrigSleepMinGapUs){
    margin_us = gap_us * kTrigSleepMarginPct / 100;
    if (margin_us < kTrigSleepMarginUs) margin_us = kTrigSleepMarginUs;
    esp_sleep_enable_timer_wakeup((uint64_t)(gap_us - margin_us));
    esp_light_sleep_start();
    if (allow_interrupt && esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_UART) return false;
    now_us = esp_timer_get_time();
  }
  while (esp_timer_get_time() < t) { }
  return true;
}

// The bench model of the whole far-red sequence without trig_farred_sequence_us()'s unit margin
// (the model is a multiple of 10 µs and the margin exactly a tenth of it, so this is exact).
static uint32_t fmod_fr_train_us(uint8_t reps){
  return (uint32_t)(trig_farred_sequence_us(reps) * 10 / 11);
}

// When, after an edge, the actinic write may start, as the floor counts it: not before
// wdelay_us; for a stream not before the read-out is surely done in quiet mode `quiet`; with
// far-red not before the train has ended.
static int64_t fmod_write_start_us(const fmod_params_t& p, uint8_t fr_reps, TrigQuietMode quiet){
  int64_t t = (int64_t) p.wdelay_us;
  const int64_t ready = (quiet == TRIG_QUIET_SLEEP) ? kFmodReadySleepUs : kFmodReadyWfiUs;
  if (p.out == FMOD_OUT_STREAM && t < ready) t = ready;
  if (fr_reps && t < trig_farred_sequence_us(fr_reps)) t = trig_farred_sequence_us(fr_reps);
  return t;
}

// Shortest period these options accept in quiet mode `quiet`: write start + one write and its
// guard + the sink's line. Without stream and far-red this is the original check, wdelay + write
// budget ≤ period (the quiet mode only matters to a stream).
static int64_t fmod_floor_us(const fmod_params_t& p, uint8_t fr_reps, TrigQuietMode quiet){
  int64_t f = fmod_write_start_us(p, fr_reps, quiet) + kFmodWriteBudgetUs;
  if (p.out == FMOD_OUT_STREAM) f += (int64_t) p.sink_us;
  return f < (int64_t) kFmodMinPeriodUs ? (int64_t) kFmodMinPeriodUs : f;
}
// The shortest period of any mode: what a refusal reports and the far-red repeats are fitted to.
// A stream's WFI floor (its sleep floor is longer); otherwise mode-independent.
static int64_t fmod_floor_us(const fmod_params_t& p, uint8_t fr_reps){
  return fmod_floor_us(p, fr_reps, TRIG_QUIET_WFI);
}

// A stream sleeps through the sequence when its period meets the sleep floor (the band
// fmod_pick_quiet_mode would choose is then always met: that floor is ≥ 1400 µs), else WFI.
static TrigQuietMode fmod_stream_quiet_mode(const fmod_params_t& p, uint8_t fr_reps){
  return ((int64_t) p.period_us >= fmod_floor_us(p, fr_reps, TRIG_QUIET_SLEEP)) ? TRIG_QUIET_SLEEP
                                                                                : TRIG_QUIET_WFI;
}

// Far-red on for the stored samples only. The warm-up ran with num_ts(3), so the leaf gets no
// far-red before the first stored sample (arrun keeps every LED driver at zero through its
// warm-up for the same reason). Same registers as arrun's far-red lines (num_ts 9; ts3..ts8,
// `reps` pulses each), written in standby, then re-armed with act_adpd_arm's settle.
static bool fmod_farred_on(uint8_t reps){
  adpd.STOP();
  bool ok = adpd.num_ts(9) == jii::adpd6000::kOk;
  for (uint8_t i = 3; ok && i < 9; i++) ok = adpd.repeats_only(i, 1, reps) == jii::adpd6000::kOk;
  adpd.RUN();
  delay(kTrigArmSettleMs);
  return ok;
}

int fmod_run(const fmod_params_t& p, bool allow_interrupt, const fmod_sink_t* sink){
  fmod_free_results();
  fmod_info_t& info = g_fmod.info;
  info.period_us = p.period_us;
  info.slots = p.slots;
  info.wdelay_us = p.wdelay_us;
  info.persist = p.persist ? 1 : 0;
  info.n = g_fmod.total;
  info.table_crc = g_fmod.crc;
  info.repeats = p.repeats;
  info.out = p.out;
  info.farred = p.farred ? 1 : 0;
  info.sink_us = (p.out == FMOD_OUT_STREAM) ? p.sink_us : 0;
  if (g_fmod.table == NULL || g_fmod.total == 0 || g_fmod.filled != g_fmod.total)
    return info.rc = FMOD_NO_TABLE;
  const uint16_t n = g_fmod.total;
  // STORE keeps every sample, so it needs a finite run that fits the RAM limit; far-red needs
  // the type-1 optics (num_ts 9 runs ts2 too); a stream needs somewhere to stream to.
  if ((p.slots != 2 && p.slots != 3) || p.out > FMOD_OUT_AVERAGE || (p.farred && p.slots != 3) ||
      (p.out == FMOD_OUT_STREAM && (sink == NULL || sink->sample == NULL)) ||
      (p.out == FMOD_OUT_STORE && (p.repeats == 0 || (uint64_t) n * p.repeats > FMOD_MAX_SAMPLES)) ||
      (uint64_t) n * p.repeats > UINT32_MAX)
    return info.rc = FMOD_BAD_ARG;
  info.total = (uint32_t) n * p.repeats;
  // The period: its range, then the floor of the chosen options (for the original options the
  // original check, wdelay + write budget ≤ period). Far-red then takes the most pulses per
  // slot that still fit. Every refusal is -20, so this order changes no result code.
  info.floor_us = (uint32_t) fmod_floor_us(p, p.farred ? 1 : 0);
  if (p.period_us < kFmodMinPeriodUs || p.period_us > kFmodMaxPeriodUs ||
      (int64_t) p.wdelay_us + kFmodWriteBudgetUs > (int64_t) p.period_us ||
      (int64_t) p.period_us < (int64_t) info.floor_us)
    return info.rc = FMOD_BAD_ARG;
  uint8_t fr_reps = 0;
  if (p.farred){
    fr_reps = 1;
    while (fr_reps < kFmodFrMaxReps && fmod_floor_us(p, (uint8_t)(fr_reps + 1)) <= (int64_t) p.period_us)
      fr_reps++;
    info.fr_reps = fr_reps;
    info.fr_train_us = fmod_fr_train_us(fr_reps);
    info.fr_on = (float)(kFmodFrSlots * (uint32_t) fr_reps * kFmodFrPulseUs) / (float) p.period_us;
  }
  const uint8_t values = (p.slots == 3) ? 8 : 6;
  info.values = values;
  if (p.out == FMOD_OUT_STORE){
    g_fmod.raw    = new (std::nothrow) uint32_t[(size_t) info.total * values];
    g_fmod.late   = new (std::nothrow) int32_t[info.total];
    g_fmod.w_done = new (std::nothrow) int32_t[info.total];
    if (g_fmod.raw == NULL || g_fmod.late == NULL || g_fmod.w_done == NULL){
      fmod_free_arrays();
      return info.rc = FMOD_NOMEM;
    }
  }else if (p.out == FMOD_OUT_AVERAGE){
    g_fmod.sums = new (std::nothrow) uint64_t[(size_t) n * values]();
    if (g_fmod.sums == NULL) return info.rc = FMOD_NOMEM;
  }
  info.quiet = (uint8_t)((p.out == FMOD_OUT_STREAM) ? fmod_stream_quiet_mode(p, fr_reps)
                                                    : fmod_pick_quiet_mode((int64_t) p.period_us));
  // From here on a stream's host has seen its header and is owed a complete reply.
  if (p.out == FMOD_OUT_STREAM && sink->begin && !sink->begin(sink->ctx)){
    fmod_free_arrays();
    return info.rc = FMOD_ABORTED;
  }
  if (!act_fast_begin(g_fmod.table[0])) return info.rc = FMOD_AS7341;

  const uint8_t* table = g_fmod.table;
  int rc = FMOD_OK;
  act_set(table[0], NULL);
  if (!act_adpd_arm(p.slots, values)){
    rc = (g_trig_poll_rc == jii::adpd6000::kOk) ? ARR_TRIG_LOST_TRIGGER : ARR_TRIG_IO_ERROR;
  }else if (fr_reps && !fmod_farred_on(fr_reps)){
    rc = ARR_TRIG_IO_ERROR;
  }else{
    g_trig_quiet_mode = (TrigQuietMode) info.quiet;
    const uint16_t bytes = (uint16_t) values * 3;
    const uint32_t total = info.total;                        // 0: until the host aborts
    const int64_t period = (int64_t) p.period_us;
    const int64_t fr_seq = fr_reps ? trig_farred_sequence_us(fr_reps) : 0;
    const int64_t write_after = ((int64_t) p.wdelay_us > fr_seq) ? (int64_t) p.wdelay_us : fr_seq;
    uint32_t ret[8];
    int64_t t_trig = 0, t_prev = 0;
    uint16_t fifo_c = 0, pos = 0;
    const int64_t t0 = esp_timer_get_time() + kFmodStartUs;
    for (uint32_t k = 0; total == 0 ? k < UINT32_MAX : k < total; k++){
      // ── pace to the slot like run_arr_trigger: light-sleep the long part, busy-wait the rest.
      // The grid is fixed (k·period from t0) and carries on across a wrap. With far-red the edge
      // never goes into the previous sample's train: if it would, it fires late (late_us shows it).
      const int64_t planned = t0 + (int64_t) k * period;
      int64_t target = planned;
      if (fr_seq && k > 0 && t_prev + fr_seq > target) target = t_prev + fr_seq;
      if (!fmod_wait_until(target, allow_interrupt)){
        rc = FMOD_ABORTED;
        break;
      }

      if (!trig_fire_and_wait((uint8_t) bytes, &t_trig, &fifo_c)){
        rc = (g_trig_poll_rc == jii::adpd6000::kOk) ? ARR_TRIG_LOST_TRIGGER : ARR_TRIG_IO_ERROR;
        break;
      }
      t_prev = t_trig;
      const int64_t late = t_trig - planned;
      if (late > (int64_t) info.max_late_us) info.max_late_us = (uint32_t) late;
      if (fifo_c != bytes){                  // one re-read, as run_arr_trigger does
        uint16_t c2 = 0;
        if (adpd.fifo_count(&c2) != jii::adpd6000::kOk || c2 != bytes){
          rc = ARR_TRIG_FIFO_DESYNC;
          break;
        }
      }
      if (adpd.readfifo_block(values, 3, ret) != jii::adpd6000::kOk){
        rc = ARR_TRIG_IO_ERROR;
        break;
      }

      // ── the next level: one write after the read-out (and after a far-red train), done before
      // the guard. table[next] wraps to table[0] after the last position: an ordinary write.
      const uint16_t next = (uint16_t)((pos + 1U == n) ? 0U : pos + 1U);
      int32_t w_us = -1;
      bool aborted = false;
      if ((total == 0 || k + 1U < total) && act_led_byte(table[next]) != act_led_byte(table[pos])){
        const int64_t t_w = t_trig + write_after;
        if (fr_seq) aborted = !fmod_wait_until(t_w, allow_interrupt);   // a train can last 0.7 s
        else while (esp_timer_get_time() < t_w) { }
        if (!aborted){
          int64_t t_done = 0;
          act_set(table[next], &t_done);
          w_us = (int32_t)(t_done - t_trig);
          if (t_done > planned + period - kFmodGuardUs) info.guard_late++;
        }
      }

      // ── keep the sample: in RAM, summed into its table position, or out through the sink ──
      if (p.out == FMOD_OUT_STORE){
        memcpy(g_fmod.raw + (size_t) k * values, ret, sizeof(uint32_t) * values);
        g_fmod.late[k] = (int32_t) late;
        g_fmod.w_done[k] = w_us;
      }else if (p.out == FMOD_OUT_AVERAGE){
        uint64_t* s = g_fmod.sums + (size_t) pos * values;
        for (uint8_t v = 0; v < values; v++) s[v] += ret[v];
      }
      info.got++;
      if (p.out == FMOD_OUT_STREAM){
        const int64_t t_s = esp_timer_get_time();
        sink->sample(sink->ctx, k, act_actual_ma(table[pos]), (int32_t) late, w_us, ret, values);
        const uint32_t took = (uint32_t)(esp_timer_get_time() - t_s);
        if (took > info.sink_max_us) info.sink_max_us = took;
      }
      // Any byte from the host while awake aborts too. What was acquired stays.
      if (aborted || (allow_interrupt && Serial.available() > 0)){
        rc = FMOD_ABORTED;
        break;
      }
      pos = next;
    }
    if (rc == FMOD_ABORTED){
      // Swallow the abort burst so its bytes are not parsed as a command after the reply
      // (a bare '\n' is ignored by the console anyway, the recommended abort byte).
      delay(20);
      while (Serial.available() > 0) Serial.read();
    }
  }
  // Read the LED register back while the bank is still held: proof of the last write, and
  // the level a persisted run leaves the leaf at.
  uint8_t led_reg = 0;
  if (act_reg_read(kActRegLed, &led_reg))
    info.led_end_ma = (led_reg & kActLedAct) ? (uint16_t)(4 + 2 * (led_reg & 0x7F)) : 0;
  act_fast_end(p.persist && rc == FMOD_OK);    // an aborted or failed run always goes dark
  act_adpd_teardown();                         // STOP ends a far-red train still running
  info.writes = g_act.writes;
  info.write_errors = g_act.errors;
  info.write_min_us = g_act.write_min_us;
  info.write_max_us = g_act.write_max_us;
  info.rows = (p.out == FMOD_OUT_STORE) ? info.got : (p.out == FMOD_OUT_AVERAGE) ? n : 0;
  return info.rc = rc;
}

int fmod_run(uint32_t period_us, uint8_t slots, uint32_t wdelay_us, bool persist, bool allow_interrupt){
  fmod_params_t p;
  p.period_us = period_us;
  p.slots = slots;
  p.wdelay_us = wdelay_us;
  p.persist = persist;
  return fmod_run(p, allow_interrupt, NULL);
}


#ifdef AMBIT_DIAG_TRIGGER
// ═════════════════════════════════════════════════════════════════════════════
// Bench diagnostics — plans/DETERMINISTIC_ADPD.md Phase 0 (gates V0, V1f)
// ═════════════════════════════════════════════════════════════════════════════
// Console-only replies to explicit console verbs (allowed by AGENTS.md), compiled
// out without -DAMBIT_DIAG_TRIGGER. Each one overrides the ambient/730 slot
// integration, so it leaves adpd_mode dirty (MPF_MODE): the next array run
// re-applies conf_slow_FR_1 instead of inheriting the diagnostic's integration.

// Standard optics, then only the COUNTS register of ts0 (ambient) and ts2 (730)
// overridden to `integ`; the fluor slot stays integ=1. Far-red adds ts3..ts8 with
// `frrep` pulses each. Returns the active slot count.
static uint8_t diag_config(bool farred, uint8_t integ, uint8_t frrep){
  adpd.STOP();
  conf_slow_FR_1();
  adpd.repeats_only(0, integ, 1);
  adpd.repeats_only(2, integ, 1);
  uint8_t num_active = 3;
  if (farred){
    num_active = 9;
    for (uint8_t i = 3; i < 9; i++) adpd.repeats_only(i, 1, frrep);
  }
  return num_active;
}

static void diag_arm(uint8_t num_active){
  g_trig_quiet_mode = TRIG_QUIET_BUSY;   // measure the chip, not a sleep
  trig_arm_ext_sync();
  adpd.clear_fifo();
  adpd.run_freq(10);          // 100 ms park: if gating failed, ~10 self-triggers/s, visible
  adpd.num_ts(num_active);
  adpd.RUN();
  delay(kTrigArmSettleMs);
}

static void diag_teardown(void){
  trig_disarm_ext_sync();
  adpd_mode = ADPD_CONFIG_MODE::MPF_MODE;   // dirty: ts0/ts2 integration was overridden
}

// Empty the FIFO by READING it. CLEAR_FIFO is specified "while not operating"
// (ADPD6000 DS, FIFO_STATUS), so a diagnostic that stays in GO between edges drains
// by reads instead.
static void diag_drain_bytes(uint16_t n){
  uint32_t scratch[16];
  while (n > 0){
    const uint16_t chunk = n > 16 ? 16 : n;
    adpd.readfifo(chunk, 1, scratch);
    n -= chunk;
  }
}

// tstat — pacing statistics of the last run_arr_trigger() (gate V1j). Late edges
// come from light-sleep overshoot (RC slow clock) or a requested rate above the
// ceiling; a residual means a FIFO desync (the run aborted with -5).
void print_trig_stats(void){
  Serial.printf("tstat: result=%d samples=%u late=%u max_late_us=%u residual=%u "
                "residual_bytes=%u residual_sample=%u count_glitches=%u glitch_bytes=%u "
                "glitch_sample=%u park_hz=%u quiet_us=%u sleepq_us=%u "
                "sleepq_rejects=%u sleepq_min_us=%u sleepq_max_us=%u wfi_us=%u quiet_mode=%u "
                "io_error=%d fifo_status=0x%04X read_max_us=%u leftover=%u warm_ms=%u arm_ms=%u warmup_seqs=%u warm_dark=%u\n",
                g_trig_stats.result, g_trig_stats.samples, g_trig_stats.late_count,
                g_trig_stats.max_late_us, g_trig_stats.residual_count,
                g_trig_stats.residual_bytes, g_trig_stats.residual_sample,
                g_trig_stats.count_glitches, g_trig_stats.glitch_bytes,
                g_trig_stats.glitch_sample, g_trig_park_hz, g_trig_quiet_us, g_trig_sleepq_us,
                g_trig_stats.sleepq_rejects, g_trig_stats.sleepq_min_us, g_trig_stats.sleepq_max_us,
                g_trig_wfi_us, g_trig_stats.quiet_mode,
                g_trig_stats.io_error, g_trig_stats.fifo_status & 0xFFFF, g_trig_stats.read_max_us,
                g_trig_stats.leftover_count, g_trig_warm_ms, g_trig_arm_ms, g_trig_stats.warmup_seqs, g_trig_warm_dark);
  Serial.flush();
}

// tsleepq,<us> — light-sleep the core for <us> right after each edge (experiment).
void diag_set_sleepq_us(uint32_t us){
  g_trig_sleepq_us = us;
  Serial.printf("tsleepq: %u us of light sleep after each edge\n", g_trig_sleepq_us);
  Serial.flush();
}

// tslotc,<lit>,<width>,<dark2>,<period> — re-time slot C (the 730 nm reflectance slot) on
// the live chip and leave it in place for BOTH engines until the next conf_slow_FR_1().
// Hypothesis under test (plan §8): slot C's lit samples start 12 µs after LED-on
// (LED_OFFSET 60, LIT_OFFSET 72) while the IR photodiode rise is ~10 µs (DS Table 15),
// so they sit on the knee; an asynchronous sync edge shifts the LED/ADC phase and the
// knee turns that into the two-level r_730 spread. Production values: 72,19,90,58.
// The datasheet's IR set is LED_WIDTH 36, LIT 10 µs after LED-on, DARK2 after LED-off +
// tD_FALL (40 µs for IR).
void diag_set_slotc_timing(uint16_t lit, uint16_t width, uint16_t dark2, uint16_t period){
  adpd.STOP();
  // Same optics as conf_slow_FR_1() programs for slot C: LED2 (730) at I720 on driver 2,
  // driver 1 off, gains IR / IRRef. preset_config_3 writes led_config/SNR_config to the
  // slot, so they must hold slot-C values first.
  adpd.led_config.driver1_current = 0;
  adpd.led_config.led1_channel = LED_A;
  adpd.led_config.driver2_current = adpd_current_config.I720;
  adpd.led_config.led2_channel = LED_A;
  adpd.SNR_config.TIA_gain_CH1 = adpd_gains_config.IR;
  adpd.SNR_config.TIA_gain_CH2 = adpd_gains_config.IRRef;
  adpd.preset_config_3(2, 4);                 // production slot C, then override the timing
  adpd.DI_config.LIT_OFFSET = lit;
  adpd.DI_config.LED_pulse_width = width;
  adpd.DI_config.DARK_OFFSET2 = dark2;
  adpd.DI_config.period_min = period;
  adpd.ts_setup(jii::adpd6000::Slot::C, &(adpd.DI_config));
  adpd.num_ts(3);
  adpd_mode = ADPD_CONFIG_MODE::ARRAY_MODE1;  // both engines now run with this slot C
  Serial.printf("tslotc: slot C LED_OFFSET=60 LIT_OFFSET=%u LED_WIDTH=%u DARK2=%u MIN_PERIOD=%u (integ 4)\n",
                lit, width, dark2, period);
  Serial.flush();
}

// tblk,<N>,<freq> — gate V2: N sequences in EXT_SYNC at `freq`, odd ones read with the
// per-value readfifo(), even ones with readfifo_block(). Both must give the same column
// statistics (same chip, same target, interleaved in time) and leave the FIFO empty. The
// unpack is identical by construction (MSB-first over the same byte stream); this catches
// a transaction-length or ordering mistake on real data, including values > 65535
// (raw sun sits near 65 8xx on this bench).
int measure_block_read(uint16_t N, uint16_t freq){
  if (N == 0) N = 400;
  if (N > 4000) N = 4000;
  if (freq == 0) freq = 500;
  const uint8_t expected_readout = 8, expected_readout_bytes = 24;
  const int64_t period_us = 1000000LL / freq;
  const uint8_t num_active = diag_config(false, 4, 1);
  g_trig_quiet_mode = TRIG_QUIET_BUSY;
  ambit_boot_gesture_pause();
  diag_arm(num_active);

  // Welford per method per column
  double mean[2][8] = {{0}}, m2[2][8] = {{0}};
  uint32_t n[2] = {0, 0}, leftover[2] = {0, 0}, rc_err[2] = {0, 0}, big[2] = {0, 0};
  uint32_t ret[8] = {0};
  uint16_t fifo_c = 0;
  int64_t next_trigger = esp_timer_get_time(), t_trig = 0;
  uint16_t lost = 0;
  uint32_t t_pv_max = 0, t_blk_max = 0;

  for (uint16_t k = 0; k < N; k++){
    while (esp_timer_get_time() < next_trigger) { }
    if (!trig_fire_and_wait(expected_readout_bytes, &t_trig, &fifo_c)){ lost++; break; }
    next_trigger = t_trig + period_us;
    const uint8_t m = k & 1;                       // 0 = per-value, 1 = block
    const int64_t t0 = esp_timer_get_time();
    const int32_t rc = m ? adpd.readfifo_block(expected_readout, 3, ret)
                         : adpd.readfifo(expected_readout, 3, ret);
    const uint32_t took = (uint32_t)(esp_timer_get_time() - t0);
    if (m){ if (took > t_blk_max) t_blk_max = took; } else { if (took > t_pv_max) t_pv_max = took; }
    if (rc != jii::adpd6000::kOk){ rc_err[m]++; continue; }
    uint16_t left = 0;
    if (adpd.fifo_count(&left) == jii::adpd6000::kOk && left != 0){ leftover[m]++; diag_drain_bytes(left); }
    n[m]++;
    for (uint8_t c = 0; c < 8; c++){
      if (ret[c] > 65535) big[m]++;
      const double d = (double)ret[c] - mean[m][c];
      mean[m][c] += d / n[m];
      m2[m][c] += d * ((double)ret[c] - mean[m][c]);
    }
  }
  diag_teardown();
  ambit_boot_gesture_resume();

  Serial.printf("tblk: N=%u freq=%u per-value n=%u block n=%u lost=%u rc_err=%u/%u leftover=%u/%u values>65535=%u/%u read_max_us=%u/%u\n",
                N, freq, n[0], n[1], lost, rc_err[0], rc_err[1], leftover[0], leftover[1], big[0], big[1], t_pv_max, t_blk_max);
  const char* names[8] = {"sun", "leaf", "s_dark", "s_lit", "r_dark", "r_lit", "s730", "r730"};
  for (uint8_t c = 0; c < 8; c++){
    const double sd0 = n[0] > 1 ? sqrt(m2[0][c] / (n[0] - 1)) : 0, sd1 = n[1] > 1 ? sqrt(m2[1][c] / (n[1] - 1)) : 0;
    Serial.printf("tblk: %-7s per-value %10.1f sd %7.1f | block %10.1f sd %7.1f | dmean %+8.1f\n",
                  names[c], mean[0][c], sd0, mean[1][c], sd1, mean[1][c] - mean[0][c]);
  }
  Serial.println("tblk end");
  Serial.flush();
  return (lost || rc_err[0] || rc_err[1]) ? -1 : 0;
}

// tinteg,<n> — on-chip integration (NUM_INT) of the ambient (A) and 730 (C) slots for BOTH
// engines until the next conf_slow_FR_1(); production is 4, the fluor slot stays 1. The
// slot-C spread in EXT_SYNC survives every ESP-side change and every slot-C timing change;
// the one thing slots A/C share and slot B (unaffected) does not is NUM_INT=4. Values scale
// with n, compare sd/mean.
void diag_set_integ(uint8_t n){
  if (n == 0) n = 4;
  adpd.STOP();
  adpd.repeats_only(0, n, 1);
  adpd.repeats_only(2, n, 1);
  adpd_mode = ADPD_CONFIG_MODE::ARRAY_MODE1;
  Serial.printf("tinteg: slots A and C NUM_INT=%u (fluor slot stays 1)\n", n);
  Serial.flush();
}

// twfi,<us> — block on a one-shot timer (idle task -> WFI) for <us> after each edge.
void diag_set_wfi_us(uint32_t us){
  g_trig_wfi_us = us;
  Serial.printf("twfi: %u us blocked on a timer (core idle/WFI) after each edge\n", g_trig_wfi_us);
  Serial.flush();
}

// twarm,<ms> — wait after arming before the first edge of each line (post-idle transient test).
void diag_set_warm_ms(uint32_t ms){
  g_trig_warm_ms = ms;
  Serial.printf("twarm: %u ms after RUN() before the first edge\n", g_trig_warm_ms);
  Serial.flush();
}
// twarmn,<n> — warm-up sequences discarded at the start of a run (production 3; 0 disables).
void diag_set_warmup_n(uint8_t n){
  g_trig_warmup_n = n;
  Serial.printf("twarmn: %u warm-up sequences per run\n", g_trig_warmup_n);
  Serial.flush();
}
// twarmdark,<0|1> — warm-up sequences with the LED drivers at zero current (experiment).
void diag_set_warm_dark(uint8_t on){
  g_trig_warm_dark = on ? 1 : 0;
  Serial.printf("twarmdark: warm-up sequences %s\n", g_trig_warm_dark ? "with LEDs dark" : "with LEDs on (production)");
  Serial.flush();
}
// tarm,<ms> — arm settle after RUN() (production 5 ms).
void diag_set_arm_ms(uint32_t ms){
  g_trig_arm_ms = ms;
  Serial.printf("tarm: %u ms settle after RUN()\n", g_trig_arm_ms);
  Serial.flush();
}

// tseqfr,<frrep>,<start_us>,<step_us>,<reps> — far-red tail boundary (PHASE3_HANDOFF 1.2).
// Arms the far-red config (num_ts 9, ts3..8 with <frrep> pulses each) and fires <reps> edges
// at a fixed inter-edge delay, counting lost edges (no full readout within 20 ms) and
// residuals; then shortens the delay by <step_us> and repeats until edges are lost at
// three consecutive delays or the delay reaches the head time. The largest delay that still
// loses edges bounds the whole sequence (head + illumination tail). Values read after each
// edge are drained (never stored), the FIFO is emptied by reads, never CLEAR_FIFO in GO.
int measure_farred_tail(uint8_t frrep, uint32_t start_us, uint32_t step_us, uint16_t reps){
  if (frrep == 0) frrep = 1;
  if (start_us == 0) start_us = 4000;
  if (step_us == 0) step_us = 100;
  if (reps == 0) reps = 50;
  const uint8_t expected_readout = 8, expected_readout_bytes = 24;
  const uint8_t num_active = diag_config(true, 4, frrep);
  ambit_boot_gesture_pause();
  diag_arm(num_active);
  uint32_t ret[8];
  uint16_t fifo_c = 0;
  int64_t t_trig = 0;
  uint32_t boundary_us = 0, last_clean_us = 0;
  uint8_t lossy_in_a_row = 0;
  Serial.printf("tseqfr: frrep=%u start=%u step=%u reps=%u (delay_us, lost, residual)\n", frrep, start_us, step_us, reps);
  for (uint32_t d = start_us; d >= 450 && d <= start_us; d -= step_us){
    uint16_t lost = 0, residual = 0;
    int64_t next = esp_timer_get_time();
    for (uint16_t k = 0; k < reps; k++){
      while (esp_timer_get_time() < next) { }
      const bool got = trig_fire_and_wait(expected_readout_bytes, &t_trig, &fifo_c);
      next = t_trig + d;
      if (!got){ lost++; if (fifo_c) diag_drain_bytes(fifo_c); continue; }
      if (fifo_c > expected_readout_bytes) residual++;
      diag_drain_bytes(fifo_c);
    }
    Serial.printf("tseqfr: %u,%u,%u\n", d, lost, residual);
    if (lost == 0 && residual == 0){ last_clean_us = d; lossy_in_a_row = 0; }
    else { if (boundary_us == 0) boundary_us = d; if (++lossy_in_a_row >= 3) break; }
    // after a lossy step let the chip finish whatever tail is running
    delay(20);
    (void)ret;
  }
  diag_teardown();
  ambit_boot_gesture_resume();
  Serial.printf("tseqfr: frrep=%u first_lossy_delay_us=%u last_clean_delay_us=%u (model now %lld us)\n",
                frrep, boundary_us, last_clean_us, (long long) trig_farred_sequence_us(frrep));
  Serial.println("tseqfr end");
  Serial.flush();
  return 0;
}

// tquiet,<us> — blind wait after the edge before the first fifo_count() poll.
void diag_set_quiet_us(uint32_t us){
  g_trig_quiet_us = us;
  Serial.printf("tquiet: %u us of SPI silence after each edge\n", g_trig_quiet_us);
  Serial.flush();
}

// tpark,<hz> — set the parked internal TIMESLOT_PERIOD used by run_arr_trigger
// (default 10 Hz). Experiment knob for the r_730 noise question; 0 restores 10.
void diag_set_park_hz(uint32_t hz){
  g_trig_park_hz = hz ? hz : 10;
  Serial.printf("tpark: parked period now %u Hz\n", g_trig_park_hz);
  Serial.flush();
}

// traw,<mode>,<N>,<freq> — raw readouts, standard type-1 config (num_ts=3, amb/730
// integ 4), no calibration, no calc_signal. mode 0: free-run at `freq` (the chip's own
// RC time base); mode 1: EXT_SYNC paced at `freq`. Buffered, printed after the run so
// the UART cannot disturb the acquisition. Columns: idx,sun,leaf,s_dark,s_lit,r_dark,
// r_lit,s730,r730. Purpose: V1 saw s_630 +9 % in EXT_SYNC with r_630 equal — this shows
// whether dark, lit or both moved, per channel.
int measure_raw(uint8_t mode, uint16_t N, uint16_t freq){
  if (N == 0) N = 50;
  if (N > 300) N = 300;
  if (freq == 0) freq = 200;
  const uint8_t expected_readout = 8, expected_readout_bytes = 24;
  uint32_t* buf = new uint32_t[(size_t)N * 8];
  if (buf == NULL){ Serial.println("traw: no memory"); return -1; }
  uint16_t got = 0;
  uint32_t ret[8] = {0};

  adpd.STOP();
  conf_slow_FR_1();
  adpd.num_ts(3);
  AS_LED_OFF(); AS_LED_Current(0);

  if (mode == 0){
    adpd.run_freq(freq);
    adpd.clear_fifo();
    adpd.RUN();
    delay(2);
    const int64_t t0 = esp_timer_get_time();
    while (got < N && (esp_timer_get_time() - t0) < 20000000LL){
      uint16_t fifo_c = adpd.fifo_count();
      while (fifo_c >= expected_readout_bytes && got < N){
        adpd.readfifo(expected_readout, 3, ret);
        fifo_c -= expected_readout_bytes;
        memcpy(buf + (size_t)got * 8, ret, sizeof(ret));
        got++;
      }
    }
    adpd.STOP();
  }else{
    ambit_boot_gesture_pause();
    trig_arm_ext_sync();
    adpd.clear_fifo();
    adpd.run_freq(g_trig_park_hz);
    adpd.RUN();
    delay(kTrigArmSettleMs);
    const int64_t period_us = 1000000LL / freq;
    g_trig_quiet_mode = trig_pick_quiet_mode(period_us);
    int64_t next_trigger = esp_timer_get_time(), t_trig = 0;
    uint16_t fifo_c = 0;
    while (got < N){
      while (esp_timer_get_time() < next_trigger) { }
      if (!trig_fire_and_wait(expected_readout_bytes, &t_trig, &fifo_c)) break;
      next_trigger = t_trig + period_us;
      if (adpd.readfifo_block(expected_readout, 3, ret) != jii::adpd6000::kOk) break;
      memcpy(buf + (size_t)got * 8, ret, sizeof(ret));
      got++;
    }
    trig_disarm_ext_sync();
    adpd_mode = ADPD_CONFIG_MODE::ARRAY_MODE1;
    ambit_boot_gesture_resume();
    g_trig_quiet_mode = TRIG_QUIET_BUSY;
  }

  Serial.printf("traw: mode=%u freq=%u N=%u got=%u\n", mode, freq, N, got);
  Serial.println("idx,sun,leaf,s_dark,s_lit,r_dark,r_lit,s730,r730");
  for (uint16_t i = 0; i < got; i++){
    const uint32_t* r = buf + (size_t)i * 8;
    Serial.printf("%u,%u,%u,%u,%u,%u,%u,%u,%u\n", i, r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7]);
  }
  Serial.println("traw end");
  Serial.flush();
  delete[] buf;
  return got == N ? 0 : -1;
}

// tseq,<reps>,<farred>,<integ>[,<frrep>] — per-sequence execution time. One edge
// -> time until the FIFO holds a full type-1 readout, min/mean/max over `reps`.
// 1/t_seq is the hard ceiling on the triggered rate; the far-red number is the
// DATA-slot (head) time only, the illumination tail is not visible in the FIFO
// and must be scoped on the LED line. The measured time includes one
// fifo_count() poll (tens of µs), a slight over-estimate within the V0 ±10 %.
int measure_tseq(uint16_t reps, bool farred, uint8_t integ, uint8_t frrep){
  if (reps == 0)  reps = 200;
  if (integ == 0) integ = 4;     // production value on the ambient/730 slots
  if (frrep == 0) frrep = 1;
  const uint8_t expected_readout = 8, expected_readout_bytes = 24;
  const uint8_t num_active = diag_config(farred, integ, frrep);
  diag_arm(num_active);

  uint32_t ret[8] = {0};
  uint32_t dt = 0, dt_min = 0xFFFFFFFFUL, dt_max = 0;
  uint64_t dt_sum = 0;
  uint16_t ok = 0, timeouts = 0, residuals = 0;
  int64_t t0 = 0;
  uint16_t fifo_c = 0;

  for (uint16_t n = 0; n < reps; n++){
    const bool got = trig_fire_and_wait(expected_readout_bytes, &t0, &fifo_c);
    dt = (uint32_t)(esp_timer_get_time() - t0);
    if (got){
      adpd.readfifo(expected_readout, 3, ret);
      if (fifo_c > expected_readout_bytes){          // more than one sequence: count + drain
        residuals++;
        diag_drain_bytes(fifo_c - expected_readout_bytes);
      }
      if (dt < dt_min) dt_min = dt;
      if (dt > dt_max) dt_max = dt;
      dt_sum += dt;
      ok++;
      // Far-red: let the illumination tail finish before the next edge (plan §4.2).
      if (farred){
        while ((esp_timer_get_time() - t0) < trig_farred_sequence_us(frrep)) { }
      }
    }else{
      timeouts++;
      if (fifo_c > 0) diag_drain_bytes(fifo_c);      // partial sequence: drain by reads
    }
  }
  diag_teardown();

  const uint32_t mean = ok ? (uint32_t)(dt_sum / ok) : 0;
  Serial.printf("tseq: num_ts=%u integ(amb/730)=%u frrep=%u reps=%u ok=%u timeouts=%u residuals=%u\n",
                num_active, integ, farred ? frrep : 0, reps, ok, timeouts, residuals);
  Serial.printf("tseq_us: min=%u mean=%u max=%u max_rate_hz~%u\n",
                (ok ? dt_min : 0), mean, dt_max, (mean ? (uint32_t)(1000000UL / mean) : 0));
  if (farred){
    Serial.printf("tseq_note: far-red dt is DATA-slot (head) time only; the LED tail runs "
                  "~%u us beyond FIFO-ready (provisional floor) - scope the LED line.\n",
                  (unsigned)(trig_farred_sequence_us(frrep) - mean));
  }
  Serial.flush();
  return 0;
}

// tidle,<farred>,<integ>,<gate> — is the ADPD firing sequences we did NOT
// trigger? Arms EXT_SYNC exactly like run_arr_trigger, then sits 2 s sending
// ZERO edges and watches the FIFO. GO_autorun>0: GO=1 ran a sequence on its own.
// idle_max>0: the internal timer self-triggers (real spurious LED pulses). Both 0:
// the engine is edge-gated and any run-time "extra bytes" is a byte-count read
// artifact. gate: 0 = none. gate 1 (GO_SLEEP) needed the vendored ADI driver's
// sleep-mode call; the clean-room driver does not expose it, so it is refused.
int measure_idle(bool farred, uint8_t integ, uint8_t gate){
  if (gate != 0){
    Serial.println("tidle: gate=1 (GO_SLEEP) is not exposed by the clean-room driver; use gate=0");
    return -1;
  }
  if (integ == 0) integ = 1;
  const uint8_t num_active = diag_config(farred, integ, 1);
  diag_arm(num_active);

  const uint16_t initial = adpd.fifo_count();   // GO auto-run sequence(s), if any (no edge sent)
  adpd.clear_fifo();

  const int64_t t0 = esp_timer_get_time();
  uint16_t maxc = 0, c = 0;
  uint32_t polls = 0;
  while ((uint32_t)(esp_timer_get_time() - t0) < 2000000){   // 2 s, NO triggers
    c = adpd.fifo_count();
    if (c > maxc) maxc = c;
    polls++;
  }
  diag_teardown();

  Serial.printf("tidle: gate=none num_ts=%u integ=%u GO_autorun=%u bytes idle_max=%u bytes / 2000ms (%u polls)\n",
                num_active, integ, initial, maxc, polls);
  Serial.printf("tidle_verdict: GO_autorun=%s self_trigger=%s\n",
                initial == 0 ? "NO" : "YES", maxc == 0 ? "NO" : "YES");
  Serial.flush();
  return 0;
}

// tratio,<reps>,<N>,<freq>,<integ> — first-sample ratio check (plan §4.6). Repeats
// a triggered type-1 acquisition `reps` times (fresh RUN() each time so sample 0
// is a genuine first sample) and compares the first sample's fluor s/r to the
// steady-state ratio (samples [skip..N-1]) with a Welford SEM noise floor.
// Common-mode (ratio preserved) -> relative yield unaffected, no warm-up needed;
// channel-specific (ratio shifts) -> AFE settling, warm-up / drop-first warranted.
// Fires reps*N lit pulses: run on a test target, not a precious sample.
int measure_first_ratio(uint16_t reps, uint16_t N, uint16_t freq, uint8_t integ){
  if (reps == 0) reps = 20;
  if (N == 0)    N = 20;
  if (N > 512)   N = 512;
  if (freq == 0) freq = 500;
  if (integ == 0) integ = 1;
  const uint8_t skip = 3;
  if (N < (uint16_t)(skip + 3)) N = skip + 3;

  const uint8_t expected_readout = 8, expected_readout_bytes = 24;
  const int64_t period_us = 1000000LL / freq;
  const uint8_t num_active = diag_config(false, integ, 1);
  g_trig_quiet_mode = TRIG_QUIET_BUSY;
  trig_arm_ext_sync();

  uint32_t ret[8] = {0};
  double m0 = 0, M2_0 = 0, mS = 0, M2_S = 0;   // Welford: per-run first-sample & steady ratios
  uint32_t n = 0, bad = 0;

  for (uint16_t rep = 0; rep < reps; rep++){
    adpd.clear_fifo();
    adpd.run_freq(10);
    adpd.num_ts(num_active);
    adpd.RUN();
    delay(kTrigArmSettleMs);

    uint32_t s0 = 0, r0 = 0;
    double sumS_s = 0, sumS_r = 0;
    bool run_ok = true;
    int64_t next_trigger = esp_timer_get_time(), t_trig = 0;
    uint16_t fifo_c = 0;
    for (uint16_t k = 0; k < N; k++){
      while (esp_timer_get_time() < next_trigger) { /* pace */ }
      if (!trig_fire_and_wait(expected_readout_bytes, &t_trig, &fifo_c)){ run_ok = false; break; }
      next_trigger = t_trig + period_us;
      adpd.readfifo(expected_readout, 3, ret);
      if (fifo_c > expected_readout_bytes){ run_ok = false; break; }   // desync: discard run
      const uint32_t sig = calc_signal(ret[2], ret[3], 1);
      const uint32_t ref = calc_signal(ret[4], ret[5], 1);
      if (k == 0){ s0 = sig; r0 = ref; }
      else if (k >= skip){ sumS_s += sig; sumS_r += ref; }
    }
    adpd.STOP();
    if (!run_ok || r0 == 0 || sumS_r <= 0){ bad++; continue; }

    const double fr0 = (double)s0 / (double)r0;
    const double frS = sumS_s / sumS_r;
    n++;
    const double d0 = fr0 - m0; m0 += d0 / n; M2_0 += d0 * (fr0 - m0);
    const double dS = frS - mS; mS += dS / n; M2_S += dS * (frS - mS);
  }
  diag_teardown();

  if (n < 2){
    Serial.printf("tratio: only %u good runs (bad=%u) - raise reps or lower freq\n", n, bad);
    Serial.flush();
    return -1;
  }
  const double sem0 = sqrt((M2_0 / (n - 1)) / (double)n);
  const double semS = sqrt((M2_S / (n - 1)) / (double)n);
  const double dev_pct   = (m0 - mS) / mS * 100.0;
  const double noise_pct = 2.0 * sqrt(sem0*sem0 + semS*semS) / mS * 100.0;

  Serial.printf("tratio: runs=%u bad=%u N=%u freq=%u integ=%u skip=%u (lit pulses=%u)\n",
                n, bad, N, freq, integ, skip, (unsigned)reps * N);
  Serial.printf("tratio: first s/r=%.5f (SEM %.5f) steady s/r=%.5f (SEM %.5f)\n", m0, sem0, mS, semS);
  Serial.printf("tratio: deviation=%+.2f%% noise(2SEM)=+/-%.2f%%\n", dev_pct, noise_pct);
  Serial.printf("tratio_verdict: %s\n",
                (fabs(dev_pct) < noise_pct)
                  ? "COMMON-MODE -> relative yield unaffected; no warm-up needed"
                  : "RATIO SHIFTS -> channel-specific settling; warm-up / drop-first warranted");
  Serial.flush();
  return 0;
}

// ═════════════════════════════════════════════════════════════════════════════
// Actinic-modulation bench — plans/FREQ_RESPONSE_BENCH.md (checks B1–B4)
// ═════════════════════════════════════════════════════════════════════════════
// What fmod_run() needs to be right: how fast the light follows a register write and
// where inside an ADPD sequence a write corrupts the sample (tastep); how the raw dark/lit
// values behave from 0 to 255 mA — linearity, clipping, actinic -> PAM crosstalk (tamod,
// static); what a square does to the PAM signal and the LED over seconds (tamod, square).
// tasq is the bare toggle for a scope. All use the fast path above and type-1 optics.
static constexpr uint16_t kActMaxRows       = 1500;     // 1500 x (8 raw + 2) words ≈ 60 KB, one verb
static constexpr int64_t  kActMaxRunUs      = 600LL * 1000000LL;   // one bench run <= 10 min
static constexpr uint32_t kActMinPeriodUs   = 700;
static constexpr uint32_t kActMaxPeriodUs   = 2000000;
static constexpr int64_t  kActWriteBudgetUs = 250;      // planned write + guard, for validation
static constexpr int64_t  kActEdgeGuardUs   = 100;      // a write ending later counts as guard_late
static constexpr uint8_t  kActReadout       = 8;        // type-1 optics, num_ts 3: 8 values x 3 bytes
static constexpr uint16_t kActReadoutBytes  = 24;
// tasq busy-waits the whole time: past the 5 s task-watchdog window the IDF prints a
// TWDT line on UART0. Four seconds per call; repeat the call for a longer picture.
static constexpr int64_t  kActScopeMaxUs    = 4000000;

// tastep needs the write INSIDE a sequence for d < 0, so it fires and polls by hand
// instead of trig_fire_and_wait() (which sleeps / WFIs through the sequence).
static int64_t act_fire_edge(void){
  const int64_t t = esp_timer_get_time();
  digitalWrite(10, HIGH);
  delayMicroseconds(kTrigPulseUs);
  digitalWrite(10, LOW);
  return t;
}

static int act_wait_sequence(int64_t t_edge){
  while ((uint32_t)(esp_timer_get_time() - t_edge) < kTrigSampleTimeoutUs){
    uint16_t c = 0;
    if (adpd.fifo_count(&c) != jii::adpd6000::kOk) return ARR_TRIG_IO_ERROR;
    if (c == kActReadoutBytes) return ARR_TRIG_OK;
    if (c > kActReadoutBytes) return ARR_TRIG_FIFO_DESYNC;
  }
  return ARR_TRIG_LOST_TRIGGER;
}

static void act_print_raw(const uint32_t* r){
  Serial.printf("%u,%u,%u,%u,%u,%u,%u,%u\n",
                (unsigned) r[0], (unsigned) r[1], (unsigned) r[2], (unsigned) r[3],
                (unsigned) r[4], (unsigned) r[5], (unsigned) r[6], (unsigned) r[7]);
}

// tamod,<lo_mA>,<hi_mA>,<half>,<N>,<period_us>,<wdelay_us> — N EXT_SYNC samples at a
// fixed period with the actinic on a commanded square. Sample k sees
//   level(k) = hi                         if half == 0 (static level)
//            = ((k / half) odd) ? hi : lo otherwise (starts low, half samples per half-period)
// Each half-period boundary is ONE register write, issued after sample k's read-out and
// no earlier than wdelay_us after its edge. lo == hi with half > 0 is the control (the same
// writes, no light change). Pacing and quiet modes copy run_arr_trigger.
// Reply: "tamod: ..." and "tamod_writes: ..." headers, then CSV
//   idx,t_us,act_mA,w_us,sun,leaf,s_dark,s_lit,r_dark,r_lit,s730,r730
// (t_us from the first edge; act_mA = level held during the sample; w_us = completion of
// the write issued after it, µs after its edge, -1 none) and "tamod end".
int measure_act_mod(uint16_t lo, uint16_t hi, uint16_t half, uint16_t N, uint32_t period_us, uint32_t wdelay_us){
  if (lo > kActMaxMa || hi > kActMaxMa || N == 0 || N > kActMaxRows ||
      period_us < kActMinPeriodUs || period_us > kActMaxPeriodUs ||
      (int64_t) wdelay_us + kActWriteBudgetUs > (int64_t) period_us ||
      (int64_t) N * (int64_t) period_us > kActMaxRunUs){
    Serial.printf("ERROR tamod lo=%u hi=%u half=%u N=%u period_us=%u wdelay_us=%u\n",
                  lo, hi, half, N, (unsigned) period_us, (unsigned) wdelay_us);
    Serial.flush();
    return -1;
  }
  uint32_t* raw    = new (std::nothrow) uint32_t[(size_t) N * kActReadout];
  uint32_t* t_edge = new (std::nothrow) uint32_t[N];
  int32_t*  w_done = new (std::nothrow) int32_t[N];
  if (raw == NULL || t_edge == NULL || w_done == NULL){
    delete[] raw; delete[] t_edge; delete[] w_done;
    Serial.println("ERROR tamod no memory");
    Serial.flush();
    return -1;
  }
  auto level = [&](uint32_t k) -> uint16_t {
    if (half == 0) return hi;
    return ((k / half) & 1U) ? hi : lo;
  };

  int rc = 0;
  uint16_t got = 0;
  uint32_t guard_late = 0, max_late_us = 0;
  unsigned quiet = 0;
  if (!act_fast_begin()){
    rc = -2;                                   // AS7341 absent or bus error
  }else{
    act_set(level(0), NULL);
    if (!act_adpd_arm(3, kActReadout)){
      rc = (g_trig_poll_rc == jii::adpd6000::kOk) ? ARR_TRIG_LOST_TRIGGER : ARR_TRIG_IO_ERROR;
    }else{
      g_trig_quiet_mode = trig_pick_quiet_mode((int64_t) period_us);
      quiet = (unsigned) g_trig_quiet_mode;
      uint32_t ret[kActReadout];
      int64_t next_trigger = esp_timer_get_time(), t_trig = 0, t_first = 0;
      int64_t now_us = 0, gap_us = 0, margin_us = 0;
      uint16_t fifo_c = 0;
      for (uint16_t k = 0; k < N; k++){
        now_us = esp_timer_get_time();
        while ((gap_us = next_trigger - now_us) > kTrigSleepMinGapUs){
          margin_us = gap_us * kTrigSleepMarginPct / 100;
          if (margin_us < kTrigSleepMarginUs) margin_us = kTrigSleepMarginUs;
          esp_sleep_enable_timer_wakeup((uint64_t)(gap_us - margin_us));
          esp_light_sleep_start();
          now_us = esp_timer_get_time();
        }
        while (esp_timer_get_time() < next_trigger) { }

        if (!trig_fire_and_wait((uint8_t) kActReadoutBytes, &t_trig, &fifo_c)){
          rc = (g_trig_poll_rc == jii::adpd6000::kOk) ? ARR_TRIG_LOST_TRIGGER : ARR_TRIG_IO_ERROR;
          break;
        }
        if (k == 0) t_first = t_trig;
        else if (t_trig - next_trigger > (int64_t) max_late_us) max_late_us = (uint32_t)(t_trig - next_trigger);
        next_trigger = t_trig + (int64_t) period_us;
        if (fifo_c != kActReadoutBytes){
          uint16_t c2 = 0;
          if (adpd.fifo_count(&c2) != jii::adpd6000::kOk || c2 != kActReadoutBytes){
            rc = ARR_TRIG_FIFO_DESYNC;
            break;
          }
        }
        if (adpd.readfifo_block(kActReadout, 3, ret) != jii::adpd6000::kOk){
          rc = ARR_TRIG_IO_ERROR;
          break;
        }
        memcpy(raw + (size_t) k * kActReadout, ret, sizeof(ret));
        t_edge[k] = (uint32_t)(t_trig - t_first);
        w_done[k] = -1;
        if (half != 0 && (uint32_t) k + 1U < N && ((uint32_t) k + 1U) % half == 0){
          const int64_t t_w = t_trig + (int64_t) wdelay_us;
          while (esp_timer_get_time() < t_w) { }
          int64_t t_done = 0;
          act_set(level((uint32_t) k + 1U), &t_done);
          w_done[k] = (int32_t)(t_done - t_trig);
          if (t_done > next_trigger - kActEdgeGuardUs) guard_late++;
        }
        got++;
      }
    }
    act_fast_end();
    act_adpd_teardown();
  }

  Serial.printf("tamod: lo=%u hi=%u lo_mA=%u hi_mA=%u half=%u N=%u got=%u period_us=%u wdelay_us=%u quiet=%u rc=%d\n",
                lo, hi, act_actual_ma(lo), act_actual_ma(hi), half, N, got, (unsigned) period_us,
                (unsigned) wdelay_us, quiet, rc);
  Serial.printf("tamod_writes: n=%u errors=%u write_min_us=%u write_max_us=%u guard_late=%u max_late_us=%u\n",
                (unsigned) g_act.writes, (unsigned) g_act.errors, (unsigned) g_act.write_min_us,
                (unsigned) g_act.write_max_us, (unsigned) guard_late, (unsigned) max_late_us);
  Serial.println("idx,t_us,act_mA,w_us,sun,leaf,s_dark,s_lit,r_dark,r_lit,s730,r730");
  for (uint16_t k = 0; k < got; k++){
    Serial.printf("%u,%u,%u,%d,", k, (unsigned) t_edge[k], act_actual_ma(level(k)), (int) w_done[k]);
    act_print_raw(raw + (size_t) k * kActReadout);
  }
  Serial.println("tamod end");
  Serial.flush();
  delete[] raw; delete[] t_edge; delete[] w_done;
  return rc;
}

// tastep,<lo_mA>,<hi_mA>,<d_start_us>,<d_step_us>,<n_steps>,<reps>,<rest_ms> —
// equivalent-time step response of the actinic AS THE ADPD SEES IT, and the write
// keep-out window, without a scope. Per row: level lo, rest_ms, one lo->hi write and one
// edge with d = edge − write completion ≈ d_set, then back to lo:
//   d_set >= 0  the write completes, the edge fires d µs later: from which d does the
//               sample see the settled level? (driver delay + rise/fall)
//   d_set <  0  the edge fires first and the write starts |d_set| µs into the sequence:
//               which part of the sequence does a light change corrupt? (keep-out window)
// Rows run rep-outer, delay-inner, so drift and LED heating spread over every delay.
// lo > hi measures the fall. The FIFO is busy-polled (core awake through the sequence):
// this measures optics and timing, not the noise floor.
// Reply: "tastep: ..." and "tastep_writes: ..." headers, CSV
//   idx,d_set_us,d_us,sun,leaf,s_dark,s_lit,r_dark,r_lit,s730,r730
// (d_us = measured edge − write completion, signed) and "tastep end".
int measure_act_step(uint16_t lo, uint16_t hi, int32_t d_start, int32_t d_step,
                     uint16_t n_steps, uint16_t reps, uint16_t rest_ms){
  const int64_t d_end = (int64_t) d_start + (int64_t) d_step * ((int64_t) n_steps - 1);
  const int64_t d_hi  = (d_end > d_start) ? d_end : (int64_t) d_start;
  const uint32_t rows = (uint32_t) n_steps * reps;
  if (lo > kActMaxMa || hi > kActMaxMa || n_steps == 0 || reps == 0 || rows > kActMaxRows ||
      d_start < -5000 || d_start > 20000 || d_end < -5000 || d_end > 20000 ||
      rest_ms == 0 || rest_ms > 1000 ||
      (int64_t) rows * ((int64_t) rest_ms * 1000 + (d_hi > 0 ? d_hi : 0) + 2000) > kActMaxRunUs){
    Serial.printf("ERROR tastep lo=%u hi=%u d_start_us=%d d_step_us=%d n_steps=%u reps=%u rest_ms=%u\n",
                  lo, hi, (int) d_start, (int) d_step, n_steps, reps, rest_ms);
    Serial.flush();
    return -1;
  }
  uint32_t* raw    = new (std::nothrow) uint32_t[(size_t) rows * kActReadout];
  int32_t*  d_meas = new (std::nothrow) int32_t[rows];
  if (raw == NULL || d_meas == NULL){
    delete[] raw; delete[] d_meas;
    Serial.println("ERROR tastep no memory");
    Serial.flush();
    return -1;
  }

  int rc = 0;
  uint16_t got = 0;
  if (!act_fast_begin()){
    rc = -2;
  }else{
    act_set(lo, NULL);
    if (!act_adpd_arm(3, kActReadout)){
      rc = (g_trig_poll_rc == jii::adpd6000::kOk) ? ARR_TRIG_LOST_TRIGGER : ARR_TRIG_IO_ERROR;
    }else{
      uint32_t ret[kActReadout];
      for (uint16_t r = 0; r < reps && rc == 0; r++){
        for (uint16_t i = 0; i < n_steps; i++){
          const int32_t d = d_start + d_step * (int32_t) i;
          delay(rest_ms);                      // at lo: LED cools, target recovers, idle task runs
          int64_t t_edge = 0, t_done = 0;
          if (d >= 0){
            act_set(hi, &t_done);
            while (esp_timer_get_time() < t_done + d) { }
            t_edge = act_fire_edge();
          }else{
            t_edge = act_fire_edge();
            while (esp_timer_get_time() < t_edge - d) { }
            act_set(hi, &t_done);
          }
          rc = act_wait_sequence(t_edge);
          if (rc == ARR_TRIG_OK && adpd.readfifo_block(kActReadout, 3, ret) != jii::adpd6000::kOk)
            rc = ARR_TRIG_IO_ERROR;
          act_set(lo, NULL);
          if (rc != ARR_TRIG_OK) break;
          d_meas[got] = (int32_t)(t_edge - t_done);
          memcpy(raw + (size_t) got * kActReadout, ret, sizeof(ret));
          got++;
        }
      }
    }
    act_fast_end();
    act_adpd_teardown();
  }

  Serial.printf("tastep: lo=%u hi=%u lo_mA=%u hi_mA=%u d_start_us=%d d_step_us=%d n_steps=%u reps=%u "
                "rest_ms=%u rows=%u got=%u rc=%d\n",
                lo, hi, act_actual_ma(lo), act_actual_ma(hi), (int) d_start, (int) d_step, n_steps,
                reps, rest_ms, (unsigned) rows, got, rc);
  Serial.printf("tastep_writes: n=%u errors=%u write_min_us=%u write_max_us=%u\n",
                (unsigned) g_act.writes, (unsigned) g_act.errors, (unsigned) g_act.write_min_us,
                (unsigned) g_act.write_max_us);
  Serial.println("idx,d_set_us,d_us,sun,leaf,s_dark,s_lit,r_dark,r_lit,s730,r730");
  for (uint16_t row = 0; row < got; row++){
    const int32_t d_set = d_start + d_step * (int32_t)(row % n_steps);
    Serial.printf("%u,%d,%d,", row, (int) d_set, (int) d_meas[row]);
    act_print_raw(raw + (size_t) row * kActReadout);
  }
  Serial.println("tastep end");
  Serial.flush();
  delete[] raw; delete[] d_meas;
  return rc;
}

// tasq,<lo_mA>,<hi_mA>,<half_us>,<cycles> — the transition alone, for a scope: ADPD
// stopped, actinic toggled lo<->hi (hi first) with one register write per transition on a
// fixed half_us grid. Probe SCL or SDA (the bus is otherwise silent, so every burst is
// one write and the level latches at its STOP condition) against a fast photodiode at
// the leaf position. At most kActScopeMaxUs per call; LED off at the end.
// Reply: one "tasq: ..." line with the write timing.
int measure_act_scope(uint16_t lo, uint16_t hi, uint32_t half_us, uint32_t cycles){
  if (lo > kActMaxMa || hi > kActMaxMa || half_us < 200 || half_us > 1000000 || cycles == 0 ||
      2LL * (int64_t) half_us * (int64_t) cycles > kActScopeMaxUs){
    Serial.printf("ERROR tasq lo=%u hi=%u half_us=%u cycles=%u\n",
                  lo, hi, (unsigned) half_us, (unsigned) cycles);
    Serial.flush();
    return -1;
  }
  adpd.STOP();                                 // no measuring pulses on the scope photodiode
  if (!act_fast_begin()){
    Serial.println("ERROR tasq as7341");
    Serial.flush();
    return -2;
  }
  uint32_t late_max = 0;
  int64_t slot = esp_timer_get_time() + 100;
  for (uint32_t c = 0; c < 2U * cycles; c++){
    while (esp_timer_get_time() < slot) { }
    const int64_t late = esp_timer_get_time() - slot;
    if (late > (int64_t) late_max) late_max = (uint32_t) late;
    act_set((c & 1U) ? lo : hi, NULL);
    slot += half_us;
  }
  act_fast_end();
  Serial.printf("tasq: lo_mA=%u hi_mA=%u half_us=%u cycles=%u writes=%u errors=%u write_min_us=%u "
                "write_max_us=%u late_max_us=%u\n",
                act_actual_ma(lo), act_actual_ma(hi), (unsigned) half_us, (unsigned) cycles,
                (unsigned) g_act.writes, (unsigned) g_act.errors, (unsigned) g_act.write_min_us,
                (unsigned) g_act.write_max_us, (unsigned) late_max);
  Serial.flush();
  return 0;
}
#endif  // AMBIT_DIAG_TRIGGER


int external_trigger_run(void){

  adpd.STOP();
  conf_slow_FR_1();

  adpd.led_config.driver1_current = adpd_current_config.I620;
  adpd.led_config.led1_channel = LED_A;
  adpd.led_config.driver2_current = 0;
  adpd.led_config.led2_channel = LED_A;
  adpd.SNR_config.TIA_gain_CH1 = adpd_gains_config.Fluo;
  adpd.SNR_config.TIA_gain_CH2 = adpd_gains_config.FluoRef;
  adpd.preset_config_2(1, 4);


  digitalWrite(10, LOW);
  adpd.gpio_config.GPIO0_cfg = 1;
  adpd.gpio_config.SYNC_GPIO = 0;
  adpd.gpio_config.EXT_SYNC_EN = 1;
  adpd.gpio_setup(&(adpd.gpio_config));


  // set to max possible bytes
  uint8_t expected_readout = 6, num_integration = 4;
  uint8_t expected_readout_bytes = expected_readout * 3;
  
    // data counter and buffer
  // [sun-amb, leaf-ir, lit_leaf-ir, dark_leaf-ir, lit_leaf-ref, dark_leaf-ref]
  uint32_t ret[expected_readout] = {0};
  uint16_t fifo_c = 0;  
  uint32_t read_fluor, read_fluoRef, read_sun, read_leaf;
  float_t leaf_temp = 0.0;

  adpd.clear_fifo();
  adpd.run_freq(10);
  adpd.num_ts(2);
  adpd.RUN();
  delay(5);
  uint8_t unknown_input_counter = 0;

  unsigned int watchdog_timer = millis(), trigger_timer = 0, start_timer = millis(), temp_timer = millis();
  bool keep_running = true, do_measure = false, change_act = false;
  double obj_T, chip_T;
  char c, c1, c2;

  Serial.println("Run");

  while(keep_running){ 
    
    while (Serial.available() == 0){
      if (millis() - watchdog_timer > 30000){
        keep_running = false;
        break;
      }
      delayMicroseconds(200);
    }
    if (!keep_running) break;
    
    while (Serial.available() > 0){
      c = Serial.read();
      if (c == 'G'){
        do_measure = true;
        watchdog_timer = millis();
      }else if(c == 'E'){
        do_measure = false;
        keep_running = false;
      }else if(c == 'A'){
        delay(1);
        c1 = 0;
        if (Serial.available() > 0){
          c1 = Serial.read();
          change_act = true;
        }
      }else if(c == 'T'){
        temp_timer = millis();
        mlx_measure(&obj_T, &chip_T);
        Serial.printf("T:%d,o:%.3f,a:%.3f,d:%d\n", millis() - start_timer, obj_T, chip_T, millis() - temp_timer);
        Serial.flush();
        watchdog_timer = millis();
        continue;
      }
      else{
        unknown_input_counter += 1;
        if (unknown_input_counter > 200) keep_running = false;
      }
    }

    if (!keep_running) break;
    if (change_act){
      change_act = false;
      if (c1 > 3){
        AS_LED_Current(c1);
        AS_LED_ON();
      }else{
        AS_LED_OFF();
      }
    }
    if (!do_measure) continue;


    fifo_c = 0;
    adpd_trigger();
    do_measure = false;
    trigger_timer = millis(); 
    delay(1);
    while (fifo_c != expected_readout_bytes){
      fifo_c = adpd.fifo_count();
      if (fifo_c >= expected_readout_bytes) break;
      if (millis() - trigger_timer > 100) break;
    }
    if (fifo_c < expected_readout_bytes){
      Serial.println("NOT ENOUGH IN FIFO");
      break;
    }
    adpd.readfifo(expected_readout, 3, ret);
    if (fifo_c > expected_readout_bytes){
      adpd.clear_fifo();
      Serial.printf("Extra %d byte in FIFO", fifo_c - expected_readout_bytes);
    }

    read_fluor = apply_adpd_calibration(ambit_calibration::S630, calc_signal(ret[2], ret[3], num_integration));
    read_fluoRef = apply_adpd_calibration(ambit_calibration::R630, calc_signal(ret[4], ret[5], num_integration));
    read_sun = apply_adpd_calibration(ambit_calibration::SUN, ret[0]);
    read_leaf = apply_adpd_calibration(ambit_calibration::LEAF, ret[1]);



    Serial.printf("T:%d,S:%d,R:%d,F:%d,B:%d\n", millis() - start_timer, read_fluor, read_fluoRef, read_sun, read_leaf);
    Serial.flush();    
  } /// End of Loop


  adpd.STOP();
  adpd.clear_fifo();
    
  adpd.gpio_config.GPIO0_cfg = 0;
  adpd.gpio_config.EXT_SYNC_EN = 0;
  adpd.gpio_setup(&(adpd.gpio_config));

  AS_LED_Current(0);
  AS_LED_OFF();

  Serial.println("Stop");

  return 0;
}


int external_trigger_run_Flash(unsigned int gate_time, unsigned int dt, const uint16_t num){
  adpd.STOP();
  const uint8_t _NUM_TS = 8;

  adpd.led_config.driver1_current = 80;
  adpd.led_config.led1_channel = LED_A;
    // LED 2A = 730nm
  adpd.led_config.driver2_current = 0;
  adpd.led_config.led2_channel = LED_A;
  adpd.SNR_config.TIA_gain_CH1 = 1;
  adpd.SNR_config.TIA_gain_CH2 = 5;
  
  for (uint8_t i = 0; i < 12; i++){
    adpd.preset_config_ext_fast(i, 2);
  }

  digitalWrite(STF_FLASH_PIN, LOW);
  digitalWrite(10, LOW);
  adpd.gpio_config.GPIO0_cfg = 1;
  adpd.gpio_config.SYNC_GPIO = 0;
  adpd.gpio_config.EXT_SYNC_EN = 1;
  adpd.gpio_setup(&(adpd.gpio_config));
  AS_LED_OFF();
  AS_LED_Current(dt);


  // set to max possible bytes
  uint8_t expected_readout = _NUM_TS * 4, num_integration = 2;
  uint8_t expected_readout_bytes = expected_readout * 3;
  
    // data counter and buffer

  uint32_t ret[expected_readout] = {0};
  uint16_t fifo_c = 0;  
  uint32_t read_fluor, read_fluoRef, read_sun, read_leaf;
  float_t leaf_temp = 0.0;

  adpd.clear_fifo();
  adpd.run_freq(10);
  adpd.num_ts(_NUM_TS);
  adpd.RUN();
  delay(5);
  uint16_t _counter = 0;

  unsigned int watchdog_timer = millis(), trigger_timer = 0, start_timer = millis(), temp_timer = millis();
  bool keep_running = true, do_measure = false, change_act = false;
  double obj_T, chip_T;
  char c, c1, c2;

  dataclass *d_fluor = new dataclass; // fluorescence signal
  dataclass *d_fluoRef = new dataclass; // fluorescence reference
  
  

  Serial.println("Run");
  unsigned long timer1 = micros();
  unsigned long timer2 = micros();
  unsigned int flash_duration = expected_readout;
  uint16_t _num_sample = num < 20 ? num * _NUM_TS : 20 * _NUM_TS + (num - 20);



  if (!( (d_fluor->init(_num_sample + 1)) && (d_fluoRef->init(_num_sample + 1)) )) goto del_classes;
  while(keep_running){
    _counter += 1;
    if (_counter > num) break;
    if (!keep_running) break;
    fifo_c = 0;
    //if ((_counter == 5) && (dt > 0)) AS_LED_ON();
    adpd_trigger();    
    timer1 = micros();
    delayMicroseconds(1000);
    fifo_c = adpd.fifo_count();
    while (fifo_c != expected_readout_bytes){
      fifo_c = adpd.fifo_count();
      if (fifo_c >= expected_readout_bytes) break;
      if (micros() - timer1 > 10000) break;
    }
    //Serial.printf("%ld: %d\n", micros() - timer1, fifo_c);

    if (fifo_c < expected_readout_bytes){
      Serial.printf("NOT ENOUGH IN FIFO: %d < %d\n", fifo_c, expected_readout_bytes);
      break;
    }
    

    if ((gate_time > 0) && (flash_duration > 0) && (_counter > 2)) digitalWrite(STF_FLASH_PIN, HIGH);
    //if ((_counter == 15) && (dt > 0)) AS_LED_OFF();

    timer1 = micros();
    for (uint8_t r = 0; r < expected_readout; r++){
      adpd.readfifo(1, 3, ret + r);
      if (flash_duration == r) digitalWrite(STF_FLASH_PIN, LOW);
    }
    //Serial.println(micros() - timer1);
    
    
    if (_counter <= 20){
      for (uint8_t r = 0; r < _NUM_TS; r++){
        d_fluor->put(apply_adpd_calibration(ambit_calibration::S630,
            calc_signal(ret[0 + r * 4], ret[1 + r * 4], num_integration)));
        d_fluoRef->put(apply_adpd_calibration(ambit_calibration::R630,
            calc_signal(ret[2 + r * 4], ret[3 + r * 4], num_integration)));
      }
    }else{
      read_fluor = 0; read_fluoRef = 0;
      for (uint8_t r = 0; r < _NUM_TS; r++){
        read_fluor += calc_signal(ret[0 + r * 4], ret[1 + r * 4], num_integration);
        read_fluoRef += calc_signal(ret[2 + r * 4], ret[3 + r * 4], num_integration);
      }
      d_fluor->put(apply_adpd_calibration(ambit_calibration::S630, read_fluor / _NUM_TS));
      d_fluoRef->put(apply_adpd_calibration(ambit_calibration::R630, read_fluoRef / _NUM_TS));
      if (_counter == 100) flash_duration = 4;
      if (_counter == 300) flash_duration = 2;
      if (_counter == 500) flash_duration = 1;
      if (_counter == 700) flash_duration = 32;
    }


    if (fifo_c > expected_readout_bytes){
      fifo_c = adpd.fifo_count();
      if (fifo_c > 0){
        adpd.clear_fifo();
        digitalWrite(STF_FLASH_PIN, LOW);
        Serial.printf("Extra %d byte in FIFO\n", fifo_c - expected_readout_bytes);
        }      
    }
    
    // flash_duration = gate_time - (micros() - timer1);    
    // if ((flash_duration > 1) && (flash_duration < 500)) delayMicroseconds(flash_duration - 1);
    // digitalWrite(STF_FLASH_PIN, LOW);
    //

    
    //Serial.printf("T:%d,S:%d,R:%d,F:%d,B:%d\n", millis() - start_timer, read_fluor, read_fluoRef, read_sun-65000, read_leaf-65000);    
    // Serial.printf("T:%d,S:%d,R:%d\n", millis() - start_timer, read_fluor, read_fluoRef);    
    // flash_duration = gate_time - (micros() - timer1);
    // if (flash_duration > 2){
    //   digitalWrite(STF_FLASH_PIN, HIGH);
    //   delayMicroseconds(flash_duration - 1);
    // }



    digitalWrite(STF_FLASH_PIN, LOW);
  } /// End of Loop
  //Serial.printf("%f for %dpoints\n", float(micros() - timer2)/num, num);
  AS_LED_OFF();
  digitalWrite(STF_FLASH_PIN, LOW);
  adpd.STOP();
  adpd.clear_fifo();

  
    
  adpd.gpio_config.GPIO0_cfg = 0;
  adpd.gpio_config.EXT_SYNC_EN = 0;
  adpd.gpio_setup(&(adpd.gpio_config));

  AS_LED_Current(0);
  AS_LED_OFF();
  digitalWrite(STF_FLASH_PIN, LOW);

  for (uint16_t n = 2; n < _num_sample; n++){
    Serial.printf("%d,%d,%.4f\n", d_fluor->arr[n], d_fluoRef->arr[n], ((float) d_fluor->arr[n]) / d_fluoRef->arr[n]);
  }
  
  del_classes:
    delete d_fluor;
    delete d_fluoRef;
  

  return 0;
}




int MPF(uint16_t mode, uint16_t dc_current){
  if (adpd_gains_config.init == false) ESP_LOGE(TAG, "Gain preset not initized, use default!");
  if (adpd_current_config.init == false) ESP_LOGE(TAG, "Current preset not initized, use default!");
  return MPF(mode, adpd_current_config.I620, dc_current, adpd_gains_config.Fluo, adpd_gains_config.FluoRef);

}


int MPF(uint16_t mode, uint16_t current, uint16_t dc_current, uint8_t sign_gain, uint8_t ref_gain){

  
  const uint8_t num_integration = 1;
  const uint16_t _data_size = 1080;
  
  ESP_LOGV(TAG, "RUN MPF with mode:%d, pulse current:%d, DC current %d", mode, current, dc_current);

  dataclass *d_fluor = new dataclass; // fluorescence signal
  dataclass *d_fluoRef = new dataclass; // fluorescence reference
  if (!( (d_fluor->init(_data_size)) && (d_fluoRef->init(_data_size)) )) return -1;
  ESP_LOGV(TAG, "Memory allocation completed");


  adpd.STOP();
  adpd.run_freq(10);
  adpd.clear_fifo();
  adpd.gpio_config.GPIO0_cfg = 1;
  adpd.gpio_config.SYNC_GPIO = 0;
  adpd.gpio_config.EXT_SYNC_EN = 1;
  adpd.gpio_setup(&(adpd.gpio_config));

  adpd.led_config.driver1_current = current;
  adpd.led_config.driver2_current = 0;
  adpd.SNR_config.TIA_gain_CH2 = ref_gain;
  adpd.SNR_config.TIA_gain_CH1 = sign_gain;

  adpd_mode = ADPD_CONFIG_MODE::MPF_MODE;


   // data buffers
  uint32_t ret[48] = {0};
  uint16_t fifo_c = 0;
  int32_t tmp_var = 0;
  uint32_t avg_arr1[12] = {0};
  uint32_t avg_buf[4] = {0};
  uint16_t as_current = 255;
  uint8_t expected_readout = 12 * 4;    // 12 timeslots, 4 data per ts
  uint16_t decay_interval = 1;
  // PHASE 0----------------------------------------------
  // Apply a baseline without actinic
  // fixed at 2 Hz x 20 pts
  if (mode == 0){
    AS_LED_OFF();
    AS_LED_Current(as_current);
    adpd.preset_config_ext_fast(0);
    expected_readout = 4;
    adpd.RUN();
    delayMicroseconds(1500);
    adpd_trigger();
    delayMicroseconds(1500);
    ESP_LOGV(TAG, "Phase-0 Started");
    for (uint8_t i = 0; i < 20; i++){
      adpd_trigger(); 
      adpd.readfifo(expected_readout, 3, ret); 
      for (uint8_t m = 0; m < 4; m++){    // sign-dark, sign-lit, ref-dark, ref lit
        avg_buf[m] = ret[m];
      }
      d_fluor->put(apply_adpd_calibration(ambit_calibration::S630,
          calc_signal(avg_buf[0], avg_buf[1], num_integration)));
      d_fluoRef->put(apply_adpd_calibration(ambit_calibration::R630,
          calc_signal(avg_buf[2], avg_buf[3], num_integration)));
      delay(500);
    }
    ESP_LOGV(TAG, "Phase-0 Completed");
  }

  
  // PHASE 1---------------------------------------------------
  // 12 timeslots
  // Rapid induction, all timeslot saved
  ESP_LOGV(TAG, "Phase-1 Config");
  expected_readout = 48;
  for (uint8_t i = 0; i < 12; i++){
    adpd.preset_config_ext_fast(i);
  }
  adpd.RUN();
  // AS Light kept until this point
  AS_LED_OFF();
  AS_LED_Current(0);
  delay(2);
  ESP_LOGV(TAG, "Phase-1 LED ON");
  // Light ON
  AS_LED_ON();
  delayMicroseconds(1);  
  adpd_trigger();
  delayMicroseconds(1500);

  for (uint8_t i = 0; i < 4; i++){
    adpd_trigger(); 
    adpd.readfifo(expected_readout, 3, ret); 
    for (uint8_t j = 0; j < 12; j++){

      d_fluor->put(apply_adpd_calibration(ambit_calibration::S630,
          calc_signal(ret[0 + j * 4], ret[1 + j * 4], num_integration)));
      d_fluoRef->put(apply_adpd_calibration(ambit_calibration::R630,
          calc_signal(ret[2 + j * 4], ret[3 + j * 4], num_integration)));
    }
    delayMicroseconds(500);
  }
  ESP_LOGV(TAG, "Phase-1 Completed; Phase-2 start");

  // PHASE 2------------------------------------
  // 300ms induction, 200x12ts, 200 final pts
  for (uint8_t i = 0; i < 200; i++){
    adpd_trigger(); 
    adpd.readfifo(expected_readout, 3, ret); 
    // reset avg arrays
    for (uint8_t m = 0; m < 4; m++){    // find median for sign-dark, sign-lit, ref-dark, ref lit
      memset(avg_arr1, 0, sizeof(avg_arr1));
      for (uint8_t n = 0; n < 12; n++){   // put 12 ts into sorting array
        sorted_insert(avg_arr1, 12, ret[m + n * 4]);
      }
      avg_buf[m] = (avg_arr1[5] + avg_arr1[6] + avg_arr1[7]) / 3; // pick the middle 3 numbers and average
    }


    // Serial.printf("P2, %d, %d, %d\n", avg_buf[0], avg_buf[1], calc_signal(avg_buf[0], avg_buf[1], num_integration));
    // Serial.printf("P2, %d, %d, %d\n", avg_buf[2], avg_buf[3], calc_signal(avg_buf[2], avg_buf[3], num_integration));

   
    d_fluor->put(apply_adpd_calibration(ambit_calibration::S630,
        calc_signal(avg_buf[0], avg_buf[1], num_integration)));
    // Serial.println(d_fluor->arr[d_fluor->write_ptr - 1]);
    d_fluoRef->put(apply_adpd_calibration(ambit_calibration::R630,
        calc_signal(avg_buf[2], avg_buf[3], num_integration)));
    // Serial.println(d_fluoRef->arr[d_fluoRef->write_ptr - 1]);
    delayMicroseconds(500);
  }

  ESP_LOGV(TAG, "Phase-2 Completed; Phase-3 Start");


  // PHASE 3------------------------------------
  // 150ms induction X cycles, 100x12ts, 50 final pts
  for (uint8_t j = 0; j < 8; j++){
    AS_LED_Current(220 - j * 30);
    ESP_LOGV(TAG, "LED set to %d", 220 - j * 30);
    memset(avg_buf, 0, sizeof(avg_buf));
    for (uint8_t i = 0; i < 40; i++){
      adpd_trigger(); 
      adpd.readfifo(expected_readout, 3, ret);
      // reset avg arrays
      for (uint8_t m = 0; m < 4; m++){    // find median for sign-dark, sign-lit, ref-dark, ref lit
        memset(avg_arr1, 0, sizeof(avg_arr1));
        for (uint8_t n = 0; n < 12; n++){   // put 12 ts into sorting array
          sorted_insert(avg_arr1, 12, ret[m + n * 4]);
        }
        avg_buf[m] += (avg_arr1[5] + avg_arr1[6] + avg_arr1[7]) / 3; // pick the middle 3 numbers and average
      }

      if (i % 2 == 1){
        d_fluor->put(apply_adpd_calibration(ambit_calibration::S630,
            calc_signal(avg_buf[0] / 2, avg_buf[1] / 2, num_integration)));
        d_fluoRef->put(apply_adpd_calibration(ambit_calibration::R630,
            calc_signal(avg_buf[2] / 2, avg_buf[3] / 2, num_integration)));
        memset(avg_buf, 0, sizeof(avg_buf));
      }   
      delayMicroseconds(500);
    }    
  }

  ESP_LOGV(TAG, "Phase-3 Completed; Phase-4 Start");
  // PHASE 4------------------------------------
  AS_LED_Current(as_current);
  // prepare for single timeslot decay kinetic
  expected_readout = 4;
  adpd.preset_config_ext_fast(0);
  adpd.clear_fifo();
  adpd.RUN();
  delayMicroseconds(1000);
  adpd_trigger();
  delayMicroseconds(1500);
  memset(avg_buf, 0, sizeof(avg_buf));

  for (uint8_t i = 0; i < 200; i++){
    adpd_trigger(); 
    adpd.readfifo(expected_readout, 3, ret); 
    for (uint8_t m = 0; m < 4; m++){    // sign-dark, sign-lit, ref-dark, ref lit
      avg_buf[m] += ret[m];
    }
    if (i % 4 == 3){



      // Serial.printf("P4, %d, %d, %d\n", avg_buf[0]/4, avg_buf[1]/4, calc_signal(avg_buf[0]/4, avg_buf[1]/4, num_integration));
      // Serial.printf("P4, %d, %d, %d\n", avg_buf[2]/4, avg_buf[3]/4, calc_signal(avg_buf[2]/4, avg_buf[3]/4, num_integration));


      d_fluor->put(apply_adpd_calibration(ambit_calibration::S630,
          calc_signal(avg_buf[0] / 4, avg_buf[1] / 4, num_integration)));
      // Serial.println(d_fluor->arr[d_fluor->write_ptr - 1]);
      d_fluoRef->put(apply_adpd_calibration(ambit_calibration::R630,
          calc_signal(avg_buf[2] / 4, avg_buf[3] / 4, num_integration)));
      // Serial.println(d_fluoRef->arr[d_fluoRef->write_ptr - 1]);
      memset(avg_buf, 0, sizeof(avg_buf));
    }
    if (i == 149) {
      if (mode == 0) AS_LED_OFF();        // dark mode, actinic OFF
      if (mode == 1) AS_LED_Current(dc_current);  // light mode, actinic set
    }
    delayMicroseconds(1400);
  }

  ESP_LOGV(TAG, "Phase-4 Completed");
// PHASE -1 ---------------------------
// Dark decay with increasing interval
  if (mode == 0){
    ESP_LOGV(TAG, "Phase-minus1 Started");
    AS_LED_OFF();
    for (uint8_t i = 0; i < 160; i++){
      adpd_trigger(); 
      adpd.readfifo(expected_readout, 3, ret); 
      for (uint8_t m = 0; m < 4; m++){    // sign-dark, sign-lit, ref-dark, ref lit
        avg_buf[m] += ret[m];
      }
      if (i % 4 == 3){
        d_fluor->put(apply_adpd_calibration(ambit_calibration::S630,
            calc_signal(avg_buf[0] / 4, avg_buf[1] / 4, num_integration)));
        d_fluoRef->put(apply_adpd_calibration(ambit_calibration::R630,
            calc_signal(avg_buf[2] / 4, avg_buf[3] / 4, num_integration)));
        memset(avg_buf, 0, sizeof(avg_buf));
        decay_interval += 5;
      }
      delayMicroseconds(1400);
      delay(decay_interval);
    }
  }

  ESP_LOGV(TAG, "Measurement Completed");
  // Completed

  adpd.STOP();

  if (CONNECTION_TYPE == CONNECTION_TYPES::PLOTTING){
    uint16_t l = d_fluor->get_length();
    uint32_t ploter1, ploter2;
    for (uint16_t i = 0; i < l; i++){
      ploter1 = d_fluor->pop();
      ploter2 = d_fluoRef->pop();
      Serial.printf("F:%3.4f,S:%d,R:%d\n", (float)ploter1/(float)ploter2, ploter1, ploter2);      
    }   
  }else if (CONNECTION_TYPE == CONNECTION_TYPES::AMBYTE){
    d_fluor->fsm_send_esp(0);
    d_fluoRef->fsm_send_esp(1);
  }
  else{
    d_fluor->send_serial("s_630");
    d_fluoRef->send_serial("r_630");
    Serial.println("Data sent");
  }

  ESP_LOGV(TAG, "All Completed");


  adpd.gpio_config.GPIO0_cfg = 0;
  adpd.gpio_config.SYNC_GPIO = 0;
  adpd.gpio_config.EXT_SYNC_EN = 0;
  adpd.gpio_setup(&(adpd.gpio_config));
  
  delete d_fluor;
  delete d_fluoRef;
  return 0;
}


/* Leaf temperature as centi-degC (signed int16 in the low 16 bits). The old
 * time/type bit-packing is gone: env arrays sent to the ambyte are now a plain
 * centi-degC series. Absolute time comes from the ambyte RTC; within-run point
 * timing from the run freq. Only mode 4 (leaf temp) is emitted now; mode/t0 are
 * kept so call sites are unchanged. */
uint32_t PAM_get_env(uint8_t mode, unsigned int t0){
  (void) t0;
  if (mode == 4){
    int16_t centi = (int16_t) (mlx_measure() * 100.0);
    return (uint32_t) (uint16_t) centi;
  }
  return 0;
}

uint32_t PAM_retrieve_env(uint32_t r, uint8_t* mode, float_t* data_f, int16_t* data_i){
  int16_t data = (int16_t) (r & 0x00000FFF);
  uint8_t d_type = (uint8_t) ((r & 0x0000F000) >> 12);
  uint32_t t = ((r & 0xFFFF0000) >> 10);

  if (d_type < 4){
    t += data;
    if (mode != NULL) *mode = d_type;
  }else if (d_type == 4){ // temperature
    if (data_f != NULL) *data_f = (data / 20.0 - 20);
    if (mode != NULL) *mode = d_type;  }
  
  
  return t;
}





int sandbox(uint8_t I620, uint8_t g1, uint8_t g2){

  
  // variables for each trace

  // data counter and buffer
  // [sun-amb, leaf-ir, lit_leaf-ir, dark_leaf-ir, lit_leaf-ref, dark_leaf-ref]
  uint32_t ret[16] = {0};
  uint16_t fifo_c = 0;
  uint16_t fifo_c1 = 0;


  adpd.STOP();
  adpd.gpio_config.GPIO0_cfg = 1;
  adpd.gpio_config.SYNC_GPIO = 0;
  adpd.gpio_config.EXT_SYNC_EN = 1;
  adpd.gpio_setup(&(adpd.gpio_config));

  adpd.led_config.driver1_current = I620;
  adpd.led_config.driver2_current = 0;
  adpd.SNR_config.TIA_gain_CH2 = 5;
  adpd.SNR_config.TIA_gain_CH1 = 1;

  adpd.preset_config_ext_fast(0, 1);
  adpd.preset_config_ext_fast(1, 2);
  adpd.preset_config_ext_fast(2, 3);
  adpd.preset_config_ext_fast(3, 4);
  
  adpd.run_freq(10);
  adpd.clear_fifo();

  adpd.RUN();
  delay(1);
  int64_t timer = 0;


  for (uint16_t i = 0; i < 200; i++){
    digitalWrite(10, HIGH);
    delayMicroseconds(1);
    digitalWrite(10, LOW);
    timer = esp_timer_get_time();
    if (i > 0){
      
      adpd.readfifo(16, 3, ret);

      Serial.printf("Data:%d,%d,%d,%d,", ret[0], ret[1], ret[2],ret[3]);
      Serial.printf("%d,%d,%d,%d,", ret[4], ret[5], ret[6],ret[7]);
      Serial.printf("%d,%d,%d,%d,", ret[8], ret[9], ret[10],ret[11]);
      Serial.printf("%d,%d,%d,%d\n", ret[12], ret[13], ret[14],ret[15]);

      
      delay(100);
      
    }else{
      delayMicroseconds(1500);
    }
    //Serial.println(esp_timer_get_time() - timer);

  }
  //Serial.println(adpd.fifo_count());
  adpd.readfifo(16, 3, ret);

  adpd.STOP();   


  return 0;

}



static bool PAM_interrupt(bool enable, bool check_sleep){
  uint8_t ret = 0;
  if (!enable) return false;
  if (check_sleep){ //  after light sleep
    if (esp_sleep_get_wakeup_cause() == 8){ //  wake up serial
      Serial.flush();
      ret = serial_read_until(177, 0, 0, 25, true);
    }
  }else{
    ret = serial_read_until(177, 0, 0, 15, true);
  }
  if (ret == 1) return true;
  return false;
}


void actinic_test(uint8_t act1, uint8_t act2, uint8_t t1, uint8_t t2){
  AS_LED_Current(act1);
  AS_LED_ON();
  delay(t1 * 1000);
  AS_LED_Current(act2);
  delay(3000);
  AS_LED_OFF();            
  AS_LED_Current(0);
  

}




int fluor_offset_test(uint8_t current, uint8_t num_integ, uint8_t lit_offset, uint8_t dark1_offset, uint8_t dark2_offset, uint8_t pulse_offset, uint8_t pulse_duration){

    // Setup timeslot 2:  Fluor and Ref channels,  4 x 3 bytes
    // LED 1A = 620nm
  adpd.led_config.driver1_current = current;
  adpd.led_config.led1_channel = LED_A;
    // LED 2A = 730nm
  adpd.led_config.driver2_current = 0;
  adpd.led_config.led2_channel = LED_A;
  adpd.SNR_config.TIA_gain_CH1 = 1;
  adpd.SNR_config.TIA_gain_CH2 = 5;
  adpd.preset_config_2x(0, num_integ, lit_offset, dark1_offset, dark2_offset, pulse_offset, pulse_duration);

  adpd_mode = ADPD_CONFIG_MODE::ARRAY_MODE1;

  return 0;
}


int fluor_offset(uint32_t* fret){
  if (fret == nullptr) return FLUOR_OFFSET_INVALID_ARGUMENT;

  if (adpd_mode != ADPD_CONFIG_MODE::ARRAY_MODE1){
    const int config_result = conf_slow_FR_1();
    if (config_result != jii::adpd6000::kOk) return FLUOR_OFFSET_CONFIG_ERROR;
    ESP_LOGW(TAG, "Run array was not configured!");
  }

  constexpr uint8_t expected_readout = 8;
  constexpr uint16_t expected_readout_bytes = expected_readout * 3;
  constexpr uint8_t num_integration = 1;
  constexpr uint16_t num_points = 64;
  constexpr uint8_t repeat_count = 4;
  // Four 64-point blocks at 100 Hz normally take about 2.6 seconds. Five
  // seconds tolerates scheduling/FIFO jitter but bounds a missing or failed
  // sensor. wrap_safe_timeout_elapsed() remains correct across millis() wrap.
  constexpr uint32_t acquisition_timeout_ms = 5000U;
  const uint32_t acquisition_start = millis();

  auto fail_after_stop = [](int result) {
    adpd.STOP();
    return result;
  };

  if (adpd.STOP() != jii::adpd6000::kOk) return FLUOR_OFFSET_ADPD_ERROR;
  if (adpd.run_freq(100) != jii::adpd6000::kOk ||
      adpd.num_ts(3) != jii::adpd6000::kOk){
    return fail_after_stop(FLUOR_OFFSET_ADPD_ERROR);
  }
  AS_LED_OFF();
  AS_LED_Current(0);

  uint32_t ret_fluor = 0, ret_fluoRef = 0, ret_sun = 0;
  uint32_t ret_leaf = 0, ret_r730 = 0, ret_r730Ref = 0;

  for (uint8_t repeat = 0; repeat < repeat_count; ++repeat){
    // STOP does not guarantee the FIFO is empty. Clear it for every block so
    // a queued frame from the prior block cannot bias the next average.
    if (adpd.clear_fifo() != jii::adpd6000::kOk ||
        adpd.RUN() != jii::adpd6000::kOk){
      return fail_after_stop(FLUOR_OFFSET_ADPD_ERROR);
    }
    delay(1);

    uint32_t fluor = 0, fluoRef = 0, sun = 0;
    uint32_t leaf = 0, r730 = 0, r730Ref = 0;
    uint16_t counter = 0;

    while (counter < num_points){
      if (ambit_calibration::wrap_safe_timeout_elapsed(
              acquisition_start, millis(), acquisition_timeout_ms)){
        return fail_after_stop(FLUOR_OFFSET_TIMEOUT);
      }

      uint16_t fifo_count = 0;
      if (adpd.fifo_count(&fifo_count) != jii::adpd6000::kOk){
        return fail_after_stop(FLUOR_OFFSET_ADPD_ERROR);
      }
      if (fifo_count < expected_readout_bytes){
        delay(1);
        continue;
      }

      while (fifo_count >= expected_readout_bytes && counter < num_points){
        uint32_t samples[expected_readout] = {0};
        if (adpd.readfifo(expected_readout, 3, samples) != jii::adpd6000::kOk){
          return fail_after_stop(FLUOR_OFFSET_ADPD_ERROR);
        }
        fifo_count -= expected_readout_bytes;

        // 0: sun-vis; 1: leaf-ir; 2/3: fluo signal dark/lit;
        // 4/5: fluo reference dark/lit; 6/7: 730 signal/reference.
        fluor += calc_signal(samples[2], samples[3], num_integration);
        fluoRef += calc_signal(samples[4], samples[5], num_integration);
        r730 += samples[6];
        r730Ref += samples[7];
        sun += samples[0];
        leaf += samples[1];
        ++counter;
      }
    }

    if (adpd.STOP() != jii::adpd6000::kOk) return FLUOR_OFFSET_ADPD_ERROR;
    ret_fluor += fluor / counter;
    ret_fluoRef += fluoRef / counter;
    ret_sun += sun / counter;
    ret_leaf += leaf / counter;
    ret_r730 += r730 / counter;
    ret_r730Ref += r730Ref / counter;
  }

  // Leave the caller-provided vector untouched unless the full acquisition
  // succeeded. Callers can therefore safely gate NVS writes on this result.
  fret[0] = ret_fluor / repeat_count;
  fret[1] = ret_fluoRef / repeat_count;
  fret[2] = ret_sun / repeat_count;
  fret[3] = ret_leaf / repeat_count;
  fret[4] = ret_r730 / repeat_count;
  fret[5] = ret_r730Ref / repeat_count;
  return FLUOR_OFFSET_OK;

}
