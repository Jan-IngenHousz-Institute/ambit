#include "spec_meas.h"
#include "Adafruit_AS7341.h"
static const char* TAG = "SPEC";


Adafruit_AS7341 as7341;


bool as7341_setup = false;

bool check_AS7341(){
    if (as7341.begin()) {
        as7341_setup = true;
        return true;
    }
    else{
        ESP_LOGE(TAG, "AS7341 init failed");
        as7341_setup = false;
        return false;
    }
}

void AS_LED_ON(){
    as7341.enableLED(true);
}

void AS_LED_OFF(){
    as7341.enableLED(false);
}

void AS_LED_Current(uint16_t current){
    as7341.setLEDCurrent(current);  // set actinic LED current
    if (current == 0) as7341.enableLED(false);
}

	

void AS_all_channel(uint16_t T1, uint16_t T2, uint16_t *spec){
    if (!as7341_setup){
         check_AS7341();
    }
    //(T1 + 1) * (T2 + 1) * 2.78 / 1000

    as7341.setATIME(T1);
    as7341.setASTEP(T2);
    as7341.setGain(AS7341_GAIN_2X);

    if (!as7341.readAllChannels(spec)){
        Serial.println("Error reading all channels!");
    }    
}

void AS_all_channel(uint16_t T1, uint16_t T2){
    uint16_t spec[12];
    AS_all_channel(T1, T2, spec);
    for (uint8_t i = 0; i < 11; i++){
        Serial.print(spec[i]);
        Serial.print(",");
    }
    Serial.print(spec[11]);
    Serial.println("");
}

// double get_PAR(uint16_t *spec){
//     if (!as7341_setup){
//         check_AS7341();
//     }    
//     double par = 0;
    
//     as7341.setATIME(29);
//     as7341.setASTEP(499);
//     as7341.setGain(AS7341_GAIN_2X);

//     if (!as7341.readAllChannels(spec)){
//         Serial.println("Error reading all channels!");
//         return 0;
//     }
    
//     par = spec[0] + spec[1] + spec[2] + spec[3] +  spec[6] + spec[7] + spec[8] + spec[9]/2;
//     if (par < 100){
//         as7341.setGain(AS7341_GAIN_256X);
//         if (!as7341.readAllChannels(spec)){
//             Serial.println("Error reading all channels!");
//             return 0;
//         }
//         par = par * 128;
//         par = (par + spec[0] + spec[1] + spec[2] + spec[3] +  spec[6] + spec[7] + spec[8] + spec[9]/2)/2;
//     }else{
//         par = par * 128;
//     }
//     return par/36;
// }

// double raw_PAR(uint16_t *spec, as7341_gain_t gain){
//     if (!as7341_setup){
//         check_AS7341();
//     }    
//     double par = 0;

//     as7341.setATIME(29);
//     as7341.setASTEP(499);
//     as7341.setGain(gain);

//     if (!as7341.readAllChannels(spec)){
//         Serial.println("Error reading all channels!");
//         return 0;
//     }

//     uint16_t ir = (spec[5] + spec[11])/16;
//     uint16_t clear = (spec[4] + spec[10])/8;
    
//     par = spec[0] * PAR_COE1 + spec[1] * PAR_COE2 + spec[2] * PAR_COE3 + spec[3] * PAR_COE4 +  spec[6] * PAR_COE5 + spec[7] * PAR_COE6 + \
//             spec[8] * PAR_COE7 + spec[9] * PAR_COE8 + clear * PAR_COE9 + ir * PAR_COE10;
            
//     return par;
// }


// double get_PAR(uint16_t *spec){
//     double par = raw_PAR(spec, AS7341_GAIN_8X);
//     if (par < 200){
//         par = raw_PAR(spec, AS7341_GAIN_256X)/32;
//         for (uint8_t n = 0; n < 12; n++) spec[n] = spec[n]/32;
//     }
//     return par * PAR_OFFSET;    
// }

// double get_PAR(){
//     uint16_t spec[12];
//     return get_PAR(spec);    
// }

/* STATUS2 (0xA3) analog-saturation bit. The digital full-scale check downstream
 * compares counts against (atime+1)*(astep+1); ASAT_ANALOG is the case that
 * check cannot see — the front end pegs before the accumulator does, so the
 * counts look plausible and are not. Read straight off the bus rather than
 * adding a method to the vendored driver. */
#define AS7341_STATUS2_ASAT_ANALOG 0x08

static bool as7341_analog_saturated(){
    Adafruit_BusIO_Register status2_reg =
      Adafruit_BusIO_Register(as7341.i2c_dev, AS7341_STATUS2);
    uint8_t status2 = 0;
    if (!status2_reg.read(&status2)) return false;
    return (status2 & AS7341_STATUS2_ASAT_ANALOG) != 0;
}

/* Bounded replacement for delayForData(0), which waits forever: a sensor that
 * stopped raising AVALID used to hang the whole command loop, and no host could
 * tell that from a long integration. Twice the nominal integration plus 100 ms
 * covers the oscillator tolerance and SMUX setup with room to spare, and keeps
 * a dead sensor at the longest allowed exposure inside every host's 5 s reply
 * timeout. */
static bool wait_for_spectral_data(uint8_t atime, uint16_t astep){
    const uint32_t timeout_ms =
        (uint32_t) (2.0f * ambit_calibration::spec_tint_ms(atime, astep)) + 100U;
    const uint32_t start = millis();
    while (!as7341.getIsDataReady()){
        if (ambit_calibration::wrap_safe_timeout_elapsed(start, millis(), timeout_ms)) return false;
        delay(1);
    }
    return true;
}

/* Returns false if a register write failed, data-ready never came, or either
 * bank's I2C read failed. The read results used to be discarded (the second
 * assignment overwrote the first and nothing was ever tested), which left a
 * dead bus indistinguishable from a dark reading. That matters more now: cmd 35
 * divides by gain and integration time, so junk counts come out amplified
 * rather than obviously zero.
 *
 * The write results matter for the same reason since the exposure became
 * configurable: the caller reports the exposure it ASKED for, so a write that
 * failed would leave the chip integrating at the previous one while the header
 * claims the new one, and every host would divide by the wrong gain. Nothing is
 * integrated after a failed write. */
static bool dual_exposure(uint8_t atime, uint16_t astep,
                          as7341_gain_t gain1, as7341_gain_t gain2, uint16_t readings_buffer[],
                          bool *analog_saturated = nullptr){
    if (!as7341_setup){
        check_AS7341();
    }
    if (analog_saturated != nullptr) *analog_saturated = false;

    const bool low_programmed = as7341.setATIME(atime) &&
                                as7341.setASTEP(astep) &&
                                as7341.setGain(gain1);
    if (!low_programmed) return false;

    as7341.setSMUXLowChannels(true);        // Configure SMUX to read low channels
    as7341.enableSpectralMeasurement(true); // Start integration
    if (!wait_for_spectral_data(atime, astep)) return false;

    Adafruit_BusIO_Register channel_data_reg =
      Adafruit_BusIO_Register(as7341.i2c_dev, AS7341_CH0_DATA_L, 2);
    bool low_success = channel_data_reg.read((uint8_t *)readings_buffer, 12);
    // Sampled per bank, while the flag still refers to the integration just read.
    bool saturated = as7341_analog_saturated();

    if (!as7341.setGain(gain2)) return false;
    as7341.setSMUXLowChannels(false);        // Configure SMUX to read high channels
    as7341.enableSpectralMeasurement(true); // Start integration
    const bool high_ready = wait_for_spectral_data(atime, astep);

    const bool high_success =
        high_ready && channel_data_reg.read((uint8_t *)&readings_buffer[6], 12);
    saturated = saturated || as7341_analog_saturated();

    if (analog_saturated != nullptr) *analog_saturated = saturated;
    return low_success && high_success;
}

void cali_PAR(){
    if (!as7341_setup){
        check_AS7341();
    }
    uint16_t spec[12];
    uint16_t calc_spec[10];

    dual_exposure(ambit_calibration::SPEC_DEFAULT_ATIME, ambit_calibration::SPEC_DEFAULT_ASTEP,
                  AS7341_GAIN_8X, AS7341_GAIN_8X, spec);

    calc_spec[0] = spec[0] * Spec_COE1;
    calc_spec[1] = spec[1] * Spec_COE2;
    calc_spec[2] = spec[2] * Spec_COE3;
    calc_spec[3] = spec[3] * Spec_COE4;
    calc_spec[4] = spec[6] * Spec_COE5;
    calc_spec[5] = spec[7] * Spec_COE6;
    calc_spec[6] = spec[8] * Spec_COE7;
    calc_spec[7] = spec[9] * Spec_COE8;
    calc_spec[8] = spec[11] * Spec_COE9;
    calc_spec[9] = spec[10];

    for (uint8_t n = 0; n < 10; n++){
        Serial.print(calc_spec[n]);
        Serial.print(",");
    }

    Serial.println();

    return;
}

/* dual_exposure() returns the two SMUX banks back to back: the low bank lands in
 * spec[0..5] (F1-F4, Clear, NIR) and the high bank in spec[6..11] (F5-F8, Clear,
 * NIR). Every frontend reports the ten channels in wavelength order, so map once
 * here instead of restating the index arithmetic at each call site. */
static const uint8_t SPEC_RAW_INDEX[10] = {0, 1, 2, 3, 6, 7, 8, 9, 11, 10};

/* Per-channel response weights. calc_spec[9] (Clear) has always been reported
 * unweighted; it is spelled 1 here rather than left implicit. */
static const uint8_t SPEC_WEIGHT[10] = {
    Spec_COE1, Spec_COE2, Spec_COE3, Spec_COE4, Spec_COE5,
    Spec_COE6, Spec_COE7, Spec_COE8, Spec_COE9, 1};

/* The exposure cmd 35 and its mirrors use. Starts at the default; nvs1 adopts
 * the stored value at boot. */
static ambit_calibration::SpecExposure spec_exposure_current =
    ambit_calibration::SPEC_EXPOSURE_DEFAULT;

ambit_calibration::SpecExposure spec_exposure_get(){
    return spec_exposure_current;
}

/* Held to the configured bound (8x at most), so neither the setter, the NVS
 * loader nor a future autogain can leave a gain the tier-1 chain is not
 * accurate at. One-shots never come through here. */
bool spec_exposure_set(const ambit_calibration::SpecExposure &exposure){
    if (!ambit_calibration::valid_configured_spec_exposure(exposure)) return false;
    spec_exposure_current = exposure;
    return true;
}

/* The single source for the cmd 35 header: the exposure programmed into the chip
 * and the exposure written into `out` are the same argument. Before this, the
 * header was filled from constants separately from the values dual_exposure()
 * programmed, and changing one without the other would have made the firmware
 * and the host's recompute divide by the same wrong gain, so the check passed. */
bool spec_acquire(const ambit_calibration::SpecExposure &requested, spec_raw_t *out){
    /* Every caller passes a validated exposure. This only stops a future caller
     * from programming a reserved ASTEP or an over-long integration, and stays
     * honest on the wire because `out` reports what was actually programmed. */
    const ambit_calibration::SpecExposure exposure =
        ambit_calibration::valid_spec_exposure(requested)
            ? requested : ambit_calibration::SPEC_EXPOSURE_DEFAULT;

    uint16_t spec[12] = {0};
    bool analog_saturated = false;
    const as7341_gain_t gain = (as7341_gain_t) exposure.gain;
    const bool ok = dual_exposure(exposure.atime, exposure.astep, gain, gain,
                                  spec, &analog_saturated);

    out->atime = exposure.atime;
    out->astep = exposure.astep;
    out->gain_low = exposure.gain;
    out->gain_high = exposure.gain;
    out->sat_mask = 0;
    out->analog_saturated = analog_saturated;
    out->fault = !ok;

    // Capped at the 16-bit register; see spec_full_scale() for why the cap matters.
    const uint32_t full_scale = ambit_calibration::spec_full_scale(out->atime, out->astep);

    for (uint8_t n = 0; n < 10; n++){
        const uint16_t counts = spec[SPEC_RAW_INDEX[n]];
        out->raw[n] = counts;
        if (counts >= full_scale) out->sat_mask |= (uint16_t) (1U << n);
    }
    return ok;
}

/* Legacy PAR, computed deliberately from the raw counts in a uint32
 * accumulator: the weighted sum peaks at 50000 * 73 = 3.65e6, which the old
 * float accumulator handled fine but the uint16 calc_spec[] it summed did not;
 * a wrapped channel used to drag PAR down with it. Sum, coefficients and
 * operation order are otherwise unchanged, so PAR is bit-identical to the
 * pre-fix value whenever nothing overflowed. Only meaningful for counts taken
 * at SPEC_EXPOSURE_DEFAULT: nothing here divides by gain or integration time. */
static double legacy_par(const spec_raw_t &raw){
    float calc_par = 0;
    uint32_t weighted_sum = 0;
    uint32_t nir_weighted = 0;

    for (uint8_t n = 0; n < 10; n++){
        const uint16_t counts = raw.raw[n];
        if (n < 8) weighted_sum += (uint32_t) counts * SPEC_WEIGHT[n];
        else if (n == 8) nir_weighted = (uint32_t) counts * SPEC_WEIGHT[n];
    }

    calc_par = weighted_sum;
    calc_par = calc_par * 0.006 - nir_weighted * 0.0075;
    return calc_par * PAR_OFFSET;
}

/* Scaled view for the frozen 16-bit channel words (binary cmd 31, text PAR /
 * get_par, JSON par / par_raw). counts * Spec_COE* exceeds 16 bits from ~11% of
 * ADC full scale, and the old assignment let it wrap silently to near zero — a
 * bright-light reading looked like a dark one. Saturate instead: a pegged 65535
 * is monotonic and visibly at the rail, and it cannot be mistaken for darkness.
 * The returned PAR comes from the unclamped counts, so it stays correct past the
 * point where these words peg. Hosts wanting unclamped data use cmd 35.
 *
 * Always measured at SPEC_EXPOSURE_DEFAULT, whatever exposure is configured:
 * the integer weights were fitted there, cmd 31 is frozen against deployed
 * Ambytes that cannot be told about any other exposure, and spec_coef was
 * calibrated against exactly these numbers. dual_exposure() programs the chip
 * on every read, so nothing needs restoring afterwards. */
double get_PAR(uint16_t *calc_spec){
    spec_raw_t raw;
    (void) spec_acquire(ambit_calibration::SPEC_EXPOSURE_DEFAULT, &raw);
    const double par = legacy_par(raw);

    for (uint8_t n = 0; n < 10; n++){
        const uint32_t scaled = (uint32_t) raw.raw[n] * SPEC_WEIGHT[n];
        calc_spec[n] = (scaled > 0xFFFFU) ? 0xFFFFU : (uint16_t) scaled;
    }
    return par;
}


double get_PAR(){
    uint16_t spec[10];
    return get_PAR(spec);
}



uint8_t as7431_reg_write(uint8_t reg, uint8_t data){
    Wire.beginTransmission(AS7341_I2CADDR_DEFAULT);
    Wire.write(reg);
    Wire.write(data);
    return Wire.endTransmission();
}


uint8_t as7431_reg_read(uint8_t reg, uint8_t* data, uint16_t len){
    Wire.beginTransmission(AS7341_I2CADDR_DEFAULT);
    Wire.write(reg);
    Wire.endTransmission();
    Wire.requestFrom((uint8_t)AS7341_I2CADDR_DEFAULT, (uint8_t)len, (uint8_t)0);
    for (uint16_t i = 0; i < len; i++) {
        data[i] = Wire.read();
    }
    return 0;
}


void as7431_blink(uint8_t n, uint8_t intensity){

    while (Serial.available()) Serial.print(Serial.read());

    uint8_t reg = intensity >> 1;
    if (intensity < 4) reg = 1;
    reg |= 0b10000000;

    as7431_reg_write(0xA9, 0b00010000);
    as7431_reg_write(0x70, 0b00001000);
    as7431_reg_write(0x74, 0x00);



    unsigned long timer = millis();
    uint8_t a,b;
    a = 18 - n * 2;
    b = 30 - a;

    while(millis() - timer < 60000){
        for (uint8_t z = 0; z < 128; z++){
            as7431_reg_write(0x74, reg);
            delayMicroseconds(a * 1024);
            as7431_reg_write(0x74, 0x00);
            delayMicroseconds(b * 1024);
        }
        if (Serial.available() > 1) break;
    }
    as7431_reg_write(0x74, 0x00);
    as7431_reg_write(0xA9, 0x0);
    
    return;   
}