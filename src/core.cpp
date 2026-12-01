#include "core.h"
#include "PAM.h"
#include "nvs1.h"

void core_set_currents(uint8_t i620, uint8_t i720, uint8_t ir){
    adpd_current_config.I620 = i620;
    adpd_current_config.I720 = i720;
    adpd_current_config.IR   = ir;
    adpd_current_config.init = true;
    adpd_mode = ADPD_CONFIG_MODE::MPF_MODE;   // dirty: next array run re-applies
}

void core_set_gains(uint8_t fluo, uint8_t fluo_ref, uint8_t ir, uint8_t ir_ref,
                    uint8_t sun, uint8_t leaf){
    adpd_gains_config.Fluo    = fluo;
    adpd_gains_config.FluoRef = fluo_ref;
    adpd_gains_config.IR      = ir;
    adpd_gains_config.IRRef   = ir_ref;
    adpd_gains_config.Sun     = sun;
    adpd_gains_config.Leaf    = leaf;
    adpd_gains_config.init = true;
    adpd_mode = ADPD_CONFIG_MODE::MPF_MODE;   // dirty
}

void core_config_detector(void){
    conf_slow_FR_1();                         // reads the global config
    adpd_mode = ADPD_CONFIG_MODE::ARRAY_MODE1;
}

void core_ensure_array_config(void){
    if (adpd_mode != ADPD_CONFIG_MODE::ARRAY_MODE1){
        conf_slow_FR_1();
        adpd_mode = ADPD_CONFIG_MODE::ARRAY_MODE1;
    }
}

int core_run_array(uint8_t len, uint8_t* arr, uint8_t persist, bool allow_interrupt){
    core_ensure_array_config();
    return run_arr_type1(len, arr, persist, allow_interrupt);
}

int core_run_mpf(uint16_t length, uint8_t interval, bool change_act, uint8_t act){
    return run_trigger_spacer(length, interval, change_act, act, true);
}

int core_run_array_triggered(uint8_t len, uint8_t* arr, uint8_t persist, bool allow_interrupt,
                             bool json_output, bool retain){
    core_ensure_array_config();
    return run_arr_trigger(len, arr, persist, allow_interrupt, json_output, retain);
}

void core_read_spectrum(core_spectrum_t *out, ambit_calibration::SpecRequestKind request,
                        const ambit_calibration::SpecExposure *one_shot){
    const bool use_one_shot =
        request == ambit_calibration::SPEC_REQUEST_ONE_SHOT && one_shot != nullptr;
    const ambit_calibration::SpecExposure exposure =
        use_one_shot ? *one_shot : spec_exposure_get();

    (void) spec_acquire(exposure, &out->raw);   // a failure travels as raw.fault

    // Divides by the exposure the reading REPORTS, which is what keeps chan[]
    // and par independent of the setting.
    ambit_calibration::spec_tier_chain(out->raw.raw, out->raw.gain_low, out->raw.gain_high,
                                       out->raw.atime, out->raw.astep,
                                       ambit_spec_calibration.spec_offset,
                                       ambit_spec_calibration.spec_sens,
                                       ambit_spec_calibration.par_weight,
                                       ambit_spec_calibration.par_slope,
                                       ambit_spec_calibration.par_intercept,
                                       &out->tier);

    uint16_t flags = 0;
    if (out->raw.sat_mask != 0) flags |= SPEC_FLAG_SATURATED;
    if (out->tier.clip_mask != 0) flags |= SPEC_FLAG_CLIPPED;
    if (out->raw.analog_saturated) flags |= SPEC_FLAG_ANALOG_SAT;
    if (out->raw.fault) flags |= SPEC_FLAG_FAULT;
    if (request == ambit_calibration::SPEC_REQUEST_REFUSED ||
        (request == ambit_calibration::SPEC_REQUEST_ONE_SHOT && one_shot == nullptr)){
        flags |= SPEC_FLAG_ONE_SHOT_REFUSED;
    }

    /* Asserted only when the tier-2 vector is genuinely an ambit fit AND it is
     * not all-zero. The second test matters because a host can write a zero
     * vector over the setter: that collapses par to par_intercept, and a build
     * claiming an ambit fit must not vouch for it. */
    if (AMBIT_PAR_WEIGHT_IS_AMBIT_FIT &&
        !ambit_calibration::par_weight_is_unset(ambit_spec_calibration.par_weight)){
        flags |= SPEC_FLAG_PAR_FIT;
    }
    if (ambit_spec_tier3_stored) flags |= SPEC_FLAG_TIER3_STORED;

    out->flags = flags;
}
