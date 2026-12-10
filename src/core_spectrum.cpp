#include "core.h"
#include "nvs1.h"

void core_read_spectrum(core_spectrum_t *out, ambit_calibration::SpecRequestKind request,
                        const ambit_calibration::SpecExposure *one_shot){
    const bool use_one_shot =
        request == ambit_calibration::SPEC_REQUEST_ONE_SHOT && one_shot != nullptr;
    const ambit_calibration::SpecExposure exposure =
        use_one_shot ? *one_shot : spec_exposure_get();

    (void) spec_acquire(exposure, &out->raw);   // a failure travels as raw.fault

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
