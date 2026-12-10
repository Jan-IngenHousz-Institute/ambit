#pragma once

#include "calibration_math.h"

class Stream;

// A null pointer means no exposure was supplied. A present string must contain
// exactly three bounded numeric fields, including when its length is zero.
ambit_calibration::SpecRequestKind parse_spec_exposure_args(
    const char* args, size_t length, ambit_calibration::SpecExposure& exposure);

ambit_calibration::SpecRequestKind read_spec_exposure_args(
    Stream& io, int command_delimiter, ambit_calibration::SpecExposure& exposure);
