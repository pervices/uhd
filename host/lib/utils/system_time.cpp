//
// Copyright 2017 Ettus Research (National Instruments Corp.)
//
// SPDX-License-Identifier: GPL-3.0-or-later
//

#include <uhdlib/utils/system_time.hpp>
#include <time.h>

uhd::time_spec_t uhd::get_system_time(void)
{
    struct ::timespec time;
    // Use _RAW to avoid skew from NTP corrections
    clock_gettime(CLOCK_MONOTONIC_RAW, &time);
    const auto seconds = time.tv_sec;
    const auto nanoseconds = time.tv_nsec;
    return uhd::time_spec_t(seconds, nanoseconds, 1e9);
}
