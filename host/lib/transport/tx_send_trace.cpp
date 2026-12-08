// Copyright 2026 Per Vices Corporation
//
// SPDX-License-Identifier: GPL-3.0-or-later
//
// DEBUG ONLY: see tx_send_trace.hpp

#include <uhdlib/transport/tx_send_trace.hpp>

#include <format>

namespace uhd { namespace transport {

namespace {

std::string ts_to_string(const int64_t ts) {
    if(ts == tx_send_trace::NONE) {
        return "none";
    }
    return std::to_string(ts);
}

const char* kind_to_string(const tx_send_trace::kind k) {
    using enum tx_send_trace::kind;
    switch(k) {
        case send_call:          return "send_call";
        case send_return:        return "send_return";
        case sob_cached:         return "sob_cached";
        case reprime:            return "REPRIME";
        case auto_sob_time:      return "auto_sob_time";
        case rewind_rejected:    return "REWIND_REJECTED";
        case batch_recorded:     return "batch_recorded";
        case batch_dropped:      return "BATCH_DROPPED";
        case batch_not_recorded: return "batch_not_recorded";
        case eob:                return "eob";
        case set_rate:           return "set_rate";
    }
    return "unknown";
}

}

std::string tx_send_trace::format() const {
    using enum kind;

    std::string out = std::format("{} events, oldest first. All timestamps are in samples. "
        "next = next_time_spec_samples, cache = nsamps_in_cache, dev = device time\n", count);

    // Index of the oldest event: if the ring has wrapped it is the one that will be overwritten next
    const size_t oldest = (count < HISTORY_SIZE) ? 0 : next_index;

    for(size_t i = 0; i < count; i++) {
        const event& e = history[(oldest + i) % HISTORY_SIZE];

        std::string details;
        switch(e.type) {
            case send_call:
                details = std::format("nsamps_to_send={} time_spec={}", e.nsamps, ts_to_string(e.first_sample));
                break;
            case send_return:
                details = std::format("returned={}", e.nsamps);
                break;
            case sob_cached:
            case auto_sob_time:
                details = std::format("time={}", ts_to_string(e.first_sample));
                break;
            case reprime:
                details = std::format("reprime_time={} predicted_level={}", e.first_sample, e.nsamps);
                break;
            case rewind_rejected:
                details = std::format("requested={} requested_minus_cache={} (< next)", e.first_sample, e.nsamps);
                break;
            case batch_recorded:
                details = std::format("[{}, {}) n={} gap_from_prev={}{}",
                    e.first_sample, e.first_sample + e.nsamps, e.nsamps, ts_to_string(e.gap),
                    (e.gap != NONE && e.gap < 0) ? "  <<< OVERLAP" : ((e.gap != NONE && e.gap > 0) ? "  <<< gap" : ""));
                break;
            case batch_dropped:
            case batch_not_recorded:
                details = std::format("[{}, {}) n={}", e.first_sample, e.first_sample + e.nsamps, e.nsamps);
                break;
            case eob:
                details = std::format("cache_dropped={}", e.nsamps);
                break;
            case set_rate:
                details = std::format("rate={}", e.nsamps);
                break;
        }

        out += std::format("  #{:<8} {:<18} {:<48} next={} cache={} dev={} md:{}{}{}\n",
            e.call_index, kind_to_string(e.type), details,
            e.next_time_spec_samples, e.nsamps_in_cache, ts_to_string(e.device_time),
            e.sob ? " sob" : "", e.eob ? " eob" : "", e.has_time_spec ? " ts" : "");
    }

    return out;
}

}}
