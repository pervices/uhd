// Copyright 2023-2026 Per Vices Corporation

#include <uhdlib/transport/buffer_tracker.hpp>

#include <uhd/utils/log.hpp>

#include <algorithm>

namespace uhd { namespace transport {

buffer_tracker::buffer_tracker( const double rate )
:
nominal_sample_rate( rate )
{
}

void buffer_tracker::set_sample_rate( const double rate ) {
    nominal_sample_rate = rate;

    // Recorded timestamps are in samples at the old rate, so they no longer mean anything
    runs.clear();
    samples_in_runs = 0;
    newest_start = 0;
    latest_now = std::numeric_limits<int64_t>::min();
}

void buffer_tracker::record_sent( const int64_t first_sample, const int64_t nsamps ) {
    if(nsamps <= 0) [[unlikely]] {
        return;
    }

    // Continues the newest run
    if(!runs.empty() && first_sample == runs.back().end) [[likely]] {
        runs.back().end += nsamps;

    // Starts a new run: the first send, a new burst, a later time spec, a reprime, or after dropped packets
    } else {
        // send_packet_handler_mmsg rejects timestamps earlier than the end of the previous send, so this should never happen.
        // If it does the runs overlap and the prediction may be too high until the overlapping runs have played
        if(!runs.empty() && first_sample < runs.back().end && !out_of_order_logged) [[unlikely]] {
            out_of_order_logged = true;
            UHD_LOG_ERROR("SEND", "Buffer tracker received samples timestamped before samples already sent. Predicted buffer level may be inaccurate.");
        }
        runs.push_back({first_sample, first_sample + nsamps});
        newest_start = first_sample;
    }

    samples_in_runs += nsamps;
}

int64_t buffer_tracker::get_buffer_level( const uhd::time_spec_t & now ) {
    // Samples timestamped before now_sample have played.
    // Never go back to before a time already used, so that removing played runs stays consistent with the level calculation
    const int64_t now_sample = std::max((int64_t) now.to_ticks(nominal_sample_rate), latest_now);
    latest_now = now_sample;

    // Remove runs that have finished playing
    while(!runs.empty() && runs.front().end <= now_sample) {
        samples_in_runs -= runs.front().end - runs.front().start;
        runs.pop_front();
    }

    if(runs.empty()) {
        return 0;
    }

    // Runs are in timestamp order, so only the oldest run can be partly played
    const run& oldest = runs.front();
    const int64_t played = std::clamp<int64_t>(now_sample - oldest.start, 0, oldest.end - oldest.start);

    return samples_in_runs - played;
}

uhd::time_spec_t buffer_tracker::newest_run_start() const {
    return uhd::time_spec_t::from_ticks(newest_start, nominal_sample_rate);
}

}}
