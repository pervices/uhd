// Copyright 2023-2026 Per Vices Corporation

#include <uhdlib/transport/buffer_tracker.hpp>

#include <uhd/utils/log.hpp>

#include <algorithm>
#include <format>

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
    samples_in_buffered_runs = 0;
    newest_start = 0;
    latest_now = std::numeric_limits<int64_t>::min();
}

void buffer_tracker::record_sent( const int64_t first_sample, const int64_t nsamps ) {
    if(nsamps <= 0) [[unlikely]] {
        return;
    }

    // Append to the current run if the next batch is at the end of the previous
    if(!runs.empty() && first_sample == runs.back().end) [[likely]] {
        runs.back().end += nsamps;

    // Starts a new run: the first send, a new burst, a later time spec, a reprime, or after dropped packets
    } else {
        // Check if a new run overlaps with the previous one
        // If it happens, either the timestamp rewind check in send_packet_handler_mmsg
        // failed or something else is wrong. The overlapping samples are counted twice,
        // so the prediction is too high until they have played.
        // This should never happen. send_packet_handler_mmsg is meant to ignore
        // timestamps that go backwards before reaching this.
        if(!runs.empty() && first_sample < runs.back().end && !out_of_order_logged) [[unlikely]] {
            out_of_order_logged = true;
            UHD_LOG_ERROR("SEND", std::format("Buffer tracker received samples timestamped before samples already sent. Predicted buffer level may be inaccurate. "
                "DEBUG: new run [{}, {}), newest run [{}, {}), {} runs buffered, latest device time {} (all in samples). See SEND_TRACE for history",
                first_sample, first_sample + nsamps, runs.back().start, runs.back().end, runs.size(), latest_now));
        }
        runs.push_back({first_sample, first_sample + nsamps});
        newest_start = first_sample;
    }

    samples_in_buffered_runs += nsamps;
}

int64_t buffer_tracker::get_buffer_level( const uhd::time_spec_t & now ) {
    // Get the device time in samples
    // Treat old time as the latest time to avoid issues with non monotonic times
    const int64_t now_sample = std::max((int64_t) now.to_ticks(nominal_sample_rate), latest_now);
    latest_now = now_sample;

    // Remove runs that have finished playing
    while(!runs.empty() && runs.front().end <= now_sample) {
        samples_in_buffered_runs -= runs.front().end - runs.front().start;
        runs.pop_front();
    }

    if(runs.empty()) {
        return 0;
    }

    // Subtract the number of samples played in a run that has been partially played.
    // Runs are in timestamp order, so only the oldest run can be partly played
    const run& oldest = runs.front();
    const int64_t played = std::clamp<int64_t>(now_sample - oldest.start, 0, oldest.end - oldest.start);

    return samples_in_buffered_runs - played;
}

uhd::time_spec_t buffer_tracker::newest_run_start() const {
    return uhd::time_spec_t::from_ticks(newest_start, nominal_sample_rate);
}

}}
