// Copyright 2023-2024 Per Vices Corporation

#include <uhdlib/transport/buffer_tracker.hpp>

#include <uhd/utils/log.hpp>

#include <algorithm>

namespace uhd { namespace transport {

// Used to track the buffer level
// Everything else should only be called from the same thread

void buffer_tracker::set_sample_rate( const double rate ) {
    nominal_sample_rate = rate;
}

// Sets the time when this burst ends
void buffer_tracker::set_start_of_burst_time( const uhd::time_spec_t & sob ) {
    blank_period_stop.push_back(sob);

    first_sob_set = true;
    lastest_sob = sob;
}

// Removes the next burst start time
void buffer_tracker::pop_back_start_of_burst_time() {
    if(!blank_period_stop.empty()) [[likely]] {
        blank_period_stop.pop_back();
    } else {
        UHD_LOG_ERROR("SEND", "Attempted to pop start of burst time, but none exist.");
    }
}

// Sets the time when streaming begins
void buffer_tracker::set_end_of_burst_time( const uhd::time_spec_t & eob ) {
    // Skip setting eob time if no sob has been issued
    if(!first_sob_set) {
        return;
    }
    // Record the start of a new blanking period
    blank_period_start.push_back(eob);
}
// Removes the next burst end time
void buffer_tracker::pop_back_end_of_burst_time() {
    if(!blank_period_start.empty()) [[likely]] {
        blank_period_start.pop_back();
    } else {
        UHD_LOG_ERROR("SEND", "Attempted to pop end of burst time, but none exist.");
    }
}

// Gets the predicted buffer level at the time requested
int64_t buffer_tracker::get_buffer_level( const uhd::time_spec_t & now ) {

    // blank_period_start and blank_period_stop are paired by index. They should never differ in length by more
    // than one start entry, but a lost or unmatched sob/eob can break that. Only walk complete pairs so that a
    // mismatch can only affect the prediction, never memory
    const size_t num_pairs = std::min(blank_period_start.size(), blank_period_stop.size());
    if(blank_period_stop.size() > blank_period_start.size() && !mismatch_logged) [[unlikely]] {
        mismatch_logged = true;
        UHD_LOG_ERROR("SEND", "Buffer tracker has more start of bursts than end of bursts. Predicted buffer level may be inaccurate.");
    }

    size_t blank_periods_to_remove = 0;
    for(size_t n = 0; n < num_pairs; n++) {
        // Don't process blank periods in the future
        if(blank_period_stop[n] >= now) {
            break;
        }

        // Add past blank periods to the blanked time total
        blanked_time+= (blank_period_stop[n] - blank_period_start[n]);
        blank_periods_to_remove++;
    }
    //Removed past blank periods from the list of future/current blank periods
    if(blank_periods_to_remove > 0) {
        blank_period_start.erase(blank_period_start.begin(), blank_period_start.begin() + blank_periods_to_remove);
        blank_period_stop.erase(blank_period_stop.begin(), blank_period_stop.begin() + blank_periods_to_remove);
    }

    // How much time has been spent in the current blank period
    uhd::time_spec_t partial_blank_period;
    if(blank_period_start.size() > 0) {
        if(now > blank_period_start[0]) {
            partial_blank_period = now - blank_period_start[0];
        }
    } else {
        // There are no blank periods waiting
        partial_blank_period = uhd::time_spec_t(0.0);
    }


    uhd::time_spec_t time_streaming = now - blanked_time - partial_blank_period;
    uint64_t samples_consumed = (uint64_t)(time_streaming.get_full_secs() * nominal_sample_rate) + (uint64_t)(time_streaming.get_frac_secs() * nominal_sample_rate);
    if(samples_consumed > total_samples_sent) {
        return 0;
    } else {
        int64_t predicted_buffer_level = int64_t(total_samples_sent - samples_consumed);
        return std::max(predicted_buffer_level, (int64_t) 0);
    }
}

void buffer_tracker::update( const uint64_t samples_sent ) {
    total_samples_sent += samples_sent;
}


void buffer_tracker::recovery_prep( const uhd::time_spec_t & next_packet ) {
    // Clear the buffer tracker for repriming
    total_samples_sent = 0;
    first_sob_set = false;
    blank_period_start = { uhd::time_spec_t(0.0) };
    blank_period_stop.clear();
    blanked_time = uhd::time_spec_t(0.0);

    // Apply the new pseudo start of burst time
    set_start_of_burst_time(next_packet);
}

uhd::time_spec_t buffer_tracker::peek_last_sob() {
    return lastest_sob;
}

buffer_tracker::buffer_tracker( const double rate )
:
nominal_sample_rate( rate ),
blanked_time(0.0)
{
}

}}
