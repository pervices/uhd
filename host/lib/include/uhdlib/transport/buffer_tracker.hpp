// Copyright 2023-2026 Per Vices Corporation
#pragma once

#include <cstdint>
#include <deque>
#include <limits>
#include <uhd/types/time_spec.hpp>

namespace uhd { namespace transport {

// TODO: add bias based on the difference between the predicted buffer level and measured
/**
 * Predicts the number of samples in the device's buffer without reading it from the device.
 *
 * Requires that the FPGA play every packet at its timestamp and drops late packets.
 *
 * All calls must be made from the same thread.
 */
class buffer_tracker {

public:
    buffer_tracker( const double rate );

    /**
     * Change the sample rate.
     * Clears everything recorded, since recorded timestamps are counted in samples at the old rate.
     */
    void set_sample_rate( const double rate );

    /**
     * Record samples that were sent to the device.
     * Only record samples that were actually sent: not dropped packets, and not samples that failed to send.
     *
     * \param first_sample timestamp of the first sample sent in the batch to record, in samples at the
     * sample rate.
     * \param nsamps number of samples sent. Must be a continuous batch starting from first_sample
     */
    void record_sent( const int64_t first_sample, const int64_t nsamps );

    /**
     * Get the predicted number of samples in the device's buffer.
     *
     * \param now The time a packet sent now would arrive at the device. A time earlier than one already
     * used is treated as the latest time used, since get_device_time() can step back slightly when the
     * host/device offset is corrected.
     * \return Predicted number of samples in the buffer
     */
    int64_t get_buffer_level( const uhd::time_spec_t & now );

    /**
     * Get the timestamp of the first sample of the most recently started run.
     *
     * \return Start of the newest run, or 0 if nothing has been recorded
     */
    uhd::time_spec_t newest_run_start() const;

private:
    // Samples with consecutive timestamps: [start, end), in samples at nominal_sample_rate
    struct run {
        int64_t start;
        int64_t end;
    };

    double nominal_sample_rate;

    // Runs that have not finished playing, oldest first.
    // Runs never overlap and are in timestamp order, since send_packet_handler_mmsg never sends a timestamp earlier
    // than the end of the previous send. So only the oldest run can be partly played.
    std::deque<run> runs;

    /**
     * Number of samples in runs that are fully or partially in the buffer
     *
     * This could be calculated by adding runs but to avoid needing to add up every run
     * every time we increase this count when adding samples, and remove after a run
     * finishes.
     */
    int64_t samples_in_buffered_runs = 0;

    // Start of the newest run. Kept after the run itself has played and been removed
    int64_t newest_start = 0;

    // Latest device time used by get_buffer_level, in samples
    int64_t latest_now = std::numeric_limits<int64_t>::min();

    // Set once an out of order record_sent has been reported, to avoid logging repeatedly
    bool out_of_order_logged = false;
};
}}
