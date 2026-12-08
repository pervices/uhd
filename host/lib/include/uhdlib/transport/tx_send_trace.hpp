// Copyright 2026 Per Vices Corporation
//
// SPDX-License-Identifier: GPL-3.0-or-later
//
// DEBUG ONLY: history of recent TX send events, used to find where samples with
// overlapping timestamps are passed to buffer_tracker. Not intended to be merged.

#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include <string>

namespace uhd { namespace transport {

/**
 * Fixed size ring of recent events in send_packet_handler_mmsg.
 *
 * Recording an event is a struct copy into a std::array (no allocation, no formatting),
 * so it is cheap enough to leave in the fast path. Events are only formatted when
 * format() is called, which should only happen after something has gone wrong.
 *
 * All calls must be made from the same thread (the thread calling send).
 */
class tx_send_trace {
public:
    // Used for timestamps that are not known/not applicable
    static constexpr int64_t NONE = std::numeric_limits<int64_t>::min();

    enum class kind : uint8_t {
        // Entry to send(). first_sample = requested time spec (or NONE), nsamps = nsamps_to_send
        send_call,
        // Exit from send(). nsamps = value returned to the caller
        send_return,
        // A SOB with nothing to send was cached for the next call. first_sample = cached time spec (or NONE)
        sob_cached,
        // send() replaced the timestamp to reprime. first_sample = reprime time, nsamps = predicted buffer level
        reprime,
        // send() automatically applied a start time to a SOB without one. first_sample = applied time
        auto_sob_time,
        // A time spec earlier than the follow-on time was ignored. first_sample = requested time spec,
        // nsamps = requested time spec minus the cache (what was compared against next_time_spec_samples)
        rewind_rejected,
        // A batch of packets recorded in buffer_tracker. first_sample/nsamps = what was recorded,
        // gap = first_sample - end of the previous recorded batch (negative = overlap)
        batch_recorded,
        // A packet that was dropped for being late. Not recorded in buffer_tracker
        batch_dropped,
        // A batch sent but not recorded in buffer_tracker (EOB packet, blocking fc, or 0 samples)
        batch_not_recorded,
        // send_eob_packet() called. nsamps = samples dropped from the cache
        eob,
        // set_samp_rate() called. nsamps = new rate in Sps (truncated)
        set_rate,
    };

    struct event {
        kind type;
        // Which send() call this happened during (counts from 1)
        uint64_t call_index;
        // Device time when the event was recorded, in samples
        int64_t device_time;
        // Value of send_packet_handler_mmsg's variables when the event was recorded
        int64_t next_time_spec_samples;
        int64_t nsamps_in_cache;
        // Meaning depends on type, see kind
        int64_t first_sample;
        int64_t nsamps;
        int64_t gap;
        // Metadata flags of the send this event belongs to
        bool sob;
        bool eob;
        bool has_time_spec;
    };

    void record(const event& e) {
        // Shallow copy of e into the ring is equivalent to a deep copy, since event holds no pointers
        history[next_index] = e;
        next_index = (next_index + 1) % HISTORY_SIZE;
        if(count < HISTORY_SIZE) {
            count++;
        }
    }

    // Removes all events, so the next format() only shows events after this point
    void clear() {
        next_index = 0;
        count = 0;
    }

    // Formats every event in the history, oldest first, one per line
    std::string format() const;

private:
    static constexpr size_t HISTORY_SIZE = 128;

    std::array<event, HISTORY_SIZE> history{};
    // Index the next event will be written to
    size_t next_index = 0;
    // Number of valid events in history
    size_t count = 0;
};

}}
