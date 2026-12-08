//
// Copyright 2023-2024 Per Vices Corporation
//
// SPDX-License-Identifier: GPL-3.0-or-later
//

#pragma once

// UHD Includes
#include <uhd/config.hpp>
#include <uhd/convert.hpp>
#include <uhd/exception.hpp>
#include <uhd/stream.hpp>
#include <uhd/types/metadata.hpp>
#include <uhd/transport/vrt_if_packet.hpp>

#include <uhdlib/usrp/common/clock_sync.hpp>
#include <uhdlib/transport/buffer_tracker.hpp>
#include <uhdlib/transport/tx_send_trace.hpp>
#include <uhd/utils/log.hpp>
#include <uhdlib/utils/performance_mode.hpp>
#include <uhdlib/utils/pv_tx_async_msg_queue.hpp>

// Linux API
#include <sys/socket.h>

// Standard Library
#include <format>
#include <algorithm>
#include <limits>

#define MIN_MTU 9000

namespace uhd {
namespace transport {
namespace sph {
    // Socket priority for tx sockets
    // Highest possible thread priority without CAP_NET_ADMIN
    const int TX_SO_PRIORITY = 6;

    // Cache line size on AMD64 CPUs
    static constexpr size_t CACHE_LINE_SIZE = 64;

/***********************************************************************
 * Super send packet handler
 *
 * A send packet handler represents a group of channels.
 * The channel group shares a common sample rate.
 * All channels are sent in unison in send().
 **********************************************************************/
class alignas(CACHE_LINE_SIZE) send_packet_handler_mmsg {
// Declare constants first so they are initialized before constructor
private:
    // Cache line size
    // Assume it is 64, which is the case for virtually all AMD64 systems
    static constexpr uint_fast8_t CACHE_LINE_SIZE = 64;
    static constexpr uint_fast8_t _bytes_per_sample = 4;
    // Size of the vrt header in bytes
    static constexpr uint_fast8_t HEADER_SIZE = 12;

    // All tx currently uses sc16 which is 32 bits
    static constexpr uint_fast8_t _BYTES_PER_SAMPLE = 4;

    // Desired send buffer size
    static constexpr int _DEFAULT_SEND_BUFFER_SIZE = 50000000;

    /**
     * To optimize data locations we are using fixed length buffers.
     * This is the highest number of tx channels the streamer can support.
     * If this number needs to be increased to be to high we will need to move from fixed length buffers to variable length with false sharing padding.
     */
    static constexpr uint_fast8_t MAX_CHANNELS = 16;

    /**
     * The time between now and the automatic start time for bursts without time specs.
     * It is the minimum amount of time between get_device_time and the start of a burst
     * we can start sending and not have an immediate underflow
     */
    static constexpr double SEND_NOW_DELAY = 0.0002;

    /**
     * Start of non-pointer variables that are constant during streaming.
     * They must be on a separate cache line from variables that are changed by other threads.
     */

    // Desired number of samples in the tx buffer on the unit
    alignas(CACHE_LINE_SIZE) const ssize_t _DEVICE_TARGET_NSAMPS;

    // Number of packets per packet must be a multiple of this. Excess are cached and sent in the next send
    const size_t _DEVICE_PACKET_NSAMP_MULTIPLE;

protected:
    const ssize_t _max_samples_per_packet;

private:
    const size_t _MAX_SAMPLE_BYTES_PER_PACKET;

    // Tick rate of the device. It is used for timestamps
    const double _TICK_RATE;

    // Setpoint to use in blocking buffer management mode
    int64_t blocking_setpoint = 0;

    // Device buffer size
    const int64_t _DEVICE_BUFFER_SIZE;

    double _sample_rate = 0;

    /**
     * How close (in seconds) to being late a packet can be before we drop it
     * Reasons to drop packets to avoid any arrive late:
     * Currently the FPGA will play late packets when they arrive, result in permenant loss of phase (this is being changed but until then this is needed to reduce the chance of loss of phase)
     * To better catch up from underflows
     */
    double drop_lead = 0;

    // Sockets used to send sample packets to the device
    int send_sockets[MAX_CHANNELS] = {};

    // Whether or not a conversion is required between CPU and wire formats
    bool converter_used;

protected:
    const size_t _NUM_CHANNELS;

    /**
     * Which physical channel coresponds each index in the list of channels the user provided.
     * Example: The user requests channels 6, 2, 4. Then _channels = {6, 2, 4}.
     * Within this class "channel" refers the physical channel.
     * channel index refers the the index in the list provided
     */
    size_t _channels[MAX_CHANNELS] = {};

    bool use_blocking_fc = false;

    /**
     * Start of pointers that are constant but point to non const data.
     * The pointers follow the same rules as non pointer variables, but accessing the data requires special care.
     */

protected:
    // Raw pointer to clock sync to avoid smart pointer overhead/false sharing
    uhd::usrp::clock_sync* const _clock_sync;

    /**
     * Start of variables that are only written by the main sending thread.
     * Same rules as constant non pointer variables.
     */

private:
    // The FPGA requires a timestampt always be present in packets. This is used to figureout the timestamp when not specified by the user
    // The timestamp of the next sample to be sent, in samples.
    // When samples are cached this is the timestamp of the first cached sample (they are sent before the caller's next samples),
    // so the caller's next sample is at next_time_spec_samples + nsamps_in_cache.
    size_t next_time_spec_samples = 0;

    // Number of samples cached between sends to account for _DEVICE_PACKET_NSAMP_MULTIPLE restriction
    size_t nsamps_in_cache = 0;
    // Number of cached_samples dropped during the last EOB, resets after printing warning to user
    size_t dropped_nsamps_in_cache = 0;

    // Sequence number for next packet
    uint64_t next_sequence_number = 0;

    // Diagnostic info for printing at the end of streaming to avoid impacting speed
    struct timespec sendmmsg_failure_time;
    int sendmmsg_errno = 0;

    // Calculates the predicted buffer level
    // Shared by all channels, since every channel in a streamer sends the same number of samples at the same times
    buffer_tracker buffer_level_manager;

    // DEBUG: history of recent send events, dumped when samples overlapping already recorded samples are sent
    tx_send_trace send_trace;
    // DEBUG: number of send() calls so far, used to group trace events by call
    uint64_t trace_call_index = 0;
    // DEBUG: end (exclusive) of the last batch recorded in buffer_level_manager, in samples.
    // Unlike buffer_tracker's runs this is kept after the samples have played, so overlaps with
    // samples that already played are caught too (buffer_tracker only catches overlaps with runs still in the buffer)
    int64_t trace_last_recorded_end = tx_send_trace::NONE;
    // DEBUG: limits how many times the history is dumped, to avoid flooding the log
    int trace_dumps_remaining = 10;
    // DEBUG: total overlapping batches, printed on destruction
    uint64_t trace_overlap_count = 0;
    uint64_t trace_overlap_samples = 0;

    /**
     * Start of variables may be changed by other threads, and are needed by the main thread.
     * They usually need to be on their own cache line.
     * NOTE: the first variable after this point must be cache line aligned to avoid false sharing with earlier variables
     */

    /**
     * A smart pointer that own's the class used for clock sync.
     * This exists solely to maintian ownership.
     * Actual access to the class should be done through _clock_sync for avoiding false sharing
     */
    alignas(CACHE_LINE_SIZE) std::shared_ptr<uhd::usrp::clock_sync> _clock_sync_owner;

    /**
     * Start of variables that require more complex refactoring than planned for the first stage of anti false sharing
     * TODO Refactor for false sharing
     */

    // Header info for each packet, the VITA (not UDP) header is the same for every channel
    std::vector<vrt::if_packet_info_t> packet_header_infos;

private:

    //TODO move all the vectors with channel specific info here
    // Stores information about packets to send for each channel
    // Sizes of the various buffers used in send
    size_t send_buffer_info_size = 0;
    struct ch_send_buffer_info {
        const size_t _vrt_header_size;
        // Stores samples between sends, to account for limitations in number samples that can be sent at once
        std::vector<int8_t> sample_cache;
        // Stores data about the send for each packet
        std::vector<mmsghdr> msgs;
        // 0 points to header of the first packet, 1 to data, 2 to header of second packet...
        std::vector<iovec> iovecs;

        // Contains vrt header data for each packet
        std::vector<std::vector<uint32_t>> vrt_headers;

        // Stores where the samples start for each packet
        std::vector<const void*> sample_data_start_for_packet;

        // Buffer used to store data before converting from wire format to CPU format. Unused if wire and CPU format match
        std::vector<int8_t> intermediate_send_buffer;

        /*!
         * Make a new ch_send_buffer_info
         * \param size number of packets that can be handled at once
         * \param vrt_header_size size of the vrt header
         * \param cache_size number of bytes in the sample cache
         */
        ch_send_buffer_info(const size_t size, const size_t vrt_header_size, const size_t cache_size);

        // Resizes and clears the buffers to match packet_helper_buffer_size
        void resize_and_clear(size_t new_size);
    };

    // Group of recv info for each channels
    std::vector<ch_send_buffer_info> ch_send_buffer_info_group;

    // Pointers to the start of the send buffer for each channel
    std::vector<void*> _intermediate_send_buffer_pointers;
    // Wrapper to be use the same dataype as the regular buffer
    uhd::tx_streamer::buffs_type _intermediate_send_buffer_wrapper;

    // Converts samples between wire and cpu formats
    uhd::convert::converter::sptr _converter;

    // A smart pointer can have inconsistent access times but we need it to maintain ownership of the info to ensure it is not destructed
    // To solve this problem, we will put the smart pointer on it's own cache line (shown here as a pointer to a smart pointer) for ownership while using a raw pointer for actual operations

protected:
    // Buffer containing asynchronous messages related to underflows/overflows
    const std::shared_ptr<pv_tx_async_msg_queue> _async_msg_fifo;

    // TODO: add comments clarifying how the vector is used. I am delaying adding anti false sharing changes to it because it is unclear how it is used
    // Lockfiles to indicate the channel is currently actively streaming to prevent issues like changing the rate in the middle of a stream
    std::vector<int> _streaming_locks;

    /**
     * End of variables.
     */

public:
    /*!
     * Make a new packet handler for send
     * \param buffer_size size of the buffer on the unit
     */
    send_packet_handler_mmsg(const std::vector<size_t>& channels, ssize_t max_samples_per_packet, const int64_t device_buffer_size, std::vector<std::string>& dst_ips, std::vector<int>& dst_ports, int64_t device_target_nsamps, ssize_t device_packet_nsamp_multiple, double tick_rate, const std::shared_ptr<pv_tx_async_msg_queue> async_msg_fifo, const std::string& cpu_format, const std::string& wire_format, bool wire_little_endian, std::shared_ptr<uhd::usrp::clock_sync> clock_sync_info_owner, std::vector<int> streaming_locks);

    ~send_packet_handler_mmsg(void);

/*******************************************************************
 * Send:
 * The entry point for the fast-path send calls.
 * Dispatch into combinations of single packet send calls.
 ******************************************************************/
private:
    // Used to cache start of burst from a send that sent no data so it can be added to the next iteration
    bool cached_sob = false;
    uhd::time_spec_t sob_time_cache;

    // Record if the user specified a start time for this burst
    // If the user does not specify and we know the packet will arrive late we adjust the time
    // This is for compatibility with Ettus, even though it means phase may shift
    bool specified_time = false;

    // The minimum buffer level below which we reprime if
    // Set whenever the sample rate is set (see set_samp_rate), since it depends on sample rate
    //TODO: switch from repriming based on predicted buffer level to if underflows were detected once the FPGA is fixed
    int64_t _reprime_threshold = 0;

    // Set once a specified time spec has been found to be earlier than the automatic (follow-on) time
    // Used so we only log this once instead of spamming the log
    bool logged_time_spec_rewind = false;

    bool dropped_packets = false;

    /**
     * DEBUG: record an event in send_trace, filling in the fields common to every event
     * from the handler's current state.
     */
    UHD_INLINE void trace(const tx_send_trace::kind type, const int64_t first_sample, const int64_t nsamps, const int64_t gap, const uhd::tx_metadata_t& md) {
        send_trace.record({
            .type = type,
            .call_index = trace_call_index,
            .device_time = (int64_t) _clock_sync->get_device_time().to_ticks(_sample_rate),
            .next_time_spec_samples = (int64_t) next_time_spec_samples,
            .nsamps_in_cache = (int64_t) nsamps_in_cache,
            .first_sample = first_sample,
            .nsamps = nsamps,
            .gap = gap,
            .sob = md.start_of_burst,
            .eob = md.end_of_burst,
            .has_time_spec = md.has_time_spec,
        });
    }

    /**
     * DEBUG: log the trace history (oldest first) then clear it, so the next dump only has new events.
     * Does nothing after trace_dumps_remaining reaches 0.
     */
    void dump_send_trace(const std::string& reason);

public:

    void set_samp_rate(const double rate);
    void enable_blocking_fc(int64_t blocking_setpoint);
    void disable_blocking_fc();
    void lock_channel_streaming(size_t channel_num);

protected:
    /*******************************************************************
     * converts vrt packet info into header
     * packet_buff: buffer to write vrt data to
     * if_packet_info: packet info to be used to calculate the header
     ******************************************************************/
    virtual void if_hdr_pack(uint32_t* packet_buff, vrt::if_packet_info_t& if_packet_info) = 0;

    // Sends a request for the buffer level from the device, returns the result of that request
    virtual int64_t get_buffer_level_from_device(const size_t ch_i) = 0;

private:
    // Expands the buffers used in the send command, does nothing if already large enough
    void expand_send_buffer_info(size_t new_size);

private:

    /**
     * Get the number of packets that can be sent now based off current/send times
     *
     * NOTE: assumes all channels have the same number of samples
     *
     * \return How many packets to send to reach the target buffer level. Can be negative.
     */
    int check_fc_npackets();

    /**
     * Get the number of packets that can be sent now by reading the buffer level.
     *
     * \return How many packets to send to reach the target buffer level of the highest channel. Can be negative.
     */
    int check_blocking_npackets();

    void send_eob_packet(const uhd::tx_metadata_t &metadata, double timeout);

    int get_mtu(int socket_fd, std::string ip);

public:

    size_t send(
        const uhd::tx_streamer::buffs_type &sample_buffs,
        const size_t nsamps_to_send,
        const uhd::tx_metadata_t &metadata,
        const double timeout
    );

private:

    UHD_INLINE size_t send_multiple_packets(
        const uhd::tx_streamer::buffs_type &sample_buffs,
        const size_t nsamps_to_send,
        const uhd::tx_metadata_t &metadata_,
        const double timeout,
        // TODO: split sending the eob packets into their own function to be less spaghetti
        // Set when attempting to send an EOB
        // Only send dummy samples with is_eob_send, the FPGA will drop them
        const bool is_eob_send = false
    ) {

        // Number of packets to send
        int num_packets = std::ceil(((double)nsamps_to_send)/_max_samples_per_packet);

        size_t samples_in_last_packet = nsamps_to_send - (_max_samples_per_packet * (num_packets - 1));

        // Expands size of buffers used to store data to be sent
        expand_send_buffer_info(num_packets);

        if(metadata_.has_time_spec) {
            // Convert the time spec to samples/round to the nearest sample
            // minus the samples in the cache
            size_t time_spec_samples = metadata_.time_spec.to_ticks(_sample_rate) - nsamps_in_cache;

            // Error detection for if the caller requests a time that is earlier than the time the next packet should be sent at
            // Skip applying the new timestamp if it is to early
            if(time_spec_samples < next_time_spec_samples) [[unlikely]] {
                // Only from the message once
                if(!logged_time_spec_rewind) {
                    // The timestamp the caller's next sample should have: the next sample to send plus the samples in the cache,
                    // since cached samples are sent before the caller's samples
                    uhd::time_spec_t next_send_time = time_spec_t::from_ticks(next_time_spec_samples + nsamps_in_cache, _sample_rate);

                    // Get the fractional portion of the timestamp
                    // .substr(2) removes the leading 0.
                    const std::string requested_frac_secs = std::format("{:.10f}", metadata_.time_spec.get_frac_secs()).substr(2);
                    const std::string next_frac_secs = std::format("{:.10f}", next_send_time.get_frac_secs()).substr(2);
                    UHD_LOG_ERROR("SEND_PACKET_HANDLER", std::format("Packets with a timestamp of {}.{} were requested but the next packet in the burst should be later than it at: {}.{}. It will be ignored.",
                        metadata_.time_spec.get_full_secs(), requested_frac_secs,
                        next_send_time.get_full_secs(), next_frac_secs));
                }
                logged_time_spec_rewind = true;
                trace(tx_send_trace::kind::rewind_rejected, (int64_t) metadata_.time_spec.to_ticks(_sample_rate), (int64_t) time_spec_samples, tx_send_trace::NONE, metadata_);

            // Update the record of the last time a time spec was provided if it is valid
            } else {
                next_time_spec_samples = time_spec_samples;
            }
        }

        for(int n = 0; n < num_packets; n++) {
            packet_header_infos[n].packet_type = vrt::if_packet_info_t::PACKET_TYPE_DATA;
            packet_header_infos[n].packet_count = (next_sequence_number + n) & 0xf;
            packet_header_infos[n].has_sid = false;
            packet_header_infos[n].has_sid = false;
            packet_header_infos[n].has_cid = false;
            packet_header_infos[n].has_tlr = false; // No trailer
            packet_header_infos[n].has_tsi = false; // No integer timestamp
            packet_header_infos[n].has_tsf = true; // Always include a fractional timestamp (in ticks of _TICK_RATE)
            // next_time_spec_samples is already the timestamp of the first sample of the first packet (including cached samples)
            packet_header_infos[n].tsf = time_spec_t::from_ticks(next_time_spec_samples + (n * _max_samples_per_packet), _sample_rate).to_ticks(_TICK_RATE);
            packet_header_infos[n].sob = (n == 0) && metadata_.start_of_burst;
            packet_header_infos[n].eob     = metadata_.end_of_burst;
            packet_header_infos[n].fc_ack  = false; // Is not a flow control packet

            packet_header_infos[n].num_payload_bytes = _MAX_SAMPLE_BYTES_PER_PACKET;
            packet_header_infos[n].num_payload_words32 = (_MAX_SAMPLE_BYTES_PER_PACKET + 3/*round up*/)/sizeof(uint32_t);
        }

        //Set payload size info for last packet
        packet_header_infos[num_packets - 1].num_payload_bytes = samples_in_last_packet * _bytes_per_sample;
        packet_header_infos[num_packets - 1].num_payload_words32 = ((samples_in_last_packet*_bytes_per_sample) + 3/*round up*/)/sizeof(uint32_t);

        for(size_t ch_i = 0; ch_i < _NUM_CHANNELS; ch_i++) {
            for(int n = 0; n < num_packets; n++) {
                if_hdr_pack(ch_send_buffer_info_group[ch_i].vrt_headers[n].data(), packet_header_infos[n]);
            }
        }

        // Figures out where in the user provided buffer each packet should get data from
        for(size_t ch_i = 0; ch_i < _NUM_CHANNELS; ch_i++) {
            // Get data from the start of the buffer for the first packet
            // Impact of the cached samples is handled later by making adding cache to the iovec before the buffer
            ch_send_buffer_info_group[ch_i].sample_data_start_for_packet[0] = (uint8_t*)(sample_buffs[ch_i]);
            // For every other packet get data from (buffer start) + (packet_number * packet data length), the subtract samples
            for(int n = 1; n < num_packets; n++) {
                ch_send_buffer_info_group[ch_i].sample_data_start_for_packet[n] = (uint8_t*)(sample_buffs[ch_i]) + (n * _MAX_SAMPLE_BYTES_PER_PACKET) - (nsamps_in_cache * _bytes_per_sample);
            }
        }

        for(size_t ch_i = 0; ch_i < _NUM_CHANNELS; ch_i++) {
            // Sets up iovecs for the first packets
            // VRT Header
            ch_send_buffer_info_group[ch_i].iovecs[0].iov_base = ch_send_buffer_info_group[ch_i].vrt_headers[0].data();
            ch_send_buffer_info_group[ch_i].iovecs[0].iov_len = HEADER_SIZE;
            // Cached samples
            ch_send_buffer_info_group[ch_i].iovecs[1].iov_base = ch_send_buffer_info_group[ch_i].sample_cache.data();
            ch_send_buffer_info_group[ch_i].iovecs[1].iov_len = nsamps_in_cache * _bytes_per_sample;
            // Samples
            // iovecs.iov_base is const for all practical purposes, const_cast is used to allow it to use data from the buffer which is const
            ch_send_buffer_info_group[ch_i].iovecs[2].iov_base = const_cast<void*>(ch_send_buffer_info_group[ch_i].sample_data_start_for_packet[0]);
            if(num_packets > 1) {
                ch_send_buffer_info_group[ch_i].iovecs[2].iov_len = _MAX_SAMPLE_BYTES_PER_PACKET - (nsamps_in_cache * _bytes_per_sample);
            } else {
                ch_send_buffer_info_group[ch_i].iovecs[2].iov_len = (samples_in_last_packet - nsamps_in_cache) * _bytes_per_sample;
            }

            ch_send_buffer_info_group[ch_i].msgs[0].msg_hdr.msg_iov = &ch_send_buffer_info_group[ch_i].iovecs[0];
            ch_send_buffer_info_group[ch_i].msgs[0].msg_hdr.msg_iovlen = 3;

            // Setting optional data to none
            ch_send_buffer_info_group[ch_i].msgs[0].msg_hdr.msg_name = NULL;
            ch_send_buffer_info_group[ch_i].msgs[0].msg_hdr.msg_namelen = 0;
            ch_send_buffer_info_group[ch_i].msgs[0].msg_hdr.msg_control = NULL;
            ch_send_buffer_info_group[ch_i].msgs[0].msg_hdr.msg_controllen = 0;

            // Sets up iovecs and msg for packets 1 to n -1
            for(int n = 1; n < num_packets - 1; n++) {
                // VRT Header
                ch_send_buffer_info_group[ch_i].iovecs[1+(2*n)].iov_base = ch_send_buffer_info_group[ch_i].vrt_headers[n].data();
                ch_send_buffer_info_group[ch_i].iovecs[1+(2*n)].iov_len = HEADER_SIZE;
                // Samples
                // iovecs.iov_base is const for all practical purposes, const_cast is used to allow it to use data from the buffer which is const
                ch_send_buffer_info_group[ch_i].iovecs[1+(2*n)+1].iov_base = const_cast<void*>(ch_send_buffer_info_group[ch_i].sample_data_start_for_packet[n]);
                ch_send_buffer_info_group[ch_i].iovecs[1+(2*n)+1].iov_len = _MAX_SAMPLE_BYTES_PER_PACKET;

                ch_send_buffer_info_group[ch_i].msgs[n].msg_hdr.msg_iov = &ch_send_buffer_info_group[ch_i].iovecs[1+(2*n)];
                ch_send_buffer_info_group[ch_i].msgs[n].msg_hdr.msg_iovlen = 2;

                // Setting optional data to none
                ch_send_buffer_info_group[ch_i].msgs[n].msg_hdr.msg_name = NULL;
                ch_send_buffer_info_group[ch_i].msgs[n].msg_hdr.msg_namelen = 0;
                ch_send_buffer_info_group[ch_i].msgs[n].msg_hdr.msg_control = NULL;
                ch_send_buffer_info_group[ch_i].msgs[n].msg_hdr.msg_controllen = 0;
            }

            // Sets up iovecs and msgs for last packet
            if(num_packets > 1) {
                int n_last_packet = num_packets - 1;
                ch_send_buffer_info_group[ch_i].iovecs[1+(2*n_last_packet)].iov_base = ch_send_buffer_info_group[ch_i].vrt_headers[n_last_packet].data();
                ch_send_buffer_info_group[ch_i].iovecs[1+(2*n_last_packet)].iov_len = HEADER_SIZE;

                ch_send_buffer_info_group[ch_i].iovecs[1+(2*n_last_packet)+1].iov_base = const_cast<void*>(ch_send_buffer_info_group[ch_i].sample_data_start_for_packet[n_last_packet]);
                ch_send_buffer_info_group[ch_i].iovecs[1+(2*n_last_packet)+1].iov_len = samples_in_last_packet * _bytes_per_sample;

                ch_send_buffer_info_group[ch_i].msgs[n_last_packet].msg_hdr.msg_iov = &ch_send_buffer_info_group[ch_i].iovecs[1+(2*n_last_packet)];
                ch_send_buffer_info_group[ch_i].msgs[n_last_packet].msg_hdr.msg_iovlen = 2;

                ch_send_buffer_info_group[ch_i].msgs[n_last_packet].msg_hdr.msg_name = NULL;
                ch_send_buffer_info_group[ch_i].msgs[n_last_packet].msg_hdr.msg_namelen = 0;
                ch_send_buffer_info_group[ch_i].msgs[n_last_packet].msg_hdr.msg_control = NULL;
                ch_send_buffer_info_group[ch_i].msgs[n_last_packet].msg_hdr.msg_controllen = 0;
            }
        }

        // Gets the start time for use in the timeout, uses CLOCK_MONOTONIC_COARSE because it is faster and precision doesn't matter for timeouts
        // The time after which the call times out
        struct timespec timeout_time;
        clock_gettime(CLOCK_MONOTONIC_COARSE, &timeout_time);
        int64_t timeout_s = (int64_t) timeout;
        int64_t timeout_ns = (int64_t) ((timeout - timeout_s) * 1e9);
        int64_t sum_ns = timeout_ns + timeout_time.tv_nsec;
        int64_t carry = 0;
        if(sum_ns > 1e9) {
            sum_ns -= 1e9;
            carry = 1;
        }

        // Add timeout with carry to current time
        timeout_time.tv_nsec = sum_ns;
        timeout_time.tv_sec = timeout_time.tv_sec + timeout_s + carry;

        // Time at the end of the loop, used for checking timeouts
        // Make sure it is set before calling continue within the loop
        struct timespec current_time;

        // Packets and samples sent for this call of this function
        ssize_t packets_sent = 0;
        ssize_t samples_sent = 0;

        do {
            // The number of packets to send in the next sendmmsg commmand on all channels
            int packets_to_send_now = num_packets - packets_sent;

            // Get the number of packets that can be sent
            if(!use_blocking_fc) [[likely]] {
                packets_to_send_now = std::min(check_fc_npackets(), packets_to_send_now);
            } else {
                packets_to_send_now = std::min(check_blocking_npackets(), packets_to_send_now);
            }

            // If the packet to send is end of burst always send it regardless of the buffer level
            if(is_eob_send) [[unlikely]] {
                packets_to_send_now = 1;
            }

            // The buffer has enough samples, skip sending now
            /* TODO: see if setting packets_to_send_now to 0 and no continue helps
             * It may help by keeping sendmmsg related values in cache
             */
            if(packets_to_send_now < 0) {
                // Update time for the timeout check
                clock_gettime(CLOCK_MONOTONIC_COARSE, &current_time);

                continue;
            }

            // Packets sent by this pass of the send loop. Uses the channel that sent the most
            // It must use the channel that sent the most to simultaneously avoid:
            //     -Timing issues resend attempts would cause
            //     -Duplicate samples
            ssize_t packets_sent_now = std::numeric_limits<ssize_t>::min();

            // Whether the packets in this iteration were dropped instead of sent
            bool packets_dropped_this_send = false;

            // Perform send if
            // Packets are in the future (drop normal packets that would arrive to late)
            // Always send start of burst or end of packets because they are needed for control
            // Send packets without tsf since they don't have a set time
            // Also ignore send time in blocking fc mode since it doesn't apply
            if(
                /* Packet is in the future*/ (int64_t)packet_header_infos[packets_sent].tsf >= ( _clock_sync->get_device_time().to_ticks(_TICK_RATE) + (int64_t)(drop_lead * _TICK_RATE) ) ||
                /* Packet is start of burst */ packet_header_infos[packets_sent].sob ||
                /* Packet is end of burst*/ packet_header_infos[packets_sent].eob ||
                /* Packet does not have a timestamp*/ !packet_header_infos[packets_sent].has_tsf ||
                /* Blocking flow control is in use */ use_blocking_fc
            ) {
                for(size_t ch_i = 0; ch_i < _NUM_CHANNELS; ch_i++) {
                    // Send packets
                    ssize_t packets_sent_now_ch = sendmmsg(send_sockets[ch_i], &ch_send_buffer_info_group[ch_i].msgs[packets_sent], packets_to_send_now, MSG_CONFIRM);

                    // Keep the highest count of any channel so far
                    packets_sent_now = std::max(packets_sent_now, packets_sent_now_ch);

                    // Record if an error occured
                    // The performance impact of proper error handling is to large
                    // Instead cache the first time an error occured for later
                    if(packets_sent_now_ch < 0 && sendmmsg_errno == 0) [[unlikely]] {
                        sendmmsg_errno = errno;
                        clock_gettime(CLOCK_MONOTONIC_COARSE, &sendmmsg_failure_time);
                    }
                }

            // Drop packet to catch up. The dropped samples will be reported by the buffer level monitor
            } else {
                // Set a flag to inform the user packets were skipped on exit.
                // Printing is done on exit to avoid performance impacts while streaming.
                // The user can detect this occured while streaming because it will trigger an underflow.
                dropped_packets = true;

                // If the first packet is in the past, pretend it was sent to external programs but skip sending it.
                packets_sent_now = 1;
                packets_dropped_this_send = true;

                // DEBUG: the dropped packet's first sample has the same timestamp formula as the recorded batches below
                trace(tx_send_trace::kind::batch_dropped,
                    (int64_t) next_time_spec_samples + (packets_sent * _max_samples_per_packet),
                    (packets_sent + 1 == num_packets) ? (int64_t) samples_in_last_packet : (int64_t) _max_samples_per_packet,
                    tx_send_trace::NONE, metadata_);
            }

            // Replace the -1 returned by sendmmsg on failure with the number of packets sent (0)
            if(packets_sent_now < 0) [[unlikely]] {
                packets_sent_now = 0;
            }

            // Index of the first packet of this iteration, used to get the timestamp of its first sample
            const ssize_t first_packet_now = packets_sent;
            // Record packets were sent for samples sent calculations
            packets_sent += packets_sent_now;

            // Calculate the number of samples sent in this send
            // Every packet except the last of the command will be of max length
            size_t samples_sent_now;
            // The last packet of the burst was included
            if(packets_sent == num_packets) {
                samples_sent_now = ((packets_sent_now - 1) * _max_samples_per_packet) + samples_in_last_packet;

            // This send did not send the last packet of the uhd send command, all packets are max length
            } else {
                samples_sent_now = packets_sent_now * _max_samples_per_packet;
            }

            // Add the samples sent from this sendmmsg to the total for this function
            samples_sent += samples_sent_now;

            // Record the samples that reached the device for buffer level calculations
            // Skip adding dropped samples
            // Skip for blocking flow control reads the buffer level from the device instead
            // Skip if EOB
            if(!packets_dropped_this_send && !use_blocking_fc && samples_sent_now > 0 && !is_eob_send) [[likely]] {
                // Timestamp of the first sample of this iteration, matching the tsf of packet first_packet_now
                const int64_t first_sample_now = (int64_t) next_time_spec_samples + (first_packet_now * _max_samples_per_packet);

                // DEBUG: negative gap = these samples overlap samples already recorded
                const int64_t gap = (trace_last_recorded_end == tx_send_trace::NONE) ? tx_send_trace::NONE : first_sample_now - trace_last_recorded_end;
                trace(tx_send_trace::kind::batch_recorded, first_sample_now, (int64_t) samples_sent_now, gap, metadata_);
                if(gap != tx_send_trace::NONE && gap < 0) [[unlikely]] {
                    trace_overlap_count++;
                    trace_overlap_samples += (uint64_t) std::min<int64_t>(-gap, (int64_t) samples_sent_now);
                    dump_send_trace(std::format("batch [{}, {}) overlaps the previous recorded batch, which ended at {} (overlap {} samples, packets {}..{} of {} in this send_multiple_packets, nsamps_in_cache={}, tsf of first packet={} ticks)",
                        first_sample_now, first_sample_now + (int64_t) samples_sent_now, trace_last_recorded_end, -gap,
                        first_packet_now, packets_sent - 1, num_packets, nsamps_in_cache, packet_header_infos[first_packet_now].tsf));
                }
                trace_last_recorded_end = first_sample_now + (int64_t) samples_sent_now;

                buffer_level_manager.record_sent(first_sample_now, (int64_t) samples_sent_now);
            } else if(!packets_dropped_this_send && samples_sent_now > 0) {
                // DEBUG: EOB/blocking fc batches are not given to buffer_level_manager, but record them so the history is complete
                trace(tx_send_trace::kind::batch_not_recorded,
                    (int64_t) next_time_spec_samples + (first_packet_now * _max_samples_per_packet),
                    (int64_t) samples_sent_now, tx_send_trace::NONE, metadata_);
            }

            // Get the current time for checking if a timeout occured
            clock_gettime(CLOCK_MONOTONIC_COARSE, &current_time);

        } while (
            /* All packets were sent */ packets_sent < num_packets &&
            /* Timed out*/ (current_time.tv_sec < timeout_time.tv_sec ||
            (current_time.tv_sec == timeout_time.tv_sec && current_time.tv_nsec < timeout_time.tv_nsec))
        );

        // Records how many samples were sent for future timestamp calculations
        next_time_spec_samples += samples_sent;

        // Increment the sequence number counter by the number of packets actually sent
        next_sequence_number = (next_sequence_number + packets_sent) & 0xf;

        // If a start of burst was requested and no samples were sent
        if(metadata_.start_of_burst && !samples_sent) [[unlikely]] {
            // Add sob to cache to be used on the next attempt
            cached_sob = true;
            sob_time_cache = metadata_.time_spec;
            trace(tx_send_trace::kind::sob_cached, metadata_.has_time_spec ? (int64_t) metadata_.time_spec.to_ticks(_sample_rate) : tx_send_trace::NONE, 0, tx_send_trace::NONE, metadata_);
        }

        if(!is_eob_send) [[likely]] {
            return samples_sent;
        } else {
            // EOB packets have a dummy sample, ignore them when reporting the number of samples sent
            return 0;
        }
    }

    /*!
     * Prepares the converter
     * Called as part of the constructor, only in its own function to improve readability
     * \param cpu_format datatype of samples on the host system (only sc16 and fc32)
     * \param wire_format datatype of samples in the packets (only sc16)
     * \param wire_little_endian data format in packets is little endian
     */
    void setup_converter(const std::string& cpu_format, const std::string& wire_format, bool wire_little_endian);

    /*!
     * Resizes the intermediate buffers (if needed) and converts the samples
     * Returns the wrapper (set to the data in the constructor, done as a workaround because the UHD uses a vector wrapper)
     * \param samples The samples to convert
     * \param bytes Number of bytes to convert
     * \return Vector wrapper with the converted samples
     */
    UHD_INLINE uhd::tx_streamer::buffs_type* prepare_intermediate_buffers_and_convert(const uhd::tx_streamer::buffs_type& samples, const size_t num_samples) {
        for(size_t n = 0; n < _NUM_CHANNELS; n++) {
            if(ch_send_buffer_info_group[n].intermediate_send_buffer.size() < num_samples * _BYTES_PER_SAMPLE) {
                // Resizes intermediate buffer
                ch_send_buffer_info_group[n].intermediate_send_buffer.resize(num_samples * _BYTES_PER_SAMPLE);
            }
            // Updates the pointer to the intermediate buffer
            _intermediate_send_buffer_pointers[n] = ch_send_buffer_info_group[n].intermediate_send_buffer.data();
        }

        for(size_t n = 0; n < _NUM_CHANNELS; n++) {
            // TODO figure out how the converter works to optimize this, it might be possible to do all at once
            // Converts the samples
            _converter->conv(samples[n], _intermediate_send_buffer_pointers[n], num_samples);
        }

        return &_intermediate_send_buffer_wrapper;
    }

};

class send_packet_streamer_mmsg : public send_packet_handler_mmsg, public tx_streamer {
public:
    send_packet_streamer_mmsg(const std::vector<size_t>& channels, ssize_t max_samples_per_packet, const int64_t device_buffer_size, std::vector<std::string>& dst_ips, std::vector<int>& dst_ports, int64_t device_target_nsamps, ssize_t device_packet_nsamp_multiple, double tick_rate, const std::shared_ptr<pv_tx_async_msg_queue> async_msg_fifo, const std::string& cpu_format, const std::string& wire_format, bool wire_little_endian, std::shared_ptr<uhd::usrp::clock_sync> clock_sync_info, std::vector<int> streaming_locks);

    size_t get_num_channels(void) const override {
        return _NUM_CHANNELS;
    }

    size_t get_max_num_samps(void) const override {
        return _max_samples_per_packet;
    }

    // Asynchronously receive messages notifying of overflow/underflows
    bool recv_async_msg(uhd::async_metadata_t &async_metadata, double timeout = 0.1) override;

    // Asynchronously send messages notifying of overflow/underflows
    void push_async_msg( uhd::async_metadata_t &async_metadata);

    // Makes sure the correct enable_blocking_fc is used instead of the one from tx_streamer
    void enable_blocking_fc(uint64_t blocking_setpoint) override;

    // Makes sure the correct enable_blocking_fc is used instead of the one from tx_streamer
    void disable_blocking_fc() override;

    void post_output_action(const std::shared_ptr<uhd::rfnoc::action_info>&, const size_t) override;
};
} // namespace sph
} // namespace transport
} // namespace uhd
