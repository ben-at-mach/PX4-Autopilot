/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <uORB/topics/satellite_info.h>
#include <uORB/topics/sensor_gnss.h>
#include <uORB/topics/sensor_gnss_clock.h>
#include <uORB/topics/sensor_gnss_comms.h>
#include <uORB/topics/sensor_gnss_nav_bits.h>
#include <uORB/topics/sensor_gnss_obs_epoch.h>
#include <uORB/topics/sensor_gnss_relative.h>
#include <uORB/topics/sensor_gnss_security.h>
#include <uORB/topics/sensor_gnss_system.h>
#include <uORB/topics/sensor_gnss_rf.h>
#include <uORB/topics/sensor_gnss_signals.h>
#include <uORB/topics/sensor_gnss_spectrum.h>

namespace ubx_hpe
{

static constexpr uint8_t kClassNav = 0x01;
static constexpr uint8_t kClassMon = 0x0a;
static constexpr uint8_t kClassRxm = 0x02;
static constexpr uint8_t kClassSec = 0x27;
static constexpr uint8_t kIdNavPvt = 0x07;
static constexpr uint8_t kIdNavClock = 0x22;
static constexpr uint8_t kIdRxmRawx = 0x15;
static constexpr uint8_t kIdRxmSfrbx = 0x13;
static constexpr uint8_t kIdMonSys = 0x39;
static constexpr uint8_t kIdMonComms = 0x36;
static constexpr uint8_t kIdNavRelPosNed = 0x3c;
static constexpr uint8_t kIdNavDaHeading = 0x45;
static constexpr uint8_t kIdNavStatus = 0x03;
static constexpr uint8_t kIdNavHpPosLlh = 0x14;
static constexpr uint8_t kIdRxmCor = 0x34;
static constexpr uint8_t kIdSecSig = 0x09;
static constexpr uint8_t kIdNavDop = 0x04;
static constexpr uint8_t kIdNavSat = 0x35;
static constexpr uint8_t kIdNavSig = 0x43;
static constexpr uint8_t kIdMonSpan = 0x31;
static constexpr uint8_t kIdMonRf = 0x38;

static constexpr uint8_t kMaxRfBlocks = 3;

/**
 * Incremental UBX frame extractor. Feed it raw receiver bytes in any chunking and it
 * calls the handler once per frame whose Fletcher checksum is valid.
 */
class FrameParser
{
public:
	using Handler = void (*)(void *context, uint8_t msg_class, uint8_t msg_id, const uint8_t *payload, uint16_t length);

	// Largest message we keep: NAV-SIG with ~250 signals. Longer frames are skipped and counted.
	static constexpr uint16_t kMaxPayload = 4096;

	void parse(const uint8_t *data, size_t length, Handler handler, void *context);

	uint32_t frames() const { return _frames; }
	uint32_t checksum_errors() const { return _checksum_errors; }
	uint32_t oversize_frames() const { return _oversize_frames; }

private:
	enum class State : uint8_t {
		Sync1, Sync2, Class, Id, Length1, Length2, Payload, CkA, CkB
	};

	State _state {State::Sync1};
	uint8_t _class {0};
	uint8_t _id {0};
	uint16_t _length {0};
	uint16_t _index {0};
	uint8_t _ck_a {0};
	uint8_t _ck_b {0};
	bool _skip_payload {false};
	uint8_t _payload[kMaxPayload];

	uint32_t _frames {0};
	uint32_t _checksum_errors {0};
	uint32_t _oversize_frames {0};

	void add_checksum(uint8_t byte) { _ck_a = static_cast<uint8_t>(_ck_a + byte); _ck_b = static_cast<uint8_t>(_ck_b + _ck_a); }
};

/** Pure payload decoders, each returns false when the payload is too short or malformed. */

/** Fills the navigation fields of a sensor_gnss sample. Leaves timestamps, device_id, DOP and RF-derived fields to the caller. */
bool decode_nav_pvt(const uint8_t *payload, uint16_t length, sensor_gnss_s &gnss);

/** iTOW of a NAV-PVT payload, used to pair it with its NAV-HPPOSLLH. */
bool nav_pvt_itow(const uint8_t *payload, uint16_t length, uint32_t &itow);

/**
 * High precision position (0.1 mm height, 1e-9 deg lat/lon). Replaces position and accuracy in gnss unless the
 * receiver flags the position invalid, in which case applied is false and gnss is untouched.
 */
bool decode_nav_hpposllh(const uint8_t *payload, uint16_t length, sensor_gnss_s &gnss, uint32_t &itow, bool &applied);

/** spoofDetState from NAV-STATUS flags2, in the sensor_gnss spoofing_state numbering (0 unknown, 1 ok, 2, 3). */
bool decode_nav_status(const uint8_t *payload, uint16_t length, uint8_t &spoofing_state);

struct SecSigInfo {
	bool jamming_known {false};    // jamming detection is enabled
	uint8_t jamming_state {0};     // sensor_gnss JAMMING_STATE
	bool spoofing_known {false};   // spoofing detection is enabled (version 2 and later)
	uint8_t spoofing_state {0};    // sensor_gnss SPOOFING_STATE
};

/** Jamming and spoofing summary from SEC-SIG. */
bool decode_sec_sig(const uint8_t *payload, uint16_t length, SecSigInfo &info);

/** Jamming and spoofing state plus the jam list per center frequency. Version 1 has no list, so count is 0. */
bool decode_sec_sig_bands(const uint8_t *payload, uint16_t length, sensor_gnss_security_s &security);

/** Receiver clock bias, drift and their accuracy. */
bool decode_nav_clock(const uint8_t *payload, uint16_t length, sensor_gnss_clock_s &clock);

/** CPU, memory and IO load and event counters. */
bool decode_mon_sys(const uint8_t *payload, uint16_t length, sensor_gnss_system_s &system);

/** Per port traffic statistics. Ports beyond PORTS_MAX are counted in none of the arrays. */
bool decode_mon_comms(const uint8_t *payload, uint16_t length, sensor_gnss_comms_s &comms);

/**
 * Raw measurements. Pseudorange and carrier phase are NaN when the receiver flags them invalid. Loss of lock is not
 * set, it can only be seen by comparing lock times between epochs. Observations beyond MAX_OBS set truncated.
 */
bool decode_rxm_rawx(const uint8_t *payload, uint16_t length, sensor_gnss_obs_epoch_s &epoch);

/** One broadcast subframe, words as the receiver delivers them. */
bool decode_rxm_sfrbx(const uint8_t *payload, uint16_t length, sensor_gnss_nav_bits_s &bits);

/** Protocol, error and usage state of the last correction message, into the sensor_gnss corrections_* fields. */
bool decode_rxm_cor(const uint8_t *payload, uint16_t length, sensor_gnss_s &gnss);

/** Longest antenna baseline for which a heading is reported as valid. */
static constexpr float kMaxHeadingBaselineM = 10.f;

/**
 * Relative position to the moving base (or reference station) in NED. Heading is NaN and heading_valid false unless
 * the receiver flags it valid with a fixed carrier solution and a baseline below kMaxHeadingBaselineM.
 * time_utc_usec, timestamps and device_id are left to the caller, itow is the epoch to derive time_utc_usec from.
 */
bool decode_nav_relposned(const uint8_t *payload, uint16_t length, sensor_gnss_relative_s &rel, uint32_t &itow);

/** Dual antenna heading of a single receiver (X20D), same output rules as decode_nav_relposned. */
bool decode_nav_daheading(const uint8_t *payload, uint16_t length, sensor_gnss_relative_s &rel, uint32_t &itow);

/** UTC of a GPS time of week, given a UTC and iTOW pair from the same receiver. 0 if no pair is known. */
uint64_t utc_from_itow(uint32_t itow, uint64_t last_utc_usec, uint32_t last_itow);

/** Horizontal, vertical and position DOP. */
bool decode_nav_dop(const uint8_t *payload, uint16_t length, float &hdop, float &vdop, float &pdop);

/** Decodes up to kMaxRfBlocks blocks. Center frequency is set from the reported band, or 0 if unknown. */
bool decode_mon_rf(const uint8_t *payload, uint16_t length, sensor_gnss_rf_s *blocks, uint8_t &num_blocks);

/** Decodes up to kMaxRfBlocks spectra. block_id is the block index in the message. */
bool decode_mon_span(const uint8_t *payload, uint16_t length, sensor_gnss_spectrum_s *blocks, uint8_t &num_blocks);

/** Satellites used in the solution are listed first. */
bool decode_nav_sat(const uint8_t *payload, uint16_t length, satellite_info_s &info);

/** Signals used in the solution are listed first. */
bool decode_nav_sig(const uint8_t *payload, uint16_t length, sensor_gnss_signals_s &signals);

/** Maps gnssId and svId to the 8-bit satellite numbering that satellite_info uses. 255 if not mappable. */
uint8_t satellite_info_svid(uint8_t gnss_id, uint8_t sv_id);

/** UTC microseconds since the Unix epoch from calendar fields. */
uint64_t utc_to_usec(uint16_t year, uint8_t month, uint8_t day, uint8_t hour, uint8_t min, uint8_t sec,
		     int32_t nano);

} // namespace ubx_hpe
