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

#include "UbxHpeParser.hpp"

#include <math.h>
#include <string.h>

#include <matrix/math.hpp>

namespace ubx_hpe
{

namespace
{

inline uint16_t rd_u16(const uint8_t *p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
inline int16_t rd_i16(const uint8_t *p) { return static_cast<int16_t>(rd_u16(p)); }
inline uint32_t rd_u32(const uint8_t *p)
{
	return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) | (static_cast<uint32_t>(p[2]) << 16)
	       | (static_cast<uint32_t>(p[3]) << 24);
}
inline int32_t rd_i32(const uint8_t *p) { return static_cast<int32_t>(rd_u32(p)); }

inline uint32_t min_u32(uint32_t a, uint32_t b) { return a < b ? a : b; }
inline uint8_t min_u8(uint8_t a, uint8_t b) { return a < b ? a : b; }

constexpr uint16_t kNavPvtSize = 92;
constexpr uint16_t kNavDopSize = 18;
constexpr uint16_t kNavRelPosNedSize = 64;
constexpr uint16_t kNavDaHeadingSize = 60;
constexpr uint16_t kNavHpPosLlhSize = 36;
constexpr uint16_t kNavStatusSize = 16;
constexpr uint16_t kHeaderSize = 4;
constexpr uint16_t kNavSatHeader = 8;
constexpr uint16_t kNavSatEntry = 12;
constexpr uint16_t kNavSigHeader = 8;
constexpr uint16_t kNavSigEntry = 16;
constexpr uint16_t kMonRfEntry = 24;
constexpr uint16_t kMonSpanEntry = 272;

constexpr uint8_t kPvtValidAll = 0x07; // validDate, validTime, fullyResolved
constexpr uint8_t kPvtFlagGnssFixOk = 0x01;
constexpr uint8_t kPvtFlagDiffSoln = 0x02;

constexpr uint32_t kNominalFreqL1 = 1575420000;
constexpr uint32_t kNominalFreqL2 = 1227600000;
constexpr uint32_t kNominalFreqL3 = 1202025000;
constexpr uint32_t kNominalFreqL5 = 1176450000;

} // namespace

void FrameParser::parse(const uint8_t *data, size_t length, Handler handler, void *context)
{
	for (size_t i = 0; i < length; ++i) {
		const uint8_t b = data[i];

		switch (_state) {
		case State::Sync1:
			if (b == 0xb5) { _state = State::Sync2; }

			break;

		case State::Sync2:
			_state = (b == 0x62) ? State::Class : (b == 0xb5 ? State::Sync2 : State::Sync1);
			_ck_a = 0;
			_ck_b = 0;
			break;

		case State::Class:
			_class = b;
			add_checksum(b);
			_state = State::Id;
			break;

		case State::Id:
			_id = b;
			add_checksum(b);
			_state = State::Length1;
			break;

		case State::Length1:
			_length = b;
			add_checksum(b);
			_state = State::Length2;
			break;

		case State::Length2:
			_length = static_cast<uint16_t>(_length | (b << 8));
			add_checksum(b);
			_index = 0;
			_skip_payload = _length > kMaxPayload;

			if (_skip_payload) {
				++_oversize_frames;
			}

			_state = (_length == 0) ? State::CkA : State::Payload;
			break;

		case State::Payload:
			if (!_skip_payload) {
				_payload[_index] = b;
			}

			add_checksum(b);

			if (++_index >= _length) {
				_state = State::CkA;
			}

			break;

		case State::CkA:
			_state = (b == _ck_a) ? State::CkB : State::Sync1;

			if (b != _ck_a && !_skip_payload) {
				++_checksum_errors;
			}

			break;

		case State::CkB:
			if (b == _ck_b) {
				if (!_skip_payload) {
					++_frames;
					handler(context, _class, _id, _payload, _length);
				}

			} else if (!_skip_payload) {
				++_checksum_errors;
			}

			_state = State::Sync1;
			break;
		}
	}
}

uint64_t utc_to_usec(uint16_t year, uint8_t month, uint8_t day, uint8_t hour, uint8_t min, uint8_t sec,
		     int32_t nano)
{
	// Days from civil date, proleptic Gregorian (Howard Hinnant)
	const int32_t y = static_cast<int32_t>(year) - (month <= 2 ? 1 : 0);
	const int32_t era = (y >= 0 ? y : y - 399) / 400;
	const uint32_t yoe = static_cast<uint32_t>(y - era * 400);
	const uint32_t doy = (153u * (month > 2 ? month - 3u : month + 9u) + 2u) / 5u + day - 1u;
	const uint32_t doe = yoe * 365u + yoe / 4u - yoe / 100u + doy;
	const int64_t days = static_cast<int64_t>(era) * 146097 + static_cast<int64_t>(doe) - 719468;
	const int64_t seconds = days * 86400 + hour * 3600 + min * 60 + sec;
	return static_cast<uint64_t>(seconds * 1000000 + nano / 1000);
}

bool decode_nav_pvt(const uint8_t *p, uint16_t length, sensor_gnss_s &gnss)
{
	if (length < kNavPvtSize) {
		return false;
	}

	const uint8_t valid = p[11];
	const uint8_t fix_type = p[20];
	const uint8_t flags = p[21];

	uint8_t fix = 0;

	if (flags & kPvtFlagGnssFixOk) {
		switch (fix_type) {
		case 1: fix = sensor_gnss_s::FIX_TYPE_EXTRAPOLATED; break; // dead reckoning only

		case 2: fix = sensor_gnss_s::FIX_TYPE_2D; break;

		case 3: // fallthrough
		case 4: fix = sensor_gnss_s::FIX_TYPE_3D; break; // 4 is GNSS plus dead reckoning

		default: fix = 0; break; // none, or time only
		}

		if (fix >= sensor_gnss_s::FIX_TYPE_3D && fix != sensor_gnss_s::FIX_TYPE_EXTRAPOLATED) {
			const uint8_t carrier = flags >> 6;

			if (carrier == 1) {
				fix = sensor_gnss_s::FIX_TYPE_RTK_FLOAT;

			} else if (carrier == 2) {
				fix = sensor_gnss_s::FIX_TYPE_RTK_FIXED;

			} else if (flags & kPvtFlagDiffSoln) {
				fix = sensor_gnss_s::FIX_TYPE_RTCM_CODE_DIFFERENTIAL;
			}
		}
	}

	gnss.fix_type = fix;
	gnss.vel_ned_valid = (flags & kPvtFlagGnssFixOk) != 0;
	gnss.satellites_used = p[23];

	gnss.longitude = rd_i32(p + 24) * 1e-7;
	gnss.latitude = rd_i32(p + 28) * 1e-7;
	gnss.altitude_ellipsoid = rd_i32(p + 32) * 1e-3;
	gnss.altitude_msl = rd_i32(p + 36) * 1e-3;
	gnss.eph = static_cast<float>(rd_u32(p + 40)) * 1e-3f;
	gnss.epv = static_cast<float>(rd_u32(p + 44)) * 1e-3f;
	gnss.vel_north = static_cast<float>(rd_i32(p + 48)) * 1e-3f;
	gnss.vel_east = static_cast<float>(rd_i32(p + 52)) * 1e-3f;
	gnss.vel_down = static_cast<float>(rd_i32(p + 56)) * 1e-3f;
	gnss.ground_speed = static_cast<float>(rd_i32(p + 60)) * 1e-3f;
	gnss.speed_accuracy = static_cast<float>(rd_u32(p + 68)) * 1e-3f;
	gnss.course_accuracy = static_cast<float>(rd_u32(p + 72)) * 1e-5f * M_PI_F / 180.f;

	float course = static_cast<float>(rd_i32(p + 64)) * 1e-5f * M_PI_F / 180.f;

	if (course > M_PI_F) {
		course -= 2.f * M_PI_F;
	}

	gnss.course = course;

	if ((valid & kPvtValidAll) == kPvtValidAll) {
		gnss.time_utc_usec = utc_to_usec(rd_u16(p + 4), p[6], p[7], p[8], p[9], p[10], rd_i32(p + 16));

	} else {
		gnss.time_utc_usec = 0;
	}

	return true;
}

namespace
{

// Shared between NAV-RELPOSNED and NAV-DAHEADING, whose flag layouts differ only in the heading valid bit
void fill_heading(sensor_gnss_relative_s &rel, bool heading_flag, bool rel_pos_valid, bool carrier_fixed,
		  int32_t heading_1e5deg, uint32_t acc_heading_1e5deg)
{
	const bool qualified = heading_flag && rel_pos_valid && carrier_fixed && rel.position_length < kMaxHeadingBaselineM;

	rel.heading_valid = qualified;
	rel.heading = NAN;
	rel.heading_accuracy = NAN;

	if (qualified) {
		float heading = heading_1e5deg * 1e-5f * M_PI_F / 180.f;

		if (heading > M_PI_F) {
			heading -= 2.f * M_PI_F;

		} else if (heading < -M_PI_F) {
			heading += 2.f * M_PI_F;
		}

		rel.heading = heading;
		rel.heading_accuracy = acc_heading_1e5deg * 1e-5f * M_PI_F / 180.f;
	}
}

} // namespace

bool decode_nav_relposned(const uint8_t *p, uint16_t length, sensor_gnss_relative_s &rel, uint32_t &itow)
{
	if (length < kNavRelPosNedSize) {
		return false;
	}

	const uint32_t flags = rd_u32(p + 60);
	rel = {};
	itow = rd_u32(p + 4);
	rel.reference_station_id = rd_u16(p + 2);

	// cm for the coarse part plus 0.1 mm high precision part, to m
	rel.position[0] = (rd_i32(p + 8) + static_cast<int8_t>(p[32]) * 1e-2f) * 1e-2f;
	rel.position[1] = (rd_i32(p + 12) + static_cast<int8_t>(p[33]) * 1e-2f) * 1e-2f;
	rel.position[2] = (rd_i32(p + 16) + static_cast<int8_t>(p[34]) * 1e-2f) * 1e-2f;
	rel.position_length = (rd_i32(p + 20) + static_cast<int8_t>(p[35]) * 1e-2f) * 1e-2f;

	rel.position_accuracy[0] = rd_u32(p + 36) * 1e-4f; // 0.1 mm to m
	rel.position_accuracy[1] = rd_u32(p + 40) * 1e-4f;
	rel.position_accuracy[2] = rd_u32(p + 44) * 1e-4f;
	rel.accuracy_length = rd_u32(p + 48) * 1e-4f;

	rel.gnss_fix_ok = flags & (1u << 0);
	rel.differential_solution = flags & (1u << 1);
	rel.relative_position_valid = flags & (1u << 2);
	rel.carrier_solution_floating = flags & (1u << 3);
	rel.carrier_solution_fixed = flags & (1u << 4);
	rel.moving_base_mode = flags & (1u << 5);
	rel.reference_position_miss = flags & (1u << 6);
	rel.reference_observations_miss = flags & (1u << 7);
	rel.relative_position_normalized = flags & (1u << 9);

	fill_heading(rel, flags & (1u << 8), rel.relative_position_valid, rel.carrier_solution_fixed,
		     rd_i32(p + 24), rd_u32(p + 52));
	return true;
}

bool decode_nav_daheading(const uint8_t *p, uint16_t length, sensor_gnss_relative_s &rel, uint32_t &itow)
{
	if (length < kNavDaHeadingSize) {
		return false;
	}

	const uint32_t flags = rd_u32(p + 56);
	rel = {};
	itow = rd_u32(p + 4);

	// mm to m, vector from antenna 1 to antenna 2
	rel.position[0] = rd_i32(p + 8) * 1e-3f;
	rel.position[1] = rd_i32(p + 12) * 1e-3f;
	rel.position[2] = rd_i32(p + 16) * 1e-3f;
	rel.position_length = rd_i32(p + 20) * 1e-3f;

	rel.position_accuracy[0] = rd_u32(p + 32) * 1e-3f;
	rel.position_accuracy[1] = rd_u32(p + 36) * 1e-3f;
	rel.position_accuracy[2] = rd_u32(p + 40) * 1e-3f;
	rel.accuracy_length = rd_u32(p + 44) * 1e-3f;

	// No reference station, moving base or normalized position flags in this message
	rel.gnss_fix_ok = flags & (1u << 0);
	rel.differential_solution = flags & (1u << 1);
	rel.relative_position_valid = flags & (1u << 2);
	rel.carrier_solution_floating = flags & (1u << 3);
	rel.carrier_solution_fixed = flags & (1u << 4);

	fill_heading(rel, flags & (1u << 6), rel.relative_position_valid, rel.carrier_solution_fixed,
		     rd_i32(p + 24), rd_u32(p + 48));
	return true;
}

uint64_t utc_from_itow(uint32_t itow, uint64_t last_utc_usec, uint32_t last_itow)
{
	if (last_utc_usec == 0) {
		return 0;
	}

	// GPS and UTC differ by a whole number of seconds, so the offset within the week is the same in both
	constexpr int64_t week_ms = 7 * 24 * 3600 * 1000LL;
	int64_t delta_ms = static_cast<int64_t>(itow) - static_cast<int64_t>(last_itow);

	if (delta_ms > week_ms / 2) {
		delta_ms -= week_ms;

	} else if (delta_ms < -week_ms / 2) {
		delta_ms += week_ms;
	}

	return static_cast<uint64_t>(static_cast<int64_t>(last_utc_usec) + delta_ms * 1000);
}

bool nav_pvt_itow(const uint8_t *p, uint16_t length, uint32_t &itow)
{
	if (length < kNavPvtSize) {
		return false;
	}

	itow = rd_u32(p);
	return true;
}

bool decode_nav_hpposllh(const uint8_t *p, uint16_t length, sensor_gnss_s &gnss, uint32_t &itow, bool &applied)
{
	applied = false;

	if (length < kNavHpPosLlhSize) {
		return false;
	}

	itow = rd_u32(p + 4);

	if (p[3] & 0x01) { // invalidLlh
		return true;
	}

	gnss.longitude = rd_i32(p + 8) * 1e-7 + static_cast<int8_t>(p[24]) * 1e-9;
	gnss.latitude = rd_i32(p + 12) * 1e-7 + static_cast<int8_t>(p[25]) * 1e-9;
	gnss.altitude_ellipsoid = rd_i32(p + 16) * 1e-3 + static_cast<int8_t>(p[26]) * 1e-4;
	gnss.altitude_msl = rd_i32(p + 20) * 1e-3 + static_cast<int8_t>(p[27]) * 1e-4;
	gnss.eph = static_cast<float>(rd_u32(p + 28)) * 1e-4f;
	gnss.epv = static_cast<float>(rd_u32(p + 32)) * 1e-4f;
	applied = true;
	return true;
}

bool decode_nav_status(const uint8_t *p, uint16_t length, uint8_t &spoofing_state)
{
	if (length < kNavStatusSize) {
		return false;
	}

	spoofing_state = (p[7] >> 3) & 0x03; // flags2 spoofDetState
	return true;
}

bool decode_sec_sig(const uint8_t *p, uint16_t length, SecSigInfo &info)
{
	if (length < 4) {
		return false;
	}

	info = {};
	const uint8_t version = p[0];
	uint8_t flags;

	if (version == 1) {
		if (length < 5) {
			return false;
		}

		flags = p[4]; // jamFlags, version 1 has no spoofing state in this byte

	} else {
		flags = p[1]; // sigSecFlags
		info.spoofing_known = (flags & 0x08) != 0;
		info.spoofing_state = (flags >> 4) & 0x07;

		if (info.spoofing_state > sensor_gnss_s::SPOOFING_STATE_DETECTED) {
			info.spoofing_state = sensor_gnss_s::SPOOFING_STATE_UNKNOWN;
		}
	}

	info.jamming_known = (flags & 0x01) != 0;

	if (info.jamming_known) {
		// 0 unknown, 1 no jamming, 2 jamming indicated. sensor_gnss only alerts on DETECTED
		const uint8_t jam_state = (flags >> 1) & 0x03;
		info.jamming_state = jam_state >= 2 ? sensor_gnss_s::JAMMING_STATE_DETECTED : jam_state;
	}

	return true;
}

bool decode_sec_sig_bands(const uint8_t *p, uint16_t length, sensor_gnss_security_s &sec)
{
	if (length < 4) {
		return false;
	}

	sec = {};
	SecSigInfo info;

	if (!decode_sec_sig(p, length, info)) {
		return false;
	}

	sec.jamming_detection_enabled = info.jamming_known;
	sec.spoofing_detection_enabled = info.spoofing_known;

	if (p[0] == 1) {
		// Version 1 has no sigSecFlags and no jam list
		sec.jamming_state = info.jamming_known ? (info.jamming_state == sensor_gnss_s::JAMMING_STATE_DETECTED ?
				    sensor_gnss_security_s::STATE_WARNING : sensor_gnss_security_s::STATE_OK) :
				    sensor_gnss_security_s::STATE_UNKNOWN;
		return true;
	}

	const uint8_t jam_state = (p[1] >> 1) & 0x03;
	sec.jamming_state = jam_state <= sensor_gnss_security_s::STATE_WARNING ? jam_state :
			    sensor_gnss_security_s::STATE_UNKNOWN;
	sec.spoofing_state = (p[1] >> 4) & 0x07;

	const uint8_t num = p[3];
	const uint8_t available = static_cast<uint8_t>(min_u32(num, (length - 4u) / 4u));
	sec.total = num;
	sec.count = min_u8(available, sensor_gnss_security_s::BANDS_MAX);

	for (uint8_t i = 0; i < sec.count; ++i) {
		const uint32_t v = rd_u32(p + 4 + 4 * i);
		sec.center_frequency_khz[i] = v & 0x00ffffffu;
		sec.jammed[i] = (v >> 24) & 1u;
	}

	return true;
}

bool decode_nav_clock(const uint8_t *p, uint16_t length, sensor_gnss_clock_s &clock)
{
	if (length < 20) {
		return false;
	}

	clock = {};
	clock.clock_bias_ns = rd_i32(p + 4);
	clock.clock_drift_nsps = rd_i32(p + 8);
	clock.time_accuracy_ns = rd_u32(p + 12);
	clock.frequency_accuracy_pps = rd_u32(p + 16);
	return true;
}

bool decode_mon_sys(const uint8_t *p, uint16_t length, sensor_gnss_system_s &sys)
{
	if (length < 18) {
		return false;
	}

	sys = {};
	sys.boot_type = p[1];
	sys.cpu_load = p[2];
	sys.cpu_load_max = p[3];
	sys.mem_usage = p[4];
	sys.mem_usage_max = p[5];
	sys.io_usage = p[6];
	sys.io_usage_max = p[7];
	sys.run_time_s = rd_u32(p + 8);
	sys.notice_count = rd_u16(p + 12);
	sys.warning_count = rd_u16(p + 14);
	sys.error_count = rd_u16(p + 16);
	return true;
}

bool decode_mon_comms(const uint8_t *p, uint16_t length, sensor_gnss_comms_s &comms)
{
	constexpr uint16_t kHeader = 8;
	constexpr uint16_t kEntry = 40;

	if (length < kHeader) {
		return false;
	}

	comms = {};
	const uint8_t n_ports = p[1];

	if (length < kHeader + n_ports * kEntry) {
		return false;
	}

	comms.tx_errors = p[2] & 0x03;
	comms.output_port = (p[2] >> 2) & 0x07;
	memcpy(comms.protocol_id, p + 4, sizeof(comms.protocol_id));
	comms.count = min_u8(n_ports, sensor_gnss_comms_s::PORTS_MAX);

	for (uint8_t i = 0; i < comms.count; ++i) {
		const uint8_t *e = p + kHeader + i * kEntry;
		comms.port_id[i] = rd_u16(e);
		comms.tx_pending[i] = rd_u16(e + 2);
		comms.tx_bytes[i] = rd_u32(e + 4);
		comms.tx_usage[i] = e[8];
		comms.tx_peak_usage[i] = e[9];
		comms.rx_pending[i] = rd_u16(e + 10);
		comms.rx_bytes[i] = rd_u32(e + 12);
		comms.rx_usage[i] = e[16];
		comms.rx_peak_usage[i] = e[17];
		comms.overrun_errors[i] = rd_u16(e + 18);

		for (uint8_t k = 0; k < 4; ++k) {
			comms.messages[i * 4 + k] = rd_u16(e + 20 + 2 * k);
		}

		comms.skipped_bytes[i] = rd_u32(e + 36);
	}

	return true;
}

namespace
{

constexpr uint8_t kGnssIdGlonass = 6;

inline double rd_f64(const uint8_t *p)
{
	uint64_t v = static_cast<uint64_t>(rd_u32(p)) | (static_cast<uint64_t>(rd_u32(p + 4)) << 32);
	double d;
	memcpy(&d, &v, sizeof(d));
	return d;
}

inline float rd_f32(const uint8_t *p)
{
	uint32_t v = rd_u32(p);
	float f;
	memcpy(&f, &v, sizeof(f));
	return f;
}

} // namespace

bool decode_rxm_rawx(const uint8_t *p, uint16_t length, sensor_gnss_obs_epoch_s &epoch)
{
	constexpr uint16_t kHeader = 16;
	constexpr uint16_t kEntry = 32;

	if (length < kHeader) {
		return false;
	}

	const uint8_t num_meas = p[11];

	if (length < kHeader + num_meas * kEntry) {
		return false;
	}

	memset(&epoch, 0, sizeof(epoch));
	epoch.time_system = sensor_gnss_obs_epoch_s::TIME_SYSTEM_GPS;
	epoch.tow_s = rd_f64(p);
	epoch.gps_week = rd_u16(p + 8);
	epoch.receiver_status = p[12];
	epoch.leap_seconds = (p[12] & 0x01) ? static_cast<int8_t>(p[10]) : sensor_gnss_obs_epoch_s::LEAP_SECONDS_UNKNOWN;
	epoch.num_obs = min_u8(num_meas, sensor_gnss_obs_epoch_s::MAX_OBS);
	epoch.truncated = num_meas > sensor_gnss_obs_epoch_s::MAX_OBS;

	for (uint8_t i = 0; i < epoch.num_obs; ++i) {
		const uint8_t *e = p + kHeader + i * kEntry;
		const uint8_t trk = e[30];
		const uint8_t cp_std = e[28] & 0x0f;
		uint16_t flags = sensor_gnss_obs_epoch_s::FLAG_DOPPLER_VALID;

		if (trk & 0x01) { flags |= sensor_gnss_obs_epoch_s::FLAG_PSEUDORANGE_VALID; }

		if (trk & 0x02) { flags |= sensor_gnss_obs_epoch_s::FLAG_CARRIER_PHASE_VALID; }

		if (trk & 0x04) { flags |= sensor_gnss_obs_epoch_s::FLAG_HALF_CYCLE_VALID; }

		if (trk & 0x08) { flags |= sensor_gnss_obs_epoch_s::FLAG_HALF_CYCLE_SUBTRACTED; }

		epoch.gnss_id[i] = e[20];
		epoch.sv_id[i] = e[21];
		epoch.sig_id[i] = e[22];
		epoch.freq_id[i] = (e[20] == kGnssIdGlonass) ? static_cast<int8_t>(e[23]) - 7 : 0;
		epoch.pseudorange_m[i] = (trk & 0x01) ? rd_f64(e) : static_cast<double>(NAN);
		epoch.carrier_phase_cycles[i] = (trk & 0x02) ? rd_f64(e + 8) : static_cast<double>(NAN);
		epoch.doppler_hz[i] = rd_f32(e + 16);
		epoch.cno_dbhz[i] = e[26];
		epoch.pseudorange_std_m[i] = 0.01f * static_cast<float>(1u << (e[27] & 0x0f));
		epoch.carrier_phase_std_cycles[i] = (cp_std == 0x0f) ? NAN : 0.004f * cp_std;
		epoch.doppler_std_hz[i] = 0.002f * static_cast<float>(1u << (e[29] & 0x0f));
		epoch.locktime_ms[i] = rd_u16(e + 24);
		epoch.flags[i] = flags;
	}

	return true;
}

bool decode_rxm_sfrbx(const uint8_t *p, uint16_t length, sensor_gnss_nav_bits_s &bits)
{
	if (length < 8) {
		return false;
	}

	const uint8_t num_words = p[4];

	if (length < 8 + num_words * 4) {
		return false;
	}

	bits = {};
	bits.gnss_id = p[0];
	bits.sv_id = p[1];
	bits.sig_id = p[2];
	bits.freq_id = (p[0] == kGnssIdGlonass) ? static_cast<int8_t>(p[3]) - 7 : 0;
	bits.channel = p[5];
	bits.num_words = min_u8(num_words, sensor_gnss_nav_bits_s::MAX_WORDS);

	for (uint8_t i = 0; i < bits.num_words; ++i) {
		bits.words[i] = rd_u32(p + 8 + 4 * i);
	}

	return true;
}

bool decode_rxm_cor(const uint8_t *p, uint16_t length, sensor_gnss_s &gnss)
{
	if (length < 8) {
		return false;
	}

	const uint32_t status = rd_u32(p + 4);
	uint8_t protocol = sensor_gnss_s::CORRECTIONS_PROTOCOL_UNKNOWN;

	switch (status & 0x1f) {
	case 1: protocol = sensor_gnss_s::CORRECTIONS_PROTOCOL_RTCM3; break;

	case 2: protocol = sensor_gnss_s::CORRECTIONS_PROTOCOL_SPARTN; break;

	case 5: protocol = sensor_gnss_s::CORRECTIONS_PROTOCOL_HAS; break;

	case 29: protocol = sensor_gnss_s::CORRECTIONS_PROTOCOL_PMP; break;

	case 30: protocol = sensor_gnss_s::CORRECTIONS_PROTOCOL_QZSS_L6; break;

	default: break;
	}

	gnss.corrections_protocol = protocol;
	gnss.corrections_crc_failed = ((status >> 5) & 0x03) == 2; // errStatus: 2 erroneous
	const uint8_t used = (status >> 7) & 0x03; // msgUsed: 0 unknown, 1 not used, 2 used
	gnss.corrections_msg_used = used <= sensor_gnss_s::CORRECTIONS_MSG_USED_USED ? used :
				    sensor_gnss_s::CORRECTIONS_MSG_USED_UNKNOWN;
	return true;
}

bool decode_nav_dop(const uint8_t *p, uint16_t length, float &hdop, float &vdop, float &pdop)
{
	if (length < kNavDopSize) {
		return false;
	}

	pdop = rd_u16(p + 6) * 0.01f;
	vdop = rd_u16(p + 10) * 0.01f;
	hdop = rd_u16(p + 12) * 0.01f;
	return true;
}

bool decode_mon_rf(const uint8_t *p, uint16_t length, sensor_gnss_rf_s *blocks, uint8_t &num_blocks)
{
	num_blocks = 0;

	if (length < kHeaderSize) {
		return false;
	}

	uint8_t n = p[1];

	if (length < kHeaderSize + n * kMonRfEntry) {
		return false;
	}

	if (n > kMaxRfBlocks) {
		n = kMaxRfBlocks;
	}

	for (uint8_t i = 0; i < n; ++i) {
		const uint8_t *b = p + kHeaderSize + i * kMonRfEntry;
		sensor_gnss_rf_s &rf = blocks[i];
		rf = {};
		rf.block_id = b[0];
		rf.jamming_state = b[1] & 0x03;
		rf.antenna_status = b[2];
		rf.antenna_power = b[3];
		rf.post_status = rd_u32(b + 4);
		rf.noise_per_ms = rd_u16(b + 12);
		rf.automatic_gain_control = rd_u16(b + 14);
		rf.jamming_indicator = b[16];
		rf.i_offset = static_cast<int8_t>(b[17]);
		rf.i_magnitude = b[18];
		rf.q_offset = static_cast<int8_t>(b[19]);
		rf.q_magnitude = b[20];

		switch (b[21]) {
		case 1: rf.center_frequency = kNominalFreqL1; break;

		case 2: rf.center_frequency = kNominalFreqL2; break;

		case 3: rf.center_frequency = kNominalFreqL3; break;

		case 4: rf.center_frequency = kNominalFreqL5; break;

		default: rf.center_frequency = 0; break;
		}
	}

	num_blocks = n;
	return true;
}

bool decode_mon_span(const uint8_t *p, uint16_t length, sensor_gnss_spectrum_s *blocks, uint8_t &num_blocks)
{
	num_blocks = 0;

	if (length < kHeaderSize) {
		return false;
	}

	uint8_t n = p[1];

	if (length < kHeaderSize + n * kMonSpanEntry) {
		return false;
	}

	if (n > kMaxRfBlocks) {
		n = kMaxRfBlocks;
	}

	for (uint8_t i = 0; i < n; ++i) {
		const uint8_t *b = p + kHeaderSize + i * kMonSpanEntry;
		sensor_gnss_spectrum_s &sp = blocks[i];
		sp = {};
		sp.block_id = i; // the message carries no block id
		memcpy(sp.spectrum, b, sizeof(sp.spectrum));
		sp.spectrum_span = rd_u32(b + 256);
		sp.resolution = rd_u32(b + 260);
		sp.center_frequency = rd_u32(b + 264);
		sp.programmable_gain_amplifier = b[268];
	}

	num_blocks = n;
	return true;
}

uint8_t satellite_info_svid(uint8_t gnss_id, uint8_t sv_id)
{
	switch (gnss_id) {
	case 0: return (sv_id >= 1 && sv_id <= 32) ? sv_id : 255;

	case 1: return (sv_id >= 120 && sv_id <= 158) ? sv_id : 255;

	case 2: return (sv_id >= 1 && sv_id <= 36) ? static_cast<uint8_t>(sv_id + 210) : 255;

	case 3:
		if (sv_id >= 1 && sv_id <= 5) { return static_cast<uint8_t>(sv_id + 158); }

		return (sv_id >= 6 && sv_id <= 37) ? static_cast<uint8_t>(sv_id + 27) : 255;

	case 4: return (sv_id >= 1 && sv_id <= 10) ? static_cast<uint8_t>(sv_id + 172) : 255;

	case 5: return (sv_id >= 1 && sv_id <= 10) ? static_cast<uint8_t>(sv_id + 192) : 255;

	case 6: return (sv_id >= 1 && sv_id <= 32) ? static_cast<uint8_t>(sv_id + 64) : 255;

	default: return 255;
	}
}

bool decode_nav_sat(const uint8_t *p, uint16_t length, satellite_info_s &info)
{
	if (length < kNavSatHeader) {
		return false;
	}

	const uint8_t num = p[5];

	if (length < kNavSatHeader + num * kNavSatEntry) {
		return false;
	}

	info = {};
	uint8_t out = 0;

	for (int pass = 0; pass < 2; ++pass) {
		const bool want_used = (pass == 0);

		for (uint8_t i = 0; i < num && out < satellite_info_s::SAT_INFO_MAX_SATELLITES; ++i) {
			const uint8_t *s = p + kNavSatHeader + i * kNavSatEntry;
			const bool used = (rd_u32(s + 8) & 0x08) != 0;

			if (used != want_used) {
				continue;
			}

			const uint8_t svid = satellite_info_svid(s[0], s[1]);
			const int8_t elev = static_cast<int8_t>(s[3]);
			const int16_t azim = rd_i16(s + 4);

			info.svid[out] = svid;
			info.prn[out] = svid;
			info.used[out] = used ? 1 : 0;
			info.snr[out] = s[2];
			// satellite_info carries unsigned angles, so a satellite below the horizon reads as 0
			info.elevation[out] = elev > 0 ? static_cast<uint8_t>(elev) : 0;
			info.azimuth[out] = azim > 0 ? static_cast<uint8_t>(azim * 255.f / 360.f) : 0;
			++out;
		}
	}

	info.count = out;
	return true;
}

bool decode_nav_sig(const uint8_t *p, uint16_t length, sensor_gnss_signals_s &signals)
{
	if (length < kNavSigHeader) {
		return false;
	}

	const uint8_t num = p[5];

	if (length < kNavSigHeader + num * kNavSigEntry) {
		return false;
	}

	signals = {};
	signals.total = num;
	uint8_t out = 0;

	for (int pass = 0; pass < 2; ++pass) {
		const bool want_used = (pass == 0);

		for (uint8_t i = 0; i < num && out < sensor_gnss_signals_s::SIGNALS_MAX; ++i) {
			const uint8_t *s = p + kNavSigHeader + i * kNavSigEntry;
			const uint16_t flags = rd_u16(s + 10);
			const bool used = (flags & sensor_gnss_signals_s::FLAG_PR_USED) != 0;

			if (used != want_used) {
				continue;
			}

			signals.gnss_id[out] = s[0];
			signals.sv_id[out] = s[1];
			signals.sig_id[out] = s[2];
			signals.freq_id[out] = s[3];
			signals.pr_res[out] = rd_i16(s + 4);
			signals.cno[out] = s[6];
			signals.quality[out] = s[7];
			signals.correction_source[out] = s[8];
			signals.iono_model[out] = s[9];
			signals.flags[out] = flags;
			++out;
		}
	}

	signals.count = out;
	return true;
}

} // namespace ubx_hpe
