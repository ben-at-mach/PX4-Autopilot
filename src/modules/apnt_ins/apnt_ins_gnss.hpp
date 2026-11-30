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

/**
 * @file apnt_ins_gnss.hpp
 *
 * GNSS observable preparation for the tightly coupled filter: GPS L1 C/A broadcast ephemeris decoded from
 * UBX-RXM-SFRBX words, satellite position, velocity and clock at the transmit time, and the corrections applied to
 * pseudorange, Doppler and carrier phase before they reach apnt_ins::Core (satellite clock, group delay, troposphere,
 * Earth rotation during signal flight). Header-only, no allocation, no uORB.
 *
 * Not modelled: ionosphere (the carrier ambiguity absorbs its mean, code is down-weighted at low elevation) and
 * any constellation or signal other than GPS L1 C/A.
 */

#pragma once

#include "apnt_ins_core.hpp"

#include <cmath>
#include <cstdint>
#include <cstring>

namespace apnt_ins
{
namespace gnss
{

static constexpr double C_LIGHT = 299792458.0;
static constexpr double MU_GPS = 3.9860050e14;
static constexpr double OMGE_GPS = 7.2921151467e-5;
static constexpr double L1_HZ = 1575.42e6;
static constexpr double L1_WAVELENGTH = C_LIGHT / L1_HZ;
static constexpr double PI = 3.1415926535897932;
static constexpr double SECONDS_PER_WEEK = 604800.0;
static constexpr int MAX_GPS_PRN = 32;

using hrt_us = uint64_t; // microseconds, same type as hrt_abstime

static constexpr uint8_t GNSS_ID_GPS = 0;
static constexpr uint8_t SIG_ID_GPS_L1CA = 0;

/** Seconds between two (week, time of week) epochs. */
inline double timeDiff(int week_a, double tow_a, int week_b, double tow_b)
{
	return (week_a - week_b) * SECONDS_PER_WEEK + (tow_a - tow_b);
}

/** Unsigned bit field of up to 32 bits, MSB first. */
inline uint32_t getBitU(const uint8_t *buf, int pos, int len)
{
	uint32_t v = 0;

	for (int i = pos; i < pos + len; i++) {
		v = (v << 1) | ((buf[i / 8] >> (7 - i % 8)) & 1u);
	}

	return v;
}

inline int32_t getBitS(const uint8_t *buf, int pos, int len)
{
	const uint32_t v = getBitU(buf, pos, len);

	if (len < 32 && (v & (1u << (len - 1)))) {
		return static_cast<int32_t>(v | (~0u << len));
	}

	return static_cast<int32_t>(v);
}

inline void setBitU(uint8_t *buf, int pos, int len, uint32_t v)
{
	for (int i = pos; i < pos + len; i++) {
		const uint8_t m = static_cast<uint8_t>(1u << (7 - i % 8));

		if (v & (1u << (len - 1 - (i - pos)))) { buf[i / 8] |= m; } else { buf[i / 8] &= static_cast<uint8_t>(~m); }
	}
}

struct Ephemeris {
	bool valid{false};
	uint8_t prn{0};
	uint8_t svh{0};          // 6 bit health, 0 healthy
	uint16_t iodc{0};
	uint8_t iode{0};
	int toe_week{0}, toc_week{0};
	double toe{0}, toc{0};   // [s of week]
	double A{0}, e{0}, i0{0}, OMG0{0}, omg{0}, M0{0}, deln{0}, OMGd{0}, idot{0};
	double crc{0}, crs{0}, cuc{0}, cus{0}, cic{0}, cis{0};
	double f0{0}, f1{0}, f2{0}, tgd{0};
};

struct SatState {
	Vec3 pos;          // ECEF at the transmit time [m]
	Vec3 vel;          // [m/s]
	double clk{0};     // satellite clock offset including relativity [s]
	double clk_rate{0};
};

/** Keplerian position and clock at (week, tow). Same equations as the IS-GPS-200 user algorithm. */
inline bool ephPosClk(const Ephemeris &eph, int week, double tow, Vec3 &pos, double &clk)
{
	if (!eph.valid || eph.A <= 0.0) { return false; }

	const double tk = timeDiff(week, tow, eph.toe_week, eph.toe);
	const double M = eph.M0 + (std::sqrt(MU_GPS / (eph.A * eph.A * eph.A)) + eph.deln) * tk;
	double E = M, Ek = 0.0;
	int n = 0;

	for (; std::fabs(E - Ek) > 1e-13 && n < 30; n++) {
		Ek = E;
		E -= (E - eph.e * std::sin(E) - M) / (1.0 - eph.e * std::cos(E));
	}

	if (n >= 30) { return false; }

	const double sinE = std::sin(E), cosE = std::cos(E);
	double u = std::atan2(std::sqrt(1.0 - eph.e * eph.e) * sinE, cosE - eph.e) + eph.omg;
	double r = eph.A * (1.0 - eph.e * cosE);
	double i = eph.i0 + eph.idot * tk;
	const double s2 = std::sin(2.0 * u), c2 = std::cos(2.0 * u);
	u += eph.cus * s2 + eph.cuc * c2;
	r += eph.crs * s2 + eph.crc * c2;
	i += eph.cis * s2 + eph.cic * c2;
	const double x = r * std::cos(u), y = r * std::sin(u), ci = std::cos(i);
	const double O = eph.OMG0 + (eph.OMGd - OMGE_GPS) * tk - OMGE_GPS * eph.toe;
	const double so = std::sin(O), co = std::cos(O);
	pos = Vec3(x * co - y * ci * so, x * so + y * ci * co, y * std::sin(i));
	const double t = timeDiff(week, tow, eph.toc_week, eph.toc);
	clk = eph.f0 + eph.f1 * t + eph.f2 * t * t - 2.0 * std::sqrt(MU_GPS * eph.A) * eph.e * sinE / (C_LIGHT * C_LIGHT);
	return true;
}

/** Satellite state at the transmit time; velocity and clock rate by central difference over +-0.1 s. */
inline bool satelliteState(const Ephemeris &eph, int week, double tow, SatState &s)
{
	constexpr double h = 0.1;
	Vec3 p1, p2;
	double c1, c2;

	if (!ephPosClk(eph, week, tow, s.pos, s.clk) || !ephPosClk(eph, week, tow - h, p1, c1)
	    || !ephPosClk(eph, week, tow + h, p2, c2)) {
		return false;
	}

	s.vel = (p2 - p1) / (2.0 * h);
	s.clk_rate = (c2 - c1) / (2.0 * h);
	return true;
}

/**
 * Per-satellite GPS LNAV decoder. Subframes 1 to 3 are kept as 24 data bits per word (parity removed), the layout
 * the RTKLIB decoder uses, and an ephemeris is published once the three agree on IODE/IODC.
 */
class LnavDecoder
{
public:
	/**
	 * @param words ten 32 bit words as delivered by UBX-RXM-SFRBX (data in bits 29..6, parity in 5..0)
	 * @param ref_week full GPS week used to resolve the 10 bit broadcast week
	 * @return true when eph was updated
	 */
	bool decode(const uint32_t words[10], int ref_week, Ephemeris &eph)
	{
		const uint32_t how = words[1] >> 6;
		const int id = (how >> 2) & 7;

		if (id < 1 || id > 3) { return false; }

		uint8_t *sf = _sf[id - 1];

		for (int i = 0; i < 10; i++) { setBitU(sf, i * 24, 24, words[i] >> 6); }

		_have[id - 1] = true;
		_tow6[id - 1] = static_cast<int>(getBitU(sf, 24, 17));

		if (!(_have[0] && _have[1] && _have[2])) { return false; }

		// the three subframes must come from one issue of data
		const uint8_t *s1 = _sf[0], *s2 = _sf[1], *s3 = _sf[2];
		const uint32_t iodc0 = getBitU(s1, 48 + 10 + 2 + 4 + 6, 2);
		const uint32_t iodc1 = getBitU(s1, 48 + 10 + 2 + 4 + 6 + 2 + 1 + 87 + 8, 8);
		const uint32_t iodc = (iodc0 << 8) + iodc1;
		const uint32_t iode2 = getBitU(s2, 48, 8);
		const uint32_t iode3 = getBitU(s3, 48 + 16 + 32 + 16 + 32 + 16 + 32 + 24, 8);

		if (iode2 != iode3 || iode2 != (iodc & 0xff)) { return false; }

		if (eph.valid && eph.prn == _prn && eph.iode == iode2 && eph.iodc == iodc) { return false; }

		Ephemeris e;
		e.prn = _prn;
		int i = 48;
		const int week10 = static_cast<int>(getBitU(s1, i, 10));
		i += 10 + 2 + 4;
		e.svh = static_cast<uint8_t>(getBitU(s1, i, 6));
		i += 6 + 2 + 1 + 87;
		const int tgd = getBitS(s1, i, 8);
		i += 8 + 8;
		const double toc = getBitU(s1, i, 16) * 16.0;
		i += 16;
		e.f2 = getBitS(s1, i, 8) * std::ldexp(1.0, -55);
		i += 8;
		e.f1 = getBitS(s1, i, 16) * std::ldexp(1.0, -43);
		i += 16;
		e.f0 = getBitS(s1, i, 22) * std::ldexp(1.0, -31);
		e.tgd = tgd == -128 ? 0.0 : tgd * std::ldexp(1.0, -31);
		e.iodc = static_cast<uint16_t>(iodc);

		i = 48;
		e.iode = static_cast<uint8_t>(getBitU(s2, i, 8)); i += 8;
		e.crs = getBitS(s2, i, 16) * std::ldexp(1.0, -5); i += 16;
		e.deln = getBitS(s2, i, 16) * std::ldexp(1.0, -43) * PI; i += 16;
		e.M0 = getBitS(s2, i, 32) * std::ldexp(1.0, -31) * PI; i += 32;
		e.cuc = getBitS(s2, i, 16) * std::ldexp(1.0, -29); i += 16;
		e.e = getBitU(s2, i, 32) * std::ldexp(1.0, -33); i += 32;
		e.cus = getBitS(s2, i, 16) * std::ldexp(1.0, -29); i += 16;
		const double sqrtA = getBitU(s2, i, 32) * std::ldexp(1.0, -19); i += 32;
		const double toes = getBitU(s2, i, 16) * 16.0;
		e.A = sqrtA * sqrtA;

		i = 48;
		e.cic = getBitS(s3, i, 16) * std::ldexp(1.0, -29); i += 16;
		e.OMG0 = getBitS(s3, i, 32) * std::ldexp(1.0, -31) * PI; i += 32;
		e.cis = getBitS(s3, i, 16) * std::ldexp(1.0, -29); i += 16;
		e.i0 = getBitS(s3, i, 32) * std::ldexp(1.0, -31) * PI; i += 32;
		e.crc = getBitS(s3, i, 16) * std::ldexp(1.0, -5); i += 16;
		e.omg = getBitS(s3, i, 32) * std::ldexp(1.0, -31) * PI; i += 32;
		e.OMGd = getBitS(s3, i, 24) * std::ldexp(1.0, -43) * PI;
		i += 24 + 8;
		e.idot = getBitS(s3, i, 14) * std::ldexp(1.0, -43) * PI;

		// full week from the 10 bit field, then the week of toe/toc across the week handover
		const int week = week10 + 1024 * static_cast<int>(std::lround((ref_week - week10) / 1024.0));
		const double tow = _tow6[0] * 6.0;
		int toe_week = week;

		if (toes < tow - 302400.0) { toe_week++; } else if (toes > tow + 302400.0) { toe_week--; }

		e.toe_week = toe_week; e.toe = toes;
		e.toc_week = toe_week; e.toc = toc;
		e.valid = true;
		eph = e;
		return true;
	}

	void setPrn(uint8_t prn) { _prn = prn; }

private:
	uint8_t _sf[3][30] {};
	bool _have[3] {};
	int _tow6[3] {};
	uint8_t _prn{0};
};

/** Saastamoinen-like zenith delay with exponential height scaling and 1/sin(el) mapping [m]. */
inline double troposphereDelay(double height, double elevation)
{
	const double h = height < 0.0 ? 0.0 : (height > 10000.0 ? 10000.0 : height);
	const double s = std::sin(elevation > 0.087 ? elevation : 0.087);
	return 2.3 * std::exp(-1.16e-4 * h) / s;
}

struct Geometry {
	double elevation{0};   // [rad]
	double range{0};       // geometric range to the Sagnac-corrected satellite position [m]
};

/** Rotate a satellite ECEF vector from the transmit epoch frame to the reception epoch frame. */
inline Vec3 sagnacRotate(const Vec3 &v, double travel_time)
{
	const double a = OMGE_GPS * travel_time, c = std::cos(a), s = std::sin(a);
	return Vec3(c * v(0) + s * v(1), -s * v(0) + c * v(1), v(2));
}

/** One satellite's corrected observables, ready for the filter. */
struct PreparedObs {
	Vec3 sv_pos;           // ECEF in the reception epoch frame
	Vec3 sv_vel;
	double pseudorange{0}; // corrected [m]
	double range_rate{0};  // corrected [m/s]
	double carrier{0};     // corrected [m]
	float elevation{0};
};

/**
 * Apply the satellite clock, group delay, troposphere and Earth rotation corrections.
 * @param rx receiver position estimate, used for elevation, height and flight time only
 * @return false if there is no usable ephemeris at this time
 */
inline bool prepareObservation(const Ephemeris &eph, int week, double tow_rx, const Vec3 &rx, double pseudorange,
			       double carrier_cycles, double doppler_hz, PreparedObs &o)
{
	if (!eph.valid || eph.svh != 0) { return false; }

	// transmit time on the satellite clock: receiver time minus flight time, then minus the satellite clock offset
	double tow = tow_rx - pseudorange / C_LIGHT;
	SatState s;
	Vec3 p;
	double clk;

	if (!ephPosClk(eph, week, tow, p, clk)) { return false; }

	tow -= clk;

	if (!satelliteState(eph, week, tow, s)) { return false; }

	if (std::fabs(timeDiff(week, tow, eph.toe_week, eph.toe)) > 14400.0) { return false; }

	const double tau = (s.pos - rx).norm() / C_LIGHT;
	o.sv_pos = sagnacRotate(s.pos, tau);
	o.sv_vel = sagnacRotate(s.vel, tau);
	double lat, lon, h;
	ecefToGeodetic(rx, lat, lon, h);
	const Vec3 up(std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon), std::sin(lat));
	const Vec3 los = (o.sv_pos - rx) / (o.sv_pos - rx).norm();
	const double el = std::asin(std::fmax(-1.0, std::fmin(1.0, los.dot(up))));
	o.elevation = static_cast<float>(el);
	const double trop = troposphereDelay(h, el);
	const double clk_m = C_LIGHT * s.clk;
	o.pseudorange = pseudorange + clk_m - C_LIGHT * eph.tgd - trop;
	o.carrier = carrier_cycles * L1_WAVELENGTH + clk_m - trop;
	o.range_rate = -L1_WAVELENGTH * doppler_hz + C_LIGHT * s.clk_rate;
	return true;
}

/** Observation flags of one signal, same bit values as sensor_gnss_obs_epoch FLAG_* (checked in the module). */
enum EpochFlag : uint16_t {
	FLAG_PSEUDORANGE_VALID = 1, FLAG_CARRIER_PHASE_VALID = 2, FLAG_DOPPLER_VALID = 4, FLAG_HALF_CYCLE_VALID = 8,
	FLAG_LOSS_OF_LOCK = 64
};

static constexpr int MAX_EPOCH_OBS = 64;

/** One receiver epoch as arrays, borrowed from the caller (uORB message or a log replay). */
struct Epoch {
	int week{0};
	double tow{0};                   // receiver time of measurement [s of week]
	bool time_is_gps{true};
	bool clock_reset{false};         // receiver clock jumped, carrier phase restarted
	int num_obs{0};
	const uint8_t *gnss_id{nullptr};
	const uint8_t *sv_id{nullptr};
	const uint8_t *sig_id{nullptr};
	const double *pseudorange{nullptr};      // [m]
	const double *carrier_cycles{nullptr};
	const float *doppler_hz{nullptr};        // positive for approaching satellite
	const float *cno{nullptr};               // [dBHz]
	const float *carrier_std_cycles{nullptr};
	const uint16_t *locktime_ms{nullptr};
	const uint16_t *flags{nullptr};
};

enum class Source : uint8_t { Pseudorange, Doppler, Carrier, DeltaPhase };

struct Settings {
	int mode{0};          // 0 off, 1 pseudorange and Doppler, 2 plus carrier phase, 3 plus delta phase (no ambiguities)
	float el_min{0.17f};  // [rad]
	float cn0_min{30.f};  // [dBHz]
};

struct Counters {
	uint32_t pr_fused{0}, pr_rejected{0}, dop_fused{0}, dop_rejected{0}, cp_fused{0}, cp_rejected{0}, dp_fused{0}, dp_rejected{0}, dropped{0};
};

/**
 * Tightly coupled GNSS aiding for apnt_ins::Core: collects ephemerides from navigation words and turns each receiver
 * epoch into delayed pseudorange, Doppler and carrier-phase updates. The state is large, so keep one instance on the heap.
 */
class Aiding
{
public:
	static constexpr hrt_us AMB_TIMEOUT_US = 2000000;
	static constexpr int AMB_MAX_REJECTS = 3;
	static constexpr double DP_MAX_INTERVAL = 2.0; // [s] longest carrier difference

	/** @param words ten 32 bit RXM-SFRBX words of a GPS L1 C/A subframe */
	bool ingestNavBits(uint8_t gnss_id, uint8_t sig_id, uint8_t sv_id, const uint32_t *words, int num_words, int ref_week)
	{
		if (gnss_id != GNSS_ID_GPS || sig_id != SIG_ID_GPS_L1CA || sv_id < 1 || sv_id > MAX_GPS_PRN || num_words < 10
		    || ref_week <= 0) {
			return false;
		}

		_lnav[sv_id].setPrn(sv_id);
		return _lnav[sv_id].decode(words, ref_week, _eph[sv_id]);
	}

	void setEphemeris(const Ephemeris &e)
	{
		if (e.prn >= 1 && e.prn <= MAX_GPS_PRN) { _eph[e.prn] = e; }
	}

	const Ephemeris &ephemeris(int prn) const { return _eph[prn]; }

	int healthyEphemerides() const
	{
		int n = 0;

		for (const auto &e : _eph) { n += (e.valid && e.svh == 0) ? 1 : 0; }

		return n;
	}

	const Counters &counters() const { return _cnt; }

	/** Call after a filter (re)initialization. */
	void reset()
	{
		for (auto &l : _lock_prev) { l = 0; }

		for (auto &p : _prev) { p.valid = false; }
	}

	/**
	 * Fuse one epoch. @param now time stamp for ambiguity ageing [us] @param delay age of the measurement [s]
	 * @param sink called as sink(Source, sv, UpdateResult) for every attempted update
	 * @return true if any measurement was fused
	 */
	template <typename Sink>
	bool update(Core &core, const Epoch &ep, hrt_us now, float delay, const Settings &set, Sink &&sink)
	{
		if (set.mode <= 0) { return false; }

		if (!ep.time_is_gps || ep.week <= 0 || !std::isfinite(ep.tow)) { _cnt.dropped++; return false; }

		if (ep.clock_reset) {
			for (int k = 0; k < N_AMB; k++) { if (core.slotActive(k)) { core.releaseSlot(k); } }

			core.clearGnssClock();
		}

		const Vec3 rx = core.position();
		const int n_obs = ep.num_obs < MAX_EPOCH_OBS ? ep.num_obs : MAX_EPOCH_OBS;
		int n = 0;

		for (int i = 0; i < n_obs; i++) {
			const uint8_t sv = ep.sv_id[i];

			if (ep.gnss_id[i] != GNSS_ID_GPS || ep.sig_id[i] != SIG_ID_GPS_L1CA || sv < 1 || sv > MAX_GPS_PRN) {
				continue; // other constellations and signals are not decoded yet
			}

			const uint16_t f = ep.flags[i];
			const bool slip = ep.locktime_ms[i] < _lock_prev[sv] || (f & FLAG_LOSS_OF_LOCK);
			_lock_prev[sv] = ep.locktime_ms[i];
			const bool cp_ok = (f & FLAG_CARRIER_PHASE_VALID) && (f & FLAG_HALF_CYCLE_VALID) && std::isfinite(ep.carrier_cycles[i]);
			PreparedObs o;

			if (!(f & FLAG_PSEUDORANGE_VALID) || !std::isfinite(ep.pseudorange[i]) || !std::isfinite(ep.doppler_hz[i])
			    || !(ep.cno[i] >= set.cn0_min)
			    || !prepareObservation(_eph[sv], ep.week, ep.tow, rx, ep.pseudorange[i], cp_ok ? ep.carrier_cycles[i] : 0.0,
						   static_cast<double>(ep.doppler_hz[i]), o)
			    || o.elevation < set.el_min) {
				_cnt.dropped++;
				continue;
			}

			// strongest signals first, so they get the limited ambiguity slots
			int j = n++;

			while (j > 0 && ep.cno[_cand[j - 1].idx] < ep.cno[i]) {
				_cand[j] = _cand[j - 1];
				j--;
			}

			_cand[j].idx = static_cast<uint8_t>(i);
			_cand[j].slip = slip || ep.clock_reset;
			_cand[j].obs = o;
			_cand[j].obs.carrier = cp_ok ? o.carrier : static_cast<double>(NAN);
		}

		if (!core.gnssClockSet()) {
			if (n < 4) { return false; }

			// first epoch: the mean residual sets the clock bias and drift, the updates start with the next epoch
			double sb = 0.0, sd = 0.0;
			const Vec3 v = core.velocity();

			for (int c = 0; c < n; c++) {
				const Vec3 dx = rx - _cand[c].obs.sv_pos;
				const double rho = dx.norm();
				sb += _cand[c].obs.pseudorange - rho;
				sd += _cand[c].obs.range_rate - dx.dot(v - _cand[c].obs.sv_vel) / rho;
			}

			core.setGnssClock(sb / n + sd / n * static_cast<double>(delay), sd / n);
			return false;
		}

		bool fused = false;
		const Config &cfg = core.config();

		for (int c = 0; c < n; c++) {
			const Candidate &g = _cand[c];
			const int i = g.idx;
			const int sv = ep.sv_id[i];
			const float cno = ep.cno[i];
			const float el = g.obs.elevation;

			UpdateResult res = core.updateGnssRangeRate(g.obs.sv_pos, g.obs.sv_vel, g.obs.range_rate,
					   core.gnssSigma(cfg.gdop_a, cfg.gdop_b, el, cno), delay);
			sink(Source::Doppler, sv, res);
			_cnt.dop_fused += res.fused; _cnt.dop_rejected += res.rejected; fused |= res.fused;

			res = core.updateGnssPseudorange(g.obs.sv_pos, g.obs.pseudorange, core.gnssSigma(cfg.gpr_a, cfg.gpr_b, el, cno), delay);
			sink(Source::Pseudorange, sv, res);
			_cnt.pr_fused += res.fused; _cnt.pr_rejected += res.rejected; fused |= res.fused;

			if (set.mode < 2) { continue; }

			if (set.mode == 3) {
				// delta phase needs the previous epoch of the same satellite and an unbroken carrier in between
				PrevCarrier &pc = _prev[sv];
				const double dt = pc.valid ? timeDiff(ep.week, ep.tow, pc.week, pc.tow) : 0.0;
				const bool have = std::isfinite(g.obs.carrier);

				if (have && !g.slip && pc.valid && dt > 0.0 && dt <= DP_MAX_INTERVAL) {
					float sigma = core.gnssSigma(cfg.gcp_a, cfg.gcp_b, el, cno);

					if (ep.carrier_std_cycles && std::isfinite(ep.carrier_std_cycles[i])) {
						const float s = static_cast<float>(static_cast<double>(ep.carrier_std_cycles[i]) * L1_WAVELENGTH);
						sigma = s > sigma ? s : sigma;
					}

					res = core.updateGnssDeltaPhase(g.obs.sv_pos, pc.sv_pos, pc.mark,
									g.obs.carrier - pc.carrier, dt, 1.4142136f * sigma, delay);
					sink(Source::DeltaPhase, sv, res);
					_cnt.dp_fused += res.fused; _cnt.dp_rejected += res.rejected; fused |= res.fused;
				}

				// an unflagged slip is rejected once, and the next epoch differences against the new phase
				pc.valid = have;
				pc.mark = core.positionMark(delay);
				pc.carrier = g.obs.carrier; pc.sv_pos = g.obs.sv_pos; pc.week = ep.week; pc.tow = ep.tow;
				continue;
			}

			if (!std::isfinite(g.obs.carrier)) { continue; }

			const uint32_t key = (static_cast<uint32_t>(GNSS_ID_GPS) << 16) | (static_cast<uint32_t>(sv) << 8) | SIG_ID_GPS_L1CA;
			float sigma = core.gnssSigma(cfg.gcp_a, cfg.gcp_b, el, cno);

			if (ep.carrier_std_cycles && std::isfinite(ep.carrier_std_cycles[i])) {
				const float s = static_cast<float>(static_cast<double>(ep.carrier_std_cycles[i]) * L1_WAVELENGTH);
				sigma = s > sigma ? s : sigma;
			}

			res = core.updateGnssCarrier(key, g.obs.sv_pos, g.obs.carrier, sigma, delay, g.slip);
			const int slot = core.findSlot(key);

			if (slot >= 0) {
				_amb_seen[slot] = now;

				if (!res.rejected) { _amb_rejects[slot] = 0; }

				if (res.rejected && ++_amb_rejects[slot] >= AMB_MAX_REJECTS) {
					core.releaseSlot(slot); // a slip the receiver did not flag: start the ambiguity over
				}
			}

			if (!res.skipped && !res.no_slot) {
				sink(Source::Carrier, sv, res);
				_cnt.cp_fused += res.fused; _cnt.cp_rejected += res.rejected; fused |= res.fused;
			}
		}

		for (int k = 0; k < N_AMB; k++) {
			if (core.slotActive(k) && now - _amb_seen[k] > AMB_TIMEOUT_US) { core.releaseSlot(k); }
		}

		return fused;
	}

private:
	struct Candidate {
		uint8_t idx;
		bool slip;
		PreparedObs obs;
	};

	Ephemeris _eph[MAX_GPS_PRN + 1] {};
	LnavDecoder _lnav[MAX_GPS_PRN + 1] {};
	Candidate _cand[MAX_EPOCH_OBS] {};
	uint16_t _lock_prev[MAX_GPS_PRN + 1] {};

	struct PrevCarrier {
		bool valid{false};
		int week{0};
		double tow{0};
		double carrier{0};
		Vec3 sv_pos;
		Core::PositionMark mark;
	};

	PrevCarrier _prev[MAX_GPS_PRN + 1] {};
	hrt_us _amb_seen[N_AMB] {};
	uint8_t _amb_rejects[N_AMB] {};
	Counters _cnt;
};

} // namespace gnss
} // namespace apnt_ins
