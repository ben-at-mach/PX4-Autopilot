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
 * @file apnt_ins_core.hpp
 *
 * 18-state ECEF error-state INS EKF aided by Iridium APNT range rate and pseudorange and by baro height.
 * Header-only, no allocation, no uORB: the PX4 module wraps it and the unit tests drive it directly.
 *
 * Nominal state (double): position p and velocity v in ECEF, rotation R (body FRD to ECEF), gyro bias, accel bias,
 * receiver clock drift d (m/s, seen by range rate), baro bias hb and clock bias cb (m, relative to the first
 * pseudorange; the ~1e14 m constant is kept in cb_ref).
 * Error state (float, true minus estimate, attitude error in the ECEF frame):
 *   [dp(3) dv(3) dtheta(3) dbg(3) dba(3) dd dhb dcb]
 *
 * Delayed Iridium measurements use the no-buffer forward approximation: the current nominal state is back-propagated
 * over the delay with the last IMU acceleration, the innovation is formed there, and the update is applied to the
 * current state with H' = H*Phi^-1 (first order, current F) and R' = R + H' Qd H'^T. No history or stochastic
 * cloning is kept.
 */

#pragma once

#include <matrix/math.hpp>
#include <cmath>
#include <cstdint>

namespace apnt_ins
{

using Vec3 = matrix::Vector3<double>;
using Mat3 = matrix::SquareMatrix<double, 3>;
static constexpr int N_AMB = 12;           // carrier-phase ambiguity slots
static constexpr int N_STATES = 20 + N_AMB;

using MatN = matrix::SquareMatrix<float, N_STATES>;
using VecN = matrix::Vector<float, N_STATES>;

enum StateIndex {
	IDX_P = 0, IDX_V = 3, IDX_TH = 6, IDX_BG = 9, IDX_BA = 12, IDX_D = 15, IDX_HB = 16, IDX_CB = 17,
	IDX_GCB = 18, // GNSS receiver clock bias [m]
	IDX_GD = 19,  // GNSS receiver clock drift [m/s]
	IDX_AMB = 20  // N_AMB carrier-phase ambiguities, one per tracked signal [m]
};

static constexpr double WGS84_A = 6378137.0;
static constexpr double WGS84_F = 1.0 / 298.257223563;
static constexpr double WGS84_E2 = WGS84_F * (2.0 - WGS84_F);
static constexpr double EARTH_MU = 3.986004418e14;
static constexpr double EARTH_J2 = 1.08262668e-3;
static constexpr double EARTH_RATE = 7.292115e-5;

inline Mat3 skew(const Vec3 &a)
{
	Mat3 s;
	s(0, 0) = 0; s(0, 1) = -a(2); s(0, 2) = a(1);
	s(1, 0) = a(2); s(1, 1) = 0; s(1, 2) = -a(0);
	s(2, 0) = -a(1); s(2, 1) = a(0); s(2, 2) = 0;
	return s;
}

inline Mat3 expmSo3(const Vec3 &w)
{
	Mat3 I;
	I.setIdentity();
	const double th = w.norm();

	if (th < 1e-9) {
		return I + skew(w);
	}

	const Mat3 K = skew(w / th);
	return I + K * std::sin(th) + (K * K) * (1.0 - std::cos(th));
}

inline Mat3 orthonormalize(const Mat3 &R)
{
	matrix::Quaternion<double> q{matrix::Dcm<double>(R)};
	q.normalize();
	return Mat3(matrix::Dcm<double>(q));
}

inline Vec3 earthRate() { return Vec3(0.0, 0.0, EARTH_RATE); }

/** plumb gravity: gravitation with J2 plus centrifugal */
inline Vec3 gravity(const Vec3 &p)
{
	const double r = p.norm();
	const double z2 = (p(2) / r) * (p(2) / r);
	const double k = 1.5 * EARTH_J2 * (WGS84_A / r) * (WGS84_A / r);
	const double c = -EARTH_MU / (r * r * r);
	return Vec3(c * p(0) * (1 + k * (1 - 5 * z2)) + EARTH_RATE * EARTH_RATE * p(0),
		    c * p(1) * (1 + k * (1 - 5 * z2)) + EARTH_RATE * EARTH_RATE * p(1),
		    c * p(2) * (1 + k * (3 - 5 * z2)));
}

/** gravity gradient without the J2 part, including the centrifugal term */
inline Mat3 gravityGradient(const Vec3 &p)
{
	const double r = p.norm();
	const Vec3 rh = p / r;
	Mat3 I;
	I.setIdentity();
	const Mat3 so = skew(earthRate());
	Mat3 rr;

	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			rr(i, j) = rh(i) * rh(j);
		}
	}

	return (I - rr * 3.0) * (-EARTH_MU / (r * r * r)) - so * so;
}

inline void ecefToGeodetic(const Vec3 &p, double &lat, double &lon, double &h)
{
	lon = std::atan2(p(1), p(0));
	const double pxy = std::hypot(p(0), p(1));
	lat = std::atan2(p(2), pxy * (1.0 - WGS84_E2));
	double N = WGS84_A;

	for (int i = 0; i < 6; i++) {
		const double s = std::sin(lat);
		N = WGS84_A / std::sqrt(1.0 - WGS84_E2 * s * s);
		h = (std::fabs(lat) < 1.4) ? pxy / std::cos(lat) - N : p(2) / s - N * (1.0 - WGS84_E2);
		lat = std::atan2(p(2), pxy * (1.0 - WGS84_E2 * N / (N + h)));
	}
}

inline Vec3 geodeticToEcef(double lat, double lon, double h)
{
	const double s = std::sin(lat);
	const double N = WGS84_A / std::sqrt(1.0 - WGS84_E2 * s * s);
	return Vec3((N + h) * std::cos(lat) * std::cos(lon), (N + h) * std::cos(lat) * std::sin(lon),
		    (N * (1.0 - WGS84_E2) + h) * s);
}

/** rotation NED to ECEF: columns are north, east, down expressed in ECEF */
inline Mat3 rotNedToEcef(double lat, double lon)
{
	const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
	Mat3 R;
	R(0, 0) = -sl * co; R(0, 1) = -so; R(0, 2) = -cl * co;
	R(1, 0) = -sl * so; R(1, 1) = co; R(1, 2) = -cl * so;
	R(2, 0) = cl; R(2, 1) = 0; R(2, 2) = -sl;
	return R;
}

/**
 * ECEF strapdown step with bias-corrected body increments. acc is the coordinate acceleration (specific force plus gravity
 * minus Coriolis) and f_dt the specific-force increment, both in ECEF.
 */
inline void strapdown(Vec3 &pos, Vec3 &vel, Mat3 &R, const Vec3 &dtheta, const Vec3 &dvb, double dt, Vec3 &acc, Vec3 &f_dt)
{
	const Vec3 om = earthRate();
	const Mat3 Rn = expmSo3(om * (-dt)) * R * expmSo3(dtheta);
	f_dt = ((R + Rn) * 0.5) * dvb;
	const Vec3 a_dt = f_dt + gravity(pos) * dt - om.cross(vel) * (2.0 * dt);
	const Vec3 vn = vel + a_dt;
	pos = pos + (vel + vn) * (0.5 * dt);
	vel = vn;
	R = Rn;
	acc = a_dt / dt;
}

struct Config {
	// process noise densities
	float sig_a{0.005f};      // accel noise [m/s^2/sqrt(Hz)]
	float sig_g{5e-4f};       // gyro noise [rad/s/sqrt(Hz)]
	float sig_bg{2e-6f};      // gyro bias walk
	float sig_ba{1e-4f};      // accel bias walk
	float q_drift{7e-4f};     // clock drift walk [m^2/s^3]
	float q_baro{1e-3f};      // baro bias walk [m^2/s]
	float q_clock{1.f};       // clock bias noise on top of cb' = d [m^2/s]

	// measurement models
	float sig_rr{0.5f};       // range rate sigma [m/s], x1.6 below rr_cn0_good
	float rr_cn0_good{45.f};
	float gate_rr{20.f};      // innovation gate [sigma]
	float sig_pr[4] {100.f, 165.f, 250.f, 350.f}; // pseudorange sigma by C/N0 bin: >=52, >=47, >=42, below [m]
	float gate_pr{6.f};
	float sig_baro{3.f};

	// GNSS observables: sigma = sqrt(a^2 + b^2 / sin^2(elevation)) * C/N0 scale (1 above gnss_cn0_good)
	float gpr_a{1.f};         // pseudorange [m]
	float gpr_b{3.f};
	float gdop_a{0.1f};       // Doppler as range rate [m/s]
	float gdop_b{0.3f};
	float gcp_a{0.005f};      // carrier phase [m]
	float gcp_b{0.01f};
	float gnss_cn0_good{45.f};
	float gate_gpr{5.f};      // innovation gates [sigma]
	float gate_gdop{5.f};
	float gate_gcp{5.f};
	float q_gdrift{1e-3f};    // GNSS clock drift walk [m^2/s^3]
	float q_gclock{1.f};      // GNSS clock bias noise on top of gcb' = gd [m^2/s]
	float q_amb{1e-8f};       // ambiguity random walk [m^2/s]
	float gcb0{50.f};         // GNSS clock bias sigma when set from the first epoch [m]
	float gd0{1.f};           // GNSS clock drift sigma when set from the first epoch [m/s]

	// initial uncertainty (1 sigma)
	float p0{20.f};
	float v0{0.5f};
	float att0{0.05f};
	float bg0{2e-4f};
	float ba0{0.05f};
	float d0{1.f};
	float hb0{5.f};
	float cb0{400.f};         // clock bias sigma at the first pseudorange [m]

	float cov_dt{0.1f};       // covariance prediction interval [s]
	float min_delay{1e-3f};   // delays below this are applied at arrival without compensation [s]
};

struct UpdateResult {
	bool fused{false};
	bool rejected{false};
	bool skipped{false};      // measurement used only to set up the clock bias or a new carrier-phase ambiguity
	bool no_slot{false};      // carrier phase not used, all ambiguity slots busy
	float innovation{0.f};
	float innovation_variance{0.f};
	float test_ratio{0.f};    // innovation^2 / (gate^2 * S)
	float variance_used{0.f}; // R, including the delay inflation A Qd A^T
};

class Core
{
public:
	explicit Core(const Config &cfg = Config()) : _cfg(cfg) {}

	void setConfig(const Config &cfg) { _cfg = cfg; }
	const Config &config() const { return _cfg; }

	void init(const Vec3 &pos, const Vec3 &vel, const Mat3 &R_eb, const Vec3 &bg, const Vec3 &ba, double clock_drift,
		  double baro_bias, float p0 = -1.f, float v0 = -1.f, float att0 = -1.f)
	{
		_pos = pos; _vel = vel; _R = R_eb; _bg = bg; _ba = ba; _d = clock_drift; _hb = baro_bias;
		_cb = 0.0; _cb_ref = 0.0; _cb_set = false;
		_gcb = 0.0; _gd = 0.0; _gclk_set = false; _corr = Vec3();

		for (int k = 0; k < N_AMB; k++) { _amb[k] = 0.0; _amb_key[k] = 0; _amb_active[k] = false; }

		_acc = Vec3(); _fe = Vec3();
		_acc_dt = 0.f; _f_dt = Vec3();
		_P.setZero();
		p0 = p0 > 0.f ? p0 : _cfg.p0;
		v0 = v0 > 0.f ? v0 : _cfg.v0;
		att0 = att0 > 0.f ? att0 : _cfg.att0;
		const float s[N_STATES] = {p0, p0, p0, v0, v0, v0,
					   att0, att0, att0, _cfg.bg0, _cfg.bg0, _cfg.bg0,
					   _cfg.ba0, _cfg.ba0, _cfg.ba0, _cfg.d0, _cfg.hb0, _cfg.cb0
					  };

		for (int i = 0; i < N_STATES; i++) { _P(i, i) = s[i] * s[i]; }

		_initialized = true;
	}

	bool initialized() const { return _initialized; }

	/** Strapdown step with body-frame delta angle [rad] and delta velocity [m/s] over dt [s]. */
	void propagate(const Vec3 &delta_angle, const Vec3 &delta_velocity, double dt)
	{
		if (!_initialized || !(dt > 0.0) || dt >= 0.05) { return; }

		Vec3 f_dt;
		strapdown(_pos, _vel, _R, delta_angle - _bg * dt, delta_velocity - _ba * dt, dt, _acc, f_dt);
		_cb += _d * dt;
		_gcb += _gd * dt;
		_fe = f_dt / dt;
		_acc_dt += static_cast<float>(dt);
		_f_dt = _f_dt + f_dt;

		if (_acc_dt >= _cfg.cov_dt) { flushCovariance(); }
	}

	/** Bring the covariance up to the current nominal state. Called before every measurement. */
	void flushCovariance()
	{
		if (_acc_dt <= 0.f) { return; }

		const float dt = _acc_dt;
		buildF(_R, _f_dt / static_cast<double>(dt), _pos, _T1);
		scale(_T1, dt);
		mul(_T1, _T1, _T2);

		for (int i = 0; i < N_STATES; i++) {
			for (int j = 0; j < N_STATES; j++) {
				_T2(i, j) = (i == j ? 1.f : 0.f) + _T1(i, j) + 0.5f * _T2(i, j); // Phi = I + F dt + (F dt)^2 / 2
			}
		}

		float q[N_STATES];
		qDiag(dt, q);
		mul(_T2, _P, _T1);
		mulT(_T1, _T2, _P);

		for (int i = 0; i < N_STATES; i++) { _P(i, i) += q[i]; }

		symmetrize();
		_R = orthonormalize(_R);
		_acc_dt = 0.f;
		_f_dt = Vec3();
	}

	/** Range rate (pseudorange_rate): rho_dot + clock drift. @param delay measurement age [s] */
	UpdateResult updateRangeRate(const Vec3 &sv_pos, const Vec3 &sv_vel, double range_rate, float cn0, float delay)
	{
		flushCovariance();
		const float sigma = _cfg.sig_rr * (cn0 >= _cfg.rr_cn0_good ? 1.f : 1.6f);
		Vec3 p = _pos, v = _vel;
		double d = _d;
		const bool delayed = delay > _cfg.min_delay;

		if (delayed) { backPropagate(delay, p, v); d = _d; }

		const Vec3 dx = p - sv_pos;
		const double rho = dx.norm();
		const Vec3 dv = v - sv_vel;
		const double rd = dx.dot(dv) / rho;
		VecN H;
		H.setZero();

		for (int i = 0; i < 3; i++) {
			H(IDX_P + i) = static_cast<float>((dv(i) - rd * dx(i) / rho) / rho);
			H(IDX_V + i) = static_cast<float>(dx(i) / rho);
		}

		H(IDX_D) = 1.f;
		return applyMeasurement(H, range_rate - (rd + d), sigma * sigma, _cfg.gate_rr, delayed ? delay : 0.f);
	}

	/** Pseudorange. The first one only sets the clock bias reference. */
	UpdateResult updatePseudorange(const Vec3 &sv_pos, double pseudorange, float cn0, float delay)
	{
		flushCovariance();
		UpdateResult res;

		if (!_cb_set) {
			_cb_ref = pseudorange - (_pos - sv_pos).norm();
			_cb = 0.0;
			_cb_set = true;

			for (int i = 0; i < N_STATES; i++) { _P(IDX_CB, i) = 0.f; _P(i, IDX_CB) = 0.f; }

			_P(IDX_CB, IDX_CB) = _cfg.cb0 * _cfg.cb0;
			res.skipped = true;
			return res;
		}

		const float sigma = cn0 >= 52.f ? _cfg.sig_pr[0] : cn0 >= 47.f ? _cfg.sig_pr[1] : cn0 >= 42.f ? _cfg.sig_pr[2] :
				    _cfg.sig_pr[3];
		Vec3 p = _pos, v = _vel;
		double cb = _cb;
		const bool delayed = delay > _cfg.min_delay;

		if (delayed) { backPropagate(delay, p, v); cb = _cb - static_cast<double>(_d) * static_cast<double>(delay); }

		const Vec3 dx = p - sv_pos;
		const double rho = dx.norm();
		VecN H;
		H.setZero();

		for (int i = 0; i < 3; i++) { H(IDX_P + i) = static_cast<float>(dx(i) / rho); }

		H(IDX_CB) = 1.f;
		return applyMeasurement(H, (pseudorange - _cb_ref) - rho - cb, sigma * sigma, _cfg.gate_pr, delayed ? delay : 0.f);
	}

	/** Set the GNSS receiver clock from the first epoch. @param bias [m] @param drift [m/s] */
	void setGnssClock(double bias, double drift)
	{
		flushCovariance();
		_gcb = bias; _gd = drift; _gclk_set = true;

		for (int i = 0; i < N_STATES; i++) {
			_P(IDX_GCB, i) = 0.f; _P(i, IDX_GCB) = 0.f; _P(IDX_GD, i) = 0.f; _P(i, IDX_GD) = 0.f;
		}

		_P(IDX_GCB, IDX_GCB) = _cfg.gcb0 * _cfg.gcb0;
		_P(IDX_GD, IDX_GD) = _cfg.gd0 * _cfg.gd0;
	}

	bool gnssClockSet() const { return _gclk_set; }

	/** Forget the GNSS clock, e.g. after the receiver reset its clock; the next epoch sets it again. */
	void clearGnssClock() { _gclk_set = false; }

	/** GNSS sigma [m or m/s] from the elevation [rad] and C/N0, shared by the three observables. */
	float gnssSigma(float a, float b, float elevation, float cn0) const
	{
		const float s = std::sin(std::fmax(elevation, 0.087f)); // floor at 5 deg
		float scale = 1.f;

		if (cn0 > 0.f && cn0 < _cfg.gnss_cn0_good) {
			scale = std::fmin(std::pow(10.f, (_cfg.gnss_cn0_good - cn0) / 20.f), 5.f);
		}

		return std::sqrt(a * a + b * b / (s * s)) * scale;
	}

	/**
	 * GNSS pseudorange [m], corrected for satellite clock, group delay and troposphere. sv_pos is ECEF at the
	 * reception epoch (Sagnac applied). Needs the GNSS clock to be set.
	 */
	UpdateResult updateGnssPseudorange(const Vec3 &sv_pos, double pseudorange, float sigma, float delay)
	{
		flushCovariance();
		UpdateResult res;

		if (!_gclk_set) { res.skipped = true; return res; }

		Vec3 p = _pos, v = _vel;
		double gcb = _gcb;
		const bool delayed = delay > _cfg.min_delay;

		if (delayed) { backPropagate(delay, p, v); gcb = _gcb - static_cast<double>(_gd) * static_cast<double>(delay); }

		const Vec3 dx = p - sv_pos;
		const double rho = dx.norm();
		VecN H;
		H.setZero();

		for (int i = 0; i < 3; i++) { H(IDX_P + i) = static_cast<float>(dx(i) / rho); }

		H(IDX_GCB) = 1.f;
		return applyMeasurement(H, pseudorange - rho - gcb, sigma * sigma, _cfg.gate_gpr, delayed ? delay : 0.f);
	}

	/** GNSS Doppler as range rate [m/s] (minus wavelength times Doppler), corrected for satellite clock drift. */
	UpdateResult updateGnssRangeRate(const Vec3 &sv_pos, const Vec3 &sv_vel, double range_rate, float sigma, float delay)
	{
		flushCovariance();
		UpdateResult res;

		if (!_gclk_set) { res.skipped = true; return res; }

		Vec3 p = _pos, v = _vel;
		const bool delayed = delay > _cfg.min_delay;

		if (delayed) { backPropagate(delay, p, v); }

		const Vec3 dx = p - sv_pos;
		const double rho = dx.norm();
		const Vec3 dv = v - sv_vel;
		const double rd = dx.dot(dv) / rho;
		VecN H;
		H.setZero();

		for (int i = 0; i < 3; i++) {
			H(IDX_P + i) = static_cast<float>((dv(i) - rd * dx(i) / rho) / rho);
			H(IDX_V + i) = static_cast<float>(dx(i) / rho);
		}

		H(IDX_GD) = 1.f;
		return applyMeasurement(H, range_rate - (rd + _gd), sigma * sigma, _cfg.gate_gdop, delayed ? delay : 0.f);
	}

	/** Receiver position at a measurement time, with the corrections injected so far, for time-differenced updates. */
	struct PositionMark {
		Vec3 pos;
		Vec3 corr;
	};

	PositionMark positionMark(float delay) const
	{
		Vec3 p = _pos, v = _vel;

		if (delay > _cfg.min_delay) { backPropagate(delay, p, v); }

		return PositionMark{p, _corr};
	}

	/**
	 * GNSS time-differenced carrier phase (delta phase) as mean range rate [m/s] over one epoch interval. No
	 * ambiguity is involved. The model is rho(p, sv) - rho(p_prev, sv_prev) + gd dt. The previous receiver position
	 * is the INS position at that time plus the position corrections injected since, so the displacement over the
	 * interval comes from the strapdown path and the update constrains the mean velocity error and the clock drift.
	 * @param sv_prev satellite position at the previous epoch
	 * @param prev receiver position mark taken at the previous epoch
	 * @param delta_m change of the corrected carrier phase between the two epochs [m]
	 * @param dt interval between the epochs [s]
	 * @param sigma_m one-sigma noise of delta_m
	 */
	UpdateResult updateGnssDeltaPhase(const Vec3 &sv_pos, const Vec3 &sv_prev, const PositionMark &prev, double delta_m,
					  double dt, float sigma_m, float delay)
	{
		flushCovariance();
		UpdateResult res;

		if (!_gclk_set || !(dt > 0.0)) { res.skipped = true; return res; }

		Vec3 p = _pos, v = _vel;
		const bool delayed = delay > _cfg.min_delay;

		if (delayed) { backPropagate(delay, p, v); }

		const Vec3 p_prev = prev.pos + (_corr - prev.corr);
		const Vec3 d1 = p - sv_pos, d0 = p_prev - sv_prev;
		const double r1 = d1.norm(), r0 = d0.norm();
		const Vec3 u1 = d1 / r1, u0 = d0 / r0;
		VecN H;
		H.setZero();

		for (int i = 0; i < 3; i++) {
			H(IDX_P + i) = static_cast<float>((u1(i) - u0(i)) / dt);
			H(IDX_V + i) = static_cast<float>(u0(i));
		}

		H(IDX_GD) = 1.f;
		const double pred = (r1 - r0) / dt + _gd;
		// the strapdown displacement measures the mean velocity over the interval, the state is the velocity at its end:
		// add the variance of their difference from velocity and clock drift random walk
		const double R = static_cast<double>(sigma_m) * static_cast<double>(sigma_m) / (dt * dt)
				 + (static_cast<double>(_cfg.sig_a) * static_cast<double>(_cfg.sig_a) + static_cast<double>(_cfg.q_gdrift)) * dt / 3.0;
		return applyMeasurement(H, delta_m / dt - pred, static_cast<float>(R), _cfg.gate_gcp, delayed ? delay : 0.f);
	}

	/**
	 * GNSS carrier phase [m], corrected for satellite clock and troposphere. key identifies the signal; the caller
	 * chooses its encoding. A new signal takes a free slot. Its ambiguity is set from the filter prediction with the
	 * cross-covariance e_A = -H e_x, so the first epoch carries no information and later epochs constrain the change
	 * in range.
	 * @param reset drop the ambiguity first (cycle slip, loss of lock)
	 */
	UpdateResult updateGnssCarrier(uint32_t key, const Vec3 &sv_pos, double carrier_m, float sigma, float delay,
				       bool reset)
	{
		flushCovariance();
		UpdateResult res;

		if (!_gclk_set) { res.skipped = true; return res; }

		int k = findSlot(key);

		if (k >= 0 && reset) { releaseSlot(k); k = -1; }

		Vec3 p = _pos, v = _vel;
		double gcb = _gcb;
		const bool delayed = delay > _cfg.min_delay;

		if (delayed) { backPropagate(delay, p, v); gcb = _gcb - static_cast<double>(_gd) * static_cast<double>(delay); }

		const Vec3 dx = p - sv_pos;
		const double rho = dx.norm();
		VecN H;
		H.setZero();

		for (int i = 0; i < 3; i++) { H(IDX_P + i) = static_cast<float>(dx(i) / rho); }

		H(IDX_GCB) = 1.f;

		if (k < 0) {
			for (int i = 0; i < N_AMB; i++) {
				if (!_amb_active[i]) { k = i; break; }
			}

			if (k < 0) { res.no_slot = true; return res; }

			float R = sigma * sigma;
			const VecN Hm = mapDelayed(H, delayed ? delay : 0.f, R);
			_amb_key[k] = key; _amb_active[k] = true;
			_amb[k] = carrier_m - rho - gcb;
			VecN PH;

			for (int i = 0; i < N_STATES; i++) {
				float s = 0.f;

				for (int j = 0; j < N_STATES; j++) { s += _P(i, j) * Hm(j); }

				PH(i) = s;
			}

			for (int i = 0; i < N_STATES; i++) { _P(IDX_AMB + k, i) = -PH(i); _P(i, IDX_AMB + k) = -PH(i); }

			_P(IDX_AMB + k, IDX_AMB + k) = Hm.dot(PH) + R;
			res.skipped = true;
			return res;
		}

		H(IDX_AMB + k) = 1.f;
		return applyMeasurement(H, carrier_m - rho - gcb - _amb[k], sigma * sigma, _cfg.gate_gcp, delayed ? delay : 0.f);
	}

	int findSlot(uint32_t key) const
	{
		for (int i = 0; i < N_AMB; i++) {
			if (_amb_active[i] && _amb_key[i] == key) { return i; }
		}

		return -1;
	}

	bool slotActive(int k) const { return _amb_active[k]; }
	uint32_t slotKey(int k) const { return _amb_key[k]; }

	int activeSlots() const
	{
		int n = 0;

		for (int i = 0; i < N_AMB; i++) { n += _amb_active[i] ? 1 : 0; }

		return n;
	}

	void releaseSlot(int k)
	{
		_amb_active[k] = false; _amb_key[k] = 0; _amb[k] = 0.0;

		for (int i = 0; i < N_STATES; i++) { _P(IDX_AMB + k, i) = 0.f; _P(i, IDX_AMB + k) = 0.f; }
	}

	/** Baro altitude [m] on the same datum as the initial baro bias (the bias absorbs the MSL/ellipsoid offset). */
	UpdateResult updateBaro(double baro_alt)
	{
		flushCovariance();
		double lat, lon, h;
		ecefToGeodetic(_pos, lat, lon, h);
		VecN H;
		H.setZero();
		H(IDX_P + 0) = static_cast<float>(std::cos(lat) * std::cos(lon));
		H(IDX_P + 1) = static_cast<float>(std::cos(lat) * std::sin(lon));
		H(IDX_P + 2) = static_cast<float>(std::sin(lat));
		H(IDX_HB) = 1.f;
		return applyMeasurement(H, baro_alt - (h + _hb), _cfg.sig_baro * _cfg.sig_baro, 0.f, 0.f);
	}

	/** Error-state transition for the current nominal state (exposed for tests). */
	MatN transitionF() const { MatN F; buildF(_R, _fe, _pos, F); return F; }

	// accessors
	const Vec3 &position() const { return _pos; }
	const Vec3 &velocity() const { return _vel; }
	const Mat3 &rotation() const { return _R; }
	const Vec3 &gyroBias() const { return _bg; }
	const Vec3 &accelBias() const { return _ba; }
	double clockDrift() const { return _d; }
	double clockBias() const { return _cb; }
	bool clockBiasSet() const { return _cb_set; }
	double baroBias() const { return _hb; }
	double gnssClockBias() const { return _gcb; }
	double gnssClockDrift() const { return _gd; }
	const MatN &covariance() const { return _P; }
	float sigma(int i) const { return std::sqrt(_P(i, i)); }
	Vec3 acceleration() const { return _acc; }

	/** NaN and covariance sanity check. */
	bool healthy() const
	{
		for (int i = 0; i < N_STATES; i++) {
			if (!std::isfinite(_P(i, i)) || _P(i, i) < 0.f || _P(i, i) > 1e12f) { return false; }
		}

		return std::isfinite(_pos(0)) && std::isfinite(_vel(0)) && std::isfinite(_R(0, 0)) && std::isfinite(_d);
	}

private:
	// The 18x18 products are written out in loops so no matrix temporaries land on the work-queue stack.
	static void mul(const MatN &A, const MatN &B, MatN &C)
	{
		for (int i = 0; i < N_STATES; i++) {
			for (int j = 0; j < N_STATES; j++) {
				float s = 0.f;

				for (int k = 0; k < N_STATES; k++) { s += A(i, k) * B(k, j); }

				C(i, j) = s;
			}
		}
	}

	/** C = A * B^T */
	static void mulT(const MatN &A, const MatN &B, MatN &C)
	{
		for (int i = 0; i < N_STATES; i++) {
			for (int j = 0; j < N_STATES; j++) {
				float s = 0.f;

				for (int k = 0; k < N_STATES; k++) { s += A(i, k) * B(j, k); }

				C(i, j) = s;
			}
		}
	}

	static void scale(MatN &A, float s)
	{
		for (int i = 0; i < N_STATES; i++) {
			for (int j = 0; j < N_STATES; j++) { A(i, j) *= s; }
		}
	}

	static void buildF(const Mat3 &R, const Vec3 &fe, const Vec3 &pos, MatN &F)
	{
		F.setZero();
		const Mat3 G = gravityGradient(pos);
		const Mat3 so = skew(earthRate());
		const Mat3 fx = skew(fe);

		for (int i = 0; i < 3; i++) {
			F(IDX_P + i, IDX_V + i) = 1.f;

			for (int j = 0; j < 3; j++) {
				F(IDX_V + i, IDX_P + j) = static_cast<float>(G(i, j));
				F(IDX_V + i, IDX_V + j) = static_cast<float>(-2.0 * so(i, j));
				F(IDX_V + i, IDX_TH + j) = static_cast<float>(-fx(i, j));
				F(IDX_V + i, IDX_BA + j) = static_cast<float>(-R(i, j));
				F(IDX_TH + i, IDX_TH + j) = static_cast<float>(-so(i, j));
				F(IDX_TH + i, IDX_BG + j) = static_cast<float>(-R(i, j));
			}
		}

		F(IDX_CB, IDX_D) = 1.f;
		F(IDX_GCB, IDX_GD) = 1.f;
	}

	void qDiag(float dt, float q[N_STATES]) const
	{
		for (int i = 0; i < N_STATES; i++) { q[i] = 0.f; }

		for (int i = 0; i < 3; i++) {
			q[IDX_V + i] = _cfg.sig_a * _cfg.sig_a * dt;
			q[IDX_TH + i] = _cfg.sig_g * _cfg.sig_g * dt;
			q[IDX_BG + i] = _cfg.sig_bg * _cfg.sig_bg * dt;
			q[IDX_BA + i] = _cfg.sig_ba * _cfg.sig_ba * dt;
		}

		q[IDX_D] = _cfg.q_drift * dt;
		q[IDX_HB] = _cfg.q_baro * dt;
		q[IDX_CB] = _cfg.q_clock * dt;
		q[IDX_GD] = _cfg.q_gdrift * dt;
		q[IDX_GCB] = _cfg.q_gclock * dt;

		for (int k = 0; k < N_AMB; k++) { q[IDX_AMB + k] = _amb_active[k] ? _cfg.q_amb * dt : 0.f; }
	}

	/** Nominal position and velocity at the measurement time, using the last IMU acceleration. */
	void backPropagate(float delay, Vec3 &p, Vec3 &v) const
	{
		p = _pos - _vel * static_cast<double>(delay) + _acc * (0.5 * static_cast<double>(delay) * static_cast<double>(delay));
		v = _vel - _acc * static_cast<double>(delay);
	}

	/**
	 * Scalar update. With delay > 0, H is the measurement row at the delayed state: it is mapped to the current
	 * error state with Phi^-1 = I - F delay + (F delay)^2 / 2 and R is inflated by H' Qd H'^T.
	 */
	VecN mapDelayed(const VecN &H_delayed, float delay, float &R)
	{
		VecN H = H_delayed;

		if (delay > 0.f) {
			// H' = H (I - Fd + Fd^2 / 2) with Fd = F delay, as column vectors: H' = H - Fd^T H + Fd^T (Fd^T H) / 2
			buildF(_R, _fe, _pos, _T1);
			scale(_T1, delay);
			VecN t1, t2;

			for (int i = 0; i < N_STATES; i++) {
				float s = 0.f;

				for (int k = 0; k < N_STATES; k++) { s += _T1(k, i) * H_delayed(k); }

				t1(i) = s;
			}

			for (int i = 0; i < N_STATES; i++) {
				float s = 0.f;

				for (int k = 0; k < N_STATES; k++) { s += _T1(k, i) * t1(k); }

				t2(i) = s;
			}

			H = H_delayed - t1 + t2 * 0.5f;
			float q[N_STATES];
			qDiag(delay, q);

			for (int i = 0; i < N_STATES; i++) { R += H(i) * H(i) * q[i]; }
		}

		return H;
	}

	UpdateResult applyMeasurement(const VecN &H_delayed, double innovation, float R, float gate, float delay)
	{
		const VecN H = mapDelayed(H_delayed, delay, R);
		UpdateResult res;
		res.variance_used = R;
		VecN PH;

		for (int i = 0; i < N_STATES; i++) {
			float s = 0.f;

			for (int k = 0; k < N_STATES; k++) { s += _P(i, k) * H(k); }

			PH(i) = s;
		}

		const float S = H.dot(PH) + R;
		res.innovation = static_cast<float>(innovation);
		res.innovation_variance = S;

		if (!(S > 0.f) || !std::isfinite(S) || !std::isfinite(innovation)) {
			res.rejected = true;
			return res;
		}

		res.test_ratio = static_cast<float>(innovation * innovation) / ((gate > 0.f ? gate * gate : 1.f) * S);

		if (gate > 0.f && std::fabs(innovation) > static_cast<double>(gate * std::sqrt(S))) {
			res.rejected = true;
			return res;
		}

		const VecN K = PH / S;
		const VecN dx = K * static_cast<float>(innovation);
		inject(dx);

		for (int i = 0; i < N_STATES; i++) {
			for (int j = 0; j < N_STATES; j++) { _T1(i, j) = (i == j ? 1.f : 0.f) - K(i) * H(j); } // I - K H
		}

		mul(_T1, _P, _T2);
		mulT(_T2, _T1, _P);

		for (int i = 0; i < N_STATES; i++) {
			for (int j = 0; j < N_STATES; j++) { _P(i, j) += K(i) * K(j) * R; }
		}

		symmetrize();
		res.fused = true;
		return res;
	}

	void inject(const VecN &dx)
	{
		const auto D = [&dx](int i) { return static_cast<double>(dx(i)); };
		const Vec3 dp(D(IDX_P), D(IDX_P + 1), D(IDX_P + 2));
		const Vec3 dv(D(IDX_V), D(IDX_V + 1), D(IDX_V + 2));
		const Vec3 dth(D(IDX_TH), D(IDX_TH + 1), D(IDX_TH + 2));
		_pos = _pos + dp;
		_corr = _corr + dp;
		_vel = _vel + dv;
		Mat3 I;
		I.setIdentity();
		_R = orthonormalize((I + skew(dth)) * _R);

		for (int i = 0; i < 3; i++) { _bg(i) += D(IDX_BG + i); _ba(i) += D(IDX_BA + i); }

		_d += D(IDX_D);
		_hb += D(IDX_HB);
		_cb += D(IDX_CB);
		_gcb += D(IDX_GCB);
		_gd += D(IDX_GD);

		for (int k = 0; k < N_AMB; k++) { _amb[k] += D(IDX_AMB + k); }
	}

	void symmetrize()
	{
		for (int i = 0; i < N_STATES; i++) {
			for (int j = i + 1; j < N_STATES; j++) {
				const float m = 0.5f * (_P(i, j) + _P(j, i));
				_P(i, j) = m; _P(j, i) = m;
			}
		}
	}

	Config _cfg;
	bool _initialized{false};
	Vec3 _pos, _vel, _bg, _ba, _acc, _fe, _f_dt;
	Vec3 _corr; // sum of all position corrections injected since init
	Mat3 _R;
	double _d{0.0}, _hb{0.0}, _cb{0.0}, _cb_ref{0.0};
	bool _cb_set{false};
	double _gcb{0.0}, _gd{0.0};
	bool _gclk_set{false};
	double _amb[N_AMB] {};
	uint32_t _amb_key[N_AMB] {};
	bool _amb_active[N_AMB] {};
	float _acc_dt{0.f};
	MatN _P;
	MatN _T1, _T2; // scratch
};

} // namespace apnt_ins
