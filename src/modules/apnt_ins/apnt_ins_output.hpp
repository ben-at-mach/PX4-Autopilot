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
 * @file apnt_ins_output.hpp
 *
 * Output predictor and frame conversions for apnt_ins.
 *
 * The filter state jumps at every Iridium update (tens of meters). Controllers need a smooth, low-latency state, so the
 * output state is propagated with the same IMU increments as the filter and tracked toward the filter state with first-order
 * loops and rate limits (position, velocity, attitude). When the filter state and the output state agree, they evolve
 * identically. The unapplied position correction is reported so the output can be given an honest accuracy.
 *
 * Frames (all with body FRD):
 *   ECEF  Earth-fixed Cartesian, position in m, velocity and attitude relative to the ECEF axes.
 *   VCLL  vehicle-carried local level: NED axes at the vehicle's current latitude and longitude. Position is geodetic.
 *   LTP   local tangent plane: NED axes fixed at an origin (for example the EKF2 local origin), position relative to it.
 */

#pragma once

#include "apnt_ins_core.hpp"

#include <algorithm>
#include <cmath>

namespace apnt_ins
{

struct OutputConfig {
	float tau_pos{0.25f};   // [s] position tracking time constant
	float tau_vel{0.25f};   // [s] velocity tracking time constant
	float tau_att{0.5f};    // [s] attitude tracking time constant
	float slew_pos{10.f};   // [m/s] largest rate at which a position correction is applied
	float slew_vel{5.f};    // [m/s^2] largest rate at which a velocity correction is applied
	float slew_att{0.1f};   // [rad/s] largest rate at which an attitude correction is applied
	double snap_pos{2000.0}; // [m] corrections larger than this are applied at once
};

/** Quaternion (w, x, y, z) of a rotation matrix. */
inline matrix::Quaternion<double> quatFromMat(const Mat3 &R)
{
	matrix::Quaternion<double> q{matrix::Dcm<double>(R)};
	q.normalize();
	return q;
}

struct VcllState {
	double lat{0}, lon{0}, alt{0};  // [rad] [rad] [m, ellipsoid]
	Vec3 vel_ned;                   // [m/s]
	Mat3 R_nb;                      // body FRD to NED at the vehicle
	Mat3 R_en;                      // NED at the vehicle to ECEF
};

inline VcllState toVcll(const Vec3 &pos, const Vec3 &vel, const Mat3 &R_eb)
{
	VcllState s;
	ecefToGeodetic(pos, s.lat, s.lon, s.alt);
	s.R_en = rotNedToEcef(s.lat, s.lon);
	s.vel_ned = s.R_en.T() * vel;
	s.R_nb = s.R_en.T() * R_eb;
	return s;
}

/** Local tangent plane with NED axes fixed at the origin. */
struct Ltp {
	double lat{0}, lon{0}, alt{0};  // origin [rad] [rad] [m, ellipsoid]
	Vec3 origin_ecef;
	Mat3 R_e0;                      // NED at the origin to ECEF
	bool valid{false};

	void setOrigin(double lat_rad, double lon_rad, double alt_m)
	{
		lat = lat_rad; lon = lon_rad; alt = alt_m;
		origin_ecef = geodeticToEcef(lat, lon, alt);
		R_e0 = rotNedToEcef(lat, lon);
		valid = true;
	}

	Vec3 position(const Vec3 &pos_ecef) const { return R_e0.T() * (pos_ecef - origin_ecef); }
	Vec3 velocity(const Vec3 &vel_ecef) const { return R_e0.T() * vel_ecef; }
	Mat3 attitude(const Mat3 &R_eb) const { return R_e0.T() * R_eb; }
};

class OutputPredictor
{
public:
	void setConfig(const OutputConfig &c) { _cfg = c; }

	void reset(const Core &c)
	{
		_pos = c.position(); _vel = c.velocity(); _R = c.rotation();
		_pending_pos = 0.f; _pending_att = 0.f;
		_valid = true;
	}

	void invalidate() { _valid = false; }
	bool valid() const { return _valid; }

	/** Call after Core::propagate with the same raw increments; dt is the increment duration. */
	void step(const Core &c, const Vec3 &dtheta, const Vec3 &dvb, double dt)
	{
		if (!_valid) { reset(c); }

		if (!(dt > 0.0) || dt >= 0.05) { return; }

		strapdown(_pos, _vel, _R, dtheta - c.gyroBias() * dt, dvb - c.accelBias() * dt, dt, _acc, _f_dt);
		_omega = dtheta / dt - c.gyroBias();

		const Vec3 ep = c.position() - _pos;
		const double rp = ep.norm();

		if (rp > _cfg.snap_pos || !std::isfinite(rp)) { reset(c); return; }

		_pos = _pos + track(ep, rp, _cfg.tau_pos, _cfg.slew_pos, dt);
		_pending_pos = static_cast<float>((c.position() - _pos).norm());

		const Vec3 ev = c.velocity() - _vel;
		_vel = _vel + track(ev, ev.norm(), _cfg.tau_vel, _cfg.slew_vel, dt);

		const matrix::Quaternion<double> qd = quatFromMat(c.rotation() * _R.T());
		const double w = qd(0) < 0 ? -qd(0) : qd(0), sgn = qd(0) < 0 ? -1.0 : 1.0;
		const Vec3 v(sgn * qd(1), sgn * qd(2), sgn * qd(3));
		const double s = v.norm();
		const double angle = 2.0 * std::atan2(s, w);
		_pending_att = static_cast<float>(angle);

		if (s > 1e-12 && angle > 0.0) {
			const double a = std::min(angle, std::min(angle / static_cast<double>(_cfg.tau_att), static_cast<double>(_cfg.slew_att)) * dt);
			_R = orthonormalize(expmSo3(v * (a / s)) * _R);
			_pending_att = static_cast<float>(angle - a);
		}
	}

	const Vec3 &position() const { return _pos; }
	const Vec3 &velocity() const { return _vel; }
	const Mat3 &rotation() const { return _R; }
	const Vec3 &acceleration() const { return _acc; }     // ECEF coordinate acceleration
	const Vec3 &angularVelocity() const { return _omega; } // body, bias corrected
	float pendingPosition() const { return _pending_pos; } // [m] correction not yet applied
	float pendingAttitude() const { return _pending_att; } // [rad]

private:
	static Vec3 track(const Vec3 &e, double r, float tau, float slew, double dt)
	{
		if (!(r > 0.0)) { return Vec3(); }

		const double rate = std::min(r / static_cast<double>(tau), static_cast<double>(slew));
		return e * (std::min(r, rate * dt) / r);
	}

	OutputConfig _cfg;
	bool _valid{false};
	Vec3 _pos, _vel, _acc, _f_dt, _omega;
	Mat3 _R;
	float _pending_pos{0.f}, _pending_att{0.f};
};

} // namespace apnt_ins
