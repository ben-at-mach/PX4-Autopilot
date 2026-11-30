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
 * @file apnt_ins_trajectory.hpp
 *
 * Test and replay helper, not part of the firmware. Turns a velocity profile into the exact IMU increments that apnt_ins::Core
 * integrates back to the same position and velocity. The body frame is the local NED frame (attitude follows the
 * local-level frame), so heading and bank do not enter.
 */

#pragma once

#include "apnt_ins_core.hpp"

namespace apnt_ins
{

inline Vec3 logSo3(const Mat3 &M)
{
	const double c = std::fmax(-1.0, std::fmin(1.0, (M(0, 0) + M(1, 1) + M(2, 2) - 1.0) * 0.5));
	const double th = std::acos(c);
	const Vec3 w(M(2, 1) - M(1, 2), M(0, 2) - M(2, 0), M(1, 0) - M(0, 1));

	if (th < 1e-9) { return w * 0.5; }

	return w * (th / (2.0 * std::sin(th)));
}

struct ImuStep {
	Vec3 dtheta;  // body delta angle [rad]
	Vec3 dvb;     // body delta velocity [m/s]
	Vec3 p, v;    // truth at the end of the step
	Mat3 R;       // truth body to ECEF at the end of the step
};

/** Truth state in ECEF with the body frame equal to the NED frame. */
class NedFrameTrajectory
{
public:
	void init(const Vec3 &pos, const Vec3 &vel_ecef)
	{
		_p = pos; _v = vel_ecef;
		_R = Rne(pos);
	}

	const Vec3 &position() const { return _p; }
	const Vec3 &velocity() const { return _v; }
	const Mat3 &rotation() const { return _R; }

	/** Advance by dt to the given NED velocity and return the IMU increments of the step. */
	ImuStep step(const Vec3 &v_ned_next, double dt)
	{
		Vec3 pn = _p, vn = _v;

		for (int it = 0; it < 4; it++) {
			vn = Rne(pn) * v_ned_next;
			pn = _p + (_v + vn) * (0.5 * dt);
		}

		const Mat3 Rn = Rne(pn);
		const Vec3 om = earthRate();
		const Vec3 f_dt = (vn - _v) - gravity(_p) * dt + om.cross(_v) * (2.0 * dt);
		const Mat3 Rm = (_R + Rn) * 0.5;
		const Mat3 M = _R.T() * expmSo3(om * dt) * Rn;
		ImuStep s;
		s.dtheta = logSo3(M);
		s.dvb = matrix::inv(Rm) * f_dt;
		_p = pn; _v = vn; _R = Rn;
		s.p = _p; s.v = _v; s.R = _R;
		return s;
	}

private:
	static Mat3 Rne(const Vec3 &p)
	{
		double lat, lon, h;
		ecefToGeodetic(p, lat, lon, h);
		return rotNedToEcef(lat, lon);
	}

	Vec3 _p, _v;
	Mat3 _R;
};

} // namespace apnt_ins
