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
 * @file apnt_ins_init.hpp
 *
 * Stationary alignment for apnt_ins initialization without EKF2: roll and pitch from the mean specific force, gyro bias
 * from the mean gyro (after removing earth rate), and optionally the heading from the tilt-compensated magnetometer.
 * Valid only while the vehicle is at rest; motion during the window restarts the alignment.
 */

#pragma once

#include "apnt_ins_core.hpp"

#include <algorithm>
#include <cmath>

namespace apnt_ins
{

class Aligner
{
public:
	enum class Status { Collecting, NotStationary, Ready };

	// Limits on the window statistics (SI units)
	static constexpr double MAX_GYRO_MEAN = 0.1;     // [rad/s]
	static constexpr double MAX_GYRO_STD = 0.05;     // [rad/s] root of the summed variance
	static constexpr double MAX_ACCEL_STD = 0.5;     // [m/s^2] root of the summed variance
	static constexpr double MAX_ACCEL_NORM_ERR = 1.0; // [m/s^2] mean norm against standard gravity

	void reset() { *this = Aligner(); }

	void addImu(const Vec3 &dtheta, const Vec3 &dvel, double dt)
	{
		if (!(dt > 0.0) || dt > 0.05) { return; }

		const Vec3 w = dtheta / dt;
		const Vec3 a = dvel / dt;

		for (int i = 0; i < 3; i++) {
			_sw[i] += w(i) * dt; _sa[i] += a(i) * dt;
			_sww[i] += w(i) * w(i) * dt; _saa[i] += a(i) * a(i) * dt;
		}

		_t += dt;
	}

	void addMag(const Vec3 &m)
	{
		_sm = _sm + m;
		_nm++;
	}

	double duration() const { return _t; }
	int magSamples() const { return _nm; }

	Vec3 meanGyro() const { return _t > 0 ? Vec3(_sw[0] / _t, _sw[1] / _t, _sw[2] / _t) : Vec3(); }
	Vec3 meanAccel() const { return _t > 0 ? Vec3(_sa[0] / _t, _sa[1] / _t, _sa[2] / _t) : Vec3(); }
	Vec3 meanMag() const { return _nm > 0 ? _sm / static_cast<double>(_nm) : Vec3(); }

	Status status(double window_s) const
	{
		if (_t < window_s) { return Status::Collecting; }

		const Vec3 w = meanGyro(), a = meanAccel();
		double vw = 0.0, va = 0.0;

		for (int i = 0; i < 3; i++) {
			vw += std::max(_sww[i] / _t - w(i) * w(i), 0.0);
			va += std::max(_saa[i] / _t - a(i) * a(i), 0.0);
		}

		const bool ok = w.norm() < MAX_GYRO_MEAN && std::sqrt(vw) < MAX_GYRO_STD && std::sqrt(va) < MAX_ACCEL_STD
				&& std::fabs(a.norm() - 9.80665) < MAX_ACCEL_NORM_ERR;
		return ok ? Status::Ready : Status::NotStationary;
	}

	/** Roll and pitch [rad] from the mean specific force of a body at rest (FRD, specific force is up). */
	void rollPitch(double &roll, double &pitch) const
	{
		const Vec3 f = meanAccel();
		roll = std::atan2(-f(1), -f(2));
		pitch = std::atan2(f(0), std::sqrt(f(1) * f(1) + f(2) * f(2)));
	}

	/** Magnetic heading [rad] of the body x axis from the tilt-compensated mean field; add declination for true heading. */
	double magneticHeading(double roll, double pitch) const
	{
		const Vec3 m = meanMag();
		const double sr = std::sin(roll), cr = std::cos(roll), sp = std::sin(pitch), cp = std::cos(pitch);
		const double mx = m(0) * cp + m(1) * sr * sp + m(2) * cr * sp;
		const double my = m(1) * cr - m(2) * sr;
		return std::atan2(-my, mx);
	}

	/** Gyro bias: mean gyro minus the earth rate seen in the body. R_eb is body to ECEF. */
	Vec3 gyroBias(const Mat3 &R_eb) const { return meanGyro() - R_eb.T() * earthRate(); }

private:
	double _sw[3] {}, _sa[3] {}, _sww[3] {}, _saa[3] {};
	double _t{0.0};
	Vec3 _sm;
	int _nm{0};
};

/** Body-to-NED rotation from roll, pitch, yaw [rad]. */
inline Mat3 rotFromEuler(double roll, double pitch, double yaw)
{
	const matrix::Dcm<double> D{matrix::Euler<double>(roll, pitch, yaw)};
	Mat3 R;

	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) { R(i, j) = D(i, j); }
	}

	return R;
}

} // namespace apnt_ins
