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

#include "ApntIns.hpp"

#include <lib/mathlib/mathlib.h>
#include <matrix/math.hpp>

using namespace apnt_ins;

ModuleBase::Descriptor ApntIns::desc{task_spawn, custom_command, print_usage};

ApntIns::ApntIns() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::lp_default)
{
	updateConfig();
	_state_pub.advertise();
	_aid_pub.advertise();
}

ApntIns::~ApntIns()
{
	releaseImu();
}

int ApntIns::task_spawn(int argc, char *argv[])
{
	ApntIns *obj = new ApntIns();

	if (!obj) {
		PX4_ERR("alloc failed");
		return -1;
	}

	desc.object.store(obj);
	desc.task_id = task_id_is_work_queue;
	obj->start();
	return 0;
}

int ApntIns::custom_command(int argc, char *argv[])
{
	if (argc >= 1 && strcmp(argv[0], "reset") == 0) {
		ApntIns *obj = get_instance<ApntIns>(desc);

		if (!obj) {
			PX4_ERR("not running");
			return 1;
		}

		obj->requestReset();
		return 0;
	}

	return print_usage("unknown command");
}

void ApntIns::updateConfig()
{
	Config c;
	c.sig_a = _param_sig_a.get();
	c.sig_g = _param_sig_g.get();
	c.sig_bg = _param_sig_bg.get();
	c.sig_ba = _param_sig_ba.get();
	c.q_drift = _param_q_drift.get();
	c.q_baro = _param_q_baro.get();
	c.q_clock = _param_q_clk.get();
	c.sig_rr = _param_rr_sig.get();
	c.gate_rr = _param_rr_gate.get();
	c.sig_pr[0] = _param_pr_sig0.get();
	c.sig_pr[1] = _param_pr_sig1.get();
	c.sig_pr[2] = _param_pr_sig2.get();
	c.sig_pr[3] = _param_pr_sig3.get();
	c.gate_pr = _param_pr_gate.get();
	c.sig_baro = _param_baro_sig.get();
	_core.setConfig(c);
}

void ApntIns::releaseImu()
{
	if (_imu_idx >= 0) {
		_imu_subs[_imu_idx].unregisterCallback();
		_imu_idx = -1;
	}
}

bool ApntIns::selectImu()
{
	sensor_selection_s sel;

	if (!_sensor_selection_sub.copy(&sel) || sel.accel_device_id == 0 || sel.gyro_device_id == 0) {
		return false;
	}

	for (int i = 0; i < MAX_IMU; i++) {
		vehicle_imu_s imu;

		if (_imu_probe[i].copy(&imu) && imu.accel_device_id == sel.accel_device_id && imu.gyro_device_id == sel.gyro_device_id) {
			if (!_imu_subs[i].registerCallback()) {
				return false;
			}

			_imu_idx = i;
			_accel_device_id = sel.accel_device_id;
			_gyro_device_id = sel.gyro_device_id;
			return true;
		}
	}

	return false;
}

void ApntIns::Run()
{
	if (should_exit()) {
		ScheduleClear();
		releaseImu();
		exit_and_cleanup(desc);
		return;
	}

	if (_parameter_update_sub.updated()) {
		parameter_update_s pupdate;
		_parameter_update_sub.copy(&pupdate);
		updateParams();
		updateConfig();
	}

	// follow the IMU EKF2 uses; a switch changes the bias, so start over
	if (_imu_idx >= 0 && _sensor_selection_sub.updated()) {
		sensor_selection_s sel;

		if (_sensor_selection_sub.copy(&sel) && (sel.accel_device_id != _accel_device_id || sel.gyro_device_id != _gyro_device_id)) {
			releaseImu();
			_initialized = false;
		}
	}

	if (_imu_idx < 0 && !selectImu()) {
		ScheduleDelayed(100_ms);
		return;
	}

	vehicle_imu_s imu;

	while (_imu_subs[_imu_idx].update(&imu)) {
		processImu(imu);
	}
}

bool ApntIns::tryInit()
{
	const hrt_abstime now = hrt_absolute_time();
	vehicle_attitude_s att;
	vehicle_global_position_s gpos;
	vehicle_local_position_s lpos;
	vehicle_air_data_s air;

	if (!_attitude_sub.copy(&att) || !_global_position_sub.copy(&gpos) || !_local_position_sub.copy(&lpos)
	    || !_air_data_sub.copy(&air)) {
		return false;
	}

	if (now - att.timestamp > INIT_INPUT_MAX_AGE || now - gpos.timestamp > INIT_INPUT_MAX_AGE
	    || now - lpos.timestamp > INIT_INPUT_MAX_AGE || now - air.timestamp > INIT_INPUT_MAX_AGE) {
		return false;
	}

	if (!gpos.lat_lon_valid || !gpos.alt_valid || gpos.dead_reckoning || !lpos.v_xy_valid || !lpos.v_z_valid
	    || !PX4_ISFINITE(air.baro_alt_meter) || !PX4_ISFINITE(gpos.alt_ellipsoid)) {
		return false;
	}

	const double lat = math::radians(gpos.lat);
	const double lon = math::radians(gpos.lon);
	const Vec3 pos = geodeticToEcef(lat, lon, static_cast<double>(gpos.alt_ellipsoid));
	const Mat3 R_en = rotNedToEcef(lat, lon);
	const Vec3 v_ned(lpos.vx, lpos.vy, lpos.vz);
	const matrix::Dcmf R_nb_f{matrix::Quatf(att.q)};
	Mat3 R_nb;

	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) { R_nb(i, j) = R_nb_f(i, j); }
	}

	Vec3 bg, ba;
	estimator_sensor_bias_s bias;

	if (_sensor_bias_sub.copy(&bias)) {
		if (bias.gyro_bias_valid && bias.gyro_device_id == _gyro_device_id) {
			bg = Vec3(bias.gyro_bias[0], bias.gyro_bias[1], bias.gyro_bias[2]);
		}

		if (bias.accel_bias_valid && bias.accel_device_id == _accel_device_id) {
			ba = Vec3(bias.accel_bias[0], bias.accel_bias[1], bias.accel_bias[2]);
		}
	}

	// baro bias absorbs the MSL-to-ellipsoid offset and any baro error
	_core.init(pos, R_en * v_ned, R_en * R_nb, bg, ba, _param_d0.get(), static_cast<double>(air.baro_alt_meter) - gpos.alt_ellipsoid);
	_initialized = true;
	_last_aiding = 0;
	_latency_floor_valid = false;
	_n_resets++;
	return true;
}

void ApntIns::processImu(const vehicle_imu_s &imu)
{
	if (_reset_requested || (_initialized && !_core.healthy())) {
		_initialized = false;
		_reset_requested = false;
	}

	if (!_initialized && !tryInit()) {
		return;
	}

	const double dt = imu.delta_angle_dt * 1e-6;
	_core.propagate(Vec3(imu.delta_angle[0], imu.delta_angle[1], imu.delta_angle[2]),
			Vec3(imu.delta_velocity[0], imu.delta_velocity[1], imu.delta_velocity[2]), dt);
	_last_imu_sample = imu.timestamp_sample;

	const hrt_abstime now = hrt_absolute_time();
	iridium_apnt_svi_s svi;

	while (_svi_sub.update(&svi)) {
		handleSvi(svi, now);
	}

	handleBaro(now);

	if (imu.timestamp_sample - _last_publish >= STATE_PUBLISH_INTERVAL) {
		publishState(imu.timestamp_sample);
		_last_publish = imu.timestamp_sample;
	}
}

void ApntIns::handleSvi(const iridium_apnt_svi_s &svi, hrt_abstime now)
{
	// state 1 and 2 are initializing and pending; 0 (n/a) is what the receiver logs showed for every usable burst
	const bool usable = svi.sv_id >= 1 && svi.sv_id <= 66 && svi.state != 1 && svi.state != 2 && svi.time_of_validity_us != 0
			    && PX4_ISFINITE(svi.pseudorange_rate) && std::isfinite(svi.pseudorange)
			    && std::isfinite(svi.sv_position_ecef[0]) && std::isfinite(svi.sv_position_ecef[1])
			    && std::isfinite(svi.sv_position_ecef[2]) && PX4_ISFINITE(svi.sv_velocity_ecef[0])
			    && PX4_ISFINITE(svi.sv_velocity_ecef[1]) && PX4_ISFINITE(svi.sv_velocity_ecef[2]);

	if (!usable) {
		_n_dropped++;
		return;
	}

	// The time of validity is GPS time and the FMU clock has no known relation to it. The smallest observed
	// (reception - validity) is taken as the minimum latency; anything above it is delay. The floor creeps up
	// slowly so it follows clock drift and recovers after an unusually fast sample.
	const double lat_us = static_cast<double>(svi.timestamp) - static_cast<double>(svi.time_of_validity_us);

	if (!_latency_floor_valid) {
		_latency_floor_us = lat_us;
		_latency_floor_valid = true;

	} else {
		_latency_floor_us += static_cast<double>(svi.timestamp - _latency_floor_time) * LATENCY_FLOOR_CREEP;
		_latency_floor_us = math::min(_latency_floor_us, lat_us);
	}

	_latency_floor_time = svi.timestamp;

	const float queue_age = static_cast<float>(now - svi.timestamp) * 1e-6f;
	const float delay = static_cast<float>((lat_us - _latency_floor_us) * 1e-6) + _param_dly_min.get() + queue_age;

	if (delay > _param_dly_max.get()) {
		_n_dropped++;
		return;
	}

	_last_delay = delay;
	const Vec3 sv_pos(svi.sv_position_ecef[0], svi.sv_position_ecef[1], svi.sv_position_ecef[2]);
	const Vec3 sv_vel(svi.sv_velocity_ecef[0], svi.sv_velocity_ecef[1], svi.sv_velocity_ecef[2]);
	const float cn0 = PX4_ISFINITE(svi.cn0) ? svi.cn0 : 0.f;

	UpdateResult res = _core.updateRangeRate(sv_pos, sv_vel, static_cast<double>(svi.pseudorange_rate), cn0, delay);
	publishAid(res, apnt_ins_aid_source_s::SOURCE_RANGE_RATE, svi.sv_id, delay, _last_imu_sample);

	if (res.fused) { _n_rr_fused++; _last_aiding = now; }

	if (res.rejected) { _n_rr_rejected++; }

	res = _core.updatePseudorange(sv_pos, svi.pseudorange, cn0, delay);

	if (!res.skipped) {
		publishAid(res, apnt_ins_aid_source_s::SOURCE_PSEUDORANGE, svi.sv_id, delay, _last_imu_sample);

		if (res.fused) { _n_pr_fused++; _last_aiding = now; }

		if (res.rejected) { _n_pr_rejected++; }
	}
}

void ApntIns::handleBaro(hrt_abstime now)
{
	vehicle_air_data_s air;

	if (!_air_data_sub.update(&air) || now - _last_baro < BARO_INTERVAL || !PX4_ISFINITE(air.baro_alt_meter)) {
		return;
	}

	_last_baro = now;
	const UpdateResult res = _core.updateBaro(static_cast<double>(air.baro_alt_meter));
	publishAid(res, apnt_ins_aid_source_s::SOURCE_BARO, 0, 0.f, _last_imu_sample);
}

void ApntIns::publishAid(const UpdateResult &res, uint8_t source, int32_t sv_id, float delay, hrt_abstime ts_sample)
{
	apnt_ins_aid_source_s m{};
	m.timestamp = hrt_absolute_time();
	m.timestamp_sample = ts_sample;
	m.source = source;
	m.sv_id = sv_id;
	m.delay = delay > _core.config().min_delay ? delay : 0.f;
	m.innovation = res.innovation;
	m.innovation_variance = res.innovation_variance;
	m.observation_variance = res.variance_used;
	m.test_ratio = res.test_ratio;
	m.fused = res.fused;
	m.rejected = res.rejected;
	_aid_pub.publish(m);
}

void ApntIns::publishState(hrt_abstime ts_sample)
{
	apnt_ins_state_s s{};
	s.timestamp = hrt_absolute_time();
	s.timestamp_sample = ts_sample;

	const Vec3 &p = _core.position();
	double lat, lon, h;
	ecefToGeodetic(p, lat, lon, h);
	const Mat3 R_en = rotNedToEcef(lat, lon);
	const Vec3 v_ned = R_en.T() * _core.velocity();
	const Mat3 R_nb = R_en.T() * _core.rotation();
	matrix::Dcmf R_nb_f;

	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) { R_nb_f(i, j) = static_cast<float>(R_nb(i, j)); }
	}

	const matrix::Quatf q{R_nb_f};
	q.copyTo(s.q);

	s.time_since_aiding = _last_aiding != 0 ? static_cast<float>(s.timestamp - _last_aiding) * 1e-6f : -1.f;
	s.aided = _last_aiding != 0 && (s.timestamp - _last_aiding) < AIDED_TIMEOUT;
	s.valid = _initialized && _core.healthy() && s.aided;

	for (int i = 0; i < 3; i++) {
		s.position_ecef[i] = p(i);
		s.velocity_ecef[i] = static_cast<float>(_core.velocity()(i));
		s.velocity_ned[i] = static_cast<float>(v_ned(i));
		s.gyro_bias[i] = static_cast<float>(_core.gyroBias()(i));
		s.accel_bias[i] = static_cast<float>(_core.accelBias()(i));
		s.position_std[i] = _core.sigma(IDX_P + i);
		s.velocity_std[i] = _core.sigma(IDX_V + i);
		s.attitude_std[i] = _core.sigma(IDX_TH + i);
	}

	s.latitude_deg = math::degrees(lat);
	s.longitude_deg = math::degrees(lon);
	s.altitude_ellipsoid = static_cast<float>(h);
	s.clock_drift = static_cast<float>(_core.clockDrift());
	s.clock_bias = _core.clockBias();
	s.baro_bias = static_cast<float>(_core.baroBias());
	s.clock_drift_std = _core.sigma(IDX_D);
	s.clock_bias_std = _core.sigma(IDX_CB);
	s.delay_estimate = _last_delay;
	s.n_rr_fused = _n_rr_fused;
	s.n_rr_rejected = _n_rr_rejected;
	s.n_pr_fused = _n_pr_fused;
	s.n_pr_rejected = _n_pr_rejected;
	s.n_dropped = _n_dropped;
	s.n_resets = _n_resets;
	_state_pub.publish(s);
}

int ApntIns::print_status()
{
	PX4_INFO("IMU instance %d, initialized %d, healthy %d", _imu_idx, _initialized, _initialized && _core.healthy());

	if (_initialized) {
		double lat, lon, h;
		ecefToGeodetic(_core.position(), lat, lon, h);
		PX4_INFO("lat %.6f lon %.6f alt(ellipsoid) %.1f m", math::degrees(lat), math::degrees(lon), h);
		PX4_INFO("sigma: pos %.1f m, vel %.2f m/s, clock drift %.2f m/s (%.2f)", (double)_core.sigma(IDX_P),
			 (double)_core.sigma(IDX_V), _core.clockDrift(), (double)_core.sigma(IDX_D));
	}

	PX4_INFO("rr fused %" PRIu32 " rejected %" PRIu32 ", pr fused %" PRIu32 " rejected %" PRIu32 ", dropped %" PRIu32
		 ", inits %" PRIu32 ", last delay %.3f s", _n_rr_fused, _n_rr_rejected, _n_pr_fused, _n_pr_rejected, _n_dropped, _n_resets,
		 (double)_last_delay);
	return 0;
}

int ApntIns::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
ECEF INS error-state EKF (18 states) aided by Iridium APNT range rate and pseudorange and by baro height. Runs next to
EKF2 and is not used by any controller. It is initialized from EKF2 (position, velocity, attitude, sensor bias) and
then runs on the same IMU without GNSS.

Delayed Iridium measurements are fused with a no-buffer forward approximation: the state is back-propagated over the
measured delay, the innovation is formed there, and the update is mapped to the current state with the first-order
transition and a noise term for the process noise over the delay.

Publishes apnt_ins_state and apnt_ins_aid_source.
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("apnt_ins", "estimator");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_COMMAND_DESCR("reset", "Re-initialize from EKF2");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
	return 0;
}

extern "C" __EXPORT int apnt_ins_main(int argc, char *argv[])
{
	return ModuleBase::main(ApntIns::desc, argc, argv);
}
