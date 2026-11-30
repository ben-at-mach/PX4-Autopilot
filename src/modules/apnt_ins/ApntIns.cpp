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
#include <lib/world_magnetic_model/geo_mag_declination.h>
#include <px4_platform_common/getopt.h>
#include <matrix/math.hpp>

using namespace apnt_ins;

ModuleBase::Descriptor ApntIns::desc{task_spawn, custom_command, print_usage};

ApntIns::ApntIns() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::lp_default),
	_gnss(new apnt_ins::gnss::Aiding())
{
	updateConfig();
	_state_pub.advertise();
	_aid_pub.advertise();
	_nav_pub.advertise();
	_odom_pub.advertise();
	_lpos_pub.advertise();
	_gpos_pub.advertise();
	_att_pub.advertise();
}

ApntIns::~ApntIns()
{
	releaseImu();
	delete _gnss;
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

	if (argc >= 1 && strcmp(argv[0], "init") == 0) {
		ApntIns *obj = get_instance<ApntIns>(desc);

		if (!obj) {
			PX4_ERR("not running");
			return 1;
		}

		ManualInit m;
		bool has_lat = false, has_lon = false, has_alt = false;
		int nvel = 0;
		int myoptind = 1;
		int ch;
		const char *myoptarg = nullptr;

		while ((ch = px4_getopt(argc, argv, "l:o:a:y:n:e:d:", &myoptind, &myoptarg)) != EOF) {
			const double val = strtod(myoptarg, nullptr);

			switch (ch) {
			case 'l': m.lat = val; has_lat = true; break;

			case 'o': m.lon = val; has_lon = true; break;

			case 'a': m.alt = val; has_alt = true; break;

			case 'y': m.heading = val; m.hdg = true; break;

			case 'n': m.vned[0] = val; nvel |= 1; break;

			case 'e': m.vned[1] = val; nvel |= 2; break;

			case 'd': m.vned[2] = val; nvel |= 4; break;

			default: return print_usage("unknown option");
			}
		}

		if ((has_lat || has_lon || has_alt) && !(has_lat && has_lon && has_alt)) {
			return print_usage("-l, -o and -a go together");
		}

		if (has_lat && (fabs(m.lat) > 90.0 || fabs(m.lon) > 180.0)) {
			return print_usage("latitude or longitude out of range");
		}

		if (nvel != 0 && nvel != 7) {
			return print_usage("-n, -e and -d go together");
		}

		m.pos = has_lat;
		m.vel = nvel == 7;
		obj->requestInit(m);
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
	c.gpr_a = _param_gpr_sig.get();
	c.gdop_a = _param_gdop_sig.get();
	c.gcp_a = _param_gcp_sig.get();
	c.gate_gpr = c.gate_gdop = c.gate_gcp = _param_gnss_gate.get();
	_core.setConfig(c);

	OutputConfig oc;
	oc.tau_pos = _param_out_tau_p.get();
	oc.tau_vel = _param_out_tau_v.get();
	oc.tau_att = _param_out_tau_a.get();
	oc.slew_pos = _param_out_slw_p.get();
	oc.slew_vel = _param_out_slw_v.get();
	oc.slew_att = _param_out_slw_a.get();
	_out.setConfig(oc);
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

	// Ephemerides are collected even before the filter is initialized
	if (_param_gnss_en.get() > 0) {
		if (_obs_sub.updated()) {
			_obs_sub.copy(&_obs);
			_gnss_week = _obs.gps_week;
			_obs_pending = true;
		}

		sensor_gnss_nav_bits_s bits;

		while (_nav_bits_sub.update(&bits)) {
			handleNavBits(bits);
		}
	}

	vehicle_imu_s imu;

	while (_imu_subs[_imu_idx].update(&imu)) {
		processImu(imu);
	}
}

bool ApntIns::initWait(const char *reason)
{
	const hrt_abstime now = hrt_absolute_time();

	if (reason != _init_wait || now - _last_init_msg > 10_s) {
		PX4_INFO("waiting to initialize: %s", reason);
		_last_init_msg = now;
	}

	_init_wait = reason;
	return false;
}

bool ApntIns::tryInit()
{
	const hrt_abstime now = hrt_absolute_time();
	vehicle_air_data_s air;

	if (!_air_data_sub.copy(&air) || now - air.timestamp > INIT_INPUT_MAX_AGE || !PX4_ISFINITE(air.baro_alt_meter)) {
		return initWait("baro");
	}

	const int pos_src = _manual.pos ? INIT_MANUAL : (_param_init_pos.get() == 1 ? INIT_SECONDARY : INIT_EKF2);
	const int att_src = _manual.hdg ? INIT_MANUAL : (_param_init_hdg.get() == 1 ? INIT_SECONDARY : INIT_EKF2);

	vehicle_attitude_s att;
	vehicle_global_position_s gpos;
	vehicle_local_position_s lpos;
	const bool have_att = _attitude_sub.copy(&att) && now - att.timestamp <= INIT_INPUT_MAX_AGE;
	const bool have_gpos = _global_position_sub.copy(&gpos) && now - gpos.timestamp <= INIT_INPUT_MAX_AGE && gpos.lat_lon_valid
			       && gpos.alt_valid && !gpos.dead_reckoning && PX4_ISFINITE(gpos.alt_ellipsoid);
	const bool have_lpos = _local_position_sub.copy(&lpos) && now - lpos.timestamp <= INIT_INPUT_MAX_AGE && lpos.v_xy_valid
			       && lpos.v_z_valid;

	// position
	double lat_deg = 0.0, lon_deg = 0.0, alt = 0.0;
	float sig_p = _core.config().p0;
	int pos_used = pos_src;
	hrt_abstime pos_time = now;
	iridium_apnt_position_s ipos{};

	if (pos_src == INIT_MANUAL) {
		lat_deg = _manual.lat; lon_deg = _manual.lon; alt = _manual.alt;
		sig_p = math::max(sig_p, _param_init_psig.get());

	} else if (pos_src == INIT_SECONDARY) {
		const bool ok = _apnt_pos_sub.copy(&ipos) && now - ipos.timestamp <= INIT_APNT_MAX_AGE && ipos.gps_time_us != 0
				&& std::isfinite(ipos.latitude) && std::isfinite(ipos.longitude) && std::isfinite(ipos.altitude_ellipsoid)
				&& ipos.pfom >= 1 && ipos.pfom <= _param_init_pfom.get();

		if (!ok) { return initWait("Iridium position"); }

		lat_deg = ipos.latitude; lon_deg = ipos.longitude; alt = ipos.altitude_ellipsoid;
		pos_time = ipos.timestamp;
		float v = 0.f;

		for (int i : {0, 4, 8}) { if (PX4_ISFINITE(ipos.covariance[i])) { v = math::max(v, ipos.covariance[i]); } }

		sig_p = math::max(sig_p, sqrtf(v));

	} else {
		if (!have_gpos) { return initWait("EKF2 position"); }

		lat_deg = gpos.lat; lon_deg = gpos.lon; alt = gpos.alt_ellipsoid;
	}

	const double lat = math::radians(lat_deg);
	const double lon = math::radians(lon_deg);
	const Mat3 R_en = rotNedToEcef(lat, lon);

	// velocity in NED
	Vec3 v_ned;
	float sig_v = _core.config().v0;
	const Aligner::Status align = _align.status(_param_init_t.get());
	iridium_apnt_velocity_s ivel{};

	if (_manual.vel) {
		v_ned = Vec3(_manual.vned[0], _manual.vned[1], _manual.vned[2]);

	} else if (pos_src == INIT_SECONDARY && _apnt_vel_sub.copy(&ivel) && now - ivel.timestamp <= INIT_APNT_MAX_AGE
		   && ivel.state == iridium_apnt_velocity_s::STATE_USABLE && PX4_ISFINITE(ivel.velocity_enu[0])
		   && PX4_ISFINITE(ivel.velocity_enu[1]) && PX4_ISFINITE(ivel.velocity_enu[2])) {
		v_ned = Vec3(ivel.velocity_enu[1], ivel.velocity_enu[0], -ivel.velocity_enu[2]);
		float v = 0.f;

		for (int i : {0, 4, 8}) { if (PX4_ISFINITE(ivel.covariance[i])) { v = math::max(v, ivel.covariance[i]); } }

		sig_v = math::max(sig_v, sqrtf(v));

	} else if (have_lpos) {
		v_ned = Vec3(lpos.vx, lpos.vy, lpos.vz);

	} else if (align == Aligner::Status::Ready) {
		v_ned = Vec3(); // at rest was verified by the alignment window

	} else {
		return initWait("velocity (no source, vehicle not verified at rest)");
	}

	// attitude, gyro and accel bias
	Mat3 R_nb;
	Vec3 bg, ba;
	float sig_att = _core.config().att0;

	if (att_src == INIT_EKF2) {
		if (!have_att) { return initWait("EKF2 attitude"); }

		const matrix::Dcmf R_nb_f{matrix::Quatf(att.q)};

		for (int i = 0; i < 3; i++) {
			for (int j = 0; j < 3; j++) { R_nb(i, j) = R_nb_f(i, j); }
		}

		estimator_sensor_bias_s bias;

		if (_sensor_bias_sub.copy(&bias)) {
			if (bias.gyro_bias_valid && bias.gyro_device_id == _gyro_device_id) {
				bg = Vec3(bias.gyro_bias[0], bias.gyro_bias[1], bias.gyro_bias[2]);
			}

			if (bias.accel_bias_valid && bias.accel_device_id == _accel_device_id) {
				ba = Vec3(bias.accel_bias[0], bias.accel_bias[1], bias.accel_bias[2]);
			}
		}

	} else {
		if (align == Aligner::Status::Collecting) { return initWait("alignment (hold still)"); }

		if (align == Aligner::Status::NotStationary) {
			_align.reset();
			return initWait("vehicle moved during alignment");
		}

		double roll, pitch, yaw;
		_align.rollPitch(roll, pitch);

		if (att_src == INIT_MANUAL) {
			yaw = math::radians(_manual.heading);

		} else {
			const Vec3 m = _align.meanMag();
			const float expected = get_mag_strength_gauss(lat_deg, lon_deg);

			if (_align.magSamples() < 10 || !(expected > 0.f) || fabs(m.norm() - expected) > MAG_STRENGTH_TOL * expected) {
				_align.reset();
				return initWait("magnetometer (no data or field strength off)");
			}

			yaw = _align.magneticHeading(roll, pitch) + math::radians(get_mag_declination_degrees(lat_deg, lon_deg));
		}

		R_nb = rotFromEuler(roll, pitch, yaw);
		bg = _align.gyroBias(R_en * R_nb);
		sig_att = math::max(sig_att, math::radians(_param_init_hsig.get()));
	}

	Vec3 pos = geodeticToEcef(lat, lon, alt);
	const Vec3 v_ecef = R_en * v_ned;
	pos = pos + v_ecef * (static_cast<double>(now - pos_time) * 1e-6); // the position fix is that old

	// baro bias absorbs the MSL-to-ellipsoid offset and any baro error
	_core.init(pos, v_ecef, R_en * R_nb, bg, ba, _param_d0.get(), static_cast<double>(air.baro_alt_meter) - alt, sig_p, sig_v,
		   sig_att);

	// the local origin follows EKF2 when it has one, so local outputs are interchangeable with vehicle_local_position
	_msl_offset = have_gpos ? static_cast<double>(gpos.alt_ellipsoid) - static_cast<double>(gpos.alt)
		      : alt - static_cast<double>(air.baro_alt_meter);
	const bool ref_ok = have_gpos && have_lpos && lpos.xy_global && lpos.z_global && std::isfinite(lpos.ref_lat)
			    && std::isfinite(lpos.ref_lon);
	const double ref_lat = ref_ok ? lpos.ref_lat : lat_deg;
	const double ref_lon = ref_ok ? lpos.ref_lon : lon_deg;
	const double ref_h = ref_ok ? static_cast<double>(gpos.alt_ellipsoid) + static_cast<double>(lpos.z) : alt;
	_ltp.setOrigin(math::radians(ref_lat), math::radians(ref_lon), ref_h);
	_ref_timestamp = ref_ok ? lpos.ref_timestamp : now;
	_map.initReference(ref_lat, ref_lon, _ref_timestamp);
	_out.reset(_core);

	_init_pos_used = static_cast<uint8_t>(pos_used);
	_init_att_used = static_cast<uint8_t>(att_src);
	PX4_INFO("initialized: position %s, attitude %s, lat %.6f lon %.6f alt %.1f m, speed %.1f m/s, heading %.1f deg",
		 pos_used == INIT_MANUAL ? "manual" : pos_used == INIT_SECONDARY ? "Iridium" : "EKF2",
		 att_src == INIT_MANUAL ? "manual heading" : att_src == INIT_SECONDARY ? "mag heading" : "EKF2", lat_deg, lon_deg, alt,
		 (double)v_ned.norm(), (double)math::degrees(matrix::Eulerf(toQuatf(R_nb)).psi()));

	_manual = ManualInit();
	_align.reset();
	_init_wait = nullptr;
	_initialized = true;
	_last_aiding = 0;
	_latency_floor_valid = false;
	_gnss->reset();
	_n_resets++;
	return true;
}
void ApntIns::processImu(const vehicle_imu_s &imu)
{
	if (_manual_pending.load()) {
		_manual = _manual_req;
		_manual_pending.store(false);
		_initialized = false;
		_align.reset();
	}

	if (_reset_requested || (_initialized && !_core.healthy())) {
		_initialized = false;
		_reset_requested = false;
		_manual = ManualInit();
		_align.reset();
	}

	if (!_initialized) {
		// stationary alignment data for initialization without EKF2 attitude or velocity
		_align.addImu(Vec3(imu.delta_angle[0], imu.delta_angle[1], imu.delta_angle[2]),
			      Vec3(imu.delta_velocity[0], imu.delta_velocity[1], imu.delta_velocity[2]), imu.delta_angle_dt * 1e-6);
		vehicle_magnetometer_s mag;

		while (_mag_sub.update(&mag)) {
			if (PX4_ISFINITE(mag.magnetometer_ga[0]) && PX4_ISFINITE(mag.magnetometer_ga[1]) && PX4_ISFINITE(mag.magnetometer_ga[2])) {
				_align.addMag(Vec3(mag.magnetometer_ga[0], mag.magnetometer_ga[1], mag.magnetometer_ga[2]));
			}
		}

		// keep the window recent: restart it on motion and when it has grown stale
		const float win = _param_init_t.get();

		if (_align.status(win) == Aligner::Status::NotStationary || _align.duration() > 3.0 * win) {
			_align.reset();
		}

		if (!tryInit()) {
			return;
		}
	}

	const double dt = imu.delta_angle_dt * 1e-6;
	_core.propagate(Vec3(imu.delta_angle[0], imu.delta_angle[1], imu.delta_angle[2]),
			Vec3(imu.delta_velocity[0], imu.delta_velocity[1], imu.delta_velocity[2]), dt);
	_out.step(_core, Vec3(imu.delta_angle[0], imu.delta_angle[1], imu.delta_angle[2]),
		  Vec3(imu.delta_velocity[0], imu.delta_velocity[1], imu.delta_velocity[2]), dt);
	_last_imu_sample = imu.timestamp_sample;

	const hrt_abstime now = hrt_absolute_time();
	iridium_apnt_svi_s svi;

	while (_svi_sub.update(&svi)) {
		handleSvi(svi, now);
	}

	if (_obs_pending) {
		_obs_pending = false;
		handleGnssObs(_obs, now);
	}

	handleBaro(now);

	// the output predictor is published at the IMU rate unless APNT_OUT_RATE asks for less
	const int32_t out_rate = _param_out_rate.get();

	if (out_rate <= 0 || imu.timestamp_sample - _last_output >= static_cast<hrt_abstime>(1e6 / out_rate)) {
		publishOutputs(imu.timestamp_sample);
		_last_output = imu.timestamp_sample;
	}

	if (imu.timestamp_sample - _last_publish >= STATE_PUBLISH_INTERVAL) {
		publishState(imu.timestamp_sample);
		_last_publish = imu.timestamp_sample;
	}
}

void ApntIns::publishOutputs(hrt_abstime ts_sample)
{
	const hrt_abstime now = hrt_absolute_time();
	const Vec3 &p = _out.position();
	const VcllState v = toVcll(p, _out.velocity(), _out.rotation());
	const matrix::Quatf q_vcll = toQuatf(v.R_nb);
	const matrix::Quatf q_ecef = toQuatf(_out.rotation());
	const matrix::Quatf q_ltp = toQuatf(_ltp.attitude(_out.rotation()));
	const Vec3 p_ltp = _ltp.position(p);
	const Vec3 v_ltp = _ltp.velocity(_out.velocity());
	const Vec3 a_ned = v.R_en.T() * _out.acceleration();

	const bool aided = _last_aiding != 0 && (now - _last_aiding) < AIDED_TIMEOUT;
	const bool valid = _initialized && _core.healthy();
	const float pend = _out.pendingPosition();

	// filter variance rotated into NED (position, velocity) and body (attitude); unapplied correction counts as error
	float var_p[3], var_v[3], var_a[3];
	rotatedVariance(IDX_P, v.R_en, var_p);
	rotatedVariance(IDX_V, v.R_en, var_v);
	rotatedVariance(IDX_TH, _out.rotation(), var_a);
	var_p[0] += pend * pend; var_p[1] += pend * pend; var_p[2] += pend * pend;

	const float eph = sqrtf(math::max(var_p[0], var_p[1]));
	const float epv = sqrtf(var_p[2]);
	const float evh = sqrtf(math::max(var_v[0], var_v[1]));
	const float evv = sqrtf(var_v[2]);

	apnt_ins_nav_s n{};
	n.timestamp = now;
	n.timestamp_sample = ts_sample;
	n.valid = valid;
	n.aided = aided;
	n.reset_counter = static_cast<uint8_t>(_n_resets);

	for (int i = 0; i < 3; i++) {
		n.position_ecef[i] = p(i);
		n.velocity_ecef[i] = static_cast<float>(_out.velocity()(i));
		n.velocity_vcll[i] = static_cast<float>(v.vel_ned(i));
		n.position_ltp[i] = static_cast<float>(p_ltp(i));
		n.velocity_ltp[i] = static_cast<float>(v_ltp(i));
		n.angular_velocity[i] = static_cast<float>(_out.angularVelocity()(i));
		n.acceleration_ecef[i] = static_cast<float>(_out.acceleration()(i));
	}

	q_ecef.copyTo(n.q_ecef);
	q_vcll.copyTo(n.q_vcll);
	q_ltp.copyTo(n.q_ltp);
	n.latitude_deg = math::degrees(v.lat);
	n.longitude_deg = math::degrees(v.lon);
	n.altitude_ellipsoid = static_cast<float>(v.alt);
	n.ltp_origin_latitude_deg = math::degrees(_ltp.lat);
	n.ltp_origin_longitude_deg = math::degrees(_ltp.lon);
	n.ltp_origin_altitude_ellipsoid = static_cast<float>(_ltp.alt);
	n.position_sigma_ecef = sqrtf((_core.sigma(IDX_P) * _core.sigma(IDX_P) + _core.sigma(IDX_P + 1) * _core.sigma(IDX_P + 1)
				       + _core.sigma(IDX_P + 2) * _core.sigma(IDX_P + 2)) / 3.f);
	n.pending_position = pend;
	n.pending_attitude = _out.pendingAttitude();
	_nav_pub.publish(n);

	// PX4-convention outputs: position in the azimuthal-equidistant local frame of EKF2, NED velocity and attitude at the vehicle
	float x = 0.f, y = 0.f;
	_map.project(math::degrees(v.lat), math::degrees(v.lon), x, y);
	const float z = -static_cast<float>(v.alt - _ltp.alt);
	const float heading = matrix::Eulerf(q_vcll).psi();

	vehicle_odometry_s o{};
	o.timestamp = now;
	o.timestamp_sample = ts_sample;
	o.pose_frame = vehicle_odometry_s::POSE_FRAME_NED;
	o.velocity_frame = vehicle_odometry_s::VELOCITY_FRAME_NED;
	o.position[0] = x; o.position[1] = y; o.position[2] = z;
	q_vcll.copyTo(o.q);

	for (int i = 0; i < 3; i++) {
		o.velocity[i] = static_cast<float>(v.vel_ned(i));
		o.angular_velocity[i] = static_cast<float>(_out.angularVelocity()(i));
		o.position_variance[i] = var_p[i];
		o.velocity_variance[i] = var_v[i];
		o.orientation_variance[i] = var_a[i] + _out.pendingAttitude() * _out.pendingAttitude();
	}

	o.reset_counter = static_cast<uint8_t>(_n_resets);
	_odom_pub.publish(o);

	vehicle_attitude_s a{};
	a.timestamp = now;
	a.timestamp_sample = ts_sample;
	q_vcll.copyTo(a.q);
	a.quat_reset_counter = static_cast<uint8_t>(_n_resets);
	_att_pub.publish(a);

	vehicle_local_position_s l{};
	l.timestamp = now;
	l.timestamp_sample = ts_sample;
	l.xy_valid = l.z_valid = l.v_xy_valid = l.v_z_valid = valid;
	l.x = x; l.y = y; l.z = z;
	l.vx = static_cast<float>(v.vel_ned(0)); l.vy = static_cast<float>(v.vel_ned(1)); l.vz = static_cast<float>(v.vel_ned(2));
	l.ax = static_cast<float>(a_ned(0)); l.ay = static_cast<float>(a_ned(1)); l.az = static_cast<float>(a_ned(2));
	l.heading = heading;
	l.heading_var = var_a[2];
	l.unaided_heading = NAN;
	l.xy_global = l.z_global = true;
	l.ref_timestamp = _ref_timestamp;
	l.ref_lat = math::degrees(_ltp.lat);
	l.ref_lon = math::degrees(_ltp.lon);
	l.ref_alt = static_cast<float>(_ltp.alt - _msl_offset);
	l.dist_bottom_valid = false;
	l.eph = eph; l.epv = epv; l.evh = evh; l.evv = evv;
	l.dead_reckoning = valid && !aided;
	l.vxy_max = INFINITY; l.vz_max = INFINITY; l.hagl_min = INFINITY; l.hagl_max_z = INFINITY; l.hagl_max_xy = INFINITY;
	l.xy_reset_counter = l.z_reset_counter = l.vxy_reset_counter = l.vz_reset_counter = l.heading_reset_counter =
			static_cast<uint8_t>(_n_resets);
	_lpos_pub.publish(l);

	vehicle_global_position_s g{};
	g.timestamp = now;
	g.timestamp_sample = ts_sample;
	g.lat = math::degrees(v.lat);
	g.lon = math::degrees(v.lon);
	g.alt = static_cast<float>(v.alt - _msl_offset);
	g.alt_ellipsoid = static_cast<float>(v.alt);
	g.eph = eph; g.epv = epv;
	g.lat_lon_valid = g.alt_valid = valid;
	g.lat_lon_reset_counter = g.alt_reset_counter = static_cast<uint8_t>(_n_resets);
	g.dead_reckoning = valid && !aided;
	_gpos_pub.publish(g);
}

void ApntIns::rotatedVariance(int idx, const Mat3 &R, float out[3]) const
{
	// diag(R^T P R) for the 3x3 block of the covariance starting at idx
	for (int i = 0; i < 3; i++) {
		double s = 0.0;

		for (int j = 0; j < 3; j++) {
			for (int k = 0; k < 3; k++) {
				s += R(j, i) * static_cast<double>(_core.covariance()(idx + j, idx + k)) * R(k, i);
			}
		}

		out[i] = static_cast<float>(math::max(s, 0.0));
	}
}

matrix::Quatf ApntIns::toQuatf(const Mat3 &R)
{
	matrix::Dcmf D;

	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) { D(i, j) = static_cast<float>(R(i, j)); }
	}

	return matrix::Quatf(D);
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

void ApntIns::handleNavBits(const sensor_gnss_nav_bits_s &bits)
{
	_gnss->ingestNavBits(bits.gnss_id, bits.sig_id, bits.sv_id, bits.words, bits.num_words, _gnss_week);
}

void ApntIns::handleGnssObs(const sensor_gnss_obs_epoch_s &obs, hrt_abstime now)
{
	using namespace apnt_ins::gnss;
	static_assert(FLAG_PSEUDORANGE_VALID == sensor_gnss_obs_epoch_s::FLAG_PSEUDORANGE_VALID
		      && FLAG_CARRIER_PHASE_VALID == sensor_gnss_obs_epoch_s::FLAG_CARRIER_PHASE_VALID
		      && FLAG_DOPPLER_VALID == sensor_gnss_obs_epoch_s::FLAG_DOPPLER_VALID
		      && FLAG_HALF_CYCLE_VALID == sensor_gnss_obs_epoch_s::FLAG_HALF_CYCLE_VALID
		      && FLAG_LOSS_OF_LOCK == sensor_gnss_obs_epoch_s::FLAG_LOSS_OF_LOCK, "flag bits differ from the message");
	static_assert(MAX_EPOCH_OBS == sensor_gnss_obs_epoch_s::MAX_OBS, "observation count differs from the message");

	Settings set;
	set.mode = _param_gnss_en.get();
	set.el_min = math::radians(_param_gnss_elmin.get());
	set.cn0_min = _param_gnss_cnomin.get();

	const hrt_abstime ts = obs.timestamp_sample != 0 ? obs.timestamp_sample : obs.timestamp;
	const float delay = static_cast<float>(now - ts) * 1e-6f + _param_gnss_dly.get();

	if (set.mode <= 0 || delay > _param_dly_max.get()) {
		return;
	}

	Epoch ep;
	ep.week = obs.gps_week;
	ep.tow = obs.tow_s;
	ep.time_is_gps = obs.time_system == sensor_gnss_obs_epoch_s::TIME_SYSTEM_GPS;
	ep.clock_reset = (obs.receiver_status & 0x02) != 0; // u-blox recStat clkReset
	ep.num_obs = obs.num_obs;
	ep.gnss_id = obs.gnss_id;
	ep.sv_id = obs.sv_id;
	ep.sig_id = obs.sig_id;
	ep.pseudorange = obs.pseudorange_m;
	ep.carrier_cycles = obs.carrier_phase_cycles;
	ep.doppler_hz = obs.doppler_hz;
	ep.cno = obs.cno_dbhz;
	ep.carrier_std_cycles = obs.carrier_phase_std_cycles;
	ep.locktime_ms = obs.locktime_ms;
	ep.flags = obs.flags;

	const bool fused = _gnss->update(_core, ep, now, delay, set,
	[&](Source src, int sv, const UpdateResult & res) {
		const uint8_t source = src == Source::Pseudorange ? apnt_ins_aid_source_s::SOURCE_GNSS_PSEUDORANGE
				       : src == Source::Doppler ? apnt_ins_aid_source_s::SOURCE_GNSS_DOPPLER
				       : src == Source::Carrier ? apnt_ins_aid_source_s::SOURCE_GNSS_CARRIER
				       : apnt_ins_aid_source_s::SOURCE_GNSS_DELTA_PHASE;
		publishAid(res, source, sv, delay, _last_imu_sample);
	});

	if (fused) {
		_last_aiding = now;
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
	s.gnss_clock_bias = _core.gnssClockBias();
	s.gnss_clock_drift = static_cast<float>(_core.gnssClockDrift());
	s.gnss_clock_bias_std = _core.sigma(IDX_GCB);
	s.gnss_clock_drift_std = _core.sigma(IDX_GD);

	s.n_gnss_ephemeris = static_cast<uint8_t>(_gnss->healthyEphemerides());

	s.n_gnss_ambiguities = static_cast<uint8_t>(_core.activeSlots());
	const apnt_ins::gnss::Counters &gc = _gnss->counters();
	s.n_gnss_pr_fused = gc.pr_fused;
	s.n_gnss_pr_rejected = gc.pr_rejected;
	s.n_gnss_dop_fused = gc.dop_fused;
	s.n_gnss_dop_rejected = gc.dop_rejected;
	s.n_gnss_cp_fused = gc.cp_fused;
	s.n_gnss_cp_rejected = gc.cp_rejected;
	s.n_gnss_dp_fused = gc.dp_fused;
	s.n_gnss_dp_rejected = gc.dp_rejected;
	s.n_gnss_dropped = gc.dropped;
	s.init_position_source = _init_pos_used;
	s.init_attitude_source = _init_att_used;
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

	PX4_INFO("last init: position %s, attitude %s%s%s", _init_pos_used == INIT_MANUAL ? "manual" : _init_pos_used == INIT_SECONDARY ? "Iridium" : "EKF2",
		 _init_att_used == INIT_MANUAL ? "manual heading" : _init_att_used == INIT_SECONDARY ? "mag heading" : "EKF2",
		 _init_wait ? ", waiting: " : "", _init_wait ? _init_wait : "");
	PX4_INFO("rr fused %" PRIu32 " rejected %" PRIu32 ", pr fused %" PRIu32 " rejected %" PRIu32 ", dropped %" PRIu32
		 ", inits %" PRIu32 ", last delay %.3f s", _n_rr_fused, _n_rr_rejected, _n_pr_fused, _n_pr_rejected, _n_dropped, _n_resets,
		 (double)_last_delay);

	if (_param_gnss_en.get() > 0) {
		const apnt_ins::gnss::Counters &gc = _gnss->counters();
		PX4_INFO("GNSS: ephemerides %d, clock %s, ambiguities %d, pr %" PRIu32 "/%" PRIu32 ", doppler %" PRIu32 "/%" PRIu32
			 ", carrier %" PRIu32 "/%" PRIu32 ", delta phase %" PRIu32 "/%" PRIu32 " (fused/rejected), dropped %" PRIu32,
			 _gnss->healthyEphemerides(), _core.gnssClockSet() ? "set" : "not set", _core.activeSlots(), gc.pr_fused,
			 gc.pr_rejected, gc.dop_fused, gc.dop_rejected, gc.cp_fused, gc.cp_rejected, gc.dp_fused, gc.dp_rejected,
			 gc.dropped);
	}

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
EKF2 and no controller uses its outputs. It is initialized from EKF2 (position, velocity, attitude, sensor bias) and
then runs on the same IMU without GNSS.

Delayed Iridium measurements are fused with a no-buffer forward approximation: the state is back-propagated over the
measured delay, the innovation is formed there, and the update is mapped to the current state with the first-order
transition and a noise term for the process noise over the delay.

The output predictor propagates a second copy of the state with the same IMU increments and tracks it toward the filter
state with time constants and rate limits, so the output has no steps at Iridium updates. It is published at the IMU rate
as apnt_ins_odometry, apnt_ins_local_position, apnt_ins_global_position and apnt_ins_attitude (EKF2 message types) and as
apnt_ins_nav (ECEF, vehicle-carried local level and local tangent plane).

Publishes apnt_ins_state, apnt_ins_aid_source and the outputs above.
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("apnt_ins", "estimator");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_COMMAND_DESCR("reset", "Re-initialize from the sources set by APNT_INIT_POS and APNT_INIT_HDG");
	PRINT_MODULE_USAGE_COMMAND_DESCR("init", "Re-initialize once with values from the command line (vehicle must be at rest for -y)");
	PRINT_MODULE_USAGE_PARAM_FLOAT('l', 0, -90, 90, "Latitude [deg]", true);
	PRINT_MODULE_USAGE_PARAM_FLOAT('o', 0, -180, 180, "Longitude [deg]", true);
	PRINT_MODULE_USAGE_PARAM_FLOAT('a', 0, -1000, 100000, "Altitude above the WGS84 ellipsoid [m]", true);
	PRINT_MODULE_USAGE_PARAM_FLOAT('y', 0, -360, 360, "True heading [deg]", true);
	PRINT_MODULE_USAGE_PARAM_FLOAT('n', 0, -500, 500, "North velocity [m/s] (with -e and -d, default 0)", true);
	PRINT_MODULE_USAGE_PARAM_FLOAT('e', 0, -500, 500, "East velocity [m/s]", true);
	PRINT_MODULE_USAGE_PARAM_FLOAT('d', 0, -500, 500, "Down velocity [m/s]", true);
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
	return 0;
}

extern "C" __EXPORT int apnt_ins_main(int argc, char *argv[])
{
	return ModuleBase::main(ApntIns::desc, argc, argv);
}
