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

#include "apnt_ins_core.hpp"
#include "apnt_ins_gnss.hpp"
#include "apnt_ins_init.hpp"
#include "apnt_ins_output.hpp"

#include <drivers/drv_hrt.h>
#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <lib/geo/geo.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/apnt_ins_aid_source.h>
#include <px4_platform_common/atomic.h>
#include <uORB/topics/apnt_ins_nav.h>
#include <uORB/topics/iridium_apnt_position.h>
#include <uORB/topics/iridium_apnt_velocity.h>
#include <uORB/topics/vehicle_magnetometer.h>
#include <uORB/topics/apnt_ins_state.h>
#include <uORB/topics/vehicle_odometry.h>
#include <uORB/topics/estimator_sensor_bias.h>
#include <uORB/topics/iridium_apnt_svi.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/sensor_gnss_nav_bits.h>
#include <uORB/topics/sensor_gnss_obs_epoch.h>
#include <uORB/topics/sensor_selection.h>
#include <uORB/topics/vehicle_air_data.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_imu.h>
#include <uORB/topics/vehicle_local_position.h>

using namespace time_literals;

class ApntIns : public ModuleBase, public ModuleParams, public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;

	ApntIns();
	~ApntIns() override;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);
	int print_status() override;

	void start() { ScheduleNow(); }
	void requestReset() { _reset_requested = true; }

	struct ManualInit {
		bool pos{false}, vel{false}, hdg{false};
		double lat{0}, lon{0}, alt{0};   // [deg] [deg] [m, ellipsoid]
		double heading{0};               // [deg] true
		double vned[3] {};               // [m/s]
	};

	void requestInit(const ManualInit &m) { _manual_req = m; _manual_pending.store(true); }

private:
	static constexpr int MAX_IMU = 4;
	static constexpr hrt_abstime STATE_PUBLISH_INTERVAL = 100_ms;
	static constexpr hrt_abstime BARO_INTERVAL = 1_s;
	static constexpr hrt_abstime INIT_INPUT_MAX_AGE = 1_s;
	static constexpr hrt_abstime AIDED_TIMEOUT = 10_s;
	static constexpr hrt_abstime INIT_APNT_MAX_AGE = 5_s;
	static constexpr double MAG_STRENGTH_TOL = 0.4;   // allowed fraction of the model field strength
	enum { INIT_EKF2 = 0, INIT_SECONDARY = 1, INIT_MANUAL = 2 };
	// Allowed drift of the GPS-time to FMU-time offset between two latency minima (100 ppm)
	static constexpr double LATENCY_FLOOR_CREEP = 1e-4;

	void Run() override;
	void updateConfig();
	bool selectImu();
	void releaseImu();
	bool tryInit();
	void processImu(const vehicle_imu_s &imu);
	void handleSvi(const iridium_apnt_svi_s &svi, hrt_abstime now);
	void handleNavBits(const sensor_gnss_nav_bits_s &bits);
	void handleGnssObs(const sensor_gnss_obs_epoch_s &obs, hrt_abstime now);
	void handleBaro(hrt_abstime now);
	void publishAid(const apnt_ins::UpdateResult &res, uint8_t source, int32_t sv_id, float delay, hrt_abstime ts_sample);
	void publishState(hrt_abstime ts_sample);
	bool initWait(const char *reason);
	void publishOutputs(hrt_abstime ts_sample);
	void rotatedVariance(int idx, const apnt_ins::Mat3 &R, float out[3]) const;
	static matrix::Quatf toQuatf(const apnt_ins::Mat3 &R);

	apnt_ins::Core _core;
	apnt_ins::Aligner _align;
	ManualInit _manual{};
	ManualInit _manual_req{};
	px4::atomic_bool _manual_pending{false};
	const char *_init_wait{nullptr};
	hrt_abstime _last_init_msg{0};
	uint8_t _init_pos_used{0};
	uint8_t _init_att_used{0};
	apnt_ins::OutputPredictor _out;
	apnt_ins::Ltp _ltp;
	MapProjection _map;
	hrt_abstime _ref_timestamp{0};
	double _msl_offset{0.0};      // ellipsoid height minus AMSL height at init [m]
	hrt_abstime _last_output{0};

	uORB::Subscription _imu_probe[MAX_IMU] {{ORB_ID(vehicle_imu), 0}, {ORB_ID(vehicle_imu), 1}, {ORB_ID(vehicle_imu), 2}, {ORB_ID(vehicle_imu), 3}};
	uORB::SubscriptionCallbackWorkItem _imu_subs[MAX_IMU] {
		{this, ORB_ID(vehicle_imu), 0}, {this, ORB_ID(vehicle_imu), 1}, {this, ORB_ID(vehicle_imu), 2}, {this, ORB_ID(vehicle_imu), 3}};
	uORB::Subscription _sensor_selection_sub{ORB_ID(sensor_selection)};
	uORB::Subscription _parameter_update_sub{ORB_ID(parameter_update)};
	uORB::Subscription _svi_sub{ORB_ID(iridium_apnt_svi)};
	uORB::Subscription _obs_sub{ORB_ID(sensor_gnss_obs_epoch), 0};
	uORB::Subscription _nav_bits_sub{ORB_ID(sensor_gnss_nav_bits), 0};
	uORB::Subscription _air_data_sub{ORB_ID(vehicle_air_data)};
	uORB::Subscription _attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _global_position_sub{ORB_ID(vehicle_global_position)};
	uORB::Subscription _local_position_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _sensor_bias_sub{ORB_ID(estimator_sensor_bias)};
	uORB::Subscription _apnt_pos_sub{ORB_ID(iridium_apnt_position)};
	uORB::Subscription _apnt_vel_sub{ORB_ID(iridium_apnt_velocity)};
	uORB::Subscription _mag_sub{ORB_ID(vehicle_magnetometer)};

	uORB::Publication<apnt_ins_state_s> _state_pub{ORB_ID(apnt_ins_state)};
	uORB::Publication<apnt_ins_aid_source_s> _aid_pub{ORB_ID(apnt_ins_aid_source)};
	uORB::Publication<apnt_ins_nav_s> _nav_pub{ORB_ID(apnt_ins_nav)};
	uORB::Publication<vehicle_odometry_s> _odom_pub{ORB_ID(apnt_ins_odometry)};
	uORB::Publication<vehicle_local_position_s> _lpos_pub{ORB_ID(apnt_ins_local_position)};
	uORB::Publication<vehicle_global_position_s> _gpos_pub{ORB_ID(apnt_ins_global_position)};
	uORB::Publication<vehicle_attitude_s> _att_pub{ORB_ID(apnt_ins_attitude)};

	int _imu_idx{-1};
	uint32_t _accel_device_id{0};
	uint32_t _gyro_device_id{0};

	bool _initialized{false};
	bool _reset_requested{false};
	hrt_abstime _last_publish{0};
	hrt_abstime _last_baro{0};
	hrt_abstime _last_aiding{0};
	hrt_abstime _last_imu_sample{0};
	float _last_delay{0.f};

	// latency floor tracker for the GPS time to FMU time mapping
	bool _latency_floor_valid{false};
	double _latency_floor_us{0.0};
	hrt_abstime _latency_floor_time{0};

	uint32_t _n_rr_fused{0}, _n_rr_rejected{0}, _n_pr_fused{0}, _n_pr_rejected{0}, _n_dropped{0}, _n_resets{0};

	// GNSS observables (GPS L1 C/A). The state is large, so it lives on the heap with the module object.
	apnt_ins::gnss::Aiding *_gnss{nullptr};
	sensor_gnss_obs_epoch_s _obs{};
	bool _obs_pending{false};
	int _gnss_week{0};

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::APNT_SIG_A>) _param_sig_a,
		(ParamFloat<px4::params::APNT_SIG_G>) _param_sig_g,
		(ParamFloat<px4::params::APNT_SIG_BG>) _param_sig_bg,
		(ParamFloat<px4::params::APNT_SIG_BA>) _param_sig_ba,
		(ParamFloat<px4::params::APNT_Q_DRIFT>) _param_q_drift,
		(ParamFloat<px4::params::APNT_Q_BARO>) _param_q_baro,
		(ParamFloat<px4::params::APNT_Q_CLK>) _param_q_clk,
		(ParamFloat<px4::params::APNT_RR_SIG>) _param_rr_sig,
		(ParamFloat<px4::params::APNT_RR_GATE>) _param_rr_gate,
		(ParamFloat<px4::params::APNT_PR_SIG0>) _param_pr_sig0,
		(ParamFloat<px4::params::APNT_PR_SIG1>) _param_pr_sig1,
		(ParamFloat<px4::params::APNT_PR_SIG2>) _param_pr_sig2,
		(ParamFloat<px4::params::APNT_PR_SIG3>) _param_pr_sig3,
		(ParamFloat<px4::params::APNT_PR_GATE>) _param_pr_gate,
		(ParamFloat<px4::params::APNT_BARO_SIG>) _param_baro_sig,
		(ParamFloat<px4::params::APNT_D0>) _param_d0,
		(ParamFloat<px4::params::APNT_DLY_MIN>) _param_dly_min,
		(ParamFloat<px4::params::APNT_DLY_MAX>) _param_dly_max,
		(ParamInt<px4::params::APNT_INIT_POS>) _param_init_pos,
		(ParamInt<px4::params::APNT_INIT_HDG>) _param_init_hdg,
		(ParamInt<px4::params::APNT_INIT_PFOM>) _param_init_pfom,
		(ParamFloat<px4::params::APNT_INIT_T>) _param_init_t,
		(ParamFloat<px4::params::APNT_INIT_PSIG>) _param_init_psig,
		(ParamFloat<px4::params::APNT_INIT_HSIG>) _param_init_hsig,
		(ParamInt<px4::params::APNT_OUT_RATE>) _param_out_rate,
		(ParamFloat<px4::params::APNT_OUT_TAU_P>) _param_out_tau_p,
		(ParamFloat<px4::params::APNT_OUT_TAU_V>) _param_out_tau_v,
		(ParamFloat<px4::params::APNT_OUT_TAU_A>) _param_out_tau_a,
		(ParamFloat<px4::params::APNT_OUT_SLW_P>) _param_out_slw_p,
		(ParamFloat<px4::params::APNT_OUT_SLW_V>) _param_out_slw_v,
		(ParamFloat<px4::params::APNT_OUT_SLW_A>) _param_out_slw_a,
		(ParamInt<px4::params::APNT_GNSS_EN>) _param_gnss_en,
		(ParamFloat<px4::params::APNT_GNSS_DLY>) _param_gnss_dly,
		(ParamFloat<px4::params::APNT_GNSS_ELMIN>) _param_gnss_elmin,
		(ParamFloat<px4::params::APNT_GNSS_CNOMIN>) _param_gnss_cnomin,
		(ParamFloat<px4::params::APNT_GPR_SIG>) _param_gpr_sig,
		(ParamFloat<px4::params::APNT_GDOP_SIG>) _param_gdop_sig,
		(ParamFloat<px4::params::APNT_GCP_SIG>) _param_gcp_sig,
		(ParamFloat<px4::params::APNT_GNSS_GATE>) _param_gnss_gate
	)
};
