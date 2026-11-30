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
 * @file UbxHpe.cpp
 *
 * Minimal u-blox HPE receiver recorder.
 *
 * This module intentionally starts as a passive byte recorder for X20P/F9P-class
 * HPE receivers. Later revisions can add UBX-CFG-VALSET setup, message framing,
 * and typed HPE/RTK/status publishing without disturbing the generic PX4 GPS driver.
 */

#include <fcntl.h>
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include <drivers/drv_hrt.h>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/Serial.hpp>
#include <px4_platform_common/cli.h>
#include <px4_platform_common/getopt.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/param.h>
#include <px4_platform_common/posix.h>
#include <px4_platform_common/tasks.h>
#include <px4_platform_common/time.h>
#include <systemlib/system_time_source.h>
#include <uORB/Publication.hpp>
#include <uORB/PublicationMulti.hpp>
#include <uORB/topics/gps_dump.h>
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
#include <lib/drivers/device/Device.hpp>
#include <drivers/drv_sensor.h>

#include "UbxHpeParser.hpp"
#include "UbxHpeUbx.hpp"

using namespace time_literals;
using namespace ubx_hpe;

class UbxHpe : public ModuleBase
{
public:
	UbxHpe(const char *device, uint32_t baudrate, const char *output_path, bool exclusive_log_file, bool publish_dump,
	       uint8_t dump_instance, uint8_t receiver_port, bool configure_receiver, bool probe_baud);
	~UbxHpe() override;

	static Descriptor desc;

	static int task_spawn(int argc, char *argv[]);
	static int run_trampoline(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);
	static UbxHpe *instantiate(int argc, char *argv[]);

	int print_status() override;
	void run() override;

private:
	static constexpr size_t kReadBufferSize = 512;
	static constexpr size_t kMinReadBytes = 32;
	static constexpr int kReadTimeoutMs = 50;
	static constexpr hrt_abstime kFsyncInterval = 5_s;
	static constexpr hrt_abstime kStaleDataInterval = 5_s;
	static constexpr hrt_abstime kAckTimeout = 2_s;
	static constexpr uint32_t kFallbackBaudrate = 230400;
	static constexpr uint8_t kUbxSync1 = 0xb5;
	static constexpr uint8_t kUbxSync2 = 0x62;
	static constexpr uint8_t kUbxClassAck = 0x05;
	static constexpr uint8_t kUbxIdAckAck = 0x01;
	static constexpr uint8_t kUbxClassCfg = 0x06;
	static constexpr uint8_t kUbxIdCfgValset = 0x8a;
	static constexpr const char *kDefaultOutputPath = "/fs/microsd/ubx_hpe.ubx";
	static constexpr const char *kIncrementOutputPattern = "/fs/microsd/ubx_hpe_%03u.ubx";
	static constexpr const char *kRealtimeOutputPattern = "/fs/microsd/ubx_hpe_%llu_%03lu.ubx";

	enum class LogNameMode : int32_t {
		Fixed = 0,
		Increment = 1,
		Realtime = 2,
	};

	enum class ReceiverPort : uint8_t {
		UART1 = 1,
		UART2 = 2,
	};

	struct PortKeys {
		uint32_t baudrate;
		uint32_t stopbits;
		uint32_t databits;
		uint32_t parity;
		uint32_t inprot_ubx;
		uint32_t inprot_nmea;
		uint32_t inprot_rtcm3x;
		uint32_t outprot_ubx;
		uint32_t outprot_nmea;
		uint32_t outprot_rtcm3x;
	};

	static bool copy_string(char *dst, size_t dst_len, const char *src);
	static bool make_log_path(char *dst, size_t dst_len, LogNameMode mode, bool &exclusive);
	static bool make_increment_log_path(char *dst, size_t dst_len, bool &exclusive);
	static bool make_realtime_log_path(char *dst, size_t dst_len, bool &exclusive);
	static int32_t get_int_param(const char *name, int32_t default_value);
	static PortKeys port_keys(ReceiverPort port);
	static uint32_t msgout_key_for_port(uint32_t i2c_key, ReceiverPort port);
	static bool append_u8(uint8_t *payload, size_t payload_size, size_t &offset, uint32_t key, uint8_t value);
	static bool append_u16(uint8_t *payload, size_t payload_size, size_t &offset, uint32_t key, uint16_t value);
	static bool append_u32(uint8_t *payload, size_t payload_size, size_t &offset, uint32_t key, uint32_t value);
	static bool add_baud_candidate(uint32_t *candidates, size_t max_count, size_t &count, uint32_t baudrate);
	static void ubx_checksum(const uint8_t *data, size_t len, uint8_t &ck_a, uint8_t &ck_b);

	int open_uart();
	int open_uart_at(uint32_t baudrate);
	int configure_receiver();
	bool try_configure_at_baud(uint32_t baudrate);
	bool configure_port_protocol();
	bool configure_port_baudrate(uint32_t baudrate);
	bool configure_global_receiver_rate();
	bool configure_message_rates();
	bool send_cfg_valset(const uint8_t *payload, size_t len, bool wait_ack);
	bool send_ubx(uint8_t msg_class, uint8_t msg_id, const uint8_t *payload, size_t len);
	bool wait_for_ack(uint8_t msg_class, uint8_t msg_id, hrt_abstime timeout);
	int open_log_file();
	void close_files();
	void publish_gps_dump(const uint8_t *data, size_t len);
	void process_ubx(const uint8_t *data, size_t len);
	void handle_ubx(uint8_t msg_class, uint8_t msg_id, const uint8_t *payload, uint16_t length);
	static void handle_ubx_trampoline(void *context, uint8_t msg_class, uint8_t msg_id, const uint8_t *payload,
					  uint16_t length);
	void handle_nav_pvt(const uint8_t *payload, uint16_t length);
	void sync_system_clock(uint64_t utc_usec);
	void handle_nav_hpposllh(const uint8_t *payload, uint16_t length);
	void handle_relative(uint8_t msg_id, const uint8_t *payload, uint16_t length);
	void handle_nav_clock(const uint8_t *payload, uint16_t length);
	void handle_mon_sys(const uint8_t *payload, uint16_t length);
	void handle_mon_comms(const uint8_t *payload, uint16_t length);
	void handle_rxm_rawx(const uint8_t *payload, uint16_t length);
	void handle_rxm_sfrbx(const uint8_t *payload, uint16_t length);
	bool configure_heading_output();
	void handle_nav_status(const uint8_t *payload, uint16_t length);
	void handle_sec_sig(const uint8_t *payload, uint16_t length);
	void handle_rxm_cor(const uint8_t *payload, uint16_t length);
	void publish_pending_gnss();
	void flush_stale_gnss(hrt_abstime now);
	void handle_mon_rf(const uint8_t *payload, uint16_t length);
	void handle_mon_span(const uint8_t *payload, uint16_t length);
	void handle_nav_sat(const uint8_t *payload, uint16_t length);
	void handle_nav_sig(const uint8_t *payload, uint16_t length);
	void sync_log_file(bool force);

	char _device[64] {};
	char _output_path[96] {};
	uint32_t _baudrate {230400};
	bool _exclusive_log_file {false};
	bool _publish_dump {true};
	uint8_t _dump_instance {2};
	ReceiverPort _receiver_port {ReceiverPort::UART1};
	bool _configure_receiver {true};
	bool _probe_baud {true};
	bool _receiver_configured {false};
	uint32_t _detected_baudrate {0};
	uint32_t _requested_baudrate {230400};
	uint16_t _meas_rate {100};
	uint8_t _raw_rate {1};
	uint8_t _sol_rate {1};
	uint8_t _stat_rate {10};
	uint8_t _span_rate {50};
	uint8_t _sfrbx_rate {100};

	device::Serial _uart {};
	int _file_fd {-1};

	uint64_t _bytes_read {0};
	uint64_t _bytes_written {0};
	uint64_t _dump_messages {0};
	uint64_t _read_errors {0};
	uint64_t _write_errors {0};
	uint64_t _partial_writes {0};
	uint64_t _fsync_count {0};
	uint64_t _fsync_errors {0};
	size_t _max_read_chunk {0};
	size_t _max_write_chunk {0};
	hrt_abstime _start_time {0};
	hrt_abstime _last_byte_time {0};
	hrt_abstime _last_stale_warn_time {0};
	hrt_abstime _last_fsync_time {0};
	hrt_abstime _max_write_latency {0};
	hrt_abstime _max_fsync_latency {0};
	bool _file_dirty {false};

	perf_counter_t _cycle_perf {perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")};
	perf_counter_t _read_perf {perf_alloc(PC_ELAPSED, MODULE_NAME": read")};
	perf_counter_t _write_perf {perf_alloc(PC_ELAPSED, MODULE_NAME": write")};
	perf_counter_t _fsync_perf {perf_alloc(PC_ELAPSED, MODULE_NAME": fsync")};
	perf_counter_t _read_error_perf {perf_alloc(PC_COUNT, MODULE_NAME": read errors")};
	perf_counter_t _write_error_perf {perf_alloc(PC_COUNT, MODULE_NAME": write errors")};
	perf_counter_t _partial_write_perf {perf_alloc(PC_COUNT, MODULE_NAME": partial writes")};
	perf_counter_t _fsync_error_perf {perf_alloc(PC_COUNT, MODULE_NAME": fsync errors")};

	gps_dump_s _dump {};

	// Decoded GNSS topics, only published when UBX_HPE_DECODE is set
	bool _decode {false};
	uint32_t _device_id {0};
	hrt_abstime _sample_time {0};
	ubx_hpe::FrameParser _frame_parser {};
	sensor_gnss_s _gnss {};
	// A NAV-PVT sample is held until the NAV-HPPOSLLH of the same epoch refines its position, or until
	// kHpWait passes. It is published at once when no NAV-HPPOSLLH was seen recently.
	static constexpr hrt_abstime kHpWait = 30_ms;
	static constexpr hrt_abstime kHpSeenTimeout = 2_s;
	bool _pending_gnss {false};
	uint32_t _pending_itow {0};
	hrt_abstime _pending_time {0};
	hrt_abstime _hp_seen_time {0};
	bool _relpos {false};
	bool _raw_decode {false};
	sensor_gnss_obs_epoch_s _obs_epoch {};
	bool _dual_antenna_heading {false};
	uint64_t _last_utc_usec {0};
	uint32_t _last_utc_itow {0};
	bool _got_sec_sig_jamming {false};
	bool _got_sec_sig_spoofing {false};
	float _hdop {NAN};
	float _vdop {NAN};
	uint32_t _span_center[ubx_hpe::kMaxRfBlocks] {};
	uint32_t _pvt_count {0};
	uint32_t _decode_errors {0};

	uORB::PublicationMulti<sensor_gnss_s> _sensor_gnss_pub {ORB_ID(sensor_gnss)};
	uORB::PublicationMulti<sensor_gnss_relative_s> _sensor_gnss_relative_pub {ORB_ID(sensor_gnss_relative)};
	uORB::PublicationMulti<sensor_gnss_clock_s> _sensor_gnss_clock_pub {ORB_ID(sensor_gnss_clock)};
	uORB::PublicationMulti<sensor_gnss_comms_s> _sensor_gnss_comms_pub {ORB_ID(sensor_gnss_comms)};
	uORB::PublicationMulti<sensor_gnss_nav_bits_s> _sensor_gnss_nav_bits_pub {ORB_ID(sensor_gnss_nav_bits)};
	uORB::PublicationMulti<sensor_gnss_obs_epoch_s> _sensor_gnss_obs_epoch_pub {ORB_ID(sensor_gnss_obs_epoch)};
	uORB::PublicationMulti<sensor_gnss_security_s> _sensor_gnss_security_pub {ORB_ID(sensor_gnss_security)};
	uORB::PublicationMulti<sensor_gnss_system_s> _sensor_gnss_system_pub {ORB_ID(sensor_gnss_system)};
	uORB::PublicationMulti<satellite_info_s> _satellite_info_pub {ORB_ID(satellite_info)};
	uORB::PublicationMulti<sensor_gnss_signals_s> _sensor_gnss_signals_pub {ORB_ID(sensor_gnss_signals)};
	uORB::PublicationMulti<sensor_gnss_rf_s> _sensor_gnss_rf_pub[ubx_hpe::kMaxRfBlocks] {
		{ORB_ID(sensor_gnss_rf_block0)}, {ORB_ID(sensor_gnss_rf_block1)}, {ORB_ID(sensor_gnss_rf_block2)}};
	uORB::PublicationMulti<sensor_gnss_spectrum_s> _sensor_gnss_spectrum_pub[ubx_hpe::kMaxRfBlocks] {
		{ORB_ID(sensor_gnss_spectrum_block0)}, {ORB_ID(sensor_gnss_spectrum_block1)}, {ORB_ID(sensor_gnss_spectrum_block2)}};
	uORB::Publication<gps_dump_s> _gps_dump_pub {ORB_ID(gps_dump)};
};

UbxHpe::UbxHpe(const char *device, uint32_t baudrate, const char *output_path, bool exclusive_log_file,
	       bool publish_dump, uint8_t dump_instance, uint8_t receiver_port, bool configure_receiver, bool probe_baud) :
	_baudrate(baudrate),
	_exclusive_log_file(exclusive_log_file),
	_publish_dump(publish_dump),
	_dump_instance(dump_instance),
	_receiver_port(receiver_port == 2 ? ReceiverPort::UART2 : ReceiverPort::UART1),
	_configure_receiver(configure_receiver),
	_probe_baud(probe_baud),
	_requested_baudrate(baudrate)
{
	copy_string(_device, sizeof(_device), device);
	copy_string(_output_path, sizeof(_output_path), output_path);
	_meas_rate = static_cast<uint16_t>(get_int_param("UBX_HPE_RATE", 100));
	_raw_rate = static_cast<uint8_t>(get_int_param("UBX_HPE_RAW", 1));
	_sol_rate = static_cast<uint8_t>(get_int_param("UBX_HPE_SOL", 1));
	_stat_rate = static_cast<uint8_t>(get_int_param("UBX_HPE_STAT", 10));
	_span_rate = static_cast<uint8_t>(get_int_param("UBX_HPE_SPAN", 50));
	_sfrbx_rate = static_cast<uint8_t>(get_int_param("UBX_HPE_SFRBX", 100));
	_decode = get_int_param("UBX_HPE_DECODE", 0) != 0;
	_relpos = get_int_param("UBX_HPE_RELPOS", 0) != 0;
	_raw_decode = get_int_param("UBX_HPE_RAWDEC", 0) != 0;
	_dual_antenna_heading = get_int_param("UBX_HPE_DAHDG", 0) != 0;

	device::Device::DeviceId id {};
	id.devid_s.bus_type = device::Device::DeviceBusType_SERIAL;
	id.devid_s.devtype = DRV_GPS_DEVTYPE_UBX_20;
	id.devid_s.bus = static_cast<uint8_t>(receiver_port);
	_device_id = id.devid;
}

UbxHpe::~UbxHpe()
{
	close_files();
	perf_free(_cycle_perf);
	perf_free(_read_perf);
	perf_free(_write_perf);
	perf_free(_fsync_perf);
	perf_free(_read_error_perf);
	perf_free(_write_error_perf);
	perf_free(_partial_write_perf);
	perf_free(_fsync_error_perf);
}

bool UbxHpe::copy_string(char *dst, size_t dst_len, const char *src)
{
	if (dst_len == 0 || src == nullptr) {
		return false;
	}

	strncpy(dst, src, dst_len - 1);
	dst[dst_len - 1] = '\0';
	return true;
}

int32_t UbxHpe::get_int_param(const char *name, int32_t default_value)
{
	int32_t value = default_value;
	const param_t param = param_find(name);

	if (param != PARAM_INVALID) {
		param_get(param, &value);
	}

	return value;
}

bool UbxHpe::make_realtime_log_path(char *dst, size_t dst_len, bool &exclusive)
{
	struct timespec ts {};

	if (px4_clock_gettime(CLOCK_REALTIME, &ts) != 0 || ts.tv_sec < 1704067200) {
		return false;
	}

	const int ret = snprintf(dst, dst_len, kRealtimeOutputPattern,
				 (unsigned long long)ts.tv_sec, (unsigned long)(ts.tv_nsec / 1000000));
	exclusive = true;
	return ret > 0 && static_cast<size_t>(ret) < dst_len;
}

bool UbxHpe::make_increment_log_path(char *dst, size_t dst_len, bool &exclusive)
{
	for (unsigned i = 0; i <= 999; ++i) {
		const int ret = snprintf(dst, dst_len, kIncrementOutputPattern, i);

		if (ret <= 0 || static_cast<size_t>(ret) >= dst_len) {
			return false;
		}

		if (::access(dst, F_OK) != 0) {
			exclusive = true;
			return true;
		}
	}

	return false;
}

bool UbxHpe::make_log_path(char *dst, size_t dst_len, LogNameMode mode, bool &exclusive)
{
	exclusive = false;

	if (mode == LogNameMode::Realtime) {
		if (make_realtime_log_path(dst, dst_len, exclusive)) {
			return true;
		}

		PX4_WARN("realtime invalid, falling back to incrementing filename");
		return make_increment_log_path(dst, dst_len, exclusive);
	}

	if (mode == LogNameMode::Increment) {
		return make_increment_log_path(dst, dst_len, exclusive);
	}

	return copy_string(dst, dst_len, kDefaultOutputPath);
}

int UbxHpe::open_uart()
{
	if (_configure_receiver && configure_receiver() == PX4_OK) {
		return PX4_OK;
	}

	if (_configure_receiver) {
		PX4_WARN("receiver auto-config failed, continuing passive capture");
	}

	const uint32_t passive_baudrate = _requested_baudrate == 0 ? kFallbackBaudrate : _requested_baudrate;

	if (_requested_baudrate == 0) {
		PX4_WARN("baud parameter is 0, passive fallback uses %lu", (unsigned long)passive_baudrate);
	}

	return open_uart_at(passive_baudrate);
}

int UbxHpe::open_uart_at(uint32_t baudrate)
{
	if (_uart.isOpen()) {
		_uart.close();
	}

	if (!_uart.setPort(_device)) {
		PX4_ERR("invalid serial device %s", _device);
		return PX4_ERROR;
	}

	if (!_uart.setBaudrate(baudrate)) {
		PX4_ERR("failed to set baudrate %lu on %s", (unsigned long)baudrate, _device);
		return PX4_ERROR;
	}

	if (!_uart.open()) {
		PX4_ERR("failed to open serial device %s", _device);
		return PX4_ERROR;
	}

	_baudrate = baudrate;
	_uart.flush();
	return PX4_OK;
}


UbxHpe::PortKeys UbxHpe::port_keys(ReceiverPort port)
{
	if (port == ReceiverPort::UART2) {
		return {0x40530001, 0x20530002, 0x20530003, 0x20530004, 0x10750001,
			0x10750002, 0x10750004, 0x10760001, 0x10760002, 0x10760004};
	}

	return {0x40520001, 0x20520002, 0x20520003, 0x20520004, 0x10730001,
		0x10730002, 0x10730004, 0x10740001, 0x10740002, 0x10740004};
}

uint32_t UbxHpe::msgout_key_for_port(uint32_t i2c_key, ReceiverPort port)
{
	return i2c_key + (port == ReceiverPort::UART2 ? 2 : 1);
}

bool UbxHpe::append_u8(uint8_t *payload, size_t payload_size, size_t &offset, uint32_t key, uint8_t value)
{
	if (offset + sizeof(key) + sizeof(value) > payload_size) {
		return false;
	}

	memcpy(payload + offset, &key, sizeof(key));
	offset += sizeof(key);
	memcpy(payload + offset, &value, sizeof(value));
	offset += sizeof(value);
	return true;
}

bool UbxHpe::append_u16(uint8_t *payload, size_t payload_size, size_t &offset, uint32_t key, uint16_t value)
{
	if (offset + sizeof(key) + sizeof(value) > payload_size) {
		return false;
	}

	memcpy(payload + offset, &key, sizeof(key));
	offset += sizeof(key);
	memcpy(payload + offset, &value, sizeof(value));
	offset += sizeof(value);
	return true;
}

bool UbxHpe::append_u32(uint8_t *payload, size_t payload_size, size_t &offset, uint32_t key, uint32_t value)
{
	if (offset + sizeof(key) + sizeof(value) > payload_size) {
		return false;
	}

	memcpy(payload + offset, &key, sizeof(key));
	offset += sizeof(key);
	memcpy(payload + offset, &value, sizeof(value));
	offset += sizeof(value);
	return true;
}

bool UbxHpe::add_baud_candidate(uint32_t *candidates, size_t max_count, size_t &count, uint32_t baudrate)
{
	if (baudrate == 0) {
		return true;
	}

	for (size_t i = 0; i < count; ++i) {
		if (candidates[i] == baudrate) {
			return true;
		}
	}

	if (count >= max_count) {
		return false;
	}

	candidates[count++] = baudrate;
	return true;
}

void UbxHpe::ubx_checksum(const uint8_t *data, size_t len, uint8_t &ck_a, uint8_t &ck_b)
{
	ck_a = 0;
	ck_b = 0;

	for (size_t i = 0; i < len; ++i) {
		ck_a = static_cast<uint8_t>(ck_a + data[i]);
		ck_b = static_cast<uint8_t>(ck_b + ck_a);
	}
}

bool UbxHpe::send_ubx(uint8_t msg_class, uint8_t msg_id, const uint8_t *payload, size_t len)
{
	uint8_t header[6] {kUbxSync1, kUbxSync2, msg_class, msg_id, static_cast<uint8_t>(len & 0xff),
			   static_cast<uint8_t>((len >> 8) & 0xff)
			  };
	uint8_t checksum_input[260] {};

	if (len > sizeof(checksum_input) - 4) {
		return false;
	}

	memcpy(checksum_input, &header[2], 4);

	if (len > 0) {
		memcpy(checksum_input + 4, payload, len);
	}

	uint8_t ck_a = 0;
	uint8_t ck_b = 0;
	ubx_checksum(checksum_input, len + 4, ck_a, ck_b);

	if (_uart.write(header, sizeof(header)) != (ssize_t)sizeof(header)) {
		return false;
	}

	if (len > 0 && _uart.write(payload, len) != (ssize_t)len) {
		return false;
	}

	const uint8_t checksum[2] {ck_a, ck_b};
	return _uart.write(checksum, sizeof(checksum)) == (ssize_t)sizeof(checksum);
}

bool UbxHpe::wait_for_ack(uint8_t msg_class, uint8_t msg_id, hrt_abstime timeout)
{
	enum class State : uint8_t { Sync1, Sync2, Header, Payload, ChecksumA, ChecksumB };
	State state = State::Sync1;
	uint8_t header[4] {};
	uint8_t payload[64] {};
	size_t header_pos = 0;
	size_t payload_pos = 0;
	uint16_t payload_len = 0;
	uint8_t ck_a = 0;
	uint8_t ck_b = 0;
	const hrt_abstime start = hrt_absolute_time();

	while (hrt_elapsed_time(&start) < timeout) {
		uint8_t byte = 0;
		const ssize_t nread = _uart.readAtLeast(&byte, 1, 1, 20);

		if (nread <= 0) {
			continue;
		}

		switch (state) {
		case State::Sync1:
			state = byte == kUbxSync1 ? State::Sync2 : State::Sync1;
			break;

		case State::Sync2:
			state = byte == kUbxSync2 ? State::Header : State::Sync1;
			header_pos = 0;
			break;

		case State::Header:
			header[header_pos++] = byte;

			if (header_pos == sizeof(header)) {
				payload_len = static_cast<uint16_t>(header[2] | (header[3] << 8));
				payload_pos = 0;

				if (payload_len > sizeof(payload)) {
					state = State::Sync1;

				} else if (payload_len == 0) {
					state = State::ChecksumA;

				} else {
					state = State::Payload;
				}
			}

			break;

		case State::Payload:
			payload[payload_pos++] = byte;

			if (payload_pos >= payload_len) {
				state = State::ChecksumA;
			}

			break;

		case State::ChecksumA:
			ck_a = byte;
			state = State::ChecksumB;
			break;

		case State::ChecksumB: {
				ck_b = byte;
				uint8_t checksum_input[68] {};
				memcpy(checksum_input, header, sizeof(header));

				if (payload_len > 0) {
					memcpy(checksum_input + sizeof(header), payload, payload_len);
				}

				uint8_t expected_a = 0;
				uint8_t expected_b = 0;
				ubx_checksum(checksum_input, sizeof(header) + payload_len, expected_a, expected_b);

				if (ck_a == expected_a && ck_b == expected_b && header[0] == kUbxClassAck && payload_len == 2
				    && payload[0] == msg_class && payload[1] == msg_id) {
					return header[1] == kUbxIdAckAck;
				}

				state = State::Sync1;
				break;
			}
		}
	}

	return false;
}

bool UbxHpe::send_cfg_valset(const uint8_t *payload, size_t len, bool wait_ack)
{
	if (!send_ubx(kUbxClassCfg, kUbxIdCfgValset, payload, len)) {
		return false;
	}

	return !wait_ack || wait_for_ack(kUbxClassCfg, kUbxIdCfgValset, kAckTimeout);
}

bool UbxHpe::configure_port_protocol()
{
	uint8_t payload[96] {};
	size_t offset = 4;
	payload[0] = 0;    // version
	payload[1] = 0x01; // RAM layer only: do not persist bench bring-up changes.
	const PortKeys keys = port_keys(_receiver_port);

	return append_u8(payload, sizeof(payload), offset, keys.stopbits, 1)
	       && append_u8(payload, sizeof(payload), offset, keys.databits, 0)
	       && append_u8(payload, sizeof(payload), offset, keys.parity, 0)
	       && append_u8(payload, sizeof(payload), offset, keys.inprot_ubx, 1)
	       && append_u8(payload, sizeof(payload), offset, keys.inprot_nmea, 0)
	       && append_u8(payload, sizeof(payload), offset, keys.inprot_rtcm3x, 0)
	       && append_u8(payload, sizeof(payload), offset, keys.outprot_ubx, 1)
	       && append_u8(payload, sizeof(payload), offset, keys.outprot_nmea, 0)
	       && append_u8(payload, sizeof(payload), offset, keys.outprot_rtcm3x, 0)
	       && send_cfg_valset(payload, offset, true);
}

bool UbxHpe::configure_port_baudrate(uint32_t baudrate)
{
	uint8_t payload[16] {};
	size_t offset = 4;
	payload[0] = 0;
	payload[1] = 0x01;
	return append_u32(payload, sizeof(payload), offset, port_keys(_receiver_port).baudrate, baudrate)
	       && send_cfg_valset(payload, offset, false);
}

bool UbxHpe::configure_global_receiver_rate()
{
	uint8_t payload[32] {};
	size_t offset = 4;
	payload[0] = 0;
	payload[1] = 0x01;

	return append_u16(payload, sizeof(payload), offset, cfg_key::CFG_RATE_MEAS, _meas_rate)
	       && append_u16(payload, sizeof(payload), offset, cfg_key::CFG_RATE_NAV, 1)
	       && append_u8(payload, sizeof(payload), offset, cfg_key::CFG_RATE_TIMEREF, 0)
	       && send_cfg_valset(payload, offset, true);
}

bool UbxHpe::configure_heading_output()
{
	if (!_dual_antenna_heading) {
		return true;
	}

	uint8_t payload[24] {};
	size_t offset = 4;
	payload[0] = 0;
	payload[1] = 0x01;

	// The receiver side offset is zeroed so heading is the measured antenna baseline, as in the generic GPS driver
	return append_u8(payload, sizeof(payload), offset,
			 msgout_key_for_port(cfg_key::MSGOUT_UBX_NAV_DAHEADING_I2C, _receiver_port), _sol_rate)
	       && append_u32(payload, sizeof(payload), offset, cfg_key::NAVSPG_DAHEADING_OFFSET, 0)
	       && send_cfg_valset(payload, offset, true);
}

bool UbxHpe::configure_message_rates()
{
	uint8_t payload[96] {};
	size_t offset = 4;
	payload[0] = 0;
	payload[1] = 0x01;
	const ReceiverPort port = _receiver_port;

	return append_u8(payload, sizeof(payload), offset, msgout_key_for_port(cfg_key::MSGOUT_UBX_NAV_PVT_I2C, port),
			 _sol_rate)
	       && append_u8(payload, sizeof(payload), offset, msgout_key_for_port(cfg_key::MSGOUT_UBX_NAV_DOP_I2C, port),
			    _sol_rate)
	       && append_u8(payload, sizeof(payload), offset, msgout_key_for_port(cfg_key::MSGOUT_UBX_NAV_HPPOSLLH_I2C, port),
			    _sol_rate)
	       && append_u8(payload, sizeof(payload), offset, msgout_key_for_port(cfg_key::MSGOUT_UBX_SEC_SIG_I2C, port),
			    _stat_rate)
	       && append_u8(payload, sizeof(payload), offset, msgout_key_for_port(cfg_key::MSGOUT_UBX_NAV_RELPOSNED_I2C, port),
			    _sol_rate)
	       && append_u8(payload, sizeof(payload), offset, msgout_key_for_port(cfg_key::MSGOUT_UBX_RXM_RAWX_I2C, port),
			    _raw_rate)
	       && append_u8(payload, sizeof(payload), offset, msgout_key_for_port(cfg_key::MSGOUT_UBX_RXM_SFRBX_I2C, port),
			    _sfrbx_rate)
	       && append_u8(payload, sizeof(payload), offset, msgout_key_for_port(cfg_key::MSGOUT_UBX_NAV_STATUS_I2C, port),
			    _stat_rate)
	       && append_u8(payload, sizeof(payload), offset, msgout_key_for_port(cfg_key::MSGOUT_UBX_NAV_SAT_I2C, port),
			    _stat_rate)
	       && append_u8(payload, sizeof(payload), offset, msgout_key_for_port(cfg_key::MSGOUT_UBX_NAV_CLOCK_I2C, port),
			    _stat_rate)
	       && append_u8(payload, sizeof(payload), offset, msgout_key_for_port(cfg_key::MSGOUT_UBX_NAV_SIG_I2C, port),
			    _stat_rate)
	       && append_u8(payload, sizeof(payload), offset, msgout_key_for_port(cfg_key::MSGOUT_UBX_RXM_COR_I2C, port),
			    _stat_rate)
	       && append_u8(payload, sizeof(payload), offset, msgout_key_for_port(cfg_key::MSGOUT_UBX_MON_COMMS_I2C, port),
			    _stat_rate)
	       && append_u8(payload, sizeof(payload), offset, msgout_key_for_port(cfg_key::MSGOUT_UBX_MON_RF_I2C, port),
			    _stat_rate)
	       && append_u8(payload, sizeof(payload), offset, msgout_key_for_port(cfg_key::MSGOUT_UBX_MON_SYS_I2C, port),
			    _stat_rate)
	       && append_u8(payload, sizeof(payload), offset, msgout_key_for_port(cfg_key::MSGOUT_UBX_MON_SPAN_I2C, port),
			    _span_rate)
	       && send_cfg_valset(payload, offset, true);
}

bool UbxHpe::try_configure_at_baud(uint32_t baudrate)
{
	if (open_uart_at(baudrate) != PX4_OK) {
		return false;
	}

	// Give any in-flight NMEA/RTCM bytes a moment to drain before the ACK probe.
	px4_usleep(20000);
	_uart.flush();

	if (!configure_port_protocol()) {
		return false;
	}

	_detected_baudrate = baudrate;
	_receiver_configured = true;
	PX4_INFO("receiver responded at %lu baud", (unsigned long)baudrate);
	return true;
}

int UbxHpe::configure_receiver()
{
	uint32_t candidates[8] {};
	size_t candidate_count = 0;
	bool configured = false;

	if (_probe_baud) {
		add_baud_candidate(candidates, sizeof(candidates) / sizeof(candidates[0]), candidate_count, _requested_baudrate);

		if (_receiver_port == ReceiverPort::UART1) {
			add_baud_candidate(candidates, sizeof(candidates) / sizeof(candidates[0]), candidate_count, 38400);
			add_baud_candidate(candidates, sizeof(candidates) / sizeof(candidates[0]), candidate_count, 9600);
			add_baud_candidate(candidates, sizeof(candidates) / sizeof(candidates[0]), candidate_count, 115200);
			add_baud_candidate(candidates, sizeof(candidates) / sizeof(candidates[0]), candidate_count, 230400);
			add_baud_candidate(candidates, sizeof(candidates) / sizeof(candidates[0]), candidate_count, 460800);
			add_baud_candidate(candidates, sizeof(candidates) / sizeof(candidates[0]), candidate_count, 921600);
			add_baud_candidate(candidates, sizeof(candidates) / sizeof(candidates[0]), candidate_count, 57600);

		} else {
			add_baud_candidate(candidates, sizeof(candidates) / sizeof(candidates[0]), candidate_count, 38400);
			add_baud_candidate(candidates, sizeof(candidates) / sizeof(candidates[0]), candidate_count, 230400);
			add_baud_candidate(candidates, sizeof(candidates) / sizeof(candidates[0]), candidate_count, 115200);
			add_baud_candidate(candidates, sizeof(candidates) / sizeof(candidates[0]), candidate_count, 57600);
			add_baud_candidate(candidates, sizeof(candidates) / sizeof(candidates[0]), candidate_count, 9600);
			add_baud_candidate(candidates, sizeof(candidates) / sizeof(candidates[0]), candidate_count, 460800);
			add_baud_candidate(candidates, sizeof(candidates) / sizeof(candidates[0]), candidate_count, 921600);
		}

	} else {
		add_baud_candidate(candidates, sizeof(candidates) / sizeof(candidates[0]), candidate_count,
				   _requested_baudrate == 0 ? kFallbackBaudrate : _requested_baudrate);
	}

	for (size_t i = 0; i < candidate_count; ++i) {
		const uint32_t candidate = candidates[i];

		if (candidate == 0) {
			continue;
		}

		PX4_INFO("auto-baud receiver %s at %lu baud", _receiver_port == ReceiverPort::UART2 ? "UART2" : "UART1",
			 (unsigned long)candidate);

		if (try_configure_at_baud(candidate)) {
			configured = true;
			break;
		}
	}

	if (!configured) {
		return PX4_ERROR;
	}

	if (_requested_baudrate != 0 && _detected_baudrate != _requested_baudrate) {
		PX4_INFO("setting receiver port baud to %lu", (unsigned long)_requested_baudrate);
		configure_port_baudrate(_requested_baudrate);
		px4_usleep(100000);

		if (open_uart_at(_requested_baudrate) != PX4_OK) {
			return PX4_ERROR;
		}

	} else if (_requested_baudrate == 0) {
		PX4_INFO("keeping detected receiver baud %lu", (unsigned long)_detected_baudrate);
	}

	if (_receiver_port == ReceiverPort::UART1) {
		if (!configure_global_receiver_rate()) {
			PX4_WARN("global receiver-rate config failed");
			return PX4_ERROR;
		}

	} else {
		PX4_INFO("leaving global receiver rate unchanged on UART2 side port");
	}

	if (!configure_message_rates()) {
		PX4_WARN("message-output config failed");
		return PX4_ERROR;
	}

	// Only X20D has NAV-DAHEADING, so a rejection here must not fail the rest of the configuration
	if (!configure_heading_output()) {
		PX4_WARN("NAV-DAHEADING output config rejected, receiver may not support dual antenna heading");
	}

	PX4_INFO("configured receiver %s for UBX-only output", _receiver_port == ReceiverPort::UART2 ? "UART2" : "UART1");
	return PX4_OK;
}

int UbxHpe::open_log_file()
{
	if (_output_path[0] == '\0') {
		return PX4_OK;
	}

	const int flags = O_WRONLY | O_CREAT | (_exclusive_log_file ? O_EXCL : O_TRUNC);
	_file_fd = ::open(_output_path, flags, 0666);

	if (_file_fd < 0) {
		PX4_ERR("failed to open log file %s", _output_path);
		return PX4_ERROR;
	}

	return PX4_OK;
}

void UbxHpe::close_files()
{
	if (_file_fd >= 0) {
		sync_log_file(true);
		::close(_file_fd);
		_file_fd = -1;
	}

	if (_uart.isOpen()) {
		_uart.close();
	}
}

void UbxHpe::sync_log_file(bool force)
{
	if (_file_fd < 0 || (!_file_dirty && !force)) {
		return;
	}

	const hrt_abstime now = hrt_absolute_time();

	if (!force && _last_fsync_time != 0 && now - _last_fsync_time < kFsyncInterval) {
		return;
	}

	const hrt_abstime fsync_start = hrt_absolute_time();
	perf_begin(_fsync_perf);
	const int ret = ::fsync(_file_fd);
	perf_end(_fsync_perf);
	const hrt_abstime fsync_latency = hrt_elapsed_time(&fsync_start);

	if (fsync_latency > _max_fsync_latency) {
		_max_fsync_latency = fsync_latency;
	}

	_last_fsync_time = hrt_absolute_time();

	if (ret == 0) {
		++_fsync_count;
		_file_dirty = false;

	} else {
		++_fsync_errors;
		perf_count(_fsync_error_perf);
	}
}

void UbxHpe::publish_gps_dump(const uint8_t *data, size_t len)
{
	if (!_publish_dump) {
		return;
	}

	_dump.instance = _dump_instance;
	_dump.device_id = 0;

	while (len > 0) {
		size_t write_len = len;
		const size_t capacity = sizeof(_dump.data) - _dump.len;

		if (write_len > capacity) {
			write_len = capacity;
		}

		memcpy(&_dump.data[_dump.len], data, write_len);
		_dump.len += write_len;
		data += write_len;
		len -= write_len;

		if (_dump.len >= sizeof(_dump.data)) {
			_dump.timestamp = hrt_absolute_time();
			_gps_dump_pub.publish(_dump);
			++_dump_messages;
			_dump.len = 0;
		}
	}
}

void UbxHpe::run()
{
	_start_time = hrt_absolute_time();
	_last_stale_warn_time = _start_time;

	if (open_uart() != PX4_OK || open_log_file() != PX4_OK) {
		close_files();
		return;
	}

	if (_publish_dump) {
		_gps_dump_pub.advertise();
	}

	PX4_INFO("recording %s at %lu baud%s%s%s", _device, (unsigned long)_baudrate,
		 _output_path[0] ? " to " : "", _output_path[0] ? _output_path : "",
		 _publish_dump ? " and gps_dump" : "");

	uint8_t buffer[kReadBufferSize];

	while (!should_exit()) {
		perf_begin(_cycle_perf);
		perf_begin(_read_perf);
		const ssize_t nread = _uart.readAtLeast(buffer, sizeof(buffer), kMinReadBytes, kReadTimeoutMs);
		perf_end(_read_perf);

		if (nread < 0) {
			++_read_errors;
			perf_count(_read_error_perf);
			perf_end(_cycle_perf);
			continue;
		}

		if (nread == 0) {
			const hrt_abstime now = hrt_absolute_time();

			if (_last_byte_time == 0) {
				if (now - _start_time > kStaleDataInterval && now - _last_stale_warn_time > kStaleDataInterval) {
					PX4_WARN("no receiver bytes yet on %s", _device);
					_last_stale_warn_time = now;
				}

			} else if (now - _last_byte_time > kStaleDataInterval && now - _last_stale_warn_time > kStaleDataInterval) {
				PX4_WARN("no receiver bytes for %.1fs", (double)(now - _last_byte_time) / 1e6);
				_last_stale_warn_time = now;
			}

			if (_decode) {
				flush_stale_gnss(now);
			}

			sync_log_file(false);
			perf_end(_cycle_perf);
			continue;
		}

		const size_t bytes_read = static_cast<size_t>(nread);
		_last_byte_time = hrt_absolute_time();
		_bytes_read += bytes_read;

		if (bytes_read > _max_read_chunk) {
			_max_read_chunk = bytes_read;
		}

		publish_gps_dump(buffer, bytes_read);
		_sample_time = _last_byte_time;

		if (_file_fd >= 0) {
			const hrt_abstime write_start = hrt_absolute_time();
			perf_begin(_write_perf);
			const ssize_t nwritten = ::write(_file_fd, buffer, bytes_read);
			perf_end(_write_perf);
			const hrt_abstime write_latency = hrt_elapsed_time(&write_start);

			if (write_latency > _max_write_latency) {
				_max_write_latency = write_latency;
			}

			if (nwritten > 0) {
				_bytes_written += static_cast<uint64_t>(nwritten);
				_file_dirty = true;

				if (static_cast<size_t>(nwritten) > _max_write_chunk) {
					_max_write_chunk = static_cast<size_t>(nwritten);
				}
			}

			if (nwritten != nread) {
				++_write_errors;
				perf_count(_write_error_perf);

				if (nwritten > 0) {
					++_partial_writes;
					perf_count(_partial_write_perf);
				}
			}
		}

		if (_decode) {
			process_ubx(buffer, bytes_read);
			flush_stale_gnss(hrt_absolute_time());
		}

		sync_log_file(false);
		perf_end(_cycle_perf);
	}

	if (_publish_dump && _dump.len > 0) {
		_dump.timestamp = hrt_absolute_time();
		_gps_dump_pub.publish(_dump);
		++_dump_messages;
		_dump.len = 0;
	}

	PX4_INFO("stopped, read=%llu written=%llu dump_msgs=%llu",
		 (unsigned long long)_bytes_read,
		 (unsigned long long)_bytes_written,
		 (unsigned long long)_dump_messages);
	close_files();
}

UbxHpe *UbxHpe::instantiate(int argc, char *argv[])
{
	const char *device = "/dev/ttyS3";
	char output_path[96] {};
	bool exclusive_log_file = false;
	uint32_t baudrate = 230400;
	bool publish_dump = get_int_param("UBX_HPE_DUMP", 1) != 0;
	const bool log_file = get_int_param("UBX_HPE_FILE", 1) != 0;
	int32_t dump_instance = get_int_param("UBX_HPE_DUMP_I", 2);
	int32_t log_name_mode = get_int_param("UBX_HPE_FNAME", static_cast<int32_t>(LogNameMode::Increment));
	int32_t receiver_port = get_int_param("UBX_HPE_PORT", 1);
	const bool configure_receiver = get_int_param("UBX_HPE_CFG_ON", 1) != 0;
	const bool probe_baud = get_int_param("UBX_HPE_PROBE", 1) != 0;

	if (log_name_mode < static_cast<int32_t>(LogNameMode::Fixed) ||
	    log_name_mode > static_cast<int32_t>(LogNameMode::Realtime)) {
		log_name_mode = static_cast<int32_t>(LogNameMode::Increment);
	}

	if (log_file
	    && !make_log_path(output_path, sizeof(output_path), static_cast<LogNameMode>(log_name_mode), exclusive_log_file)) {
		PX4_ERR("failed to create log path");
		return nullptr;
	}

	int ch;
	int myoptind = 1;
	const char *myoptarg = nullptr;

	while ((ch = px4_getopt(argc, argv, "d:b:o:x", &myoptind, &myoptarg)) != EOF) {
		switch (ch) {
		case 'd':
			device = myoptarg;
			break;

		case 'b': {
				int parsed_baudrate = 0;

				if (px4_get_parameter_value(myoptarg, parsed_baudrate) != 0) {
					PX4_ERR("baudrate parsing failed");
					return nullptr;
				}

				baudrate = static_cast<uint32_t>(parsed_baudrate);
			}
			break;

		case 'o':
			copy_string(output_path, sizeof(output_path), myoptarg);
			exclusive_log_file = false;
			break;

		case 'x':
			publish_dump = false;
			break;

		default:
			print_usage("unrecognized option");
			return nullptr;
		}
	}

	if (dump_instance < 0) {
		dump_instance = 0;

	} else if (dump_instance > UINT8_MAX) {
		dump_instance = UINT8_MAX;
	}

	if (receiver_port != 1 && receiver_port != 2) {
		receiver_port = 1;
	}

	UbxHpe *instance = new UbxHpe(device, baudrate, output_path, exclusive_log_file, publish_dump,
				      static_cast<uint8_t>(dump_instance), static_cast<uint8_t>(receiver_port), configure_receiver, probe_baud);

	if (instance == nullptr) {
		PX4_ERR("alloc failed");
	}

	return instance;
}

ModuleBase::Descriptor UbxHpe::desc{task_spawn, custom_command, print_usage};

int UbxHpe::task_spawn(int argc, char *argv[])
{
	const int task_id = px4_task_spawn_cmd("ubx_hpe",
				      SCHED_DEFAULT,
				      SCHED_PRIORITY_SLOW_DRIVER,
				      PX4_STACK_ADJUSTED(2048),
				      &run_trampoline,
				      (char *const *)argv);

	if (task_id < 0) {
		desc.task_id = -1;
		return -errno;
	}

	desc.task_id = task_id;
	return PX4_OK;
}

int UbxHpe::run_trampoline(int argc, char *argv[])
{
	return ModuleBase::run_trampoline_impl(desc, [](int ac, char *av[]) -> ModuleBase * {
		return UbxHpe::instantiate(ac, av);
	}, argc, argv);
}

int UbxHpe::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

void UbxHpe::process_ubx(const uint8_t *data, size_t len)
{
	_frame_parser.parse(data, len, &UbxHpe::handle_ubx_trampoline, this);
}

void UbxHpe::handle_ubx_trampoline(void *context, uint8_t msg_class, uint8_t msg_id, const uint8_t *payload,
				   uint16_t length)
{
	static_cast<UbxHpe *>(context)->handle_ubx(msg_class, msg_id, payload, length);
}

void UbxHpe::handle_ubx(uint8_t msg_class, uint8_t msg_id, const uint8_t *payload, uint16_t length)
{
	bool ok = true;

	if (msg_class == ubx_hpe::kClassNav) {
		switch (msg_id) {
		case ubx_hpe::kIdNavPvt: handle_nav_pvt(payload, length); return;

		case ubx_hpe::kIdNavDop: {
				float pdop;
				ok = ubx_hpe::decode_nav_dop(payload, length, _hdop, _vdop, pdop);
				break;
			}

		case ubx_hpe::kIdNavSat: handle_nav_sat(payload, length); return;

		case ubx_hpe::kIdNavSig: handle_nav_sig(payload, length); return;

		case ubx_hpe::kIdNavHpPosLlh: handle_nav_hpposllh(payload, length); return;

		case ubx_hpe::kIdNavRelPosNed: // fallthrough
		case ubx_hpe::kIdNavDaHeading: handle_relative(msg_id, payload, length); return;

		case ubx_hpe::kIdNavStatus: handle_nav_status(payload, length); return;

		case ubx_hpe::kIdNavClock: handle_nav_clock(payload, length); return;

		default: break;
		}

	} else if (msg_class == ubx_hpe::kClassRxm) {
		if (msg_id == ubx_hpe::kIdRxmCor) {
			handle_rxm_cor(payload, length);

		} else if (msg_id == ubx_hpe::kIdRxmRawx) {
			handle_rxm_rawx(payload, length);

		} else if (msg_id == ubx_hpe::kIdRxmSfrbx) {
			handle_rxm_sfrbx(payload, length);
		}

	} else if (msg_class == ubx_hpe::kClassSec) {
		if (msg_id == ubx_hpe::kIdSecSig) {
			handle_sec_sig(payload, length);
		}

	} else if (msg_class == ubx_hpe::kClassMon) {
		if (msg_id == ubx_hpe::kIdMonRf) {
			handle_mon_rf(payload, length);

		} else if (msg_id == ubx_hpe::kIdMonSpan) {
			handle_mon_span(payload, length);

		} else if (msg_id == ubx_hpe::kIdMonSys) {
			handle_mon_sys(payload, length);

		} else if (msg_id == ubx_hpe::kIdMonComms) {
			handle_mon_comms(payload, length);
		}
	}

	if (!ok) {
		++_decode_errors;
	}
}

void UbxHpe::handle_nav_pvt(const uint8_t *payload, uint16_t length)
{
	// A previous sample still waiting for its NAV-HPPOSLLH will not get one anymore
	publish_pending_gnss();

	uint32_t itow = 0;

	// The RF, status and corrections fields in _gnss are kept from their last message, so decode over the previous sample
	if (!ubx_hpe::nav_pvt_itow(payload, length, itow) || !ubx_hpe::decode_nav_pvt(payload, length, _gnss)) {
		++_decode_errors;
		return;
	}

	_last_utc_usec = _gnss.time_utc_usec;
	_last_utc_itow = itow;
	sync_system_clock(_gnss.time_utc_usec);

	_pending_gnss = true;
	_pending_itow = itow;
	_pending_time = hrt_absolute_time();

	const bool hp_expected = _hp_seen_time != 0 && _pending_time - _hp_seen_time < kHpSeenTimeout;

	if (!hp_expected) {
		publish_pending_gnss();
	}
}

// Same policy as the generic GPS driver: only set the RTC when it is far off, because setting it on NuttX pauses interrupts
void UbxHpe::sync_system_clock(uint64_t utc_usec)
{
	constexpr int64_t kSetClockDriftS = 5;

	if (utc_usec == 0) {
		return;
	}

	timespec system_time {};
	px4_clock_gettime(CLOCK_REALTIME, &system_time);

	const int64_t gps_sec = static_cast<int64_t>(utc_usec / 1000000);
	const int64_t drift = static_cast<int64_t>(system_time.tv_sec) - gps_sec;

	if (drift < kSetClockDriftS && drift > -kSetClockDriftS) {
		return;
	}

	int32_t sys_time_src = 0;
	param_get(param_find("SYS_TIME_SRC"), &sys_time_src);

	if (sys_time_src & SYS_TIME_SRC_GPS) {
		timespec gps_time {};
		gps_time.tv_sec = static_cast<time_t>(gps_sec);
		gps_time.tv_nsec = static_cast<long>((utc_usec % 1000000) * 1000);
		px4_clock_settime(CLOCK_REALTIME, &gps_time);
	}
}

void UbxHpe::handle_relative(uint8_t msg_id, const uint8_t *payload, uint16_t length)
{
	const bool daheading = (msg_id == ubx_hpe::kIdNavDaHeading);

	if (daheading ? !_dual_antenna_heading : !_relpos) {
		return;
	}

	sensor_gnss_relative_s rel;
	uint32_t itow = 0;

	if (!(daheading ? ubx_hpe::decode_nav_daheading(payload, length, rel, itow)
	      : ubx_hpe::decode_nav_relposned(payload, length, rel, itow))) {
		++_decode_errors;
		return;
	}

	rel.timestamp = hrt_absolute_time();
	rel.timestamp_sample = 0; // see publish_pending_gnss
	rel.device_id = _device_id;
	rel.time_utc_usec = ubx_hpe::utc_from_itow(itow, _last_utc_usec, _last_utc_itow);
	_sensor_gnss_relative_pub.publish(rel);
}

void UbxHpe::handle_nav_hpposllh(const uint8_t *payload, uint16_t length)
{
	uint32_t itow = 0;
	bool applied = false;
	sensor_gnss_s refined = _gnss;

	if (!ubx_hpe::decode_nav_hpposllh(payload, length, refined, itow, applied)) {
		++_decode_errors;
		return;
	}

	_hp_seen_time = hrt_absolute_time();

	if (_pending_gnss && itow == _pending_itow) {
		if (applied) {
			_gnss = refined;
		}

		publish_pending_gnss();
	}
}

void UbxHpe::publish_pending_gnss()
{
	if (!_pending_gnss) {
		return;
	}

	_pending_gnss = false;
	// timestamp is when the NAV-PVT arrived, not when the sample is published after the NAV-HPPOSLLH wait. The sensors
	// module subtracts a fixed delay from it and PPS capture extrapolates from it. timestamp_sample stays 0 like the
	// GPS driver, because the receiver latency is unknown here and a value below timestamp is used as is, which would
	// skip the SENS_GNSSn_DELAY correction.
	_gnss.timestamp = _pending_time;
	_gnss.timestamp_sample = 0;
	_gnss.timestamp_time_relative = 0;
	_gnss.device_id = _device_id;
	_gnss.hdop = _hdop;
	_gnss.vdop = _vdop;
	_sensor_gnss_pub.publish(_gnss);
	++_pvt_count;
}

void UbxHpe::flush_stale_gnss(hrt_abstime now)
{
	if (_pending_gnss && now - _pending_time > kHpWait) {
		publish_pending_gnss();
	}
}

void UbxHpe::handle_nav_status(const uint8_t *payload, uint16_t length)
{
	uint8_t spoofing_state = 0;

	if (!ubx_hpe::decode_nav_status(payload, length, spoofing_state)) {
		++_decode_errors;
		return;
	}

	// SEC-SIG distinguishes suspected from detected spoofing, so it wins once the receiver reports it
	if (!_got_sec_sig_spoofing) {
		_gnss.spoofing_state = spoofing_state;
	}
}

void UbxHpe::handle_sec_sig(const uint8_t *payload, uint16_t length)
{
	ubx_hpe::SecSigInfo info;

	if (!ubx_hpe::decode_sec_sig(payload, length, info)) {
		++_decode_errors;
		return;
	}

	sensor_gnss_security_s security;

	if (ubx_hpe::decode_sec_sig_bands(payload, length, security)) {
		security.timestamp = hrt_absolute_time();
		security.timestamp_sample = _sample_time;
		security.device_id = _device_id;
		_sensor_gnss_security_pub.publish(security);
	}

	// MON-RF jammingState is always 0 on receivers that send SEC-SIG v2 or later
	_got_sec_sig_jamming = true;
	_gnss.jamming_state = info.jamming_known ? info.jamming_state : sensor_gnss_s::JAMMING_STATE_UNKNOWN;

	if (info.spoofing_known) {
		_got_sec_sig_spoofing = true;
		_gnss.spoofing_state = info.spoofing_state;
	}
}

void UbxHpe::handle_nav_clock(const uint8_t *payload, uint16_t length)
{
	sensor_gnss_clock_s msg;

	if (!ubx_hpe::decode_nav_clock(payload, length, msg)) {
		++_decode_errors;
		return;
	}

	msg.timestamp = hrt_absolute_time();
	msg.timestamp_sample = _sample_time;
	msg.device_id = _device_id;
	_sensor_gnss_clock_pub.publish(msg);
}

void UbxHpe::handle_mon_sys(const uint8_t *payload, uint16_t length)
{
	sensor_gnss_system_s msg;

	if (!ubx_hpe::decode_mon_sys(payload, length, msg)) {
		++_decode_errors;
		return;
	}

	msg.timestamp = hrt_absolute_time();
	msg.timestamp_sample = _sample_time;
	msg.device_id = _device_id;
	_sensor_gnss_system_pub.publish(msg);
}

void UbxHpe::handle_mon_comms(const uint8_t *payload, uint16_t length)
{
	sensor_gnss_comms_s msg;

	if (!ubx_hpe::decode_mon_comms(payload, length, msg)) {
		++_decode_errors;
		return;
	}

	msg.timestamp = hrt_absolute_time();
	msg.timestamp_sample = _sample_time;
	msg.device_id = _device_id;
	_sensor_gnss_comms_pub.publish(msg);
}

void UbxHpe::handle_rxm_rawx(const uint8_t *payload, uint16_t length)
{
	if (!_raw_decode) {
		return;
	}

	// Member scratch, an epoch is too large for the stack
	sensor_gnss_obs_epoch_s &msg = _obs_epoch;

	if (!ubx_hpe::decode_rxm_rawx(payload, length, msg)) {
		++_decode_errors;
		return;
	}

	msg.timestamp = hrt_absolute_time();
	msg.timestamp_sample = _sample_time;
	msg.device_id = _device_id;
	_sensor_gnss_obs_epoch_pub.publish(msg);
}

void UbxHpe::handle_rxm_sfrbx(const uint8_t *payload, uint16_t length)
{
	if (!_raw_decode) {
		return;
	}

	sensor_gnss_nav_bits_s msg;

	if (!ubx_hpe::decode_rxm_sfrbx(payload, length, msg)) {
		++_decode_errors;
		return;
	}

	msg.timestamp = hrt_absolute_time();
	msg.timestamp_sample = _sample_time;
	msg.device_id = _device_id;
	_sensor_gnss_nav_bits_pub.publish(msg);
}

void UbxHpe::handle_rxm_cor(const uint8_t *payload, uint16_t length)
{
	if (!ubx_hpe::decode_rxm_cor(payload, length, _gnss)) {
		++_decode_errors;
	}
}

void UbxHpe::handle_mon_rf(const uint8_t *payload, uint16_t length)
{
	sensor_gnss_rf_s blocks[ubx_hpe::kMaxRfBlocks];
	uint8_t num_blocks = 0;

	if (!ubx_hpe::decode_mon_rf(payload, length, blocks, num_blocks)) {
		++_decode_errors;
		return;
	}

	const hrt_abstime now = hrt_absolute_time();
	uint8_t worst_state = 0;
	uint8_t worst_indicator = 0;

	for (uint8_t i = 0; i < num_blocks; ++i) {
		sensor_gnss_rf_s &rf = blocks[i];

		// Older receivers do not report the band, MON-SPAN knows the actual center frequency
		if (rf.center_frequency == 0 && rf.block_id < ubx_hpe::kMaxRfBlocks) {
			rf.center_frequency = _span_center[rf.block_id];
		}

		rf.timestamp = now;
		rf.timestamp_sample = _sample_time;
		rf.device_id = _device_id;

		if (rf.block_id < ubx_hpe::kMaxRfBlocks) {
			_sensor_gnss_rf_pub[rf.block_id].publish(rf);
		}

		if (rf.jamming_state > worst_state) {
			worst_state = rf.jamming_state;
		}

		if (rf.jamming_indicator > worst_indicator) {
			worst_indicator = rf.jamming_indicator;
		}
	}

	if (num_blocks > 0) {
		// Noise and AGC follow block 0 as in the generic GPS driver, jamming reports the worst block
		_gnss.noise = blocks[0].noise_per_ms;
		_gnss.automatic_gain_control = blocks[0].automatic_gain_control;
		if (!_got_sec_sig_jamming) {
			_gnss.jamming_state = worst_state;
		}

		_gnss.jamming_indicator = worst_indicator;
	}
}

void UbxHpe::handle_mon_span(const uint8_t *payload, uint16_t length)
{
	sensor_gnss_spectrum_s blocks[ubx_hpe::kMaxRfBlocks];
	uint8_t num_blocks = 0;

	if (!ubx_hpe::decode_mon_span(payload, length, blocks, num_blocks)) {
		++_decode_errors;
		return;
	}

	const hrt_abstime now = hrt_absolute_time();

	for (uint8_t i = 0; i < num_blocks; ++i) {
		blocks[i].timestamp = now;
		blocks[i].timestamp_sample = _sample_time;
		blocks[i].device_id = _device_id;
		_span_center[i] = blocks[i].center_frequency;
		_sensor_gnss_spectrum_pub[i].publish(blocks[i]);
	}
}

void UbxHpe::handle_nav_sat(const uint8_t *payload, uint16_t length)
{
	satellite_info_s info;

	if (!ubx_hpe::decode_nav_sat(payload, length, info)) {
		++_decode_errors;
		return;
	}

	info.timestamp = hrt_absolute_time();
	_satellite_info_pub.publish(info);
}

void UbxHpe::handle_nav_sig(const uint8_t *payload, uint16_t length)
{
	sensor_gnss_signals_s signals;

	if (!ubx_hpe::decode_nav_sig(payload, length, signals)) {
		++_decode_errors;
		return;
	}

	signals.timestamp = hrt_absolute_time();
	signals.timestamp_sample = _sample_time;
	signals.device_id = _device_id;
	_sensor_gnss_signals_pub.publish(signals);
}

int UbxHpe::print_status()
{
	const hrt_abstime now = hrt_absolute_time();
	const double runtime_s = (_start_time > 0 && now > _start_time) ? (double)(now - _start_time) / 1e6 : 0.0;
	const double read_rate = runtime_s > 0.0 ? (double)_bytes_read / runtime_s : 0.0;
	const double write_rate = runtime_s > 0.0 ? (double)_bytes_written / runtime_s : 0.0;
	const double dump_rate = runtime_s > 0.0 ? (double)_dump_messages / runtime_s : 0.0;

	PX4_INFO("device: %s", _device);
	PX4_INFO("baudrate: %lu requested=%lu detected=%lu", (unsigned long)_baudrate,
		 (unsigned long)_requested_baudrate, (unsigned long)_detected_baudrate);
	PX4_INFO("uart open: %s", _uart.isOpen() ? "yes" : "no");

	if (_decode) {
		PX4_INFO("decode: frames=%lu pvt=%lu checksum_errors=%lu oversize=%lu decode_errors=%lu",
			 (unsigned long)_frame_parser.frames(), (unsigned long)_pvt_count,
			 (unsigned long)_frame_parser.checksum_errors(), (unsigned long)_frame_parser.oversize_frames(),
			 (unsigned long)_decode_errors);

	} else {
		PX4_INFO("decode: disabled (UBX_HPE_DECODE)");
	}

	PX4_INFO("output: %s%s", _output_path[0] ? _output_path : "disabled", _exclusive_log_file ? " (exclusive)" : "");
	PX4_INFO("gps_dump: %s instance=%u", _publish_dump ? "enabled" : "disabled", _dump_instance);
	PX4_INFO("receiver config: %s port=UART%u probe=%s configured=%s", _configure_receiver ? "enabled" : "disabled",
		 _receiver_port == ReceiverPort::UART2 ? 2 : 1, _probe_baud ? "yes" : "no",
		 _receiver_configured ? "yes" : "no");
	PX4_INFO("receiver rates: meas=%ums raw=%u sol=%u stat=%u span=%u sfrbx=%u",
		 (unsigned)_meas_rate, _raw_rate, _sol_rate, _stat_rate, _span_rate, _sfrbx_rate);
	PX4_INFO("runtime: %.1fs", runtime_s);
	PX4_INFO("bytes read: %llu", (unsigned long long)_bytes_read);
	PX4_INFO("bytes written: %llu", (unsigned long long)_bytes_written);
	PX4_INFO("rates: read %.1f B/s write %.1f B/s gps_dump %.1f msg/s", read_rate, write_rate, dump_rate);
	PX4_INFO("max chunks: read %u write %u", (unsigned)_max_read_chunk, (unsigned)_max_write_chunk);
	PX4_INFO("gps_dump messages: %llu", (unsigned long long)_dump_messages);
	PX4_INFO("read errors: %llu write errors: %llu partial writes: %llu",
		 (unsigned long long)_read_errors,
		 (unsigned long long)_write_errors,
		 (unsigned long long)_partial_writes);
	PX4_INFO("fsync: count=%llu errors=%llu max=%.3fms",
		 (unsigned long long)_fsync_count,
		 (unsigned long long)_fsync_errors,
		 (double)_max_fsync_latency / 1000.0);
	PX4_INFO("max write latency: %.3fms", (double)_max_write_latency / 1000.0);

	if (_last_byte_time > 0) {
		const hrt_abstime last_byte_age = now > _last_byte_time ? now - _last_byte_time : 0;
		PX4_INFO("last byte: %.3fs ago", (double)last_byte_age / 1e6);

	} else {
		PX4_INFO("last byte: never");
	}

	perf_print_counter(_cycle_perf);
	perf_print_counter(_read_perf);
	perf_print_counter(_write_perf);
	perf_print_counter(_fsync_perf);
	perf_print_counter(_read_error_perf);
	perf_print_counter(_write_error_perf);
	perf_print_counter(_partial_write_perf);
	perf_print_counter(_fsync_error_perf);
	return PX4_OK;
}

int UbxHpe::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Passive raw UART recorder for u-blox HPE receivers such as ZED-X20P and ZED-F9P.

The first revision records receiver bytes to a `.ubx` file and publishes the same incoming bytes on
PX4's existing `gps_dump` uORB topic. It can optionally probe baud rates and configure the selected receiver UART for UBX output before recording.
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("ubx_hpe", "driver");
	PRINT_MODULE_USAGE_COMMAND_DESCR("start", "Start UBX receiver bring-up and recording");
	PRINT_MODULE_USAGE_PARAM_STRING('d', "/dev/ttyS3", "<file:dev>", "UART device", true);
	PRINT_MODULE_USAGE_PARAM_INT('b', 230400, 9600, 4000000, "UART baudrate", true);
	PRINT_MODULE_USAGE_PARAM_STRING('o', kDefaultOutputPath, "<file>", "Override output .ubx path, empty disables file logging", true);
	PRINT_MODULE_USAGE_PARAM_FLAG('x', "Disable gps_dump uORB publication", true);
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
	return 0;
}

extern "C" __EXPORT int ubx_hpe_main(int argc, char *argv[])
{
	return ModuleBase::main(UbxHpe::desc, argc, argv);
}
