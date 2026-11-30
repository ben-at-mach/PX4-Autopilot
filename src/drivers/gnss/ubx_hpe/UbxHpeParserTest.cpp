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

#include <gtest/gtest.h>

#include <string.h>
#include <vector>

#include "UbxHpeParser.hpp"

using namespace ubx_hpe;

namespace
{

constexpr float kPiF = 3.14159265358979f;

void put_u16(std::vector<uint8_t> &v, size_t off, uint16_t x) { v[off] = x & 0xff; v[off + 1] = x >> 8; }
void put_u32(std::vector<uint8_t> &v, size_t off, uint32_t x) { for (int i = 0; i < 4; ++i) { v[off + i] = (x >> (8 * i)) & 0xff; } }

std::vector<uint8_t> frame(uint8_t cls, uint8_t id, const std::vector<uint8_t> &payload)
{
	std::vector<uint8_t> f {0xb5, 0x62, cls, id, static_cast<uint8_t>(payload.size() & 0xff),
				static_cast<uint8_t>(payload.size() >> 8)};
	f.insert(f.end(), payload.begin(), payload.end());
	uint8_t a = 0, b = 0;

	for (size_t i = 2; i < f.size(); ++i) { a += f[i]; b += a; }

	f.push_back(a);
	f.push_back(b);
	return f;
}

struct Capture {
	int count {0};
	uint8_t cls {0};
	uint8_t id {0};
	std::vector<uint8_t> payload;
};

void capture(void *ctx, uint8_t cls, uint8_t id, const uint8_t *p, uint16_t len)
{
	auto *c = static_cast<Capture *>(ctx);
	++c->count;
	c->cls = cls;
	c->id = id;
	c->payload.assign(p, p + len);
}

std::vector<uint8_t> pvt_payload()
{
	std::vector<uint8_t> p(92, 0);
	put_u16(p, 4, 2026); p[6] = 6; p[7] = 8; p[8] = 12; p[9] = 30; p[10] = 15;
	p[11] = 0x07;
	put_u32(p, 16, 500000000); // nano
	p[20] = 3; p[21] = 0x01; p[23] = 27;
	put_u32(p, 24, static_cast<uint32_t>(-1223456789)); // lon
	put_u32(p, 28, 377654321); // lat
	put_u32(p, 32, 30000); put_u32(p, 36, 28500);
	put_u32(p, 40, 1200); put_u32(p, 44, 2500);
	put_u32(p, 48, 1000); put_u32(p, 52, static_cast<uint32_t>(-2000)); put_u32(p, 56, 500);
	put_u32(p, 60, 2236);
	put_u32(p, 64, 27000000); // 270 deg
	put_u32(p, 68, 150); put_u32(p, 72, 100000);
	return p;
}

} // namespace

TEST(UbxHpeFrameParser, ExtractsFrameAcrossChunks)
{
	const auto f = frame(0x01, 0x07, pvt_payload());
	FrameParser parser;
	Capture cap;

	for (size_t i = 0; i < f.size(); i += 7) {
		parser.parse(f.data() + i, std::min<size_t>(7, f.size() - i), capture, &cap);
	}

	EXPECT_EQ(cap.count, 1);
	EXPECT_EQ(cap.cls, 0x01);
	EXPECT_EQ(cap.id, 0x07);
	EXPECT_EQ(cap.payload.size(), 92u);
}

TEST(UbxHpeFrameParser, RejectsBadChecksumAndResyncs)
{
	auto bad = frame(0x01, 0x04, std::vector<uint8_t>(18, 1));
	bad.back() ^= 0xff;
	auto good = frame(0x01, 0x04, std::vector<uint8_t>(18, 2));
	std::vector<uint8_t> stream {0x00, 0xb5, 0xb5};
	stream.insert(stream.end(), bad.begin(), bad.end());
	stream.insert(stream.end(), good.begin(), good.end());

	FrameParser parser;
	Capture cap;
	parser.parse(stream.data(), stream.size(), capture, &cap);

	EXPECT_EQ(cap.count, 1);
	EXPECT_EQ(cap.payload[0], 2);
	EXPECT_EQ(parser.checksum_errors(), 1u);
}

TEST(UbxHpeFrameParser, SkipsOversizeFrameWithoutLosingNext)
{
	const auto big = frame(0x01, 0x43, std::vector<uint8_t>(FrameParser::kMaxPayload + 1, 0));
	const auto good = frame(0x01, 0x04, std::vector<uint8_t>(18, 3));
	std::vector<uint8_t> stream = big;
	stream.insert(stream.end(), good.begin(), good.end());

	FrameParser parser;
	Capture cap;
	parser.parse(stream.data(), stream.size(), capture, &cap);

	EXPECT_EQ(cap.count, 1);
	EXPECT_EQ(cap.id, 0x04);
	EXPECT_EQ(parser.oversize_frames(), 1u);
}

TEST(UbxHpeDecode, NavPvt)
{
	sensor_gnss_s g {};
	ASSERT_TRUE(decode_nav_pvt(pvt_payload().data(), 92, g));
	EXPECT_NEAR(g.latitude, 37.7654321, 1e-9);
	EXPECT_NEAR(g.longitude, -122.3456789, 1e-9);
	EXPECT_NEAR(g.altitude_msl, 28.5, 1e-6);
	EXPECT_NEAR(g.altitude_ellipsoid, 30.0, 1e-6);
	EXPECT_NEAR(g.eph, 1.2f, 1e-6);
	EXPECT_NEAR(g.vel_east, -2.0f, 1e-6);
	EXPECT_NEAR(g.course, -M_PI_2, 1e-5); // 270 deg wraps to -90 deg
	EXPECT_EQ(g.fix_type, sensor_gnss_s::FIX_TYPE_3D);
	EXPECT_EQ(g.satellites_used, 27);
	// 2026-06-08 12:30:15.5 UTC
	EXPECT_EQ(g.time_utc_usec, 1780921815500000ull);
	EXPECT_FALSE(decode_nav_pvt(pvt_payload().data(), 91, g));
}

TEST(UbxHpeDecode, NavPvtFixTypes)
{
	auto p = pvt_payload();
	sensor_gnss_s g {};

	p[21] = 0x01 | (2 << 6);
	decode_nav_pvt(p.data(), 92, g);
	EXPECT_EQ(g.fix_type, sensor_gnss_s::FIX_TYPE_RTK_FIXED);

	p[21] = 0x01 | (1 << 6);
	decode_nav_pvt(p.data(), 92, g);
	EXPECT_EQ(g.fix_type, sensor_gnss_s::FIX_TYPE_RTK_FLOAT);

	p[21] = 0x01 | 0x02;
	decode_nav_pvt(p.data(), 92, g);
	EXPECT_EQ(g.fix_type, sensor_gnss_s::FIX_TYPE_RTCM_CODE_DIFFERENTIAL);

	p[21] = 0x00; // fix not ok
	decode_nav_pvt(p.data(), 92, g);
	EXPECT_EQ(g.fix_type, 0);
	EXPECT_FALSE(g.vel_ned_valid);

	p[21] = 0x01;
	p[11] = 0x03; // not fully resolved
	decode_nav_pvt(p.data(), 92, g);
	EXPECT_EQ(g.time_utc_usec, 0u);
}

TEST(UbxHpeDecode, NavDop)
{
	std::vector<uint8_t> p(18, 0);
	put_u16(p, 6, 150); put_u16(p, 10, 120); put_u16(p, 12, 90);
	float h, v, pd;
	ASSERT_TRUE(decode_nav_dop(p.data(), 18, h, v, pd));
	EXPECT_NEAR(pd, 1.5f, 1e-6);
	EXPECT_NEAR(v, 1.2f, 1e-6);
	EXPECT_NEAR(h, 0.9f, 1e-6);
}

TEST(UbxHpeDecode, MonRf)
{
	std::vector<uint8_t> p(4 + 2 * 24, 0);
	p[1] = 2;

	for (int i = 0; i < 2; ++i) {
		const size_t o = 4 + i * 24;
		p[o] = i; p[o + 1] = 0x01 + i; p[o + 2] = 2; p[o + 3] = 1;
		put_u16(p, o + 12, 100 + i); put_u16(p, o + 14, 4000 + i);
		p[o + 16] = 10 * (i + 1); p[o + 17] = 0xfe; p[o + 18] = 50; p[o + 19] = 3; p[o + 20] = 60;
		p[o + 21] = i == 0 ? 1 : 0;
	}

	sensor_gnss_rf_s rf[kMaxRfBlocks];
	uint8_t n = 0;
	ASSERT_TRUE(decode_mon_rf(p.data(), p.size(), rf, n));
	ASSERT_EQ(n, 2);
	EXPECT_EQ(rf[0].center_frequency, 1575420000u);
	EXPECT_EQ(rf[1].center_frequency, 0u);
	EXPECT_EQ(rf[1].block_id, 1);
	EXPECT_EQ(rf[1].jamming_state, 2);
	EXPECT_EQ(rf[1].noise_per_ms, 101);
	EXPECT_EQ(rf[1].automatic_gain_control, 4001);
	EXPECT_EQ(rf[1].jamming_indicator, 20);
	EXPECT_EQ(rf[0].i_offset, -2);
	EXPECT_FALSE(decode_mon_rf(p.data(), p.size() - 1, rf, n));
}

TEST(UbxHpeDecode, MonSpan)
{
	std::vector<uint8_t> p(4 + 272, 0);
	p[1] = 1;
	p[4] = 7; p[4 + 255] = 9;
	put_u32(p, 4 + 256, 128000000); put_u32(p, 4 + 260, 500000); put_u32(p, 4 + 264, 1575420000);
	p[4 + 268] = 12;

	sensor_gnss_spectrum_s sp[kMaxRfBlocks];
	uint8_t n = 0;
	ASSERT_TRUE(decode_mon_span(p.data(), p.size(), sp, n));
	ASSERT_EQ(n, 1);
	EXPECT_EQ(sp[0].spectrum[0], 7);
	EXPECT_EQ(sp[0].spectrum[255], 9);
	EXPECT_EQ(sp[0].spectrum_span, 128000000u);
	EXPECT_EQ(sp[0].center_frequency, 1575420000u);
	EXPECT_EQ(sp[0].programmable_gain_amplifier, 12);
}

TEST(UbxHpeDecode, NavSatUsedFirstAndMapping)
{
	const int num = 50;
	std::vector<uint8_t> p(8 + num * 12, 0);
	p[5] = num;

	for (int i = 0; i < num; ++i) {
		const size_t o = 8 + i * 12;
		p[o] = (i % 2) ? 2 : 0;   // Galileo / GPS
		p[o + 1] = 1 + (i % 30);
		p[o + 2] = 40;
		p[o + 3] = (i == 3) ? 0xf6 : 45; // -10 deg for one
		put_u16(p, o + 4, 180);
		put_u32(p, o + 8, (i < 45 && i >= 20) ? 0x08 : 0); // 25 used
	}

	satellite_info_s info;
	ASSERT_TRUE(decode_nav_sat(p.data(), p.size(), info));
	EXPECT_EQ(info.count, 40);

	for (int i = 0; i < 25; ++i) { EXPECT_EQ(info.used[i], 1) << i; }

	for (int i = 25; i < 40; ++i) { EXPECT_EQ(info.used[i], 0) << i; }

	EXPECT_EQ(info.svid[0], 1 + (20 % 30)); // sat 20, GPS
	EXPECT_EQ(info.svid[1], 1 + (21 % 30) + 210); // sat 21, Galileo
	EXPECT_EQ(info.azimuth[0], 127);
	EXPECT_EQ(info.elevation[0], 45);
	EXPECT_EQ(info.elevation[25 + 3], 0); // sat 3, below horizon, clamped
}

TEST(UbxHpeDecode, SvidMapping)
{
	EXPECT_EQ(satellite_info_svid(3, 3), 161);
	EXPECT_EQ(satellite_info_svid(3, 10), 37);
	EXPECT_EQ(satellite_info_svid(6, 5), 69);
	EXPECT_EQ(satellite_info_svid(5, 2), 194);
	EXPECT_EQ(satellite_info_svid(1, 131), 131);
	EXPECT_EQ(satellite_info_svid(0, 40), 255);
	EXPECT_EQ(satellite_info_svid(7, 1), 255);
}

TEST(UbxHpeDecode, NavSigUsedFirstAndTruncation)
{
	const int num = 140;
	std::vector<uint8_t> p(8 + num * 16, 0);
	p[5] = num;

	for (int i = 0; i < num; ++i) {
		const size_t o = 8 + i * 16;
		p[o] = 2; p[o + 1] = i + 1; p[o + 2] = i % 2 ? 5 : 0; p[o + 3] = 0;
		put_u16(p, o + 4, static_cast<uint16_t>(-5));
		p[o + 6] = 38; p[o + 7] = 7; p[o + 8] = 4; p[o + 9] = 8;
		put_u16(p, o + 10, i >= 130 ? 0x09 : 0x01); // last 10 used
	}

	sensor_gnss_signals_s s;
	ASSERT_TRUE(decode_nav_sig(p.data(), p.size(), s));
	EXPECT_EQ(s.total, 140);
	EXPECT_EQ(s.count, 128);

	for (int i = 0; i < 10; ++i) { EXPECT_TRUE(s.flags[i] & sensor_gnss_signals_s::FLAG_PR_USED); }

	EXPECT_FALSE(s.flags[10] & sensor_gnss_signals_s::FLAG_PR_USED);
	EXPECT_EQ(s.sv_id[0], 131);
	EXPECT_EQ(s.pr_res[0], -5);
	EXPECT_EQ(s.cno[0], 38);
	EXPECT_EQ(s.quality[0], 7);
	EXPECT_EQ(s.iono_model[0], 8);
}

TEST(UbxHpeDecode, NavHpPosLlh)
{
	std::vector<uint8_t> p(36, 0);
	put_u32(p, 4, 123456);
	put_u32(p, 8, static_cast<uint32_t>(-1223456789)); // lon
	put_u32(p, 12, 377654321);                         // lat
	put_u32(p, 16, 30000); put_u32(p, 20, 28500);
	p[24] = static_cast<uint8_t>(-45); p[25] = 67; p[26] = 5; p[27] = static_cast<uint8_t>(-3);
	put_u32(p, 28, 125); put_u32(p, 32, 250); // 0.1 mm

	sensor_gnss_s g {};
	uint32_t itow = 0;
	bool applied = false;
	ASSERT_TRUE(decode_nav_hpposllh(p.data(), p.size(), g, itow, applied));
	EXPECT_TRUE(applied);
	EXPECT_EQ(itow, 123456u);
	EXPECT_NEAR(g.longitude, -122.3456789 - 45e-9, 1e-11);
	EXPECT_NEAR(g.latitude, 37.7654321 + 67e-9, 1e-11);
	EXPECT_NEAR(g.altitude_ellipsoid, 30.0005, 1e-9);
	EXPECT_NEAR(g.altitude_msl, 28.4997, 1e-9);
	EXPECT_NEAR(g.eph, 0.0125f, 1e-7);
	EXPECT_NEAR(g.epv, 0.025f, 1e-7);

	sensor_gnss_s untouched {};
	p[3] = 0x01; // invalidLlh
	ASSERT_TRUE(decode_nav_hpposllh(p.data(), p.size(), untouched, itow, applied));
	EXPECT_FALSE(applied);
	EXPECT_EQ(untouched.latitude, 0.0);
	EXPECT_FALSE(decode_nav_hpposllh(p.data(), 35, untouched, itow, applied));
}

TEST(UbxHpeDecode, NavPvtItow)
{
	auto p = pvt_payload();
	put_u32(p, 0, 987654);
	uint32_t itow = 0;
	ASSERT_TRUE(nav_pvt_itow(p.data(), p.size(), itow));
	EXPECT_EQ(itow, 987654u);
}

TEST(UbxHpeDecode, NavStatusSpoofing)
{
	std::vector<uint8_t> p(16, 0);
	p[7] = 3 << 3;
	uint8_t s = 0;
	ASSERT_TRUE(decode_nav_status(p.data(), p.size(), s));
	EXPECT_EQ(s, 3);
	p[7] = 0x07; // psmState bits must not leak in
	ASSERT_TRUE(decode_nav_status(p.data(), p.size(), s));
	EXPECT_EQ(s, 0);
	EXPECT_FALSE(decode_nav_status(p.data(), 15, s));
}

TEST(UbxHpeDecode, SecSig)
{
	SecSigInfo info;
	// v3: jamDetEnabled, jamState 2 (warning), spfDetEnabled, spfState 2
	std::vector<uint8_t> p {3, static_cast<uint8_t>(0x01 | (2 << 1) | 0x08 | (2 << 4)), 0, 0};
	ASSERT_TRUE(decode_sec_sig(p.data(), p.size(), info));
	EXPECT_TRUE(info.jamming_known);
	EXPECT_EQ(info.jamming_state, sensor_gnss_s::JAMMING_STATE_DETECTED);
	EXPECT_TRUE(info.spoofing_known);
	EXPECT_EQ(info.spoofing_state, 2);

	p[1] = static_cast<uint8_t>(0x01 | (1 << 1) | (3 << 4)); // spoofing detection disabled bit clear, spfState ignored by flag
	ASSERT_TRUE(decode_sec_sig(p.data(), p.size(), info));
	EXPECT_EQ(info.jamming_state, sensor_gnss_s::JAMMING_STATE_OK);
	EXPECT_FALSE(info.spoofing_known);

	p[1] = 2 << 1; // jamming detection disabled
	ASSERT_TRUE(decode_sec_sig(p.data(), p.size(), info));
	EXPECT_FALSE(info.jamming_known);
	EXPECT_EQ(info.jamming_state, 0);

	std::vector<uint8_t> v1 {1, 0, 0, 0, static_cast<uint8_t>(0x01 | (1 << 1))}; // jamFlags at offset 4
	ASSERT_TRUE(decode_sec_sig(v1.data(), v1.size(), info));
	EXPECT_EQ(info.jamming_state, sensor_gnss_s::JAMMING_STATE_OK);
	EXPECT_FALSE(decode_sec_sig(v1.data(), 4, info));
}

TEST(UbxHpeDecode, RxmCor)
{
	std::vector<uint8_t> p(12, 0);
	put_u32(p, 4, 2 | (1 << 5) | (2 << 7)); // SPARTN, error free, used
	sensor_gnss_s g {};
	ASSERT_TRUE(decode_rxm_cor(p.data(), p.size(), g));
	EXPECT_EQ(g.corrections_protocol, sensor_gnss_s::CORRECTIONS_PROTOCOL_SPARTN);
	EXPECT_FALSE(g.corrections_crc_failed);
	EXPECT_EQ(g.corrections_msg_used, sensor_gnss_s::CORRECTIONS_MSG_USED_USED);

	put_u32(p, 4, 1 | (2 << 5) | (1 << 7)); // RTCM3, erroneous, not used
	ASSERT_TRUE(decode_rxm_cor(p.data(), p.size(), g));
	EXPECT_EQ(g.corrections_protocol, sensor_gnss_s::CORRECTIONS_PROTOCOL_RTCM3);
	EXPECT_TRUE(g.corrections_crc_failed);
	EXPECT_EQ(g.corrections_msg_used, sensor_gnss_s::CORRECTIONS_MSG_USED_NOT_USED);

	put_u32(p, 4, 30);
	ASSERT_TRUE(decode_rxm_cor(p.data(), p.size(), g));
	EXPECT_EQ(g.corrections_protocol, sensor_gnss_s::CORRECTIONS_PROTOCOL_QZSS_L6);
	EXPECT_FALSE(decode_rxm_cor(p.data(), 7, g));
}

TEST(UbxHpeDecode, NavRelPosNed)
{
	std::vector<uint8_t> p(64, 0);
	p[0] = 1;
	put_u16(p, 2, 42);
	put_u32(p, 4, 345600000);
	put_u32(p, 8, 150);                          // N 1.50 m
	put_u32(p, 12, static_cast<uint32_t>(-200)); // E -2.00 m
	put_u32(p, 16, 10);                          // D 0.10 m
	put_u32(p, 20, 250);                         // length 2.50 m
	put_u32(p, 24, 27000000);                    // 270 deg
	p[32] = 5; p[33] = static_cast<uint8_t>(-5); p[34] = 0; p[35] = 10; // 0.1 mm parts
	put_u32(p, 36, 100); put_u32(p, 40, 200); put_u32(p, 44, 300); put_u32(p, 48, 150); // 0.1 mm
	put_u32(p, 52, 50000);                       // 0.5 deg
	put_u32(p, 60, 0x01 | 0x04 | (2 << 3) | 0x20 | 0x100); // fixOK, relPosValid, carrier fixed, moving base, heading valid

	sensor_gnss_relative_s r {};
	uint32_t itow = 0;
	ASSERT_TRUE(decode_nav_relposned(p.data(), 64, r, itow));
	EXPECT_EQ(itow, 345600000u);
	EXPECT_EQ(r.reference_station_id, 42);
	EXPECT_NEAR(r.position[0], 1.5005f, 1e-6);   // 150 cm + 5 * 0.1 mm
	EXPECT_NEAR(r.position[1], -2.0005f, 1e-6);  // -200 cm - 5 * 0.1 mm
	EXPECT_NEAR(r.position_length, 2.501f, 1e-6); // 250 cm + 10 * 0.1 mm
	EXPECT_NEAR(r.position_accuracy[1], 0.02f, 1e-7);
	EXPECT_NEAR(r.accuracy_length, 0.015f, 1e-7);
	EXPECT_TRUE(r.carrier_solution_fixed);
	EXPECT_FALSE(r.carrier_solution_floating);
	EXPECT_TRUE(r.moving_base_mode);
	EXPECT_TRUE(r.heading_valid);
	EXPECT_NEAR(r.heading, -M_PI_2, 1e-5);
	EXPECT_NEAR(r.heading_accuracy, 0.5f * kPiF / 180.f, 1e-6);

	put_u32(p, 60, 0x01 | 0x04 | (1 << 3) | 0x100); // carrier float: no heading
	ASSERT_TRUE(decode_nav_relposned(p.data(), 64, r, itow));
	EXPECT_FALSE(r.heading_valid);
	EXPECT_TRUE(std::isnan(r.heading));
	EXPECT_TRUE(r.carrier_solution_floating);

	put_u32(p, 60, 0x01 | 0x04 | (2 << 3) | 0x100);
	put_u32(p, 20, 1500); // 15 m baseline exceeds the heading limit
	ASSERT_TRUE(decode_nav_relposned(p.data(), 64, r, itow));
	EXPECT_FALSE(r.heading_valid);

	EXPECT_FALSE(decode_nav_relposned(p.data(), 63, r, itow));
}

TEST(UbxHpeDecode, NavDaHeading)
{
	std::vector<uint8_t> p(60, 0);
	p[0] = 2;
	put_u32(p, 4, 1000);
	put_u32(p, 8, 500); put_u32(p, 12, 500); put_u32(p, 16, 0); // mm
	put_u32(p, 20, 707);
	put_u32(p, 24, 4500000); // 45 deg
	put_u32(p, 32, 3); put_u32(p, 36, 4); put_u32(p, 40, 5); put_u32(p, 44, 2); // mm
	put_u32(p, 48, 20000); // 0.2 deg
	put_u32(p, 56, 0x01 | 0x04 | (2 << 3) | 0x40); // headingValid is bit 6 here

	sensor_gnss_relative_s r {};
	uint32_t itow = 0;
	ASSERT_TRUE(decode_nav_daheading(p.data(), 60, r, itow));
	EXPECT_EQ(itow, 1000u);
	EXPECT_NEAR(r.position[0], 0.5f, 1e-6);
	EXPECT_NEAR(r.position_length, 0.707f, 1e-6);
	EXPECT_NEAR(r.position_accuracy[2], 0.005f, 1e-7);
	EXPECT_TRUE(r.heading_valid);
	EXPECT_NEAR(r.heading, M_PI_4, 1e-5);
	EXPECT_NEAR(r.heading_accuracy, 0.2f * kPiF / 180.f, 1e-6);

	put_u32(p, 56, 0x01 | 0x04 | (2 << 3) | 0x100); // the RELPOSNED heading bit is not the DAHEADING one
	ASSERT_TRUE(decode_nav_daheading(p.data(), 60, r, itow));
	EXPECT_FALSE(r.heading_valid);
	EXPECT_FALSE(decode_nav_daheading(p.data(), 59, r, itow));
}

TEST(UbxHpeDecode, UtcFromItow)
{
	EXPECT_EQ(utc_from_itow(5000, 0, 0), 0u);
	EXPECT_EQ(utc_from_itow(5250, 1000000000, 5000), 1000250000ull);
	EXPECT_EQ(utc_from_itow(4750, 1000000000, 5000), 999750000ull);
	// Across the GPS week rollover the epoch is 20 ms earlier, not a week later
	EXPECT_EQ(utc_from_itow(604799990, 2000000000, 10), 2000000000ull - 20000);
}

TEST(UbxHpeDecode, SecSigBands)
{
	std::vector<uint8_t> p(4 + 3 * 4, 0);
	p[0] = 2;
	p[1] = 0x01 | (2 << 1) | 0x08 | (1 << 4); // jam enabled, warning, spoof enabled, no spoofing
	p[3] = 3;
	put_u32(p, 4, 1575420);
	put_u32(p, 8, 1227600 | (1u << 24));
	put_u32(p, 12, 1176450);

	sensor_gnss_security_s s {};
	ASSERT_TRUE(decode_sec_sig_bands(p.data(), p.size(), s));
	EXPECT_TRUE(s.jamming_detection_enabled);
	EXPECT_EQ(s.jamming_state, sensor_gnss_security_s::STATE_WARNING);
	EXPECT_EQ(s.spoofing_state, sensor_gnss_security_s::SPOOFING_STATE_OK);
	ASSERT_EQ(s.count, 3);
	EXPECT_EQ(s.total, 3);
	EXPECT_EQ(s.center_frequency_khz[1], 1227600u);
	EXPECT_FALSE(s.jammed[0]);
	EXPECT_TRUE(s.jammed[1]);

	// A claimed count larger than the payload only yields the entries present
	p[3] = 10;
	ASSERT_TRUE(decode_sec_sig_bands(p.data(), p.size(), s));
	EXPECT_EQ(s.count, 3);
	EXPECT_EQ(s.total, 10);
}

TEST(UbxHpeDecode, NavClock)
{
	std::vector<uint8_t> p(20, 0);
	put_u32(p, 4, static_cast<uint32_t>(-1234));
	put_u32(p, 8, 56);
	put_u32(p, 12, 7);
	put_u32(p, 16, 900);
	sensor_gnss_clock_s c {};
	ASSERT_TRUE(decode_nav_clock(p.data(), 20, c));
	EXPECT_EQ(c.clock_bias_ns, -1234);
	EXPECT_EQ(c.clock_drift_nsps, 56);
	EXPECT_EQ(c.time_accuracy_ns, 7u);
	EXPECT_EQ(c.frequency_accuracy_pps, 900u);
	EXPECT_FALSE(decode_nav_clock(p.data(), 19, c));
}

TEST(UbxHpeDecode, MonSys)
{
	std::vector<uint8_t> p(24, 0);
	p[0] = 1; p[1] = 2; p[2] = 30; p[3] = 40; p[4] = 50; p[5] = 60; p[6] = 7; p[7] = 8;
	put_u32(p, 8, 3600);
	put_u16(p, 12, 1); put_u16(p, 14, 2); put_u16(p, 16, 3);
	sensor_gnss_system_s s {};
	ASSERT_TRUE(decode_mon_sys(p.data(), 24, s));
	EXPECT_EQ(s.boot_type, sensor_gnss_system_s::BOOT_TYPE_WATCHDOG);
	EXPECT_EQ(s.cpu_load, 30);
	EXPECT_EQ(s.mem_usage_max, 60);
	EXPECT_EQ(s.io_usage_max, 8);
	EXPECT_EQ(s.run_time_s, 3600u);
	EXPECT_EQ(s.notice_count, 1);
	EXPECT_EQ(s.warning_count, 2);
	EXPECT_EQ(s.error_count, 3);
	EXPECT_FALSE(decode_mon_sys(p.data(), 17, s));
}

TEST(UbxHpeDecode, MonComms)
{
	std::vector<uint8_t> p(8 + 2 * 40, 0);
	p[1] = 2;
	p[2] = 0x01 | (3 << 2); // alloc... mem error, output on UART2
	p[4] = 0; p[5] = 5; p[6] = 0xff; p[7] = 0xff;

	for (int n = 0; n < 2; ++n) {
		const size_t o = 8 + n * 40;
		put_u16(p, o, 0x0100 + n);
		put_u16(p, o + 2, 11);
		put_u32(p, o + 4, 1000 + n);
		p[o + 8] = 5; p[o + 9] = 6;
		put_u16(p, o + 10, 12);
		put_u32(p, o + 12, 2000 + n);
		p[o + 16] = 7; p[o + 17] = 8;
		put_u16(p, o + 18, 9);
		put_u16(p, o + 20, 100 + n); put_u16(p, o + 22, 200 + n);
		put_u32(p, o + 36, 42 + n);
	}

	sensor_gnss_comms_s c {};
	ASSERT_TRUE(decode_mon_comms(p.data(), p.size(), c));
	EXPECT_EQ(c.count, 2);
	EXPECT_EQ(c.tx_errors, 1);
	EXPECT_EQ(c.output_port, sensor_gnss_comms_s::OUTPUT_PORT_UART2);
	EXPECT_EQ(c.protocol_id[1], 5);
	EXPECT_EQ(c.port_id[1], 0x0101);
	EXPECT_EQ(c.tx_bytes[1], 1001u);
	EXPECT_EQ(c.rx_bytes[0], 2000u);
	EXPECT_EQ(c.rx_peak_usage[0], 8);
	EXPECT_EQ(c.messages[4], 101);
	EXPECT_EQ(c.messages[5], 201);
	EXPECT_EQ(c.skipped_bytes[1], 43u);
	EXPECT_FALSE(decode_mon_comms(p.data(), p.size() - 1, c));
}

namespace
{

void put_f64(std::vector<uint8_t> &v, size_t off, double x)
{
	uint64_t u;
	memcpy(&u, &x, 8);
	put_u32(v, off, static_cast<uint32_t>(u));
	put_u32(v, off + 4, static_cast<uint32_t>(u >> 32));
}

void put_f32(std::vector<uint8_t> &v, size_t off, float x)
{
	uint32_t u;
	memcpy(&u, &x, 4);
	put_u32(v, off, u);
}

} // namespace

TEST(UbxHpeDecode, RxmRawx)
{
	std::vector<uint8_t> p(16 + 2 * 32, 0);
	put_f64(p, 0, 345600.25);
	put_u16(p, 8, 2400);
	p[10] = 18;
	p[11] = 2;
	p[12] = 0x01; // leap seconds known
	p[13] = 1;

	// GPS L1 with everything valid
	size_t o = 16;
	put_f64(p, o, 22000000.5);
	put_f64(p, o + 8, 115000000.25);
	put_f32(p, o + 16, -1234.5f);
	p[o + 20] = 0; p[o + 21] = 12; p[o + 22] = 0; p[o + 23] = 0;
	put_u16(p, o + 24, 64500);
	p[o + 26] = 45;
	p[o + 27] = 3;    // 0.01 * 2^3 = 0.08 m
	p[o + 28] = 5;    // 0.004 * 5 = 0.02 cycles
	p[o + 29] = 2;    // 0.002 * 4 = 0.008 Hz
	p[o + 30] = 0x0f; // pr, cp, half cycle valid, half cycle subtracted

	// GLONASS slot k = -2, carrier phase invalid
	o += 32;
	put_f64(p, o, 21000000.0);
	put_f64(p, o + 8, 99.0);
	put_f32(p, o + 16, 10.f);
	p[o + 20] = 6; p[o + 21] = 3; p[o + 22] = 0; p[o + 23] = 5; // freqId = k + 7
	p[o + 26] = 33;
	p[o + 28] = 0x0f;
	p[o + 30] = 0x01;

	sensor_gnss_obs_epoch_s e {};
	ASSERT_TRUE(decode_rxm_rawx(p.data(), p.size(), e));
	EXPECT_EQ(e.num_obs, 2);
	EXPECT_FALSE(e.truncated);
	EXPECT_EQ(e.gps_week, 2400);
	EXPECT_EQ(e.leap_seconds, 18);
	EXPECT_NEAR(e.tow_s, 345600.25, 1e-9);
	EXPECT_EQ(e.sv_id[0], 12);
	EXPECT_DOUBLE_EQ(e.pseudorange_m[0], 22000000.5);
	EXPECT_DOUBLE_EQ(e.carrier_phase_cycles[0], 115000000.25);
	EXPECT_FLOAT_EQ(e.doppler_hz[0], -1234.5f);
	EXPECT_EQ(e.locktime_ms[0], 64500);
	EXPECT_FLOAT_EQ(e.cno_dbhz[0], 45.f);
	EXPECT_NEAR(e.pseudorange_std_m[0], 0.08f, 1e-6);
	EXPECT_NEAR(e.carrier_phase_std_cycles[0], 0.02f, 1e-6);
	EXPECT_NEAR(e.doppler_std_hz[0], 0.008f, 1e-6);
	EXPECT_EQ(e.flags[0], 1 | 2 | 4 | 8 | 16);
	EXPECT_EQ(e.freq_id[0], 0);

	EXPECT_EQ(e.freq_id[1], -2);
	EXPECT_TRUE(std::isnan(e.carrier_phase_cycles[1]));
	EXPECT_TRUE(std::isnan(e.carrier_phase_std_cycles[1]));
	EXPECT_EQ(e.flags[1], 1 | 4);

	p[12] = 0; // leap seconds unknown
	ASSERT_TRUE(decode_rxm_rawx(p.data(), p.size(), e));
	EXPECT_EQ(e.leap_seconds, sensor_gnss_obs_epoch_s::LEAP_SECONDS_UNKNOWN);

	EXPECT_FALSE(decode_rxm_rawx(p.data(), p.size() - 1, e));
}

TEST(UbxHpeDecode, RxmRawxTruncated)
{
	const unsigned n = 70;
	std::vector<uint8_t> p(16 + n * 32, 0);
	p[11] = n;

	for (unsigned i = 0; i < n; ++i) { p[16 + i * 32 + 21] = i + 1; }

	sensor_gnss_obs_epoch_s e {};
	ASSERT_TRUE(decode_rxm_rawx(p.data(), p.size(), e));
	EXPECT_EQ(e.num_obs, sensor_gnss_obs_epoch_s::MAX_OBS);
	EXPECT_TRUE(e.truncated);
	EXPECT_EQ(e.sv_id[63], 64);
}

TEST(UbxHpeDecode, RxmSfrbx)
{
	std::vector<uint8_t> p(8 + 10 * 4, 0);
	p[0] = 6; p[1] = 4; p[2] = 0; p[3] = 9; p[4] = 10; p[5] = 17; p[6] = 2;

	for (int i = 0; i < 10; ++i) { put_u32(p, 8 + 4 * i, 0xa0000000u + i); }

	sensor_gnss_nav_bits_s b {};
	ASSERT_TRUE(decode_rxm_sfrbx(p.data(), p.size(), b));
	EXPECT_EQ(b.gnss_id, 6);
	EXPECT_EQ(b.sv_id, 4);
	EXPECT_EQ(b.freq_id, 2);
	EXPECT_EQ(b.channel, 17);
	EXPECT_EQ(b.num_words, 10);
	EXPECT_EQ(b.words[9], 0xa0000009u);
	EXPECT_FALSE(decode_rxm_sfrbx(p.data(), p.size() - 4, b));

	// 16 word signals fit
	std::vector<uint8_t> q(8 + 16 * 4, 0);
	q[4] = 16;
	put_u32(q, 8 + 15 * 4, 77);
	ASSERT_TRUE(decode_rxm_sfrbx(q.data(), q.size(), b));
	EXPECT_EQ(b.num_words, 16);
	EXPECT_EQ(b.words[15], 77u);
}

TEST(UbxHpeDecode, UtcConversion)
{
	EXPECT_EQ(utc_to_usec(1970, 1, 1, 0, 0, 0, 0), 0u);
	EXPECT_EQ(utc_to_usec(2000, 3, 1, 0, 0, 0, 0), 951868800ull * 1000000);
	EXPECT_EQ(utc_to_usec(2024, 2, 29, 23, 59, 59, 999000000), 1709251199999000ull);
}
