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

#include <memory>
#include <random>
#include <vector>

#include "apnt_ins_gnss.hpp"
#include "replay/apnt_ins_trajectory.hpp"

using namespace apnt_ins;
using namespace apnt_ins::gnss;

namespace
{

constexpr int WEEK = 2446;
constexpr double TOW0 = 250000.0;

double wrapPi(double a) { return std::remainder(a, 2.0 * PI); }

Ephemeris makeEph(int prn)
{
	Ephemeris e;
	e.valid = true;
	e.prn = static_cast<uint8_t>(prn);
	e.A = 26560e3 + 1e3 * prn;
	e.e = 0.004 + 0.001 * (prn % 4);
	const int i = prn - 1;
	e.i0 = 0.96 + 0.005 * (prn % 3);
	e.OMG0 = wrapPi((i % 6) * PI / 3.0 + 0.1);
	e.omg = wrapPi(0.3 * prn);
	e.M0 = wrapPi((i / 6) * PI / 2.0 + (i % 6) * 0.26 + 0.05 * prn);
	e.deln = 4e-9;
	e.OMGd = -8.0e-9;
	e.idot = 1e-10;
	e.cuc = 1e-6; e.cus = 2e-6; e.crc = 200.0; e.crs = -50.0; e.cic = 1e-7; e.cis = -1e-7;
	e.toe = TOW0; e.toc = TOW0; e.toe_week = WEEK; e.toc_week = WEEK;
	e.f0 = (prn - 4) * 1e-5; e.f1 = 1e-11; e.f2 = 0.0;
	e.tgd = 5e-9;
	e.iode = 17; e.iodc = 17;
	return e;
}

// Encodes the ephemeris into subframes 1 to 3 the way the receiver delivers them (data in bits 29..6)
void encode(const Ephemeris &e, int tow6, uint32_t w[3][10])
{
	uint8_t sf[3][30] {};
	auto put = [](uint8_t * b, int pos, int len, double v, double lsb) {
		const int64_t q = std::llround(v / lsb);
		setBitU(b, pos, len, static_cast<uint32_t>(q & ((len == 32) ? 0xffffffffll : ((1ll << len) - 1))));
	};
	const double sc = PI;

	for (int s = 0; s < 3; s++) {
		setBitU(sf[s], 24, 17, static_cast<uint32_t>(tow6));
		setBitU(sf[s], 43, 3, static_cast<uint32_t>(s + 1));
	}

	uint8_t *b = sf[0];
	setBitU(b, 48, 10, static_cast<uint32_t>(WEEK % 1024));
	setBitU(b, 48 + 12 + 4, 6, e.svh);
	setBitU(b, 48 + 22, 2, e.iodc >> 8);
	put(b, 48 + 22 + 3 + 87, 8, e.tgd, std::ldexp(1.0, -31));
	setBitU(b, 48 + 22 + 3 + 87 + 8, 8, e.iodc & 0xff);
	put(b, 48 + 22 + 3 + 87 + 16, 16, e.toc, 16.0);
	put(b, 48 + 22 + 3 + 87 + 32, 8, e.f2, std::ldexp(1.0, -55));
	put(b, 48 + 22 + 3 + 87 + 40, 16, e.f1, std::ldexp(1.0, -43));
	put(b, 48 + 22 + 3 + 87 + 56, 22, e.f0, std::ldexp(1.0, -31));

	b = sf[1];
	int i = 48;
	setBitU(b, i, 8, e.iode); i += 8;
	put(b, i, 16, e.crs, std::ldexp(1.0, -5)); i += 16;
	put(b, i, 16, e.deln / sc, std::ldexp(1.0, -43)); i += 16;
	put(b, i, 32, e.M0 / sc, std::ldexp(1.0, -31)); i += 32;
	put(b, i, 16, e.cuc, std::ldexp(1.0, -29)); i += 16;
	put(b, i, 32, e.e, std::ldexp(1.0, -33)); i += 32;
	put(b, i, 16, e.cus, std::ldexp(1.0, -29)); i += 16;
	put(b, i, 32, std::sqrt(e.A), std::ldexp(1.0, -19)); i += 32;
	put(b, i, 16, e.toe, 16.0);

	b = sf[2];
	i = 48;
	put(b, i, 16, e.cic, std::ldexp(1.0, -29)); i += 16;
	put(b, i, 32, e.OMG0 / sc, std::ldexp(1.0, -31)); i += 32;
	put(b, i, 16, e.cis, std::ldexp(1.0, -29)); i += 16;
	put(b, i, 32, e.i0 / sc, std::ldexp(1.0, -31)); i += 32;
	put(b, i, 16, e.crc, std::ldexp(1.0, -5)); i += 16;
	put(b, i, 32, e.omg / sc, std::ldexp(1.0, -31)); i += 32;
	put(b, i, 24, e.OMGd / sc, std::ldexp(1.0, -43)); i += 24;
	setBitU(b, i, 8, e.iode); i += 8;
	put(b, i, 14, e.idot / sc, std::ldexp(1.0, -43));

	for (int s = 0; s < 3; s++) {
		for (int k = 0; k < 10; k++) { w[s][k] = (getBitU(sf[s], k * 24, 24) << 6) | 0x15; } // arbitrary parity bits
	}
}

} // namespace

TEST(ApntInsGnss, LnavDecodeRoundTrip)
{
	const Ephemeris e = makeEph(7);
	uint32_t w[3][10];
	encode(e, 41667, w); // tow 250002 s
	LnavDecoder dec;
	dec.setPrn(7);
	Ephemeris out;
	EXPECT_FALSE(dec.decode(w[0], WEEK, out));
	EXPECT_FALSE(dec.decode(w[1], WEEK, out));
	EXPECT_TRUE(dec.decode(w[2], WEEK, out));
	EXPECT_TRUE(out.valid);
	EXPECT_EQ(out.toe_week, WEEK);
	EXPECT_EQ(out.iode, 17);
	EXPECT_NEAR(out.A, e.A, 0.05); // sqrt(A) has a 2^-19 resolution
	EXPECT_NEAR(out.e, e.e, 1e-9);
	EXPECT_NEAR(out.M0, e.M0, 1e-8);
	EXPECT_NEAR(out.OMG0, e.OMG0, 1e-8);
	EXPECT_NEAR(out.i0, e.i0, 1e-8);
	EXPECT_NEAR(out.omg, e.omg, 1e-8);
	EXPECT_NEAR(out.OMGd, e.OMGd, 1e-12);
	EXPECT_NEAR(out.toe, e.toe, 1e-9);
	EXPECT_NEAR(out.f0, e.f0, 1e-9);
	EXPECT_NEAR(out.tgd, e.tgd, 1e-9);
	Vec3 p0, p1;
	double c0, c1;
	EXPECT_TRUE(ephPosClk(e, WEEK, TOW0 + 1800, p0, c0));
	EXPECT_TRUE(ephPosClk(out, WEEK, TOW0 + 1800, p1, c1));
	EXPECT_LT((p0 - p1).norm(), 0.5); // broadcast quantization

	// the same issue of data again is not a new ephemeris
	EXPECT_FALSE(dec.decode(w[2], WEEK, out));
}

TEST(ApntInsGnss, LnavRejectsInconsistentIssueAndWeekRollover)
{
	Ephemeris e = makeEph(3);
	uint32_t w[3][10], w2[3][10];
	encode(e, 41667, w);
	e.iode = 18; e.iodc = 18;
	encode(e, 41667, w2);
	LnavDecoder dec;
	dec.setPrn(3);
	Ephemeris out;
	dec.decode(w[0], WEEK, out);
	dec.decode(w2[1], WEEK, out);
	EXPECT_FALSE(dec.decode(w[2], WEEK, out)); // subframe 2 belongs to another issue
	EXPECT_FALSE(out.valid);

	// a reference week 1024 weeks later still resolves the 10 bit week
	LnavDecoder dec2;
	dec2.setPrn(3);
	e.iode = 17; e.iodc = 17;
	encode(e, 41667, w);
	dec2.decode(w[0], WEEK + 1024, out);
	dec2.decode(w[1], WEEK + 1024, out);
	EXPECT_TRUE(dec2.decode(w[2], WEEK + 1024, out));
	EXPECT_EQ(out.toe_week, WEEK + 1024);
}

TEST(ApntInsGnss, SatelliteOrbitIsConsistent)
{
	Ephemeris e = makeEph(5);
	e.e = 0.0; e.cuc = e.cus = e.crc = e.crs = e.cic = e.cis = 0; e.deln = 0; e.idot = 0;
	SatState s;
	EXPECT_TRUE(satelliteState(e, WEEK, TOW0 + 600, s));
	EXPECT_NEAR(s.pos.norm(), e.A, 1e-3); // circular orbit
	// ECEF speed of a circular orbit: inertial speed with the Earth rotation removed, so check against the difference quotient
	Vec3 p1, p2;
	double c1;
	EXPECT_TRUE(ephPosClk(e, WEEK, TOW0 + 599.0, p1, c1));
	EXPECT_TRUE(ephPosClk(e, WEEK, TOW0 + 601.0, p2, c1));
	EXPECT_NEAR((p2 - p1).norm() / 2.0, s.vel.norm(), 0.01);
	EXPECT_TRUE(s.vel.norm() > 1000.0 && s.vel.norm() < 4000.0);
	// relativity: zero for a circular orbit, so the clock is the polynomial
	EXPECT_NEAR(s.clk, e.f0 + e.f1 * 600.0, 1e-15);
}

namespace
{

struct Scenario {
	static constexpr int NSV = 24;
	Ephemeris eph[NSV];
	double N_amb[NSV] {};
	std::mt19937 rng{7};
	std::normal_distribution<double> nd{0.0, 1.0};
	double cb0{3.0e5}, gd{0.3};

	Scenario()
	{
		for (int i = 0; i < NSV; i++) { eph[i] = makeEph(i + 1); N_amb[i] = 1e4 * (i + 1); }
	}

	double clockBias(double t) const { return cb0 + gd * (t - TOW0); }

	// Geometric range with Earth rotation during flight, transmit time and satellite state
	double geometry(const Ephemeris &e, const Vec3 &rx, double t, Vec3 &sv_rot, double &clk) const
	{
		double tt = t - 0.075, rho = 0.0;
		Vec3 p;

		for (int k = 0; k < 6; k++) {
			ephPosClk(e, WEEK, tt, p, clk);
			sv_rot = sagnacRotate(p, t - tt);
			rho = (sv_rot - rx).norm();
			tt = t - rho / C_LIGHT;
		}

		return rho;
	}

	struct Meas { double P, L, D, el; };

	bool measure(int i, const Vec3 &rx, const Vec3 &v, double t, double sig_p, double sig_l, double sig_d, Meas &m)
	{
		Vec3 sv;
		double clk;
		const double rho = geometry(eph[i], rx, t, sv, clk);
		double lat, lon, h;
		ecefToGeodetic(rx, lat, lon, h);
		const Vec3 up(std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon), std::sin(lat));
		m.el = std::asin((sv - rx).dot(up) / (sv - rx).norm());

		if (m.el < 0.2) { return false; }

		const double trop = troposphereDelay(h, m.el);
		const double hh = 0.1;
		Vec3 s1, s2;
		double c1, c2;
		const double r1 = geometry(eph[i], rx - v * hh, t - hh, s1, c1);
		const double r2 = geometry(eph[i], rx + v * hh, t + hh, s2, c2);
		const double rdot = (r2 - r1) / (2 * hh);
		const double clk_rate = (c2 - c1) / (2 * hh);
		const double cb = clockBias(t);
		m.P = rho + cb - C_LIGHT * clk + C_LIGHT * eph[i].tgd + trop + sig_p * nd(rng);
		m.L = rho + cb - C_LIGHT * clk - trop + L1_WAVELENGTH * N_amb[i] + sig_l * nd(rng);
		m.D = -(rdot + gd - C_LIGHT * clk_rate) / L1_WAVELENGTH + sig_d * nd(rng) / L1_WAVELENGTH;
		return true;
	}
};

struct RunResult {
	double pos_err{0}, vel_err{0}, max_nees{0};
	Counters cnt;
	int n_amb{0};
	bool healthy{false};
};

// Straight-and-turning flight, 100 Hz IMU, 1 Hz epochs delivered 0.1 s late
RunResult runScenario(int mode, double slip_time = -1.0, double slip_cycles = 0.0, bool flag_slip = false, double duration = 150.0)
{
	Scenario sc;
	std::unique_ptr<Aiding> aid(new Aiding());

	for (int i = 0; i < Scenario::NSV; i++) { aid->setEphemeris(sc.eph[i]); }

	const double lat0 = 0.6, lon0 = -2.0, h0 = 800.0;
	NedFrameTrajectory tr;
	const Mat3 R0 = rotNedToEcef(lat0, lon0);
	tr.init(geodeticToEcef(lat0, lon0, h0), R0 * Vec3(60.0, 0.0, -1.0));
	Core core;
	core.init(tr.position() + Vec3(12.0, -9.0, 8.0), tr.velocity() + Vec3(0.3, -0.2, 0.2), tr.rotation(), Vec3(), Vec3(), 0.0, 0.0);
	std::mt19937 rng(11);
	std::normal_distribution<double> nd(0.0, 1.0);
	const double dt = 0.01, delay = 0.1;
	const int steps = static_cast<int>(duration / dt);
	const int lag = static_cast<int>(delay / dt);
	std::vector<ImuStep> hist;
	hist.reserve(steps + 1);
	ImuStep s0;
	s0.p = tr.position(); s0.v = tr.velocity(); s0.R = tr.rotation();
	hist.push_back(s0);
	RunResult res;
	double err2 = 0.0, verr2 = 0.0;
	int n_err = 0;
	Settings set;
	set.mode = mode;
	uint8_t gnss[Scenario::NSV], sv[Scenario::NSV], sig[Scenario::NSV];
	double pr[Scenario::NSV], cp[Scenario::NSV];
	float dop[Scenario::NSV], cno[Scenario::NSV], cps[Scenario::NSV];
	uint16_t lock[Scenario::NSV], flags[Scenario::NSV];
	double lock_t0[Scenario::NSV] {};

	for (int k = 1; k <= steps; k++) {
		const double t = TOW0 + k * dt;
		const double psi = 0.01 * (k * dt);
		const ImuStep st = tr.step(R0 * Vec3(60.0 * std::cos(psi), 60.0 * std::sin(psi), -1.0 * std::cos(0.05 * k * dt)), dt);
		hist.push_back(st);
		core.propagate(st.dtheta + Vec3(nd(rng), nd(rng), nd(rng)) * (5e-4 * dt * 3.0),
			       st.dvb + Vec3(nd(rng), nd(rng), nd(rng)) * (0.02 * dt * 3.0), dt);

		if (k % 100 == 0 && k > lag) {
			// the epoch was measured 0.1 s ago
			const ImuStep &tru = hist[k - lag];
			const double tm = t - delay;
			Ephemeris dummy;
			(void)dummy;
			int n = 0;

			for (int i = 0; i < Scenario::NSV; i++) {
				Scenario::Meas m;

				if (!sc.measure(i, tru.p, tru.v, tm, 1.0, 0.003, 0.05, m)) { continue; }

				gnss[n] = GNSS_ID_GPS; sv[n] = static_cast<uint8_t>(i + 1); sig[n] = SIG_ID_GPS_L1CA;
				pr[n] = m.P;
				cp[n] = m.L / L1_WAVELENGTH;

				if (slip_time > 0 && tm - TOW0 >= slip_time && i == 2) { cp[n] += slip_cycles; }

				dop[n] = static_cast<float>(m.D);
				cno[n] = static_cast<float>(35.0 + 15.0 * std::sin(m.el));
				cps[n] = 0.01f;
				lock[n] = static_cast<uint16_t>(std::fmin(65535.0, (tm - TOW0) * 1000.0));

				if (flag_slip && slip_time > 0 && tm - TOW0 >= slip_time && i == 2) {
					if (lock_t0[i] == 0.0) { lock_t0[i] = tm; }

					lock[n] = static_cast<uint16_t>((tm - lock_t0[i]) * 1000.0);
				}

				flags[n] = FLAG_PSEUDORANGE_VALID | FLAG_CARRIER_PHASE_VALID | FLAG_DOPPLER_VALID | FLAG_HALF_CYCLE_VALID;
				n++;
			}

			Epoch ep;
			ep.week = WEEK; ep.tow = tm + sc.clockBias(tm) / C_LIGHT; ep.num_obs = n;
			ep.gnss_id = gnss; ep.sv_id = sv; ep.sig_id = sig; ep.pseudorange = pr; ep.carrier_cycles = cp;
			ep.doppler_hz = dop; ep.cno = cno; ep.carrier_std_cycles = cps; ep.locktime_ms = lock; ep.flags = flags;
			aid->update(core, ep, static_cast<hrt_us>(t * 1e6), static_cast<float>(delay), set,
			[](Source, int, const UpdateResult &) {});
		}

		if (t - TOW0 > duration - 30.0) {
			err2 += (core.position() - st.p).norm() * (core.position() - st.p).norm();
			verr2 += (core.velocity() - st.v).norm() * (core.velocity() - st.v).norm();
			n_err++;
			Vec3 e = core.position() - st.p;
			float nees = 0.f;

			for (int i = 0; i < 3; i++) { nees += static_cast<float>(e(i) * e(i)) / core.covariance()(i, i); }

			res.max_nees = std::fmax(res.max_nees, nees / 3.0);
		}
	}

	res.pos_err = std::sqrt(err2 / n_err);
	res.vel_err = std::sqrt(verr2 / n_err);
	res.cnt = aid->counters();
	res.n_amb = core.activeSlots();
	res.healthy = core.healthy();
	return res;
}

} // namespace

TEST(ApntInsGnss, PseudorangeDopplerConverges)
{
	const RunResult r = runScenario(1);
	std::printf("PR+Doppler: pos %.2f m, vel %.3f m/s, mean NEES/3 %.2f, fused pr %u dop %u rejected %u/%u dropped %u\n", r.pos_err,
		    r.vel_err, r.max_nees, r.cnt.pr_fused, r.cnt.dop_fused, r.cnt.pr_rejected, r.cnt.dop_rejected, r.cnt.dropped);
	EXPECT_TRUE(r.healthy);
	EXPECT_LT(r.pos_err, 3.0);
	EXPECT_LT(r.vel_err, 0.15);
	EXPECT_EQ(r.cnt.cp_fused, 0u);
	EXPECT_EQ(r.n_amb, 0);
	EXPECT_LT(r.cnt.pr_rejected + r.cnt.dop_rejected, 3u);
}

TEST(ApntInsGnss, CarrierPhaseImprovesVelocityAndPosition)
{
	const RunResult a = runScenario(1);
	const RunResult b = runScenario(2);
	std::printf("carrier: pos %.2f m (PR+Doppler %.2f), vel %.3f m/s (%.3f), ambiguities %d, fused cp %u rejected %u, NEES/3 %.2f\n",
		    b.pos_err, a.pos_err, b.vel_err, a.vel_err, b.n_amb, b.cnt.cp_fused, b.cnt.cp_rejected, b.max_nees);
	EXPECT_TRUE(b.healthy);
	EXPECT_GT(b.n_amb, 4);
	EXPECT_GT(b.cnt.cp_fused, 400u);
	EXPECT_LT(b.vel_err, a.vel_err);
	EXPECT_LT(b.pos_err, a.pos_err);
	EXPECT_LT(b.cnt.cp_rejected, 3u);
}

TEST(ApntInsGnss, DeltaPhaseImprovesVelocityWithoutAmbiguities)
{
	const RunResult a = runScenario(1);
	const RunResult d = runScenario(3);
	std::printf("delta phase: pos %.2f m (PR+Doppler %.2f), vel %.3f m/s (%.3f), ambiguities %d, fused dp %u rejected %u, NEES/3 %.2f\n",
		    d.pos_err, a.pos_err, d.vel_err, a.vel_err, d.n_amb, d.cnt.dp_fused, d.cnt.dp_rejected, d.max_nees);
	EXPECT_TRUE(d.healthy);
	EXPECT_EQ(d.n_amb, 0);
	EXPECT_GT(d.cnt.dp_fused, 400u);
	EXPECT_LT(d.vel_err, a.vel_err);
	EXPECT_LT(d.cnt.dp_rejected, d.cnt.dp_fused / 40);
}

TEST(ApntInsGnss, DeltaPhaseSurvivesUnflaggedCycleSlip)
{
	const RunResult r = runScenario(3, 60.0, 30.0, false);
	std::printf("delta phase slip: pos %.2f m, vel %.3f m/s, dp rejected %u\n", r.pos_err, r.vel_err, r.cnt.dp_rejected);
	EXPECT_TRUE(r.healthy);
	EXPECT_LT(r.vel_err, 0.15);
	EXPECT_GT(r.cnt.dp_rejected, 0u);
	EXPECT_LT(r.cnt.dp_rejected, r.cnt.dp_fused / 40);
}

TEST(ApntInsGnss, UnflaggedCycleSlipIsRecovered)
{
	const RunResult clean = runScenario(2);
	const RunResult slip = runScenario(2, 60.0, 30.0, false);    // 5.7 m, beyond what the float ambiguity can absorb
	const RunResult flagged = runScenario(2, 60.0, 7.0, true);   // 1.3 m, caught by the lock time reset
	std::printf("slip: clean %.2f m, unflagged %.2f m (rejected cp %u), flagged %.2f m (rejected cp %u)\n", clean.pos_err, slip.pos_err,
		    slip.cnt.cp_rejected, flagged.pos_err, flagged.cnt.cp_rejected);
	EXPECT_TRUE(slip.healthy);
	EXPECT_GT(slip.cnt.cp_rejected, 0u);
	EXPECT_LT(slip.pos_err, clean.pos_err + 1.0);
	EXPECT_LT(flagged.pos_err, clean.pos_err + 1.0);
}

TEST(ApntInsGnss, NoSolutionWithoutEnoughEphemerides)
{
	Scenario sc;
	std::unique_ptr<Aiding> aid(new Aiding());

	for (int i = 0; i < 3; i++) { aid->setEphemeris(sc.eph[i]); }

	Core core;
	const Vec3 p = geodeticToEcef(0.6, -2.0, 800.0);
	core.init(p, Vec3(), Mat3(), Vec3(), Vec3(), 0.0, 0.0);
	uint8_t gnss[Scenario::NSV], sv[Scenario::NSV], sig[Scenario::NSV];
	double pr[Scenario::NSV], cp[Scenario::NSV];
	float dop[Scenario::NSV], cno[Scenario::NSV];
	uint16_t lock[Scenario::NSV], flags[Scenario::NSV];
	int n = 0;

	for (int i = 0; i < Scenario::NSV; i++) {
		Scenario::Meas m;

		if (!sc.measure(i, p, Vec3(), TOW0, 0, 0, 0, m)) { continue; }

		gnss[n] = 0; sv[n] = static_cast<uint8_t>(i + 1); sig[n] = 0; pr[n] = m.P; cp[n] = 0; dop[n] = static_cast<float>(m.D);
		cno[n] = 45; lock[n] = 1000; flags[n] = FLAG_PSEUDORANGE_VALID | FLAG_DOPPLER_VALID; n++;
	}

	Epoch ep;
	ep.week = WEEK; ep.tow = TOW0; ep.num_obs = n; ep.gnss_id = gnss; ep.sv_id = sv; ep.sig_id = sig; ep.pseudorange = pr;
	ep.carrier_cycles = cp; ep.doppler_hz = dop; ep.cno = cno; ep.carrier_std_cycles = nullptr; ep.locktime_ms = lock;
	ep.flags = flags;
	Settings set;
	set.mode = 1;
	EXPECT_FALSE(aid->update(core, ep, 0, 0.f, set, [](Source, int, const UpdateResult &) {}));
	EXPECT_FALSE(core.gnssClockSet()); // fewer than four satellites with an ephemeris
	EXPECT_EQ(aid->healthyEphemerides(), 3);
}
