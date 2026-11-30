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

// Offline replay of apnt_ins tightly coupled GNSS aiding on a u-blox UBX log. Not part of the firmware build.
//
// - Decodes the GPS L1 C/A ephemerides in the log's RXM-SFRBX messages and compares them with a RINEX 3 navigation file
//   (broadcast ephemeris merged by an independent source) by IODE, parameters and satellite position.
// - Flies the filter over the RXM-RAWX epochs. The IMU is synthesized from the receiver's NAV-PVT velocity (body frame equal
//   to the NED frame, so heading does not matter), the filter starts with an offset, and the result is compared with a
//   post-processed solution (RTKLIB .pos file, UTC).
//
//   g++ -std=c++17 -O2 -I<dir with empty px4_boardconfig.h> -Isrc/lib/matrix -Iplatforms/common/include \
//       -Iplatforms/posix/include -Isrc/modules/apnt_ins src/modules/apnt_ins/replay/apnt_ins_gnss_replay.cpp -o apnt_ins_gnss_replay
//   apnt_ins_gnss_replay log.ubx brdc1.rnx[,brdc2.rnx] truth.pos [mode=2] [start_s=0] [duration_s=1800] [offset_m=15]
//   env: DECODED=1 uses only the ephemerides decoded from the log, LATENCY=0.05 [s], CSV=file writes the error per epoch,
//   IMU_ERRORS=1 adds gyro and accelerometer bias and noise to the synthesized IMU, DBG=1 prints every update
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "apnt_ins_gnss.hpp"
#include "apnt_ins_trajectory.hpp"

using namespace apnt_ins;
using namespace apnt_ins::gnss;

namespace
{

struct RawxMeas {
	uint8_t gnss, sv, sig;
	double pr, cp;
	float dop, cno;
	uint16_t lock, flags;
	float cp_std;
};

struct RawxEpoch {
	double tow;
	int week;
	bool clk_reset;
	std::vector<RawxMeas> m;
};

struct Pvt { double tow; Vec3 vned; double lat, lon, h; };
struct Sfrbx { double tow; uint8_t sv; uint32_t w[10]; };

uint32_t u32(const uint8_t *p) { uint32_t v; memcpy(&v, p, 4); return v; }
uint16_t u16(const uint8_t *p) { uint16_t v; memcpy(&v, p, 2); return v; }
double f64(const uint8_t *p) { double v; memcpy(&v, p, 8); return v; }
float f32(const uint8_t *p) { float v; memcpy(&v, p, 4); return v; }

std::vector<uint8_t> readFile(const char *path)
{
	std::vector<uint8_t> d;
	FILE *f = fopen(path, "rb");

	if (!f) { return d; }

	uint8_t buf[65536];
	size_t n;

	while ((n = fread(buf, 1, sizeof(buf), f)) > 0) { d.insert(d.end(), buf, buf + n); }

	fclose(f);
	return d;
}

double rinexNum(const std::string &s, size_t pos, size_t len = 19)
{
	std::string t = s.size() > pos ? s.substr(pos, len) : "";

	for (auto &c : t) { if (c == 'D' || c == 'd') { c = 'E'; } }

	return atof(t.c_str());
}

// days since 1980-01-06 of a civil date
long daysFromCivil(int y, unsigned m, unsigned d)
{
	y -= m <= 2;
	const long era = (y >= 0 ? y : y - 399) / 400;
	const unsigned yoe = static_cast<unsigned>(y - era * 400);
	const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
	const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
	return era * 146097 + static_cast<long>(doe) - 719468 - 3657; // 1970-01-01 to 1980-01-06 is 3657 days
}

void gpsTime(int y, int mo, int d, int h, int mi, double s, int &week, double &tow)
{
	const double secs = daysFromCivil(y, mo, d) * 86400.0 + h * 3600.0 + mi * 60.0 + s;
	week = static_cast<int>(std::floor(secs / SECONDS_PER_WEEK));
	tow = secs - week * SECONDS_PER_WEEK;
}

std::vector<Ephemeris> readRinexGps(const char *path)
{
	std::vector<Ephemeris> out;
	FILE *f = fopen(path, "r");

	if (!f) { return out; }

	char line[512];
	bool header = true;

	while (fgets(line, sizeof(line), f)) {
		std::string l(line);

		if (header) { if (l.find("END OF HEADER") != std::string::npos) { header = false; } continue; }

		if (l.size() < 3 || l[0] != 'G') { continue; }

		std::string rec[8];
		rec[0] = l;

		for (int i = 1; i < 8; i++) { if (!fgets(line, sizeof(line), f)) { break; } rec[i] = line; }

		Ephemeris e;
		e.prn = static_cast<uint8_t>(atoi(l.substr(1, 2).c_str()));
		int wk;
		double tow;
		gpsTime(atoi(l.substr(4, 4).c_str()), atoi(l.substr(9, 2).c_str()), atoi(l.substr(12, 2).c_str()),
			atoi(l.substr(15, 2).c_str()), atoi(l.substr(18, 2).c_str()), atoi(l.substr(21, 2).c_str()), wk, tow);
		e.toc_week = wk; e.toc = tow;
		e.f0 = rinexNum(l, 23); e.f1 = rinexNum(l, 42); e.f2 = rinexNum(l, 61);
		e.iode = static_cast<uint8_t>(rinexNum(rec[1], 4));
		e.crs = rinexNum(rec[1], 23); e.deln = rinexNum(rec[1], 42); e.M0 = rinexNum(rec[1], 61);
		e.cuc = rinexNum(rec[2], 4); e.e = rinexNum(rec[2], 23); e.cus = rinexNum(rec[2], 42);
		const double sqrtA = rinexNum(rec[2], 61);
		e.A = sqrtA * sqrtA;
		e.toe = rinexNum(rec[3], 4); e.cic = rinexNum(rec[3], 23); e.OMG0 = rinexNum(rec[3], 42); e.cis = rinexNum(rec[3], 61);
		e.i0 = rinexNum(rec[4], 4); e.crc = rinexNum(rec[4], 23); e.omg = rinexNum(rec[4], 42); e.OMGd = rinexNum(rec[4], 61);
		e.idot = rinexNum(rec[5], 4);
		e.toe_week = static_cast<int>(rinexNum(rec[5], 42));
		e.svh = static_cast<uint8_t>(rinexNum(rec[6], 23));
		e.tgd = rinexNum(rec[6], 42);
		e.iodc = static_cast<uint16_t>(rinexNum(rec[6], 61));
		e.valid = e.A > 0 && e.prn >= 1 && e.prn <= MAX_GPS_PRN;

		if (e.valid) { out.push_back(e); }
	}

	fclose(f);
	return out;
}

struct Truth { double tow; Vec3 p; double sdu; int q; };

std::vector<Truth> readPos(const char *path, int leap)
{
	std::vector<Truth> t;
	FILE *f = fopen(path, "r");

	if (!f) { return t; }

	char line[512];

	while (fgets(line, sizeof(line), f)) {
		if (line[0] == '%') { continue; }

		int y, mo, d, h, mi, ns, q;
		double s, lat, lon, ht, sdn, sde, sdu;

		if (sscanf(line, "%d/%d/%d %d:%d:%lf %lf %lf %lf %d %d %lf %lf %lf", &y, &mo, &d, &h, &mi, &s, &lat, &lon, &ht, &q, &ns,
			   &sdn, &sde, &sdu) < 14) { continue; }

		int wk;
		double tow;
		gpsTime(y, mo, d, h, mi, s + leap, wk, tow);
		t.push_back({wk * SECONDS_PER_WEEK + tow, geodeticToEcef(lat * PI / 180.0, lon * PI / 180.0, ht), sdu, q});
	}

	fclose(f);
	return t;
}

double median(std::vector<double> v)
{
	if (v.empty()) { return 0.0; }

	std::sort(v.begin(), v.end());
	return v[v.size() / 2];
}

double percentile(std::vector<double> v, double p)
{
	if (v.empty()) { return 0.0; }

	std::sort(v.begin(), v.end());
	return v[std::min(v.size() - 1, static_cast<size_t>(p * v.size()))];
}

} // namespace

int main(int argc, char **argv)
{
	if (argc < 4) { fprintf(stderr, "usage: %s log.ubx brdc.rnx truth.pos [mode] [start_s] [duration_s] [offset_m]\n", argv[0]); return 1; }

	const int mode = argc > 4 ? atoi(argv[4]) : 2;
	const double start_s = argc > 5 ? atof(argv[5]) : 0.0;
	const double duration = argc > 6 ? atof(argv[6]) : 1800.0;
	const double offset_m = argc > 7 ? atof(argv[7]) : 15.0;
	const double latency = getenv("LATENCY") ? atof(getenv("LATENCY")) : 0.05;
	const bool decoded_only = getenv("DECODED") != nullptr;

	// ---- parse the log
	const std::vector<uint8_t> d = readFile(argv[1]);
	std::vector<RawxEpoch> epochs;
	std::vector<Pvt> pvt;
	std::vector<Sfrbx> sfrbx;
	int ubx_week = 0;

	for (size_t i = 0; i + 8 <= d.size();) {
		if (d[i] != 0xB5 || d[i + 1] != 0x62) { i++; continue; }

		const uint16_t len = u16(&d[i + 4]);

		if (i + 8 + len > d.size()) { break; }

		uint8_t a = 0, b = 0;

		for (size_t k = i + 2; k < i + 6 + len; k++) { a = static_cast<uint8_t>(a + d[k]); b = static_cast<uint8_t>(b + a); }

		if (a != d[i + 6 + len] || b != d[i + 7 + len]) { i++; continue; }

		const uint8_t cls = d[i + 2], id = d[i + 3];
		const uint8_t *p = &d[i + 6];

		if (cls == 0x02 && id == 0x15 && len >= 16) {
			RawxEpoch e;
			e.tow = f64(p);
			e.week = u16(p + 8);
			e.clk_reset = (p[12] & 0x02) != 0;
			ubx_week = e.week;

			for (int k = 0; k < p[11] && 16 + 32 * (k + 1) <= len; k++) {
				const uint8_t *q = p + 16 + 32 * k;
				RawxMeas m;
				m.gnss = q[20]; m.sv = q[21]; m.sig = q[22];
				const uint8_t trk = q[30];
				m.pr = (trk & 1) ? f64(q) : NAN;
				m.cp = (trk & 2) ? f64(q + 8) : NAN;
				m.dop = f32(q + 16);
				m.cno = q[26];
				m.lock = u16(q + 24);
				m.flags = static_cast<uint16_t>(FLAG_DOPPLER_VALID | ((trk & 1) ? FLAG_PSEUDORANGE_VALID : 0)
								| ((trk & 2) ? FLAG_CARRIER_PHASE_VALID : 0) | ((trk & 4) ? FLAG_HALF_CYCLE_VALID : 0));
				m.cp_std = (q[28] & 0x0f) == 0x0f ? NAN : 0.004f * (q[28] & 0x0f);
				e.m.push_back(m);
			}

			epochs.push_back(std::move(e));

		} else if (cls == 0x01 && id == 0x07 && len == 92 && p[20] == 3) {
			Pvt v;
			v.tow = u32(p) * 1e-3 + ubx_week * SECONDS_PER_WEEK;
			v.vned = Vec3(static_cast<int32_t>(u32(p + 48)), static_cast<int32_t>(u32(p + 52)), static_cast<int32_t>(u32(p + 56))) * 1e-3;
			pvt.push_back(v);

		} else if (cls == 0x02 && id == 0x13 && len >= 48 && p[0] == 0 && p[2] == 0 && p[4] >= 10) {
			Sfrbx s;
			s.tow = epochs.empty() ? 0.0 : epochs.back().tow;
			s.sv = p[1];

			for (int k = 0; k < 10; k++) { s.w[k] = u32(p + 8 + 4 * k); }

			sfrbx.push_back(s);
		}

		i += 8 + len;
	}

	printf("log: %zu RAWX epochs, %zu NAV-PVT, %zu GPS L1 C/A SFRBX, week %d\n", epochs.size(), pvt.size(), sfrbx.size(), ubx_week);

	if (epochs.empty() || pvt.empty()) { return 1; }

	// ---- ephemerides: decode from the log and compare with the RINEX file
	std::vector<Ephemeris> brdc;

	for (char *tok = strtok(argv[2], ","); tok; tok = strtok(nullptr, ",")) {
		const std::vector<Ephemeris> part = readRinexGps(tok);
		brdc.insert(brdc.end(), part.begin(), part.end());
	}

	std::vector<Ephemeris> decoded;
	{
		std::unique_ptr<Aiding> aid(new Aiding());
		std::vector<Ephemeris> last(MAX_GPS_PRN + 1);

		for (const Sfrbx &s : sfrbx) {
			if (aid->ingestNavBits(0, 0, s.sv, s.w, 10, ubx_week)) { decoded.push_back(aid->ephemeris(s.sv)); }
		}
	}

	int matched = 0, unmatched = 0;
	double max_dpos = 0.0, max_dclk = 0.0;
	std::vector<double> dposv;

	for (const Ephemeris &e : decoded) {
		const Ephemeris *ref = nullptr;

		for (const Ephemeris &b : brdc) {
			if (b.prn == e.prn && b.iode == e.iode && std::fabs(timeDiff(b.toe_week, b.toe, e.toe_week, e.toe)) < 1.0) { ref = &b; }
		}

		if (!ref) { unmatched++; printf("  decoded PRN %d IODE %d toe %.0f: no match in the RINEX file\n", e.prn, e.iode, e.toe); continue; }

		matched++;

		for (double dt : {0.0, 3600.0, -3600.0}) {
			Vec3 p0, p1;
			double c0, c1;
			ephPosClk(e, e.toe_week, e.toe + dt, p0, c0);
			ephPosClk(*ref, e.toe_week, e.toe + dt, p1, c1);
			max_dpos = std::fmax(max_dpos, (p0 - p1).norm());
			max_dclk = std::fmax(max_dclk, std::fabs(c0 - c1) * C_LIGHT);
			dposv.push_back((p0 - p1).norm());
		}

		if (std::fabs(e.tgd - ref->tgd) > 1e-12 || e.svh != ref->svh || e.iodc != ref->iodc) { printf("  PRN %d: tgd/health/iodc differ\n", e.prn); }
	}

	printf("ephemeris decode: %zu decoded issues, %d matched IODE+toe in the RINEX file, %d unmatched; "
	       "max satellite position difference %.4f m, clock %.4f m (0 expected)\n", decoded.size(), matched, unmatched, max_dpos, max_dclk);

	// ---- truth
	const std::vector<Truth> truth = readPos(argv[3], 18);
	std::vector<Truth> good;

	for (const Truth &t : truth) { if (t.q <= 2 && t.sdu < 2.0) { good.push_back(t); } }

	printf("truth: %zu epochs, %zu usable\n", truth.size(), good.size());

	auto truthAt = [&](double tow, Vec3 &p) {
		// nearest usable epoch within 0.6 s
		size_t lo = 0, hi = good.size();

		while (lo < hi) { const size_t m = (lo + hi) / 2; if (good[m].tow < tow) { lo = m + 1; } else { hi = m; } }

		size_t best = lo < good.size() ? lo : good.size() - 1;

		if (lo > 0 && std::fabs(good[lo - 1].tow - tow) < std::fabs(good[best].tow - tow)) { best = lo - 1; }

		if (std::fabs(good[best].tow - tow) > 0.6) { return false; }

		p = good[best].p;
		return true;
	};
	auto pvtAt = [&](double tow, Vec3 &v) {
		size_t lo = 0, hi = pvt.size();

		while (lo < hi) { const size_t m = (lo + hi) / 2; if (pvt[m].tow < tow) { lo = m + 1; } else { hi = m; } }

		if (lo == 0 || lo >= pvt.size()) { return false; }

		const double a = (tow - pvt[lo - 1].tow) / (pvt[lo].tow - pvt[lo - 1].tow);

		if (pvt[lo].tow - pvt[lo - 1].tow > 0.5) { return false; }

		v = pvt[lo - 1].vned * (1 - a) + pvt[lo].vned * a;
		return true;
	};

	// ---- fly the filter
	const double t_first = epochs.front().week * SECONDS_PER_WEEK + epochs.front().tow;
	double t_start = t_first + start_s;
	Vec3 p_init, v_init_ned;
	size_t e0 = 0;

	while (e0 < epochs.size()) {
		const double te = epochs[e0].week * SECONDS_PER_WEEK + epochs[e0].tow;
		Vec3 pp, vv;

		if (te >= t_start && truthAt(te, pp) && pvtAt(te, vv)) { p_init = pp; v_init_ned = vv; t_start = te; break; }

		e0++;
	}

	if (e0 >= epochs.size()) { fprintf(stderr, "no start epoch with truth\n"); return 1; }

	NedFrameTrajectory tr;
	double lat0, lon0, h0;
	ecefToGeodetic(p_init, lat0, lon0, h0);
	tr.init(p_init, rotNedToEcef(lat0, lon0) * v_init_ned);
	Core core;
	core.init(p_init + Vec3(offset_m, 0.0, 0.0), tr.velocity(), tr.rotation(), Vec3(), Vec3(), 0.0, 0.0);
	std::unique_ptr<Aiding> aid(new Aiding());
	Settings set;
	set.mode = mode;
	std::vector<Ephemeris> use = decoded_only ? decoded : brdc;
	const double dt = 0.01;
	double t = t_start;
	Vec3 last_vned = v_init_ned;
	const bool imu_errors = getenv("IMU_ERRORS") != nullptr;
	std::mt19937 rng(5);
	std::normal_distribution<double> nd(0.0, 1.0);
	size_t ei = e0;
	std::vector<double> herr, verr, perr, verr_v, nis;
	std::vector<double> win_h, win_v;
	double next_report = t_start + 60.0;
	int n_pr = 0;
	FILE *csv = getenv("CSV") ? fopen(getenv("CSV"), "w") : nullptr;
	uint32_t nis_n = 0;
	double nis_sum[3] = {0, 0, 0};
	uint32_t nis_cnt[3] = {0, 0, 0};
	(void)n_pr; (void)nis_n;
	printf("replay: mode %d, start offset %.0f s, duration %.0f s, initial offset %.1f m, latency %.3f s, ephemerides %s\n", mode, t_start - t_first,
	       duration, offset_m, latency, decoded_only ? "decoded from the log" : "RINEX");
	printf("  t[s]   horiz[m] vert[m]  vel[m/s]  amb  sats\n");

	while (t < t_start + duration && ei < epochs.size()) {
		Vec3 vned = last_vned;

		if (pvtAt(t + dt, vned)) { last_vned = vned; } // NAV-PVT gaps: hold the last velocity so the clock keeps propagating

		const ImuStep st = tr.step(vned, dt);
		Vec3 dth = st.dtheta, dvb = st.dvb;

		if (imu_errors) {
			// consumer-grade MEMS: constant biases and white noise at the module defaults
			dth = dth + Vec3(2e-4, -2e-4, 1e-4) * dt + Vec3(nd(rng), nd(rng), nd(rng)) * (5e-4 * std::sqrt(dt));
			dvb = dvb + Vec3(0.05, -0.04, 0.03) * dt + Vec3(nd(rng), nd(rng), nd(rng)) * (0.005 * std::sqrt(dt));
		}

		core.propagate(dth, dvb, dt);
		t += dt;
		const RawxEpoch &ep = epochs[ei];
		const double te = ep.week * SECONDS_PER_WEEK + ep.tow;

		if (t < te + latency) { continue; }

		ei++;

		// newest ephemeris per satellite for this epoch
		for (int prn = 1; prn <= MAX_GPS_PRN; prn++) {
			const Ephemeris *best = nullptr;
			double bd = 1e18;

			for (const Ephemeris &e : use) {
				const double ddt = std::fabs(timeDiff(ep.week, ep.tow, e.toe_week, e.toe));

				if (e.prn == prn && ddt < bd && ddt < 7200.0) { best = &e; bd = ddt; }
			}

			if (best) { aid->setEphemeris(*best); }
		}

		const size_t n = ep.m.size();
		std::vector<uint8_t> gnss(n), sv(n), sig(n);
		std::vector<double> pr(n), cp(n);
		std::vector<float> dop(n), cno(n), cps(n);
		std::vector<uint16_t> lock(n), flags(n);

		for (size_t k = 0; k < n; k++) {
			const RawxMeas &m = ep.m[k];
			gnss[k] = m.gnss; sv[k] = m.sv; sig[k] = m.sig; pr[k] = m.pr; cp[k] = m.cp; dop[k] = m.dop; cno[k] = m.cno;
			cps[k] = m.cp_std; lock[k] = m.lock; flags[k] = m.flags;
		}

		Epoch e;
		e.week = ep.week; e.tow = ep.tow; e.clock_reset = ep.clk_reset; e.num_obs = static_cast<int>(n);
		e.gnss_id = gnss.data(); e.sv_id = sv.data(); e.sig_id = sig.data(); e.pseudorange = pr.data(); e.carrier_cycles = cp.data();
		e.doppler_hz = dop.data(); e.cno = cno.data(); e.carrier_std_cycles = cps.data(); e.locktime_ms = lock.data(); e.flags = flags.data();
		aid->update(core, e, static_cast<hrt_us>(t * 1e6), static_cast<float>(latency), set, [&](Source s, int svn, const UpdateResult &r) {
			if (getenv("DBG")) {
				printf("U %.1f %d %d %.3f %.4f %d\n", t - t_start, static_cast<int>(s), svn, r.innovation, r.innovation_variance, r.rejected);
			}

			if (r.fused) {
				nis_sum[static_cast<int>(s)] += r.innovation * r.innovation / r.innovation_variance;
				nis_cnt[static_cast<int>(s)]++;
			}
		});

		Vec3 pt;
		Vec3 vt;

		if (truthAt(t, pt) && pvtAt(t, vt)) {
			Vec3 err = core.position() - pt;
			double lat, lon, h;
			ecefToGeodetic(core.position(), lat, lon, h);
			const Vec3 en = rotNedToEcef(lat, lon).T() * err;
			const double he = std::hypot(en(0), en(1)), ve = std::fabs(en(2));
			const double vel_err = (core.velocity() - rotNedToEcef(lat, lon) * vt).norm();
			herr.push_back(he); verr.push_back(ve); verr_v.push_back(vel_err); win_h.push_back(he); win_v.push_back(ve);

			if (csv) { fprintf(csv, "%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%d\n", t - t_start, en(0), en(1), en(2), vel_err, core.sigma(IDX_P), core.activeSlots()); }
		}

		if (t >= next_report) {
			printf("  %5.0f  %7.2f  %7.2f  %8.3f  %3d  %3d\n", t - t_start, median(win_h), median(win_v), median(verr_v), core.activeSlots(),
			       aid->healthyEphemerides());
			win_h.clear(); win_v.clear();
			next_report += 60.0;
		}
	}

	const Counters &c = aid->counters();
	const char *names[3] = {"pseudorange", "Doppler", "carrier"};
	printf("\nposition error vs PPK (%zu epochs): horizontal median %.2f m, 95%% %.2f m; vertical median %.2f m, 95%% %.2f m\n", herr.size(),
	       median(herr), percentile(herr, 0.95), median(verr), percentile(verr, 0.95));
	printf("velocity error vs NAV-PVT: median %.3f m/s, 95%% %.3f m/s\n", median(verr_v), percentile(verr_v, 0.95));
	printf("fused/rejected: pseudorange %u/%u, Doppler %u/%u, carrier %u/%u, delta phase %u/%u, dropped %u; healthy %d\n", c.pr_fused, c.pr_rejected, c.dop_fused,
	       c.dop_rejected, c.cp_fused, c.cp_rejected, c.dp_fused, c.dp_rejected, c.dropped, core.healthy());

	for (int i = 0; i < 3; i++) {
		if (nis_cnt[i]) { printf("mean NIS %s: %.2f (1 expected for a consistent filter)\n", names[i], nis_sum[i] / nis_cnt[i]); }
	}

	if (csv) { fclose(csv); }

	return 0;
}
