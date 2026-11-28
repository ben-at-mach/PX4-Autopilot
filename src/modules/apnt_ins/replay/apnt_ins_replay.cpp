// Offline replay of apnt_ins_core. Not part of the firmware build.
//
// Reads a dump written by dippy/apnt_soop/filters/export_replay.py (initial state, delayed Iridium events, IMU rows) and writes
// position and velocity once per second. NAIVE=1 applies delayed measurements without compensation, DBG=1 prints each update.
//
//   g++ -std=c++17 -O2 -I<stub dir with empty px4_boardconfig.h> -Isrc/lib/matrix -Iplatforms/common/include \
//       -Iplatforms/posix/include -Isrc/modules/apnt_ins src/modules/apnt_ins/replay/apnt_ins_replay.cpp -o apnt_ins_replay
//   apnt_ins_replay dump.in out.csv
// Replays an export_replay.py dump through apnt_ins_core and writes position and velocity once per second.
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <string>
#include <vector>
#include "apnt_ins_core.hpp"

using namespace apnt_ins;

struct Ev { char k; double tap, tv, cn0, z, aux; Vec3 sp, sv; };

int main(int argc, char **argv)
{
	FILE *f = fopen(argv[1], "r");
	FILE *out = fopen(argv[2], "w");
	char tag[32];
	Vec3 p, v, bg, ba;
	Mat3 R;
	double d, hb, t0;
	std::vector<Ev> ev;

	while (fscanf(f, "%31s", tag) == 1) {
		if (!strcmp(tag, "H")) { fscanf(f, "%lf %lf %lf %lf %lf %lf", &p(0), &p(1), &p(2), &v(0), &v(1), &v(2)); }
		else if (!strcmp(tag, "R")) { for (int i = 0; i < 9; i++) { fscanf(f, "%lf", &R(i / 3, i % 3)); } }
		else if (!strcmp(tag, "B")) { fscanf(f, "%lf %lf %lf %lf %lf %lf %lf %lf %lf", &bg(0), &bg(1), &bg(2), &ba(0), &ba(1), &ba(2), &d, &hb, &t0); }
		else if (!strcmp(tag, "V")) { Ev e{}; e.k = 'V'; fscanf(f, "%lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf", &e.tap, &e.tv, &e.cn0, &e.z, &e.aux, &e.sp(0), &e.sp(1), &e.sp(2), &e.sv(0), &e.sv(1), &e.sv(2)); ev.push_back(e); }
		else if (!strcmp(tag, "P")) { Ev e{}; e.k = 'P'; fscanf(f, "%lf %lf %lf %lf %lf %lf %lf", &e.tap, &e.tv, &e.cn0, &e.z, &e.sp(0), &e.sp(1), &e.sp(2)); ev.push_back(e); }
		else if (!strcmp(tag, "A")) { Ev e{}; e.k = 'A'; e.tv = 0; fscanf(f, "%lf %lf", &e.tap, &e.z); ev.push_back(e); }
		else if (!strcmp(tag, "END_EVENTS")) { break; }
	}

	Core core;
	core.init(p, v, R, bg, ba, d, hb);
	size_t ei = 0;
	double next_out = t0;
	int rr = 0, rrg = 0, pr = 0, prg = 0;
	double t, dt, g[3], a[3];

	while (fscanf(f, "%31s %lf %lf %lf %lf %lf %lf %lf %lf", tag, &t, &dt, &g[0], &g[1], &g[2], &a[0], &a[1], &a[2]) == 9) {
		core.propagate(Vec3(g[0], g[1], g[2]) * dt, Vec3(a[0], a[1], a[2]) * dt, dt);

		while (ei < ev.size() && ev[ei].tap <= t) {
			const Ev &e = ev[ei++];
			const float delay = getenv("NAIVE") ? 0.f : static_cast<float>(t - e.tv);

			if (e.k == 'V') {
				const UpdateResult r = core.updateRangeRate(e.sp, e.sv, e.z, static_cast<float>(e.cn0), delay);
				(r.fused ? rr : rrg)++; if (getenv("DBG")) printf("CU %.4f %.6f %.6f\n", t, r.innovation, r.innovation_variance);

			} else if (e.k == 'P') {
				const UpdateResult r = core.updatePseudorange(e.sp, e.z, static_cast<float>(e.cn0), delay);

				if (!r.skipped) { (r.fused ? pr : prg)++; if (getenv("DBG")) printf("CU %.4f %.6f %.6f\n", t, r.innovation, r.innovation_variance); }

			} else {
				{ const UpdateResult r = core.updateBaro(e.z); if (getenv("DBG")) printf("CU %.4f %.6f %.6f\n", t, r.innovation, r.innovation_variance); }
			}
		}

		while (next_out <= t) {
			fprintf(out, "%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f\n", next_out, core.position()(0), core.position()(1), core.position()(2),
				core.velocity()(0), core.velocity()(1), core.velocity()(2));
			next_out += 1.0;
		}
	}

	printf("rr %d/%d pr %d/%d healthy %d\n", rr, rrg, pr, prg, core.healthy());
	return 0;
}
