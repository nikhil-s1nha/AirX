// Replay logged LSM6DSOX accel (plotter CSV, long format) through the Z-hold core.
// Usage: replay <csv> <run_start_s> <run_end_s> [core-variant-label]
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <vector>
#include <string>
#include <array>
#include "zcore.inc"
int main(int argc, char **argv) {
  if (argc < 4) { fprintf(stderr, "usage: replay log.csv start end\n"); return 1; }
  double t0 = atof(argv[2]), t1 = atof(argv[3]);
  FILE *f = fopen(argv[1], "r"); char line[256];
  std::map<double, std::array<float,3>> acc; std::map<double, int> have;
  if (!fgets(line, sizeof line, f)) return 1;
  while (fgets(line, sizeof line, f)) {
    char *c1 = strchr(line, ','); if (!c1) continue; *c1 = 0; char *c2 = strchr(c1 + 1, ','); if (!c2) continue; *c2 = 0;
    int ax = !strcmp(line, "lsm6dsox/accel/x") ? 0 : !strcmp(line, "lsm6dsox/accel/y") ? 1 : !strcmp(line, "lsm6dsox/accel/z") ? 2 : -1;
    if (ax < 0) continue;
    double t = atof(c1 + 1); acc[t][ax] = atof(c2 + 1); have[t] |= 1 << ax;
  }
  fclose(f);
  ZCore zc; ZParams p;
  if (!zc.start(p, 1.0f)) { printf("start refused: %s\n", zc.msg); return 0; }
  double last = -1; int n = 0;
  for (auto &kv : acc) {
    double t = kv.first; if (t < t0 || t > t1 || have[t] != 7) continue;
    float dt = last < 0 ? 0.01f : (float)(t - last); last = t;
    float a[3] = {kv.second[0], kv.second[1], kv.second[2]};
    int ph = zc.phase;
    float u = zc.step(a, true, dt, 1.0f);
    n++;
    if (zc.msg) { printf("  t=%6.2f  [%s -> %s] u=%.3f  %s\n", t, ZP_NAME[ph], ZP_NAME[zc.phase], u, zc.msg); zc.msg = nullptr; }
    else if (ph != zc.phase) printf("  t=%6.2f  %s -> %s  u=%.3f\n", t, ZP_NAME[ph], ZP_NAME[zc.phase], u);
    if (zc.phase == ZP_DONE) break;
  }
  printf("  end: phase %s after %d samples; learned bias %.3f m/s^2, gref %.3f\n", ZP_NAME[zc.phase], n, zc.b, zc.gref);
}
