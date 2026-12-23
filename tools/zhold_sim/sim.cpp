// Host simulation: vertical rail, EDF with spool lag, friction, accel bias/noise.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include "zcore.inc"
static float g_true_err = 0, g_land_v = 0;
static int g_imp_n = 0; static float g_imp_a = 0;
struct Case { const char *name; float tmax_true, gam_true, bias_mg, rect_mg, noise, fric_N, mass_true; int fail_at; float alias_amp = 0; };
int main(int argc, char **argv) {
  Case cases[] = {
    {"nominal model", 2.90f, 1.00f, 0.0f, 0.0f, 0.15f, 0.0f, 1.52f, -1},
    {"realistic: thrust +10%, nonlinear, friction, 3 mg bias, vibration", 3.20f, 1.30f, 3.0f, 2.0f, 0.30f, 1.0f, 1.60f, -1},
    {"bad: 10 mg rectification grows with throttle", 3.20f, 1.30f, 3.0f, 10.0f, 0.30f, 1.0f, 1.60f, -1},
    {"thrust 35% above model (lifts in preload?)", 3.90f, 1.00f, 2.0f, 2.0f, 0.30f, 0.5f, 1.52f, -1},
    {"accelerometer dies mid-hold", 3.20f, 1.30f, 3.0f, 2.0f, 0.30f, 1.0f, 1.60f, 1800},
    {"realistic + rotor alias at LOGGED strength (1.4 m/s^2)", 3.20f, 1.30f, 3.0f, 2.0f, 0.30f, 1.0f, 1.60f, -1, 1.4f},
    {"realistic + rotor alias after the filter fix (0.15 m/s^2)", 3.20f, 1.30f, 3.0f, 2.0f, 0.30f, 1.0f, 1.60f, -1, 0.15f},
  };
  const float G = 9.80665f, dt = 0.005f;
  bool dump = argc > 1;
  for (auto &c : cases) {
    std::mt19937 rng(42); std::normal_distribution<float> nd(0, 1);
    ZCore zc; ZParams p; float vfac = 1.0f;
    if (!zc.start(p, vfac)) { printf("%s: start refused: %s\n", c.name, zc.msg); continue; }
    float z = 0, v = 0, thr = 0; g_true_err = 0; g_land_v = 0;  // true height, speed, actual fan thrust fraction (lagged)
    float zmax = 0, hold_err_max = 0, hold_err_sum = 0; int hold_n = 0, top_hits = 0; float tlift = -1;
    // sensor frame: tilt the deck a bit so "up" isn't exactly +z
    const float tilt = 0.05f;
    FILE *f = dump ? fopen((std::string("/tmp/zsim/") + std::to_string(&c - cases) + ".csv").c_str(), "w") : nullptr;
    if (f) fprintf(f, "t,phase,z_true,z_est,zsp,u\n");
    for (int k = 0; k < 8000 && zc.phase != ZP_DONE; k++) {
      float t = k * dt;
      thr += (zc.u - thr) * (dt / 0.08f);                    // fan spool lag
      float T = c.tmax_true * G * powf(fmaxf(thr, 0), c.gam_true);   // N
      float F = T - c.mass_true * G;
      if (z <= 0 && v <= 0 && F <= c.fric_N) { F = 0; v = 0; }      // sitting on the floor
      else F -= (v > 0 ? 1 : -1) * c.fric_N;
      float acc = F / c.mass_true;
      v += acc * dt; z += v * dt;
      if (z < 0) { z = 0; if (v < 0) { if (-v > g_land_v) g_land_v = -v; g_imp_a = -v / 0.03f; g_imp_n = 6; v = 0; } }
      if (z > 0.5f) { z = 0.5f; if (v > 0) { v = 0; top_hits++; } }
      if (z > 0.002f && tlift < 0) tlift = t;
      // accelerometer: specific force along the rail, projected into a tilted sensor frame
      float sf = (z <= 0 && v == 0 ? 0 : acc) + G;
      float bias = (c.bias_mg + c.rect_mg * thr / 0.55f) * 1e-3f * G;
      static double ph_alias = 0; if (k == 0) ph_alias = 0;
      { float frot = 1450.0f * 22.4f * thr / 60.0f; float fa = fabsf(frot - 200.0f); ph_alias += 2 * M_PI * fa * dt; }
      float meas_up = sf + bias + c.noise * nd(rng) + c.alias_amp * sinf((float)ph_alias) + (g_imp_n > 0 ? (g_imp_n--, g_imp_a) : 0.0f);
      float a[3] = {meas_up * sinf(tilt) + 0.02f * nd(rng), 0.02f * nd(rng), meas_up * cosf(tilt)};
      bool ok = !(c.fail_at >= 0 && k >= c.fail_at);
      zc.step(a, ok, dt, vfac);
      if (zc.msg && !strcmp(zc.msg, "touchdown felt")) g_true_err = zc.drift - z;
      if (zc.msg) { printf("   t=%5.2f  [%s] %s\n", t, ZP_NAME[zc.phase], zc.msg); zc.msg = nullptr; }
      if (z > zmax) zmax = z;
      if (zc.phase == ZP_HOLD) { float e = fabsf(z - p.tgt); hold_err_sum += e; hold_n++; if (e > hold_err_max) hold_err_max = e; }
      if (f && k % 4 == 0) fprintf(f, "%.3f,%d,%.4f,%.4f,%.4f,%.3f\n", t, zc.phase, z, zc.z, zc.zsp, zc.u);
    }
    if (f) fclose(f);
    printf("%s\n   liftoff %.2fs  max height %.0f mm  top-stop hits %d  hold error mean %.0f / max %.0f mm (target %.0f)  drift at touchdown %s%+.0f mm (true %+.0f)  landing speed %.2f m/s  floor hits %d  bias est %.1f mg  hover u %.3f  tmax suggest %.2f\n\n",
           c.name, tlift, zmax * 1000, top_hits, hold_n ? hold_err_sum / hold_n * 1000 : -1, hold_err_max * 1000, p.tgt * 1000,
           zc.touch_seen ? "" : "(no bump) ", zc.drift * 1000, g_true_err * 1000, g_land_v, zc.floor_hits, zc.b / G * 1000, zc.uh, zc.tmax_suggest);
  }
}
