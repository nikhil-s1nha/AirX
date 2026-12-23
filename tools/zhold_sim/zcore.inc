// ZCORE-BEGIN ------------------------------------------------------------------
// fx(): float -> text. The SAMD core's printf (newlib-nano) prints %f as nothing, so every decimal in a
// message goes through this (16 rotating buffers: up to 16 calls, fxs counts as 2, in one printf).
static const char *fx(float v, int dec) {
  static char buf[16][16]; static uint8_t k = 0;
  char *b = buf[k++ & 15];
  if (!(v == v)) { strcpy(b, "nan"); return b; }
  long m = dec >= 3 ? 1000 : dec == 2 ? 100 : dec == 1 ? 10 : 1;
  long q = lroundf(fabsf(v) * m);
  if (dec <= 0) snprintf(b, 16, "%s%ld", v < 0 && q ? "-" : "", q);
  else snprintf(b, 16, "%s%ld.%0*ld", v < 0 && q ? "-" : "", q / m, dec > 3 ? 3 : dec, q % m);
  return b;
}
static const char *fxs(float v, int dec) {       // with a sign: +3.0 / -3.0
  const char *t = fx(v, dec);
  if (t[0] == '-') return t;
  static char buf[4][17]; static uint8_t k = 0; char *b = buf[k++ & 3];
  snprintf(b, 17, "+%s", t); return b;
}
// Throttle-only height hold on a vertical rail (no TVC). Pure C++: the same code
// runs in the firmware and in the host simulation.
//
// Sensors: LSM6DSOX accelerometer only. Height is NOT observable from an
// accelerometer, so the Kalman filter can only (a) learn the accel bias while the
// vehicle is known to be still on the rail floor, with the fan spinning, and
// (b) use the rail floor as a constraint (z >= 0). Everything else is dead
// reckoning, and the error grows with time squared: keep flights short.
//
// Sequence: SPIN (fan up to a low throttle) -> CAL (gravity direction and size)
// -> PRELOAD (throttle to ~80 % of the modelled hover, still on the floor:
// zero-velocity updates learn the accel bias with the fan's vibration) -> LIFT
// (throttle creeps up while the estimate dead-reckons from the learned bias, until
// the accelerometer sees liftoff: that throttle is the real hover point, friction
// and thrust-model error included. No zero-velocity updates here: the slow start
// of the motion would be absorbed into the bias) ->
// CLIMB -> HOLD -> DESC (position-controlled down to where the estimate says the
// floor is) -> SINK (open loop: thrust 3 % under the learned hover, 3 % less each
// second, until the landing bump is felt; it comes down whatever the estimate's
// drift or the rail friction, and the estimate's height at the bump is the drift)
// -> SETTLE (throttle to 0, on the floor) -> DONE. BLIND = sensor trouble.
#include <math.h>
#include <stdio.h>

struct ZParams {
  float tgt     = 0.15f;  // hold height above the rail floor (m)
  float hold_s  = 2.0f;   // time at the hold height (s)
  float climb   = 0.15f;  // setpoint climb rate (m/s)
  float desc    = 0.15f;  // setpoint descent rate (m/s)
  float amax    = 0.6f;   // setpoint acceleration limit (m/s^2): smooth starts and stops
  float ceil_m  = 0.40f;  // estimated height that forces a descent (rail travel is 0.50 m)
  float mass    = 1.52f;  // moving mass incl. rail carriage (kg)
  float tmax    = 2.90f;  // static thrust at full throttle, 22.4 V (kgf)
  float tgam    = 1.00f;  // thrust ~ u^tgam (1 = the stand's linear assumption)
  float kp      = 9.0f;   // (m/s^2) per m
  float kd      = 4.8f;   // (m/s^2) per (m/s)
  float ki      = 1.0f;   // (m/s^2) per (m s)
  float umax    = 0.75f;  // throttle fraction cap
  float ucal    = 0.50f;  // calibration spin, as a fraction of hover throttle
  float upre    = 0.80f;  // preload throttle, as a fraction of the modelled hover throttle
  float pre_s   = 3.0f;   // preload time on the floor (bias averaging)
  float lift_rate = 0.08f;// throttle creep while waiting for liftoff (fraction/s)
  float lift_acc  = 0.30f;// (unused since stand-2.0: liftoff is judged on climb, see lift_z/lift_v)
  float lift_z    = 0.015f;// liftoff: shadow-integrated climb above this (m) ...
  float lift_v    = 0.05f; // ... and climbing faster than this (m/s), together. Both are scaled
  float vib_ref   = 0.25f; //   up by (current vibration / vib_ref) when the IMU is shaking more than this
  float vib_max   = 0.8f; // vertical vibration (rms, m/s^2) above which height can't be estimated: abort
  float bump      = 2.0f; // upward jolt that counts as touchdown (m/s^2)
  float sink0     = 0.97f;// SINK: start thrust as a fraction of the learned hover thrust
  float sink_rate = 0.03f;// SINK: thrust fraction removed per second
  float sink_min  = 0.60f;// SINK: never below this fraction (it is down long before)
  float qa      = 0.30f;  // accel noise incl. vibration, 1 sigma (m/s^2)
  float qb      = 0.0005f;// accel bias random walk (m/s^2 per sqrt s)
};

enum ZPhase { ZP_SPIN, ZP_CAL, ZP_PRELOAD, ZP_LIFT, ZP_CLIMB, ZP_HOLD, ZP_DESC, ZP_SINK, ZP_SETTLE, ZP_BLIND, ZP_DONE };
static const char *const ZP_NAME[] = {"SPIN", "CAL", "PRELOAD", "LIFT", "CLIMB", "HOLD", "DESC", "SINK", "SETTLE", "BLIND", "DONE"};

struct ZCore {
  static constexpr float G = 9.80665f;
  ZParams p;
  int   phase = ZP_DONE;
  float tp = 0, tflight = 0;            // time in phase, time since CLIMB began
  float up[3] = {0, 0, 1}, gref = G;    // gravity direction and size (sensor frame)
  double sum[3] = {0, 0, 0}; int n = 0;
  float z = 0, v = 0, b = 0, P[3][3];   // estimate: height, vertical speed, accel bias
  float zsp = 0, vsp = 0, integ = 0, u = 0, uh = 0.5f, acmd = 0, avert = 0;
  float vsp_prev = 0;                   // for the setpoint-acceleration feedforward

  float u_from = 0;                     // start throttle of a ramp
  float drift = 0;                      // unconstrained height estimate at touchdown (m): the dead-reckoning error
  bool  touch_seen = false;             // landing bump detected (else drift is read at the end of SETTLE)
  float zf = 0, vf = 0;                 // unconstrained copy (no floor clamp) for the drift report
  float meff = 1.52f;                   // thrust (kgf) that holds it up: model, then measured at liftoff
  float tmax_suggest = 0;               // set if it lifted during preload
  float u_lift = 0;                     // throttle at liftoff (0 = not yet)
  float lwin[10]; int lw = 0;           // recent accel above bias (liftoff detector)
  int   floor_hits = 0;                 // flight samples where the estimate hit the floor
  double lift_sum = 0; int lift_n = 0;
  double s2[6] = {0, 0, 0, 0, 0, 0};    // CAL: sums of a_i*a_j (xx yy zz xy xz yz) for the vibration level
  float vib = 0;                        // CAL: vertical vibration, rms (m/s^2)
  float sz = 0, sv = 0;                 // liftoff detector: leaky shadow integration of accel above bias
  float vibp = 0;                       // PRELOAD: running vertical vibration estimate (rms)

  char  mbuf[112];                      // formatted event text
  const char *msg = nullptr;            // event for the caller to print, then clear

  static float clampf(float x, float lo, float hi) { return x < lo ? lo : x > hi ? hi : x; }

  // Throttle fraction for a thrust (kgf) at the current pack voltage factor.
  float uFor(float t_kgf, float vfac) const {
    if (t_kgf <= 0) return 0;
    float r = t_kgf / (p.tmax * vfac);
    if (r > 1) r = 1;
    return powf(r, 1.0f / p.tgam);
  }

  // Returns false (and sets msg) if the hover throttle is above the cap.
  bool start(const ZParams &prm, float vfac) {
    p = prm;
    meff = p.mass; u_lift = 0; lw = 0;
    uh = uFor(meff, vfac);
    if (uh >= p.umax) { msg = "hover throttle above the cap (raise zumax or check mass/tmax)"; return false; }
    kfInit();
    phase = ZP_SPIN; tp = 0; tflight = 0; u = 0; u_from = 0;
    sum[0] = sum[1] = sum[2] = 0; n = 0;
    for (int i = 0; i < 6; i++) s2[i] = 0;
    vib = 0; sz = sv = 0; vibp = 0;
    z = v = b = 0; zsp = vsp = integ = acmd = 0; drift = 0; floor_hits = 0;
    zf = vf = 0; touch_seen = false; tmax_suggest = 0; vsp_prev = 0;
    return true;
  }

  void kfInit() {
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) P[i][j] = 0;
    P[0][0] = 1e-6f; P[1][1] = 1e-6f; P[2][2] = 0.05f * 0.05f;
    z = v = b = 0;
  }

  void kfPredict(float a, float dt) {
    float ac = a - b;
    z += v * dt + 0.5f * ac * dt * dt;
    v += ac * dt;
    zf += vf * dt + 0.5f * ac * dt * dt;
    vf += ac * dt;
    // P = F P F' + Q,  F = [1 dt -dt^2/2; 0 1 -dt; 0 0 1]
    float F[3][3] = {{1, dt, -0.5f * dt * dt}, {0, 1, -dt}, {0, 0, 1}};
    float FP[3][3], N[3][3];
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) {
      FP[i][j] = 0; for (int k = 0; k < 3; k++) FP[i][j] += F[i][k] * P[k][j];
    }
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) {
      N[i][j] = 0; for (int k = 0; k < 3; k++) N[i][j] += FP[i][k] * F[j][k];
    }
    float g0 = 0.5f * dt * dt, g1 = dt, qa2 = p.qa * p.qa;
    N[0][0] += g0 * g0 * qa2; N[0][1] += g0 * g1 * qa2; N[1][0] += g0 * g1 * qa2; N[1][1] += g1 * g1 * qa2;
    N[2][2] += p.qb * p.qb * dt;
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) P[i][j] = N[i][j];
  }

  // Scalar measurement of state k (0 = z, 1 = v) with variance r.
  void kfUpdate(int k, float meas, float r) {
    float x[3] = {z, v, b};
    float s = P[k][k] + r, y = meas - x[k], K[3];
    for (int i = 0; i < 3; i++) K[i] = P[i][k] / s;
    for (int i = 0; i < 3; i++) x[i] += K[i] * y;
    float Pk[3]; for (int j = 0; j < 3; j++) Pk[j] = P[k][j];
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) P[i][j] -= K[i] * Pk[j];
    z = x[0]; v = x[1]; b = x[2];
  }

  void zupt() { kfUpdate(0, 0.0f, 1e-8f); kfUpdate(1, 0.0f, 1e-8f); }   // on the floor: exactly still

  void go(int ph, const char *m) { phase = ph; tp = 0; u_from = u; if (m) msg = m; }

  void land() {                                       // operator: come down now
    if (phase == ZP_CLIMB || phase == ZP_HOLD) { zsp = z; vsp = 0; go(ZP_DESC, "land requested: descending"); }
    else if (phase <= ZP_LIFT) go(ZP_SETTLE, "land requested before liftoff");
  }

  float sigmaZ() const { return sqrtf(P[0][0] > 0 ? P[0][0] : 0); }

  // Liftoff detector (PRELOAD/LIFT), judged on CLIMB, not on a short accel average: a leaky
  // shadow integration of the accel above the learned bias must show both height and speed.
  // Rotor vibration that aliases to a few Hz oscillates around zero and stays far below lift_z.
  bool liftCheck(float dt) {
    float e = avert - b;
    sv += e * dt - sv * dt / 0.5f;                    // leak 0.5 s: a bias error e gives at most e*0.5
    sz += sv * dt - sz * dt / 1.0f;
    vibp += (fabsf(e) - vibp) * dt / 1.0f;            // running vibration level (mean |e|, ~0.8 x rms)
    if (vibp > 1.25f * p.vib_max) {
      snprintf(mbuf, sizeof mbuf, "vibration %s m/s2 at %s throttle: too high, aborting", fx(1.25f * vibp, 2), fx(u, 2));
      go(ZP_SETTLE, mbuf); return true;
    }
    float k = vibp / (0.8f * p.vib_ref);              // vibp ~ 0.8 x rms
    if (k < 1) k = 1;
    if (!(sz > k * p.lift_z && sv > k * p.lift_v)) return false;
    // Hover point = the throttle when it started to rise. The throttle creeps linearly, so the
    // thrust surplus grows linearly from zero: z = j t^3/6, v = j t^2/2  =>  t = 3 z / v.
    // Take back the throttle crept since then, plus the fan's ~80 ms spool lag.
    float t_since = 3.0f * sz / sv + 0.08f;
    u_lift = u;
    if (phase == ZP_LIFT) u_lift = fmaxf(u - p.lift_rate * t_since, u_from);
    meff = p.tmax * vfac_now * powf(u_lift, p.tgam);
    if (phase == ZP_PRELOAD) {
      tmax_suggest = p.tmax * p.mass / meff;
      go(ZP_SETTLE, "lifted during preload: thrust model too low (see suggested tmax), aborting");
      return true;
    }
    zsp = z; vsp = clampf(v, 0, p.climb); integ = 0;  // carry on at the current climb speed
    zf = z; vf = v; touch_seen = false;
    snprintf(mbuf, sizeof mbuf, "liftoff: hover throttle %s (now %s; climb %s mm, %s m/s)", fx(u_lift, 3), fx(u, 3), fx(sz * 1000, 0), fx(sv, 2));
    msg = mbuf;
    go(ZP_CLIMB, nullptr);
    return true;
  }

  float vfac_now = 1.0f;

  float step(const float a[3], bool ok, float dt, float vfac) {
    vfac_now = vfac;
    tp += dt;
    if (phase >= ZP_CLIMB && phase <= ZP_DESC) tflight += dt;
    if (!ok && phase != ZP_BLIND && phase != ZP_DONE && phase != ZP_SETTLE) go(ZP_BLIND, "accelerometer read failed: blind sink");
    uh = uFor(meff, vfac);
    float ucal = p.ucal * uh, upre = p.upre * uh;

    if (ok && phase >= ZP_PRELOAD) {
      avert = a[0] * up[0] + a[1] * up[1] + a[2] * up[2] - gref;
      kfPredict(avert, dt);
    }

    switch (phase) {
      case ZP_SPIN:                                   // fan up to the calibration spin
        u = ucal * clampf(tp / 0.8f, 0, 1);
        if (tp >= 0.8f) go(ZP_CAL, nullptr);
        break;
      case ZP_CAL:                                    // average gravity with the fan running
        u = ucal;
        if (ok && tp > 0.2f) {
          sum[0] += a[0]; sum[1] += a[1]; sum[2] += a[2]; n++;
          s2[0] += a[0] * a[0]; s2[1] += a[1] * a[1]; s2[2] += a[2] * a[2];
          s2[3] += a[0] * a[1]; s2[4] += a[0] * a[2]; s2[5] += a[1] * a[2];
        }
        if (tp >= 1.4f) {
          float m[3] = {(float)(sum[0] / n), (float)(sum[1] / n), (float)(sum[2] / n)};
          gref = sqrtf(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
          if (n < 50 || gref < 8.8f || gref > 10.8f) { go(ZP_SETTLE, "accel calibration implausible: aborting"); break; }
          for (int i = 0; i < 3; i++) up[i] = m[i] / gref;
          // vertical vibration: variance of (a . up) = up' Cov up
          {
            double C[3][3], E[3] = {sum[0] / n, sum[1] / n, sum[2] / n};
            double S[3][3] = {{s2[0], s2[3], s2[4]}, {s2[3], s2[1], s2[5]}, {s2[4], s2[5], s2[2]}};
            for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) C[i][j] = S[i][j] / n - E[i] * E[j];
            double var = 0;
            for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) var += up[i] * C[i][j] * up[j];
            vib = (float)sqrt(var > 0 ? var : 0);
          }
          if (vib > p.vib_max) {
            snprintf(mbuf, sizeof mbuf, "vibration %s m/s2 rms at calibration (limit %s): balance the fan / soft-mount the IMU", fx(vib, 2), fx(p.vib_max, 2));
            go(ZP_SETTLE, mbuf); break;
          }
          if (vib > p.qa) p.qa = vib;                 // filter accel noise from the measured vibration
          snprintf(mbuf, sizeof mbuf, "calibrated: vibration %s m/s2 rms, filter accel noise %s", fx(vib, 2), fx(p.qa, 2));
          msg = mbuf;
          kfInit();
          sz = sv = 0; vibp = vib;
          lift_sum = 0; lift_n = 0;
          go(ZP_PRELOAD, nullptr);
        }
        break;
      case ZP_PRELOAD:                                // still on the floor: learn the bias
        u = ucal + (upre - ucal) * clampf(tp / 0.6f, 0, 1);
        if (liftCheck(dt)) break;
        zupt();
        if (tp >= p.pre_s) go(ZP_LIFT, nullptr);
        break;
      case ZP_LIFT:                                   // creep up until it leaves the floor
        u = u_from + p.lift_rate * tp;
        if (liftCheck(dt)) break;
        if (u >= p.umax) { go(ZP_SETTLE, "no liftoff below the throttle cap: aborting"); }
        break;
      case ZP_CLIMB: {                                // trapezoid: accelerate, cruise, brake into the hold
        float vbrake = sqrtf(2.0f * p.amax * fmaxf(p.tgt - zsp, 0));
        vsp = fminf(fminf(vsp + p.amax * dt, p.climb), vbrake);
        zsp += vsp * dt;
        if (p.tgt - zsp < 0.001f) { zsp = p.tgt; vsp = 0; go(ZP_HOLD, nullptr); }
        break;
      }
      case ZP_HOLD:
        zsp = p.tgt; vsp = 0;
        if (tp >= p.hold_s) { vsp = 0; go(ZP_DESC, nullptr); }
        break;
      case ZP_DESC:                                   // position-controlled down to the floor estimate
        vsp = fmaxf(vsp - p.amax * dt, -p.desc);
        zsp += vsp * dt;
        if (zsp <= 0) { zsp = 0; vsp = 0; go(ZP_SINK, nullptr); }
        break;
      case ZP_SINK: {                                 // open loop until the bump
        float f = fmaxf(p.sink0 - p.sink_rate * tp, p.sink_min);
        u = uFor(meff * f, vfac);
        if (tp > (p.sink0 - p.sink_min) / p.sink_rate + 3.0f) go(ZP_SETTLE, "no landing bump felt: throttle down");
        break;
      }
      case ZP_SETTLE: {                               // throttle down: fast once touchdown was felt,
        float ramp = (touch_seen || u_lift == 0) ? 1.0f : 6.0f;   // slowly if it might still be airborne
        u = u_from * clampf(1.0f - tp / ramp, 0, 1);
        if (tp >= ramp + 0.6f) go(ZP_DONE, nullptr);
        break;
      }
      case ZP_BLIND:                                  // open-loop sink, then off
        if (tp < 0.4f) u = u_from + (0.85f * uh - u_from) * (tp / 0.4f);
        else if (tp < 2.0f) u = 0.85f * uh;
        else u = 0.85f * uh * clampf(1.0f - (tp - 2.0f) / 1.0f, 0, 1);
        if (tp >= 3.2f) go(ZP_DONE, nullptr);
        break;
      default:
        u = 0;
        break;
    }

    // landing bump: a sharp upward jolt while sinking = the true height is 0 right now
    if (u_lift > 0 && !touch_seen && (phase == ZP_DESC || phase == ZP_SINK) && tp > 0.2f && avert - b > p.bump) {
      touch_seen = true; drift = zf;
      go(ZP_SETTLE, "touchdown felt");
    }

    // rail floor: the estimate can't go below it
    if (phase >= ZP_PRELOAD && z < 0) {
      z = 0; if (v < 0) v = 0;
      if (phase >= ZP_CLIMB && phase <= ZP_DESC && zsp > 0.03f) floor_hits++;
    }

    if (phase == ZP_CLIMB || phase == ZP_HOLD || phase == ZP_DESC) {
      // limits
      float t_budget = p.tgt / p.climb + p.hold_s + 3.0f;
      if (z > p.ceil_m && phase != ZP_DESC) { zsp = z; vsp = 0; go(ZP_DESC, "estimated height above ceiling: descending"); }
      else if (fabsf(vf) > 1.0f) { go(ZP_BLIND, "estimated speed above 1 m/s: blind sink"); return u; }
      else if (tflight > t_budget && phase != ZP_DESC) { zsp = z; vsp = 0; go(ZP_DESC, "flight time budget used: descending"); }
      // control: PID on height, through the inverse thrust model
      float e = zsp - z, ev = vsp - vf;
      float asp = (vsp - vsp_prev) / dt;              // setpoint acceleration (feedforward)
      acmd = clampf(asp + p.kp * e + p.kd * ev + integ, -0.5f * G, 0.35f * G);
      float uc = uFor(meff * (1.0f + acmd / G), vfac);
      bool sat = (uc >= p.umax && e > 0) || (uc <= 0.05f && e < 0);
      if (!sat) integ = clampf(integ + p.ki * e * dt, -0.3f * G, 0.3f * G);
      uc = clampf(uc, 0, p.umax);
      float du = 3.0f * dt;                           // throttle slew (fan spool ~0.08 s)
      u = clampf(uc, u - du, u + du);
    }
    vsp_prev = vsp;
    return clampf(u, 0, p.umax);
  }
};
// ZCORE-END --------------------------------------------------------------------
