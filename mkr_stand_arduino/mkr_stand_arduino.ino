// =============================================================================
// MKR Zero ESC stand test: staircase throttle sweep on A5 (rev D2 booster)
//
// ESC throttle : A5 / PA06, TCC1 WO[0] (mux E), 50 Hz default, 1000–2000 µs
// Vanes        : V1 D4 PB10, V2 D5 PB11, V3 D2 PA10, V4 D3 PA11 on TCC0 (mux F); servo test, see "vanes"
// Arm switch   : A1, INPUT_PULLUP, low = ON (needs a high->low edge after boot)
// Pack voltage : A3, divider 47k/4.7k
// Status LED   : D6
// Command links: USB (Serial) and Serial1 @ 921600 (XIAO ESP32C6), both active
//
// Duty is quoted as a percentage of a 50 Hz (20 ms) frame: 5 % = 1000 µs,
// 10 % = 2000 µs. The ESC reads pulse width, so if the frame rate is changed
// with `rate`, the pulse widths stay the same and the true duty is reported.
//
// Design only: not yet run on the real board. See README.md before powering.
// =============================================================================
#include <Arduino.h>
#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <SD.h>
#include <Wire.h>
#include "TorqueStand.h"
#include "StandLeanCheck.h"

// Optional load cell (HX711 on D0 = DOUT, D1 = SCK). 1 needs the library
// "HX711 Arduino Library" by Bogdan Necula (Library Manager).
// VL53L0X height sensors: needs the Pololu "VL53L0X" library (Arduino Library Manager). 0 = leave out.
#ifndef USE_VL53
#define USE_VL53 1
#endif
#if USE_VL53
#include <VL53L0X.h>
#endif
#ifndef USE_HX711
#define USE_HX711 0
#endif
#if USE_HX711
#include "HX711.h"
static HX711 hx;
#endif

// SAFETY_CHECKS 0 = plain ESC -> EDF stand test: no arming-switch check, no
// heartbeat timeout. STOP / OFF, the 1000-2000 µs clamp
// and the 3 s ESC arming wait stay. Set to 1 to turn the checks back on.
#ifndef SAFETY_CHECKS
#define SAFETY_CHECKS 1
#endif
#ifndef REQUIRE_ARM_SWITCH
#define REQUIRE_ARM_SWITCH 0   // no switch fitted on this stand; 1 = A1 must go OFF then ON before a run
#endif

// ---------------------------------------------------------------- constants --
static const uint32_t TICKS_PER_US    = 3;      // GCLK4 = 48 MHz / 16
static const uint16_t THR_FLOOR_US    = 1000;   // 5 %  (disarm / motor stopped)
static const uint16_t THR_CEIL_US     = 2000;   // 10 % (full throttle)
static const uint16_t VANE_NEUTRAL_US = 1500;
static const float    VDIV_RATIO      = 4.7f / 51.7f;   // 47k top / 4.7k bottom: 25.2 V -> 2.29 V
static const float    V5_RATIO        = 6.8f / 16.8f;   // VIN -> 10k -> A2 -> 6.8k -> GND
static const uint32_t V5_DIP_MV       = 4500;           // log a "5V DIP" event below this
static const uint32_t LINK_BAUD       = 921600;
#define FW_VERSION "stand-3.9.2-torque-tune"   // shown at boot and by `status`

#define PIN_ARM  A1
#define PIN_VBAT A3
#define PIN_BUZ  A0
#define PIN_V5   A2   // stand test only: 5 V rail sense (A2 is the M5 release wire)
#define PIN_BNO_RST A6 // BNO055 reset, active low
#define PIN_LED  6

// Port pins (group, index)
#define ESC_GRP 0
#define ESC_PIN 6          // PA06
#define MUX_E   4
#define MUX_F   5

// Types are declared before any function so the Arduino IDE's auto-generated
// prototypes can see them (this file also builds as an .ino).
struct LineBuf { char b[64]; uint8_t n; };
struct VaneCal { uint16_t z, p, m; };   // vane servo pulse at 0, +45, -45 deg (see "vanes")
// Fault / warning switches (`fault off <name>`, panel: Log card). Message-only ones just stop the log line;
// link is a real abort (it maps onto cfg hb). Until reset; the panel re-applies them.
enum : uint8_t { FM_V5DIP = 1, FM_IMU = 2, FM_STAB = 4, FM_THOLD = 8, FM_TOF = 16 };
static uint8_t fault_mute = FM_V5DIP;   // no 5 V divider fitted yet: `fault on v5dip` once it is
// ToF alpha-beta tracker; `ok` says whether h/v are valid (a zeroed height can be slightly negative).
// Up here with the other types: the Arduino IDE puts its function prototypes above the ToF section.
struct TofTrack { float h = 0, v = 0; uint32_t t = 0; uint8_t outn = 0; bool ok = false; };
static LineBuf rx_buf[2];          // [0] = USB, [1] = Serial1 link

enum State : uint8_t { ST_OFF, ST_IDLE, ST_SWEEP, ST_HOLD, ST_PROFILE, ST_ZHOLD, ST_THOLD };
static const char *const STATE_NAME[] = {"OFF", "IDLE", "SWEEP", "HOLD", "PROFILE", "ZHOLD", "THOLD"};
struct Gap { uint32_t last, max; };                 // loop timing, us
static bool isRunning(State s) { return s == ST_SWEEP || s == ST_HOLD || s == ST_PROFILE || s == ST_ZHOLD || s == ST_THOLD; }

// ---------------------------------------------------- simulated thrust profile --
// Drop-and-catch profile (stand_profile_sim, 8 Dec). Time in s, thrust as a fraction
// of full thrust. ASSUMED linear model: pulse_us = 1000 + 1000 * fraction
// (5 % duty = 0 thrust, 10 % = full). Real EDFs are closer to thrust ~ throttle^1.5-2;
// compare the load cell against the command to see how far off that is.
// The browser panel draws its own copy of this table: change both together.
struct ProfPt { float t, f; };
static const ProfPt PROFILE[] = {
  {0.0f, 0.12f},   // pre-spin / belly idle
  {1.2f, 0.20f},   // belly, glide nudges
  {1.6f, 0.50f},   // flip: thrust rises as it comes upright
  {2.0f, 0.80f},
  {2.5f, 0.97f},   // landing burn peak
  {3.5f, 0.97f},
  {4.5f, 0.75f},   // braking tapers
  {5.0f, 0.62f},
  {6.0f, 0.55f},   // terminal hover ~ weight
  {7.5f, 0.52f},
  {8.0f, 0.56f},   // small corrections
  {8.5f, 0.50f},
  {9.5f, 0.50f},   // slow drop to the arms
  {10.3f, 0.48f},
  {10.6f, 0.00f},  // catch: cut after 0.3 s
};
static const int PROF_N = sizeof(PROFILE) / sizeof(PROFILE[0]);
static const uint32_t PROF_COUNTDOWN_MS = 3000;
static const uint32_t PROF_DT_MS = 20;            // 50 Hz command + log rate

// ------------------------------------------------------------------ config --
struct Config {
  uint16_t start_us  = 1000;   // 5.0 %
  uint16_t end_us    = 2000;   // 10.0 %
  uint16_t step_us   = 100;    // 0.5 %  -> 11 levels
  uint32_t hold_ms   = 1000;   // hold at each level
  bool     down      = false;  // also step back down after the top level
  uint16_t esc_hz    = 50;
  uint16_t vane_hz   = 50;     // 330 only after B3 confirms the DS-239MG is happy
  uint32_t hb_ms     = SAFETY_CHECKS ? 1000 : 0;   // abort if no line from the host (0 = off)
  uint32_t arm_ms    = 3000;   // minimum time at 1000 µs before any run
  uint32_t lv_mv     = 0;      // low-pack limit, 0 = off: no pack sensor fitted yet (19800 = 3.30 V/cell x 6)
  // flight mode (`fly on`): throttle limits and the failsafe thresholds
  uint16_t thr_cap_us = 1600;  // highest throttle `thr` will command (1000..2000 us); raise once thrust vs weight is known
  uint16_t thr_slew   = 150;   // throttle change rate for `thr`, us per second
  uint16_t fs_rate    = 120;   // controlled descent: throttle drop, us per second
  uint32_t fs_hb_ms   = 1500;  // link silence before the controlled descent starts
  uint32_t lvd_mv     = 21800; // pack below this for 1.5 s: controlled descent
  uint32_t lvc_mv     = 20400; // pack below this for 0.5 s: motor cut
  uint32_t lvw_mv     = 22200; // pack below this: warning line
  uint16_t tg_ceil_mm = 200;   // ToF guard: a sensor reads this far above its pre-run value for 0.1 s: controlled descent
  uint16_t tg_rate_mms = 500;  // ToF guard: climbing faster than this (and 60 mm up) for 0.1 s: controlled descent
  float    vb_gain   = 1.000f; // DMM calibration of A3
  bool     vsense    = false;  // false = no divider on A3: ignore it (no LV check, thrust model at 22.4 V)
  float    prof_scale = 0.50f; // profile cap: fraction of full thrust. Raise run by run.
  float    prof_slew  = 2.0f;  // max change of thrust fraction per second (fan spool ~0.08 s)
  float    hx_cal     = 1.0f;  // load cell counts per gram (calibrate with a known weight)
  float    hx_lever   = 1.43f; // stand lever ratio: thrust = load x lever
  uint16_t imu_hz     = 100;   // IMU stream rate (I lines)
  uint8_t  lsm_lpf    = 6;     // LSM6DSOX accel LPF2 code: 6 = ODR/400 = ~8 Hz at 3333 Hz
  bool     imu_stream = true;
};
static Config cfg;

// ------------------------------------------------------------------- state --
static State    state         = ST_OFF;
static uint16_t thr_us        = THR_FLOOR_US;
static uint32_t pulses_since  = 0;   // when 1000 µs pulses started (ESC arming)
static uint32_t last_rx_ms    = 0;
// Link age check. last_rx_ms can be a few ms NEWER than the loop's `now` (a line read after `now` was
// taken), so the difference must be signed: unsigned, it wraps to a huge age and a false timeout.
static bool linkSilent(uint32_t now, uint32_t ms) { return (int32_t)(now - last_rx_ms) > (int32_t)ms; }
// One-time fault override (`override tilt lv`): the named faults are ignored, through the next run only.
// Height holds (zhold, thold) keep their own sensor aborts: their throttle is computed from that sensor.
// Cleared by the end of that run, STOP, OFF, a reset, or 120 s without a run. The ESC arming wait still applies.
enum : uint8_t { OVR_OFF, OVR_ARMED, OVR_ACTIVE };
static uint8_t  ovr           = OVR_OFF;
static uint32_t ovr_ms        = 0;
static uint8_t  ovr_mask      = 0;   // the faults named
static uint8_t  ovr_seen      = 0;   // faults already reported in this run
enum : uint8_t { OF_ARM = 2, OF_LV = 4, OF_TILT = 8, OF_IMU = 16, OF_MODEL = 32, OF_LATE = 64 };
static bool overridden(uint8_t bit, const char *what);   // true = ignore this fault (says so once per run)
static void overrideClear();
static void noOverride(const char *what);                 // says so when the override is on but can't help
static void refuse(const char *err);                      // an # ERR line + that note
static uint32_t off_at        = 0;   // pending "off" after a run is stopped (0 = none)
static bool     vanes_on      = false;

static uint16_t plan[256];
static uint16_t plan_len = 0, plan_idx = 0;
static uint32_t step_deadline = 0;

static bool     a1_low = false, a1_seen_high = false, a1_raw = true;
static uint32_t a1_change_ms = 0;

static uint32_t v5_mv = 0, v5_min_mv = 0xFFFF;   // 5 V rail: smoothed, and min since last T line
static float    vpack_v  = 0.0f;

// profile run
static uint8_t  prof_phase = 0;         // 0 = countdown, 1 = running
static uint32_t prof_t0 = 0, prof_last = 0;
static float    prof_cmd = 0.0f;
static int      prof_count_shown = -1;
static uint32_t beep_until = 0;
static File     prof_file;
static bool     sd_ok = false;

// IMUs
static bool     wdt_on = false;
static uint8_t  imu_present = 0;          // bit0 BNO055, bit1 LSM6DSOX, bit2 LIS3MDL
static uint32_t imu_err[3] = {0, 0, 0};   // failed reads per sensor
static uint8_t  imu_fail_run[3] = {0, 0, 0};

// load cell
static long     hx_offset = 0;
static long     hx_raw = 0;
static bool     hx_have = false;
static uint8_t  tare_left = 0;
static long long tare_sum = 0;
static uint32_t lv_since = 0;
static const char *reset_cause = "?";

// Torque pipeline is opt-in; legacy stabilizer stays available unchanged.
static airx::Mode torque_mode = airx::Legacy;
static airx::Params torque_cfg;
static airx::StandLeanCheck leanCheck;
static airx::Grid torque_grid, torque_staging;
static bool torque_shadow = true, torque_table_ready = false, torque_staging_on = false;
static float torque_thrust_N = 0;
static airx::Result torque_result;
static float torque_bias[3] = {0,0,0}; // sensor-frame dps, learned motor OFF
static bool torque_bias_ok = false, torque_bias_lsm = true;
static uint16_t torque_zero_n = 0;
static float torque_zero_sum[3] = {0,0,0}, torque_zero_sumsq[3] = {0,0,0};
static bool torque_zero_on = false;
static uint32_t torque_service_us = 0, torque_report_ms = 0;
static void standStopVanes(const char *why);

// ------------------------------------------------------------------ output --
// Serial1 TX: lines go into a ring that the DMA controller feeds to SERCOM5, so logging does not hold up the control loop.
// (The core's own TX buffer is not interrupt-safe on the SAMD core: bytes came out of order.) No interrupts are used: txPump()
// starts the next block, from out() and from every loop pass. When the ring is nearly full, data lines (I, A, B, T, ...) are
// dropped whole and counted; '#' lines wait for room. Serial1 reception is untouched.
static const uint16_t TX_N = 4096, TX_KEEP = 1024;        // TX_KEEP: room only '#' lines may use
static char     tx_buf[TX_N];
static uint16_t tx_head = 0, tx_tail = 0, tx_dma = 0;     // write here, sending from here, bytes the DMA is sending now
static uint32_t tx_drop = 0;
static DmacDescriptor tx_desc __attribute__((aligned(16))), tx_wb __attribute__((aligned(16)));

static void txInit() {
  PM->AHBMASK.reg |= PM_AHBMASK_DMAC;
  PM->APBBMASK.reg |= PM_APBBMASK_DMAC;
  DMAC->BASEADDR.reg = (uint32_t)&tx_desc;
  DMAC->WRBADDR.reg = (uint32_t)&tx_wb;
  DMAC->CTRL.reg = DMAC_CTRL_DMAENABLE | DMAC_CTRL_LVLEN(0xF);
  DMAC->CHID.reg = 0;                                     // channel 0, the only one used
  DMAC->CHCTRLA.reg = DMAC_CHCTRLA_SWRST;
  while (DMAC->CHCTRLA.reg & DMAC_CHCTRLA_SWRST) {}
  DMAC->CHCTRLB.reg = DMAC_CHCTRLB_TRIGSRC(SERCOM5_DMAC_ID_TX) | DMAC_CHCTRLB_TRIGACT_BEAT;
}
static bool txDone() { return DMAC->CHINTFLAG.reg & (DMAC_CHINTFLAG_TCMPL | DMAC_CHINTFLAG_TERR); }
static void txStart(const char *p, uint16_t n) {
  DMAC->CHINTFLAG.reg = DMAC_CHINTFLAG_TCMPL | DMAC_CHINTFLAG_TERR;
  tx_desc.BTCTRL.reg = DMAC_BTCTRL_VALID | DMAC_BTCTRL_BEATSIZE_BYTE | DMAC_BTCTRL_SRCINC;
  tx_desc.BTCNT.reg = n;
  tx_desc.SRCADDR.reg = (uint32_t)(p + n);                // the DMA wants the END address
  tx_desc.DSTADDR.reg = (uint32_t)&SERCOM5->USART.DATA.reg;
  tx_desc.DESCADDR.reg = 0;
  __DMB();
  DMAC->CHCTRLA.reg = DMAC_CHCTRLA_ENABLE;
}
static void txPump() {
  if (tx_dma) {
    if (!txDone()) return;
    tx_tail = (tx_tail + tx_dma) % TX_N;
    tx_dma = 0;
  }
  if (tx_head == tx_tail) return;
  tx_dma = (tx_head > tx_tail ? tx_head : TX_N) - tx_tail;   // up to the end of the ring, the rest next time
  txStart(tx_buf + tx_tail, tx_dma);
}
static uint16_t txFree() { return (uint16_t)((tx_tail + TX_N - 1 - tx_head) % TX_N); }
static void linkWrite(const char *s, uint16_t n, bool must) {
  txPump();
  const uint16_t need = n + (must ? 0 : TX_KEEP);
  if (need > TX_N - 1) { tx_drop++; return; }
  for (uint32_t t0 = millis(); txFree() < need; txPump())
    if (!must || millis() - t0 > 50) { tx_drop++; return; }  // 50 ms: the whole ring drains in 45
  for (uint16_t i = 0; i < n; i++) { tx_buf[tx_head] = s[i]; tx_head = (tx_head + 1) % TX_N; }
  txPump();
}

// USB copy of every line, while a terminal is open. The core waits up to 70 ms for a computer that stopped reading,
// so each 64-byte packet is only sent once the last one is gone, waiting 2 ms at most.
static bool usb_open = false;
static const uint8_t USB_CDC_IN = 3;                       // the core's CDC data IN endpoint
static bool usbReady() { return !USB->DEVICE.DeviceEndpoint[USB_CDC_IN].EPSTATUS.bit.BK1RDY; }
static void usbWrite(const char *s, uint16_t n) {
  static bool stuck = false;
  while (n) {
    for (uint32_t t0 = micros(); !usbReady();) if (stuck || micros() - t0 > 2000) { stuck = true; return; }
    if (stuck) { stuck = false; Serial.write("\r\n", 2); continue; }    // end the line that was cut
    const uint16_t k = n > 63 ? 63 : n;
    Serial.write((const uint8_t *)s, k);
    s += k; n -= k;
  }
}

static void out(const char *s) {
  const uint16_t n = strlen(s);
  const bool must = s[0] == '#';
  char b[300];
  if (n > sizeof b - 2) { tx_drop++; return; }
  memcpy(b, s, n); b[n] = '\r'; b[n + 1] = '\n';
  linkWrite(b, n + 2, must);
  if (usb_open) usbWrite(b, n + 2);
}

static void outf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void outf(const char *fmt, ...) {
  char b[96];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(b, sizeof b, fmt, ap);
  va_end(ap);
  out(b);
}

// value_x100 -> "12.34" (no float printf on newlib-nano)
static const char *fx2(char *b, uint32_t v) {
  snprintf(b, 12, "%lu.%02lu", (unsigned long)(v / 100), (unsigned long)(v % 100));
  return b;
}
static uint32_t pct50_x100(uint16_t us) { return us / 2; }                 // % of 20 ms frame
static uint32_t duty_x100(uint16_t us)  { return (uint32_t)us * cfg.esc_hz / 100; }
static bool     vpack_valid()           { return cfg.vsense && vpack_v > 5.0f; }   // divider connected and enabled

// -------------------------------------------------------------- hardware --
static uint32_t periodTicks(uint16_t hz) { return (1000000UL * TICKS_PER_US) / hz; }

static void clockInit() {
  PM->APBCMASK.reg |= PM_APBCMASK_TCC0 | PM_APBCMASK_TCC1;
  GCLK->GENDIV.reg = GCLK_GENDIV_ID(4) | GCLK_GENDIV_DIV(16);
  while (GCLK->STATUS.bit.SYNCBUSY) {}
  GCLK->GENCTRL.reg = GCLK_GENCTRL_ID(4) | GCLK_GENCTRL_SRC_DFLL48M |
                      GCLK_GENCTRL_IDC | GCLK_GENCTRL_GENEN;
  while (GCLK->STATUS.bit.SYNCBUSY) {}
  GCLK->CLKCTRL.reg = GCLK_CLKCTRL_ID_TCC0_TCC1 | GCLK_CLKCTRL_GEN_GCLK4 | GCLK_CLKCTRL_CLKEN;
  while (GCLK->STATUS.bit.SYNCBUSY) {}
}

static void tccSetup(Tcc *t, uint16_t hz, uint8_t nch, uint16_t us) {
  t->CTRLA.bit.ENABLE = 0;
  while (t->SYNCBUSY.bit.ENABLE) {}
  t->CTRLA.bit.SWRST = 1;
  while (t->SYNCBUSY.bit.SWRST) {}
  t->WAVE.reg = TCC_WAVE_WAVEGEN_NPWM;
  while (t->SYNCBUSY.bit.WAVE) {}
  t->PER.reg = periodTicks(hz) - 1;
  while (t->SYNCBUSY.bit.PER) {}
  for (uint8_t i = 0; i < nch; i++) {
    t->CC[i].reg = (uint32_t)us * TICKS_PER_US;
    while (t->SYNCBUSY.reg & (TCC_SYNCBUSY_CC0 << i)) {}
  }
  t->CTRLA.bit.ENABLE = 1;
  while (t->SYNCBUSY.bit.ENABLE) {}
}

static void tccSetRate(Tcc *t, uint16_t hz) {     // buffered: lands at period end
  while (t->SYNCBUSY.bit.PERB) {}
  t->PERB.reg = periodTicks(hz) - 1;
}

static void pinMux(uint8_t g, uint8_t p, uint8_t fn) {
  if (p & 1) PORT->Group[g].PMUX[p >> 1].bit.PMUXO = fn;
  else       PORT->Group[g].PMUX[p >> 1].bit.PMUXE = fn;
  PORT->Group[g].PINCFG[p].bit.PMUXEN = 1;
}
static void pinUnmux(uint8_t g, uint8_t p) { PORT->Group[g].PINCFG[p].bit.PMUXEN = 0; }

// Throttle write: hard-clamped, buffered (CCB) so it changes on a frame boundary.
static void escWrite(uint16_t us) {
  if (us < THR_FLOOR_US) us = THR_FLOOR_US;
  if (us > THR_CEIL_US)  us = THR_CEIL_US;
  thr_us = us;
  while (TCC1->SYNCBUSY.bit.CCB0) {}
  TCC1->CCB[0].reg = (uint32_t)us * TICKS_PER_US;
}

// Pulses on: A5 routed to TCC1. Pulses off: A5 back to GPIO, driven low.
static void escPulses(bool on) {
  if (on) {
    escWrite(THR_FLOOR_US);
    pinMux(ESC_GRP, ESC_PIN, MUX_E);
  } else {
    pinUnmux(ESC_GRP, ESC_PIN);
    thr_us = THR_FLOOR_US;
  }
}

static void vanesPreload();   // vanes section: calibrated neutral into CC0..CC3
static void vanesSet(bool on) {
  if (on) {
    vanesPreload();
    pinMux(1, 10, MUX_F);  // D4 PB10 -> WO[4] (CC0)  V1
    pinMux(1, 11, MUX_F);  // D5 PB11 -> WO[5] (CC1)  V2
    pinMux(0, 10, MUX_F);  // D2 PA10 -> WO[2] (CC2)  V3
    pinMux(0, 11, MUX_F);  // D3 PA11 -> WO[3] (CC3)  V4
  } else {                 // back to high-Z GPIO: servos see no pulses
    pinUnmux(1, 10); pinUnmux(1, 11); pinUnmux(0, 10); pinUnmux(0, 11);
  }
  vanes_on = on;
}

// Watchdog: GCLK2 = OSCULP32K / 32 = 1024 Hz, 256 cycles = 250 ms.
static void wdtInit(uint8_t per = WDT_CONFIG_PER_256_Val) {
  GCLK->GENDIV.reg = GCLK_GENDIV_ID(2) | GCLK_GENDIV_DIV(4);
  while (GCLK->STATUS.bit.SYNCBUSY) {}
  GCLK->GENCTRL.reg = GCLK_GENCTRL_ID(2) | GCLK_GENCTRL_GENEN |
                      GCLK_GENCTRL_SRC_OSCULP32K | GCLK_GENCTRL_DIVSEL;
  while (GCLK->STATUS.bit.SYNCBUSY) {}
  GCLK->CLKCTRL.reg = GCLK_CLKCTRL_ID_WDT | GCLK_CLKCTRL_CLKEN | GCLK_CLKCTRL_GEN_GCLK2;
  while (GCLK->STATUS.bit.SYNCBUSY) {}
  WDT->CTRL.reg = 0;
  while (WDT->STATUS.bit.SYNCBUSY) {}
  WDT->CONFIG.reg = WDT_CONFIG_PER(per);
  WDT->CTRL.reg = WDT_CTRL_ENABLE;
  while (WDT->STATUS.bit.SYNCBUSY) {}
  wdt_on = true;
}
static void wdtFeed() {
  if (wdt_on && !WDT->STATUS.bit.SYNCBUSY) WDT->CLEAR.reg = WDT_CLEAR_CLEAR_KEY;
}

static const char *readResetCause() {
  uint8_t r = PM->RCAUSE.reg;
  if (r & PM_RCAUSE_WDT)   return "WDT";
  if (r & PM_RCAUSE_BOD33) return "BOD33";
  if (r & PM_RCAUSE_BOD12) return "BOD12";
  if (r & PM_RCAUSE_SYST)  return "SYST";
  if (r & PM_RCAUSE_EXT)   return "EXT";
  if (r & PM_RCAUSE_POR)   return "POR";
  return "?";
}

// ------------------------------------------------------------ state logic --
static void emitStep() {
  char a[12], b[12];
  outf("S,%lu,%u,%u,%u,%s,%s", (unsigned long)millis(), plan_idx + 1, plan_len, thr_us,
       fx2(a, pct50_x100(thr_us)), fx2(b, duty_x100(thr_us)));
}

static const struct { const char *name, *alias; uint8_t bit; } OVR_NAMES[] = {
  {"lv", " lv pack ", OF_LV}, {"arm", " arm switch ", OF_ARM}, {"tilt", " tilt stilt ", OF_TILT},
  {"imu", " imu bno lsm ", OF_IMU}, {"model", " model ", OF_MODEL}, {"late", " late ", OF_LATE},
};
static void overrideStatus() {
  if (ovr == OVR_OFF) { out("# OVERRIDE off: normal fault checks apply"); return; }
  char n[40] = "";
  for (auto &e : OVR_NAMES) if (ovr_mask & e.bit) { strcat(n, " "); strcat(n, e.name); }
  outf(ovr == OVR_ACTIVE ? "# OVERRIDE ACTIVE:%s; this run only" : "# OVERRIDE armed:%s; next run only, start it within 120 s", n);
}
static void overrideClear() {
  if (ovr == OVR_OFF) return;
  ovr = OVR_OFF; ovr_mask = ovr_seen = 0;
  overrideStatus();
}
static bool overridden(uint8_t bit, const char *what) {
  if (ovr == OVR_OFF) return false;
  const bool yes = ovr_mask & bit;
  if (!(ovr_seen & bit)) { ovr_seen |= bit; outf(yes ? "# OVERRIDE ignored: %s" : "# OVERRIDE can't skip: %s (not named in it)", what); }
  return yes;
}
static void noOverride(const char *what) {
  if (ovr != OVR_OFF) outf("# OVERRIDE can't skip: %s", what);
}
static void refuse(const char *err) {
  out(err);
  noOverride("this is needed to run, it isn't a fault");
}
static bool nameIn(const char *names, const char *n) {
  char key[24]; snprintf(key, sizeof key, " %s ", n);
  return strstr(names, key) != nullptr;
}
static const char *notOverridable(const char *n) {   // nullptr = not one of these
  static const struct { const char *names, *why; } NO[] = {
    {" link wifi wi-fi panel hb heartbeat cable timeout ", "a lost link always stops the motor"},
    {" stop off x ", "STOP and OFF always work"},
    {" esc arming on ", "the ESC needs its 3 s at 1000 us"},
    {" zero gyro live torque tlut ", "torque live needs its setup steps first (gyro zero, valid settings)"},
    {" thold zhold tof height ", "a height hold computes its throttle from its sensors"},
  };
  for (auto &e : NO) if (nameIn(e.names, n)) return e.why;
  return nullptr;
}
// override <fault> [<fault> ...] | off | status. All names must be good, or nothing changes.
static void overrideCommand(const char *a1, const char *a2) {
  if (a1 && !strcmp(a1, "off")) { if (ovr == OVR_OFF) overrideStatus(); else overrideClear(); return; }
  if (a1 && !strcmp(a1, "status")) { overrideStatus(); return; }
  if (!a1 || !strcmp(a1, "all")) { out("# ERR name the faults: override lv|arm|tilt|imu|model|late  (or off, status)"); return; }
  uint8_t add = 0;
  for (const char *n = a1; n; n = n == a1 ? a2 : strtok(nullptr, " \t")) {
    uint8_t bit = 0;
    for (auto &e : OVR_NAMES) if (nameIn(e.alias, n)) bit = e.bit;
    if (!bit) {
      const char *why = notOverridable(n);
      if (why) { outf("# ERR can't override %s", n); outf("# OVERRIDE can't skip: %s", why); }
      else outf("# ERR unknown fault %.20s: override lv|arm|tilt|imu|model|late", n);
      return;
    }
    add |= bit;
  }
  if (ovr == OVR_OFF) ovr_mask = 0;
  ovr = isRunning(state) ? OVR_ACTIVE : OVR_ARMED; ovr_ms = millis();
  ovr_mask |= add; ovr_seen &= ~add;
  overrideStatus();
}
static void overrideTick(uint32_t now) {
  if (ovr != OVR_ARMED) return;
  if (isRunning(state)) { ovr = OVR_ACTIVE; overrideStatus(); }
  else if ((int32_t)(now - ovr_ms) > 120000) overrideClear();
}

// ---- flight mode: see flyService(). The attitude loop keeps running on board; the laptop only sets throttle.
static bool     fly_on = false;            // `fly on`: link loss / low pack start a controlled descent instead of a cut
static bool     fly_ctl = false;           // `thr` active: throttle slews toward fly_target_us
static bool     fs_desc = false;           // controlled descent running
static bool     fly_lvw_warned = false;
static uint16_t fly_target_us = THR_FLOOR_US;
static float    fly_us_f = 0;
static uint32_t fs_t0 = 0, fly_slew_ms = 0, fly_lvd_since = 0, fly_lvc_since = 0;

static void toIdle() {
  fly_on = fly_ctl = fs_desc = fly_lvw_warned = false; fly_lvd_since = fly_lvc_since = 0; fly_target_us = THR_FLOOR_US;
  overrideClear();                               // one run only
  escWrite(THR_FLOOR_US);
  if (prof_file) prof_file.close();
  prof_phase = 0;
  state = ST_IDLE;
  plan_len = plan_idx = 0;
  lv_since = 0;
}

static void abortRun(const char *why) {
  standStopVanes(why); // STOP/ESC/link/arm faults must stop the controller as well as the EDF.
  bool was_running = isRunning(state);
  if (state != ST_OFF) toIdle(); else overrideClear();
  outf("# ABORT %s%s", why, was_running ? "" : " (not running)");
}

static void goOff() {
  standStopVanes("off");
  if (isRunning(state)) {                         // stop the motor with 1000 µs first
    toIdle();
    off_at = millis() + 500;
    if (off_at == 0) off_at = 1;
    out("# STOPPING, pulses off in 0.5 s");
    return;
  }
  overrideClear();
  escPulses(false);
  state = ST_OFF;
  off_at = 0;
  out("# OFF (no pulses, A5 low)");
}

static bool canRun(const char **why) {
  if (state == ST_OFF) { noOverride("the ESC has to be ON first"); *why = "pulses off: send 'on' first"; return false; }
  if (off_at)          { *why = "turning off"; return false; }
  if (millis() - pulses_since < cfg.arm_ms) { noOverride("the ESC arming wait"); *why = "ESC still arming at 1000 us"; return false; }
#if REQUIRE_ARM_SWITCH
  if (!a1_seen_high && !overridden(OF_ARM, "arm switch")) { *why = "arm switch was ON at boot: switch it OFF then ON"; return false; }
  if (!a1_low && !overridden(OF_ARM, "arm switch"))       { *why = "arm switch is OFF"; return false; }
#endif
  if (cfg.lv_mv && vpack_valid() && vpack_v * 1000.0f < cfg.lv_mv && !overridden(OF_LV, "low pack")) { *why = "pack below lv limit"; return false; }
  return true;
}

static void buildPlan() {
  plan_len = 0;
  uint16_t us = cfg.start_us;
  for (;;) {
    plan[plan_len++] = us;
    if (us >= cfg.end_us || plan_len >= 128) break;
    us = (uint16_t)min((uint32_t)us + cfg.step_us, (uint32_t)cfg.end_us);
  }
  if (cfg.down)
    for (int i = plan_len - 2; i >= 0 && plan_len < 256; i--) plan[plan_len++] = plan[i];
}

static void startSweep() {
  const char *why;
  if (isRunning(state)) { out("# ERR already running: send stop"); return; }
  if (!canRun(&why)) { outf("# ERR %s", why); return; }
  buildPlan();
  plan_idx = 0;
  char a[12], b[12];
  outf("# SWEEP START %u levels %s..%s %% hold %lu ms", plan_len,
       fx2(a, pct50_x100(cfg.start_us)), fx2(b, pct50_x100(cfg.end_us)),
       (unsigned long)cfg.hold_ms);
  state = ST_SWEEP;
  escWrite(plan[0]);
  step_deadline = millis() + cfg.hold_ms;
  emitStep();
}

static void startHold(uint16_t us) {
  const char *why;
  if (state == ST_SWEEP || state == ST_PROFILE) { out("# ERR run in progress: send stop"); return; }
  if (!canRun(&why)) { outf("# ERR %s", why); return; }
  state = ST_HOLD;
  fly_ctl = false; fs_desc = false; fly_target_us = us;
  escWrite(us);
  plan_idx = 0; plan_len = 1;
  emitStep();
}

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

static ZParams zprm;      // Z-hold settings (cfg z...)
static ZCore   zc;
static uint32_t z_last_us = 0, z_last_out = 0, z_fail = 0;

// -------------------------------------------------------------------- IMUs --
// Direct register access on the STEMMA QT chain (SERCOM2, 400 kHz): no libraries.
//   BNO055   0x28  IMUPLUS fusion, 100 Hz. Burst 0x08..0x35 (46 bytes).
//   LSM6DSOX 0x6A  833 Hz, +-16 g, +-2000 dps. Burst 0x20..0x2D (temp, gyro, accel).
//   LIS3MDL  0x1C  80 Hz UHP, +-4 gauss. Burst 0x28..0x2D.
// Raw sensor frames: the -30 deg sled rotation is NOT applied here.
// Stream line (raw register values; the plot page applies the scales):
//   I,ms,present, bno: ax ay az gx gy gz heading roll pitch qw qx qy qz lx ly lz temp calib,
//                 lsm: temp gx gy gz ax ay az,  lis: mx my mz
// A missing sensor leaves its fields empty.
#define BNO_ADDR 0x28
#define LSM_ADDR 0x6A
#define LIS_ADDR 0x1C
static const char *const IMU_NAME[3] = {"bno055", "lsm6dsox", "lis3mdl"};

static void waitMs(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) wdtFeed();
}

// Sensor reads use the core's Wire calls. 3.9.0 had its own driver with a 5 ms limit: on the stand it timed out in bursts and
// the BNO055 dropped out every 1-4 s, while Wire had run for hours without an error. A bus that hangs for good is left to the
// watchdog (250 ms: reset, motor off).
static uint32_t i2c_max_us = 0, i2c_fails = 0;   // slowest transfer, failed transfers (shown by `timing`)
static bool i2cDone(uint32_t t0, bool ok) {
  const uint32_t us = micros() - t0;
  if (us > i2c_max_us) i2c_max_us = us;
  if (!ok) i2c_fails++;
  return ok;
}
static bool i2cWr(uint8_t addr, uint8_t reg, uint8_t val) {
  const uint32_t t0 = micros();
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return i2cDone(t0, Wire.endTransmission() == 0);
}
static bool i2cRd(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n) {
  const uint32_t t0 = micros();
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(addr, n) != n) return i2cDone(t0, false);
  for (uint8_t i = 0; i < n; i++) buf[i] = (uint8_t)Wire.read();
  return i2cDone(t0, true);
}

// The control step's raw IMU data, kept for the log so the sensors are read once per cycle, not twice.
static uint8_t  ctl_bno[46], ctl_lsm[14];        // registers 0x08.. and 0x20..
static uint32_t ctl_ms = 0;                      // when they were read
static bool     ctl_new = false;                 // complete and not logged yet
// Loop timing: longest gap between radio checks and between control steps, and the slowest part of the loop.
// Restarted at each run start, printed when the run ends, or by `timing`.
static Gap gap_rx = {0, 0}, gap_ctl = {0, 0};
static const char *lap_name = "-";
static uint32_t lap_us = 0, lap_max = 0;
static void gapMark(Gap &g, uint32_t t) {
  t |= 1;                                        // 0 = not started
  if (g.last && t - g.last > g.max) g.max = t - g.last;
  g.last = t;
}
static void lap(const char *name) {
  const uint32_t t = micros(), d = t - lap_us;
  if (d > lap_max) { lap_max = d; lap_name = name; }
  lap_us = t;
}
static void timingReset() { gap_rx = gap_ctl = {0, 0}; lap_max = i2c_max_us = 0; lap_name = "-"; lap_us = micros(); }
static void timingReport() {
  outf("# TIMING longest gap: radio %lu us, control %lu us (0 = stab off)",
       (unsigned long)gap_rx.max, (unsigned long)gap_ctl.max);
  outf("# TIMING slowest part: %s %lu us; slowest I2C %lu us", lap_name, (unsigned long)lap_max, (unsigned long)i2c_max_us);
  outf("# TIMING since boot: %lu failed I2C transfers, %lu log lines dropped", (unsigned long)i2c_fails, (unsigned long)tx_drop);
}
static bool     ctl_share = false;               // the control step is reading everything the log wants
static bool stab_on_flag();
static bool imuShared() { return cfg.imu_stream && cfg.imu_hz <= 100 && (imu_present & 3) == 3; }

static int16_t le16(const uint8_t *b, int i) { return (int16_t)(b[i] | (b[i + 1] << 8)); }

static uint8_t bno_last_id = 0;                  // last chip-id byte read (0 = no reply)

static bool bnoConfigure() {                     // chip already booted: set IMUPLUS mode
  uint8_t id = 0;
  bool rx = i2cRd(BNO_ADDR, 0x00, &id, 1);
  bno_last_id = rx ? id : 0;
  if (!rx || id != 0xA0) return false;
  i2cWr(BNO_ADDR, 0x3D, 0x00);  waitMs(25);      // OPR_MODE = CONFIG
  i2cWr(BNO_ADDR, 0x07, 0x00);                   // PAGE 0
  i2cWr(BNO_ADDR, 0x3E, 0x00);                   // PWR_MODE normal
  i2cWr(BNO_ADDR, 0x3B, 0x00);                   // UNIT_SEL: m/s2, dps, deg, degC
  waitMs(10);
  i2cWr(BNO_ADDR, 0x3D, 0x08);  waitMs(25);      // OPR_MODE = IMUPLUS
  uint8_t m = 0;                                 // confirm the mode took
  return i2cRd(BNO_ADDR, 0x3D, &m, 1) && (m & 0x0F) == 0x08;
}

// The chip can answer, accept IMUPLUS and still send all zeros (seen on the stand after a reset),
// so it only counts as started once a unit quaternion arrives.
static uint8_t bno_tries = 0, bno_silent = 0;    // last bnoInit(): resets used, times it came up silent
static uint8_t bno_sys_st = 0, bno_sys_err = 0;  // SYS_STATUS / SYS_ERR at the last silent start
static bool bnoLive() {
  uint8_t b[8];
  if (!i2cRd(BNO_ADDR, 0x20, b, 8)) return false;
  float n = 0;
  for (int i = 0; i < 4; i++) { float q = le16(b, 2 * i) / 16384.0f; n += q * q; }
  return n > 0.8f && n < 1.2f;
}
static void bnoNoteSilent() {
  if (bno_silent < 255) bno_silent++;
  uint8_t b[2] = {0, 0};
  if (i2cRd(BNO_ADDR, 0x39, b, 2)) { bno_sys_st = b[0]; bno_sys_err = b[1]; }
}

static bool bnoInit() {                          // up to 3 tries, hardware reset each time
  bno_tries = bno_silent = bno_sys_st = bno_sys_err = 0;
  for (int attempt = 0; attempt < 3; attempt++) {
    bno_tries++;
    digitalWrite(PIN_BNO_RST, LOW);
    waitMs(10);
    digitalWrite(PIN_BNO_RST, HIGH);
    waitMs(650);                                 // BNO055 boot (~650 ms typ.)
    bool conf = false;
    for (int t = 0; t < 10 && !conf; t++) {      // then poll up to 500 ms more
      conf = bnoConfigure();
      if (!conf) waitMs(50);
    }
    if (!conf) continue;
    for (int t = 0; t < 50; t++) {               // up to 1 s for the first real attitude
      if (bnoLive()) return true;
      waitMs(20);
    }
    bnoNoteSilent();                             // configured but silent: reset it again
  }
  return false;
}

// Idle recovery, one short step per call so commands stay responsive (longest step ~60 ms):
// reset -> 1.2 s -> configure -> 1 s -> accept only if live, else start over.
static void bnoRecover(uint32_t now) {
  static uint8_t ph = 0;
  static uint32_t at = 0;
  if (imu_present & 1) { ph = 0; at = now + 1000; return; }
  if (isRunning(state) || (int32_t)(now - at) < 0) return;
  if (ph == 0) {
    digitalWrite(PIN_BNO_RST, LOW);
    waitMs(10);
    digitalWrite(PIN_BNO_RST, HIGH);
    ph = 1; at = millis() + 1200;
  } else if (ph == 1) {
    bool ok = bnoConfigure();
    ph = ok ? 2 : 0; at = millis() + (ok ? 1000 : 2000);
  } else if (bnoLive()) {
    imu_present |= 1; imu_fail_run[0] = 0; ph = 0;
    out("# IMU bno055 recovered");
  } else {
    bnoNoteSilent();
    ph = 0; at = now;
  }
}

static bool lsmInit() {
  uint8_t id = 0;
  if (!i2cRd(LSM_ADDR, 0x0F, &id, 1) || id != 0x6C) return false;
  i2cWr(LSM_ADDR, 0x12, 0x01);  waitMs(20);      // CTRL3_C: software reset
  i2cWr(LSM_ADDR, 0x12, 0x44);                   // BDU + auto-increment
  // Anti-aliasing for the 200 Hz control loop: the fan's once-per-rev shake (140-200 Hz and up)
  // must be filtered INSIDE the sensor, before it is sampled. 3333 Hz output, LPF2 at ODR/400
  // (~8 Hz) by default; cfg lsmlpf 0..7 = ODR/4 /10 /20 /45 /100 /200 /400 /800.
  i2cWr(LSM_ADDR, 0x17, (uint8_t)(cfg.lsm_lpf << 5));  // CTRL8_XL: LPF2 cutoff
  i2cWr(LSM_ADDR, 0x10, 0x96);                   // CTRL1_XL: 3333 Hz, +-16 g, LPF2 on
  i2cWr(LSM_ADDR, 0x11, 0x7C);                   // CTRL2_G: 833 Hz, 2000 dps
  return true;
}

static bool lisInit() {
  uint8_t id = 0;
  if (!i2cRd(LIS_ADDR, 0x0F, &id, 1) || id != 0x3D) return false;
  i2cWr(LIS_ADDR, 0x21, 0x00);                   // CTRL_REG2: +-4 gauss
  i2cWr(LIS_ADDR, 0x20, 0xFC);                   // CTRL_REG1: temp on, UHP XY, 80 Hz
  i2cWr(LIS_ADDR, 0x23, 0x0C);                   // CTRL_REG4: UHP Z
  i2cWr(LIS_ADDR, 0x24, 0x40);                   // CTRL_REG5: BDU
  i2cWr(LIS_ADDR, 0x22, 0x00);                   // CTRL_REG3: continuous
  return true;
}

static void imuInit() {
  Wire.begin();
  Wire.setClock(400000);
  imu_present = 0;
  if (bnoInit()) imu_present |= 1;
  if (lsmInit()) imu_present |= 2;
  if (lisInit()) imu_present |= 4;
  for (int i = 0; i < 3; i++) { imu_err[i] = 0; imu_fail_run[i] = 0; }
  if (!(imu_present & 1))
    outf("# IMU bno055 not started: %s (0x%02X); retrying every 3 s while idle",
         bno_silent ? "no attitude data" : bno_last_id ? "chip not ready" : "no reply", bno_last_id);
  outf("# IMU bno055 %s, lsm6dsox %s, lis3mdl %s", (imu_present & 1) ? "ok" : "MISSING",
       (imu_present & 2) ? "ok" : "MISSING", (imu_present & 4) ? "ok" : "MISSING");
}

static void imuResult(int i, bool ok) {
  if (ok) { imu_fail_run[i] = 0; return; }
  imu_err[i]++;
  if (++imu_fail_run[i] >= 20) {                 // 20 failed reads in a row: drop it
    imu_present &= ~(1 << i);
    if (!(fault_mute & FM_IMU)) outf("# IMU lost %s (send: imu reinit)", IMU_NAME[i]);
  }
}

static int appInts(char *line, int n, int cap, const int16_t *v, int cnt) {
  for (int i = 0; i < cnt && n < cap; i++) n += snprintf(line + n, cap - n, ",%d", v[i]);
  return n;
}
static int appEmpty(char *line, int n, int cap, int cnt) {
  for (int i = 0; i < cnt && n < cap - 1; i++) line[n++] = ',';
  line[n] = 0;
  return n;
}

static void imuPoll(uint32_t now) {
  static uint32_t last = 0;
  if (!imu_present || !cfg.imu_stream) return;
  uint32_t per = 1000 / cfg.imu_hz;
  // While the stabilizer runs, log what it just read. If it has nothing for 30 ms (failed reads), read here.
  const bool share = stab_on_flag() && ctl_share && now - last < per + 30;
  if (share ? !ctl_new || now - last + 3 < per : now - last < per) return;
  if (share) { last = now; now = ctl_ms; }
  else { last = (now - last > 2 * per) ? now : last + per; ctl_share = false; }
  ctl_new = false;

  char line[256];
  const int cap = sizeof line;
  int n = snprintf(line, cap, "I,%lu,%u", (unsigned long)now, imu_present);
  uint8_t b[46];
  int16_t v[18];

  if (share) memcpy(b, ctl_bno, 46);
  bool ok = share || ((imu_present & 1) && i2cRd(BNO_ADDR, 0x08, b, 46));
  if (imu_present & 1) imuResult(0, ok);
  if (ok) {
    for (int i = 0; i < 3; i++) v[i]      = le16(b, 0 + 2 * i);    // accel   (0x08)
    for (int i = 0; i < 3; i++) v[3 + i]  = le16(b, 12 + 2 * i);   // gyro    (0x14)
    for (int i = 0; i < 3; i++) v[6 + i]  = le16(b, 18 + 2 * i);   // euler h r p (0x1A)
    for (int i = 0; i < 4; i++) v[9 + i]  = le16(b, 24 + 2 * i);   // quat w x y z (0x20)
    for (int i = 0; i < 3; i++) v[13 + i] = le16(b, 32 + 2 * i);   // linear accel (0x28)
    v[16] = (int8_t)b[44];                                         // temp
    v[17] = b[45];                                                 // CALIB_STAT
    n = appInts(line, n, cap, v, 18);
    static uint8_t zeros = 0;                                      // answering but silent (quaternion 0,0,0,0)
    if (v[9] | v[10] | v[11] | v[12]) zeros = 0;
    else if (!isRunning(state) && ++zeros >= 50) {
      zeros = 0; imu_present &= ~1;                                // bnoRecover() restarts it
      bnoNoteSilent();
      if (!(fault_mute & FM_IMU)) out("# IMU bno055 sends only zeros: restarting it");
    }
  } else {
    n = appEmpty(line, n, cap, 18);
  }

  if (share) memcpy(b, ctl_lsm, 14);
  ok = share || ((imu_present & 2) && i2cRd(LSM_ADDR, 0x20, b, 14));
  if (imu_present & 2) imuResult(1, ok);
  if (ok) {
    for (int i = 0; i < 7; i++) v[i] = le16(b, 2 * i);             // temp, gx gy gz, ax ay az
    n = appInts(line, n, cap, v, 7);
  } else {
    n = appEmpty(line, n, cap, 7);
  }

  ok = (imu_present & 4) && i2cRd(LIS_ADDR, 0x28 | 0x80, b, 6);    // MSB = auto-increment
  if (imu_present & 4) imuResult(2, ok);
  if (ok) {
    for (int i = 0; i < 3; i++) v[i] = le16(b, 2 * i);
    n = appInts(line, n, cap, v, 3);
  } else {
    n = appEmpty(line, n, cap, 3);
  }
  out(line);
}

static void imuStatus() {
  uint8_t c = 0;
  bool okc = (imu_present & 1) && i2cRd(BNO_ADDR, 0x35, &c, 1);
  outf("# IMU present %u (bno=1 lsm=2 lis=4), stream %s @ %u Hz", imu_present,
       cfg.imu_stream ? "on" : "off", cfg.imu_hz);
  outf("# IMU read errors bno %lu lsm %lu lis %lu", (unsigned long)imu_err[0],
       (unsigned long)imu_err[1], (unsigned long)imu_err[2]);
  outf("# BNO start: %u resets, %u silent, last silent sys %u err %u", bno_tries, bno_silent, bno_sys_st, bno_sys_err);
  if (okc) outf("# BNO calib sys %u gyro %u accel %u mag %u", c >> 6, (c >> 4) & 3, (c >> 2) & 3, c & 3);
}

// ------------------------------------------------------------------ Z hold --
// Telemetry: Z,ms,phase,zsp_mm,z_mm,zfree_mm,v_mm_s,bias_mm_s2,avert_mm_s2,u_x1000,pulse_us,sigma_z_mm
// Thrust-model voltage factor. Only a believable 6S reading (18..26.5 V) is used: a mis-wired
// divider (e.g. reading ~11 V) would otherwise shrink the modelled thrust 3x, which over-boosts the
// stabilizer gain schedule and skews Z-hold. Outside that range the model assumes 22.4 V.
static bool vpack_plausible() { return vpack_valid() && vpack_v >= 18.0f && vpack_v <= 26.5f; }
static float zVfac() { return vpack_plausible() ? powf(vpack_v / 22.4f, 1.611f) : 1.0f; }
static void openRunFile();   // profile section: SD log file

static void zStart() {
  const char *why;
  if (isRunning(state)) { out("# ERR already running: send stop"); return; }
  if (!canRun(&why)) { outf("# ERR %s", why); return; }
  if (!(imu_present & 2)) { refuse("# ERR Z-hold needs the LSM6DSOX"); return; }
  if (!zc.start(zprm, zVfac())) {
    outf("# ERR %s", zc.msg); zc.msg = nullptr;
    noOverride("a height hold needs its sensors");
    outf("# model hover throttle %ld/1000 (mass %ld g, tmax %ld/100 kgf, pack %s %lu mV)", lroundf(zc.uh * 1000),
         lroundf(zprm.mass * 1000), lroundf(zprm.tmax * 100), vpack_valid() ? "read" : "assumed",
         (unsigned long)(vpack_valid() ? lroundf(vpack_v * 1000.0f) : 22400));
    if (vpack_valid()) out("# if A3 has no divider wired, send: cfg vsense 0");
    return;
  }
  if (!vpack_valid()) out("# note: no pack voltage, thrust model uses 22.4 V");
  else outf("# note: thrust model uses pack %lu mV (cfg vsense 0 if A3 is not wired)", (unsigned long)lroundf(vpack_v * 1000.0f));
  state = ST_ZHOLD;
  z_last_us = micros();
  z_fail = 0;
  openRunFile();
  outf("# ZHOLD START target %ld mm hold %ld/10 s, model hover u %ld/1000", lroundf(zprm.tgt * 1000),
       lroundf(zprm.hold_s * 10), lroundf(zc.uh * 1000));
}

static void zTick(uint32_t now) {
  uint32_t t = micros();
  if (t - z_last_us < 5000) return;                       // 200 Hz
  float dt = (t - z_last_us) * 1e-6f;
  if (dt > 0.05f) dt = 0.05f;
  z_last_us = t;
  uint8_t b[6];
  float a[3] = {0, 0, 0};
  bool ok = i2cRd(LSM_ADDR, 0x28, b, 6);
  if (ok) {
    for (int i = 0; i < 3; i++) a[i] = le16(b, 2 * i) * (0.000488f * 9.80665f);
    z_fail = 0;
  } else if (++z_fail < 5) {                              // ride through a few bad reads
    ok = true;
    for (int i = 0; i < 3; i++) a[i] = zc.up[i] * (zc.gref + zc.avert);
  }
  float u = zc.step(a, ok, dt, zVfac());
  escWrite((uint16_t)(1000.0f + 1000.0f * u + 0.5f));
  if (zc.msg) {
    outf("# ZHOLD %s: %s", ZP_NAME[zc.phase], zc.msg);
    if (strstr(zc.msg, "abort") || strstr(zc.msg, "vibration")) noOverride("a height hold needs its sensors");
    zc.msg = nullptr;
  }
  if (now - z_last_out >= 20) {                           // 50 Hz telemetry
    z_last_out = now;
    char line[110];
    snprintf(line, sizeof line, "Z,%lu,%s,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%u,%ld", (unsigned long)now, ZP_NAME[zc.phase],
             lroundf(zc.zsp * 1000), lroundf(zc.z * 1000), lroundf(zc.zf * 1000), lroundf(zc.vf * 1000),
             lroundf(zc.b * 1000), lroundf(zc.avert * 1000), lroundf(u * 1000), thr_us, lroundf(zc.sigmaZ() * 1000));
    out(line);
    if (prof_file) prof_file.println(line);
  }
  if (zc.phase == ZP_DONE) {
    outf("# ZHOLD DONE: liftoff u %ld/1000 (model %ld/1000), bias %ld/10 mg", lroundf(zc.u_lift * 1000),
         lroundf(zc.uFor(zprm.mass, zVfac()) * 1000), lroundf(zc.b / 9.80665f * 10000));
    if (zc.touch_seen) outf("# ZHOLD drift at touchdown %ld mm (estimate minus truth)", lroundf(zc.drift * 1000));
    else out("# ZHOLD no landing bump felt: drift unknown");
    if (zc.tmax_suggest > 0) outf("# ZHOLD suggested tmax %ld/100 kgf (cfg ztmax)", lroundf(zc.tmax_suggest * 100));
    if (zc.u_lift > 0) outf("# ZHOLD learned hover thrust %ld g (model mass %ld g)", lroundf(zc.meff * 1000), lroundf(zprm.mass * 1000));
    toIdle();
  }
}

// ----------------------------------------------------------------- profile --
static float profileAt(float t) {
  if (t <= PROFILE[0].t) return PROFILE[0].f;
  for (int i = 1; i < PROF_N; i++)
    if (t <= PROFILE[i].t) {
      float a = (t - PROFILE[i - 1].t) / (PROFILE[i].t - PROFILE[i - 1].t);
      return PROFILE[i - 1].f + a * (PROFILE[i].f - PROFILE[i - 1].f);
    }
  return 0.0f;
}

// Load cell: thrust in grams, or false if no reading.
static bool thrustG(long *g) {
#if USE_HX711
  if (!hx_have || cfg.hx_cal == 0.0f) return false;
  *g = lroundf((float)(hx_raw - hx_offset) / cfg.hx_cal * cfg.hx_lever);
  return true;
#else
  (void)g;
  return false;
#endif
}

static void hxPoll() {
#if USE_HX711
  if (!hx.is_ready()) return;               // never wait for the HX711
  hx_raw = hx.read();
  hx_have = true;
  if (tare_left) {
    tare_sum += hx_raw;
    if (--tare_left == 0) {
      hx_offset = (long)(tare_sum / 16);
      out("# TARE done");
    }
  }
#endif
}

static void openRunFile() {
  if (!sd_ok) return;
  char name[13];
  for (int n = 0; n < 1000; n++) {
    snprintf(name, sizeof name, "RUN%03d.CSV", n);
    wdtFeed();
    if (!SD.exists(name)) break;
  }
  prof_file = SD.open(name, FILE_WRITE);
  if (prof_file) {
    prof_file.println("t_ms,target_x1000,cmd_x1000,pulse_us,vpack_mV,v5_mV,thrust_g");
    outf("# SD logging to %s", name);
  } else {
    out("# SD open failed (panel CSV only)");
  }
}

static void startProfile() {
  const char *why;
  if (isRunning(state)) { out("# ERR already running: send stop"); return; }
  if (!canRun(&why)) { outf("# ERR %s", why); return; }
  state = ST_PROFILE;
  prof_phase = 0;
  prof_t0 = millis();
  prof_count_shown = -1;
  prof_cmd = 0.0f;
  escWrite(THR_FLOOR_US);
  outf("# PROFILE START scale %ld/100 slew %ld/100 per s, %lu ms", lroundf(cfg.prof_scale * 100.0f),
       lroundf(cfg.prof_slew * 100.0f), (unsigned long)(PROFILE[PROF_N - 1].t * 1000.0f));
}

static void profileTick(uint32_t now) {
  if (prof_phase == 0) {                                  // 3 s countdown at 1000 µs
    uint32_t el = now - prof_t0;
    int left = (int)((PROF_COUNTDOWN_MS - el + 999) / 1000);
    if (el >= PROF_COUNTDOWN_MS) {
      prof_phase = 1;
      prof_t0 = prof_last = now;
      openRunFile();
      out("# PROFILE GO");
      return;
    }
    if (left != prof_count_shown) {
      prof_count_shown = left;
      beep_until = now + 150;
      outf("# PROFILE in %d", left);
    }
    return;
  }
  if (now - prof_last < PROF_DT_MS) return;
  float dt = (now - prof_last) / 1000.0f;
  prof_last = now;
  float t = (now - prof_t0) / 1000.0f;
  float target = cfg.prof_scale * profileAt(t);
  float step = cfg.prof_slew * dt;
  float d = target - prof_cmd;
  if (d > step) d = step;
  if (d < -step) d = -step;
  prof_cmd += d;
  if (prof_cmd < 0.0f) prof_cmd = 0.0f;
  if (prof_cmd > 1.0f) prof_cmd = 1.0f;
  escWrite((uint16_t)(1000.0f + 1000.0f * prof_cmd + 0.5f));

  char th[16];
  long g;
  if (thrustG(&g)) snprintf(th, sizeof th, "%ld", g);
  else strcpy(th, "-");
  char line[80];
  snprintf(line, sizeof line, "%lu,%ld,%ld,%u,%lu,%lu,%s", (unsigned long)(now - prof_t0),
           lroundf(target * 1000.0f), lroundf(prof_cmd * 1000.0f), thr_us,
           (unsigned long)lroundf(vpack_v * 1000.0f), (unsigned long)v5_mv, th);
  outf("P,%s", line);
  if (prof_file) prof_file.println(line);

  if (t > PROFILE[PROF_N - 1].t + 0.5f) {
    toIdle();
    beep_until = now + 400;
    out("# PROFILE DONE, back at 1000 us");
  }
}

// ------------------------------------------------------------------ vanes --
// Four TVC vanes, DS-239MG servos, DIRECT DRIVE (vane angle = servo angle, linear). Pins per the handoff:
//   V1 D4 PB10 -> TCC0 CC0 (vane at   0 deg, +x_B)    V2 D5 PB11 -> CC1 (90 deg, +y_B)
//   V3 D2 PA10 -> CC2      (vane at 180 deg)          V4 D3 PA11 -> CC3 (270 deg)
// Sign: +d turns the vane's TRAILING edge counter-clockwise, seen from the nose looking aft
// (right-handed about +z_B, the nose axis). The panel drawing shows the same convention.
// Calibration = three measured pulses per vane: zero, +45 deg, -45 deg (`vcal start`, see README).
// Port map: which pin drives which vane (`vport`). The calibration belongs to the vane (servo + vane
// at that position), so moving a plug to another pin keeps its calibration; only the output moves.
// The four outputs are fixed to their TCC0 channels: D4 = CC0, D5 = CC1, D2 = CC2, D3 = CC3.
// Thrust-vector mixer (`tv x y [roll]`, the panel's drag point), in vane degrees:
//   a vane deflected +d turns the flow toward its +tangent side, so it pushes the vehicle along -tangent.
//   V1 (+x, tangent +y)  V2 (+y, tangent -x)  V3 (-x, tangent -y)  V4 (-y, tangent +x)
//   side force (fx, fy) with no roll:  d1 = -fy, d3 = +fy, d2 = +fx, d4 = -fx;  roll adds r to all four.
//   Scaled down together if max|d| would pass vlim. (Sign of the real force: check on the stand.)
//   d >= 0: us = z + (p - z) * d / 45        d < 0: us = z + (z - m) * d / 45
// Separate slopes either side absorb a servo whose travel is not symmetric.
// Operating limit +-40 deg by default (cfg vlim, up to 45), command slew 1000 deg/s (cfg vslew).
// Telemetry at 25 Hz while the vanes are on: V,ms,mode,d1..d4 (deg x10),us1..us4,lim (deg)
static const float VCAL_REF = 45.0f;            // calibration marks at +-45 deg
// (struct VaneCal is defined near the top, with the other types: Arduino IDE prototypes)
// VANE-CAL-BEGIN  (paste the `# VCAL {...}` numbers here and reflash)
static const VaneCal VANE_CAL_DEFAULT[4] = {
  {1340, 1830, 920}, {1359, 1860, 840}, {1589, 2069, 1100}, {1719, 2210, 1200},
};
// VANE-CAL-END
// VANE-PORT-BEGIN  output channel per vane: 0 = D4, 1 = D5, 2 = D2, 3 = D3
static const uint8_t VANE_PORT_DEFAULT[4] = {3, 0, 2, 1};
// VANE-PORT-END
static const char *const PORT_PIN[4] = {"D4", "D5", "D2", "D3"};
static uint8_t vport[4] = {VANE_PORT_DEFAULT[0], VANE_PORT_DEFAULT[1], VANE_PORT_DEFAULT[2], VANE_PORT_DEFAULT[3]};
static VaneCal vcal[4] = {VANE_CAL_DEFAULT[0], VANE_CAL_DEFAULT[1], VANE_CAL_DEFAULT[2], VANE_CAL_DEFAULT[3]};
enum VMode : uint8_t { VM_HOLD, VM_SWEEP, VM_STEPS, VM_WIGGLE };
static const char *const VM_NAME[] = {"HOLD", "SWEEP", "STEPS", "WIGGLE"};
static bool     v_tv = false;                   // vanes are following the thrust-vector mixer
static float    tv_x = 0, tv_y = 0, tv_r = 0;   // last tv command (after saturation)
static uint8_t  v_wig = 0;                      // vane being wiggled (VM_WIGGLE)
static float    vane_cmd[4] = {0, 0, 0, 0}, vane_pos[4] = {0, 0, 0, 0};
static uint16_t vane_raw[4] = {0, 0, 0, 0};     // non-zero: raw pulse override (calibration / servo cmd)
static uint16_t vane_us[4]  = {1500, 1500, 1500, 1500};
static uint8_t  vmode = VM_HOLD;
static uint32_t vt0 = 0, v_last_us = 0, v_last_out = 0;
static float    v_amp = 22.0f, v_slew = 1000.0f, v_lim = 40.0f;
static const uint16_t RAW_MIN = 500, RAW_MAX = 2500;   // absolute pulse limits (jog / servo)
// calibration wizard: 0 = off, 1 = jog to zero, 2 = jog to +45, 3 = jog to -45
static uint8_t  vc_step = 0;
static VaneCal  vc_old[4], vc_new[4];
static const char *const VC_NAME[] = {"", "CAL0", "CAL+", "CAL-"};

static uint16_t vaneUs(int i, float d) {
  if (vane_raw[i]) return vane_raw[i];
  const VaneCal &c = vcal[i];
  float us = d >= 0 ? c.z + ((float)c.p - c.z) * d / VCAL_REF : c.z + ((float)c.z - c.m) * d / VCAL_REF;
  if (us < RAW_MIN) us = RAW_MIN;
  if (us > RAW_MAX) us = RAW_MAX;
  return (uint16_t)(us + 0.5f);
}
static float vaneDeg(const VaneCal &c, uint16_t us) {   // inverse map, for telemetry while jogging
  float hp = (float)c.p - c.z, hm = (float)c.z - c.m, e = (float)us - c.z;
  if (hp != 0 && e * hp >= 0) return e / hp * VCAL_REF;
  if (hm != 0) return e / hm * VCAL_REF;
  return 0;
}
static void vanesPreload() {                       // pins about to be routed: no glitch to an old value
  for (int i = 0; i < 4; i++) {
    vane_pos[i] = vane_cmd[i] = 0;
    vane_raw[i] = 0;
    vane_us[i] = vaneUs(i, 0);
    uint8_t ch = vport[i];
    TCC0->CC[ch].reg = (uint32_t)vane_us[i] * TICKS_PER_US;
    while (TCC0->SYNCBUSY.reg & (TCC_SYNCBUSY_CC0 << ch)) {}
  }
}
static void vanesWrite() {                         // buffered: lands on a frame boundary
  for (int i = 0; i < 4; i++) {
    vane_us[i] = vaneUs(i, vane_pos[i]);
    uint8_t ch = vport[i];
    while (TCC0->SYNCBUSY.reg & (TCC_SYNCBUSY_CCB0 << ch)) {}
    TCC0->CCB[ch].reg = (uint32_t)vane_us[i] * TICKS_PER_US;
  }
}
static void vcalCancel(const char *why) {
  if (!vc_step) return;
  vc_step = 0;
  for (int i = 0; i < 4; i++) { vcal[i] = vc_old[i]; vane_raw[i] = 0; vane_cmd[i] = vane_pos[i] = 0; }
  outf("# VCAL cancelled (%s): previous calibration kept", why);
}
static void vanesNeutral(const char *why) {
  bool was = vmode != VM_HOLD && vmode != VM_WIGGLE;
  vmode = VM_HOLD;
  v_tv = false; tv_x = tv_y = tv_r = 0;
  for (int i = 0; i < 4; i++) vane_cmd[i] = 0;
  if (was && why) outf("# VANES test stopped: %s", why);
}

// Thrust-vector mixer (see the header): side force (fx, fy) + roll, vane degrees, scaled to vlim.
static void vaneMix(float fx, float fy, float r, float used[3]) {
  float big = fmaxf(fabsf(fx), fabsf(fy)) + fabsf(r);
  if (big > v_lim) { float k = v_lim / big; fx *= k; fy *= k; r *= k; }
  vane_cmd[0] = -fy + r; vane_cmd[1] = fx + r; vane_cmd[2] = fy + r; vane_cmd[3] = -fx + r;
  if (used) { used[0] = fx; used[1] = fy; used[2] = r; }
}
static bool stab_on_flag();                      // stabilizer section below
static void stabOff(const char *why);

// Test sequences (vane degrees). Returns false when the sequence is over.
//  SWEEP: each vane alone, a smooth sine 0 -> +amp -> 0 -> -amp -> 0 over 3 s (V1, V2, V3, V4),
//         then all four together (3 s), then V1/V3 opposed (2 s), then V2/V4 opposed (2 s). 19 s.
//  STEPS: each vane in turn: 0, +10, -10, +amp, -amp, 0, holding 1 s each (the B3 check). 24 s.
static bool vaneSequence(float t, float cmd[4]) {
  for (int i = 0; i < 4; i++) cmd[i] = 0;
  float A = v_amp;
  if (vmode == VM_SWEEP) {
    if (t < 12.0f) { int k = (int)(t / 3.0f); cmd[k] = A * sinf(2 * (float)M_PI * (t - 3 * k) / 3.0f); return true; }
    if (t < 15.0f) { float d = A * sinf(2 * (float)M_PI * (t - 12) / 3.0f); for (int i = 0; i < 4; i++) cmd[i] = d; return true; }
    if (t < 17.0f) { float d = A * sinf(2 * (float)M_PI * (t - 15) / 2.0f); cmd[0] = d; cmd[2] = -d; return true; }
    if (t < 19.0f) { float d = A * sinf(2 * (float)M_PI * (t - 17) / 2.0f); cmd[1] = d; cmd[3] = -d; return true; }
    return false;
  }
  if (vmode == VM_WIGGLE) {                        // +-10 deg, 3 times, 1.5 s: "which vane is this?"
    if (t >= 1.5f) return false;
    cmd[v_wig] = ((int)(t / 0.25f) % 2 ? -10.0f : 10.0f);
    return true;
  }
  if (vmode == VM_STEPS) {
    const float lv[6] = {0, fminf(10, A), -fminf(10, A), A, -A, 0};
    int k = (int)t;                                // 1 s per level
    if (k >= 24) return false;
    cmd[k / 6] = lv[k % 6];
    return true;
  }
  return false;
}

static void vaneTick(uint32_t now) {
  uint32_t t = micros();
  if (t - v_last_us < 5000) return;                // 200 Hz command update
  float dt = (t - v_last_us) * 1e-6f;
  if (dt > 0.05f) dt = 0.05f;
  v_last_us = t;
  if (vc_step && isRunning(state)) vcalCancel("a motor run started");
  if (isRunning(state) && (vane_raw[0] | vane_raw[1] | vane_raw[2] | vane_raw[3])) {
    for (int i = 0; i < 4; i++) vane_raw[i] = 0;
    out("# VANES raw pulses cleared: a motor run started");
  }
  if (vmode != VM_HOLD) {
    if (isRunning(state)) vanesNeutral("a motor run started");
    else if (!vaneSequence((now - vt0) / 1000.0f, vane_cmd)) {
      bool wig = vmode == VM_WIGGLE;
      vanesNeutral(nullptr);
      if (!wig) out("# VANES test done, all at neutral");
    }
  }
  float step = v_slew * dt;
  for (int i = 0; i < 4; i++) {
    float e = vane_cmd[i] - vane_pos[i];
    vane_pos[i] += e > step ? step : e < -step ? -step : e;
  }
  if (!vanes_on) return;
  vanesWrite();
  if (now - v_last_out >= 40) {                    // 25 Hz telemetry
    v_last_out = now;
    float d[4];
    for (int i = 0; i < 4; i++) {
      if (!vane_raw[i]) { d[i] = vane_pos[i]; continue; }
      // raw pulse shown as an angle: through the active cal, or while calibrating through the old
      // slopes moved onto the new zero (and the new +45 once it is marked)
      VaneCal c = vc_step ? vc_old[i] : vcal[i];
      if (vc_step >= 2) {
        int sh = (int)vc_new[i].z - c.z;
        c.z = (uint16_t)(c.z + sh); c.p = (uint16_t)(c.p + sh); c.m = (uint16_t)(c.m + sh);
      }
      if (vc_step == 3) c.p = vc_new[i].p;
      d[i] = vaneDeg(c, vane_raw[i]);
    }
    char line[120];
    snprintf(line, sizeof line, "V,%lu,%s,%d,%d,%d,%d,%u,%u,%u,%u,%d,%c%c%c%c", (unsigned long)now,
             vc_step ? VC_NAME[vc_step] : vane_raw[0] || vane_raw[1] || vane_raw[2] || vane_raw[3] ? "RAW"
                     : stab_on_flag() ? "STAB" : v_tv && vmode == VM_HOLD ? "TV" : VM_NAME[vmode],
             (int)lroundf(d[0] * 10), (int)lroundf(d[1] * 10), (int)lroundf(d[2] * 10), (int)lroundf(d[3] * 10),
             vane_us[0], vane_us[1], vane_us[2], vane_us[3], (int)lroundf(v_lim),
             PORT_PIN[vport[0]][1], PORT_PIN[vport[1]][1], PORT_PIN[vport[2]][1], PORT_PIN[vport[3]][1]);
    out(line);
  }
}

static void printVcalJson(const char *tag, const VaneCal *c) {
  char b[192];
  snprintf(b, sizeof b, "# %s {\"ref\":45,\"z\":[%u,%u,%u,%u],\"p\":[%u,%u,%u,%u],\"m\":[%u,%u,%u,%u],"
           "\"port\":[\"%s\",\"%s\",\"%s\",\"%s\"]}", tag,
           c[0].z, c[1].z, c[2].z, c[3].z, c[0].p, c[1].p, c[2].p, c[3].p, c[0].m, c[1].m, c[2].m, c[3].m,
           PORT_PIN[vport[0]], PORT_PIN[vport[1]], PORT_PIN[vport[2]], PORT_PIN[vport[3]]);
  out(b);
}
static void vcalPrompt() {
  static const char *const what[] = {"", "zero: jog every vane straight", "+45: jog every vane to +45 (trailing edge CCW from the nose)",
                                     "-45: jog every vane to -45 (trailing edge CW from the nose)"};
  outf("# VCAL step %u/3 %s", vc_step, what[vc_step]);
  out("#   jog <n|all> <+-us>, servo <n> <us>; then vcal mark (vcal back / vcal cancel)");
}
static void vcalCommand(char *a1) {
  if (!a1 || !strcmp(a1, "json") || !strcmp(a1, "show")) { printVcalJson("VCAL-NOW", vcal); return; }
  if (!strcmp(a1, "start")) {
    if (isRunning(state)) { out("# ERR not during a motor run"); return; }
    stabOff("calibration");
    if (!vanes_on) vanesSet(true);
    vanesNeutral("calibration");
    if (!vc_step) for (int i = 0; i < 4; i++) vc_old[i] = vcal[i];
    for (int i = 0; i < 4; i++) { vc_new[i] = vc_old[i]; vane_raw[i] = vc_old[i].z; vane_cmd[i] = vane_pos[i] = 0; }
    vc_step = 1;
    vcalPrompt();
    return;
  }
  if (!vc_step) { out("# ERR not calibrating: vcal start"); return; }
  if (!strcmp(a1, "cancel")) { vcalCancel("user"); return; }
  if (!strcmp(a1, "back")) {
    if (vc_step == 1) { out("# ERR already at step 1 (vcal cancel to leave)"); return; }
    vc_step--;
    for (int i = 0; i < 4; i++) vane_raw[i] = vc_step == 1 ? vc_new[i].z : vc_new[i].p;
    vcalPrompt();
    return;
  }
  if (strcmp(a1, "mark")) { out("# ERR vcal start|mark|back|cancel|json"); return; }
  if (vc_step == 1) {
    for (int i = 0; i < 4; i++) {
      vc_new[i].z = vane_raw[i];
      int span = (int)vc_old[i].p - vc_old[i].z;      // pre-position at the old +45 estimate
      long g = (long)vc_new[i].z + span;
      vane_raw[i] = (uint16_t)(g < RAW_MIN ? RAW_MIN : g > RAW_MAX ? RAW_MAX : g);
    }
    outf("# VCAL zero marked: %u %u %u %u us", vc_new[0].z, vc_new[1].z, vc_new[2].z, vc_new[3].z);
    vc_step = 2; vcalPrompt(); return;
  }
  if (vc_step == 2) {
    for (int i = 0; i < 4; i++) {
      int dz = (int)vane_raw[i] - vc_new[i].z;
      if (abs(dz) < 150) { outf("# ERR V%d +45 is only %d us from zero: jog it further", i + 1, dz); return; }
    }
    for (int i = 0; i < 4; i++) {
      vc_new[i].p = vane_raw[i];
      long g = 2L * vc_new[i].z - vc_new[i].p;       // pre-position at the mirror image
      vane_raw[i] = (uint16_t)(g < RAW_MIN ? RAW_MIN : g > RAW_MAX ? RAW_MAX : g);
    }
    outf("# VCAL +45 marked: %u %u %u %u us", vc_new[0].p, vc_new[1].p, vc_new[2].p, vc_new[3].p);
    vc_step = 3; vcalPrompt(); return;
  }
  // step 3: -45
  for (int i = 0; i < 4; i++) {
    int dp = (int)vc_new[i].p - vc_new[i].z, dm = (int)vane_raw[i] - vc_new[i].z;
    if (abs(dm) < 150 || (dp > 0) == (dm > 0)) {
      outf("# ERR V%d -45 must be on the other side of zero from +45 (now %+d us vs %+d)", i + 1, dm, dp); return;
    }
  }
  for (int i = 0; i < 4; i++) { vc_new[i].m = vane_raw[i]; vcal[i] = vc_new[i]; vane_raw[i] = 0; vane_cmd[i] = vane_pos[i] = 0; }
  vc_step = 0;
  out("# VCAL done, applied now (until reset). Send this line to reflash the constants:");
  printVcalJson("VCAL", vcal);
  for (int i = 0; i < 4; i++) {
    int kp = (int)vcal[i].p - vcal[i].z, km = (int)vcal[i].z - vcal[i].m;
    int asym = abs(abs(kp) - abs(km)) * 100 / (abs(kp) > abs(km) ? abs(kp) : abs(km));
    long sp = lroundf(kp * 100.0f / 45), sm = lroundf(km * 100.0f / 45);   // us/deg x100
    outf("# V%d 0:%u +45:%u -45:%u  %c%ld.%02ld / %c%ld.%02ld us/deg%s", i + 1, vcal[i].z, vcal[i].p, vcal[i].m,
         sp < 0 ? '-' : '+', labs(sp) / 100, labs(sp) % 100, sm < 0 ? '-' : '+', labs(sm) / 100, labs(sm) % 100,
         asym > 15 ? "  WARN sides differ >15%" : "");
  }
}

static void vaneCommand(const char *cmd, char *a1, char *a2) {
  if (vc_step && strcmp(cmd, "servo") && strcmp(cmd, "jog")) {
    out("# ERR calibrating: jog / servo / vcal mark|back|cancel"); return;
  }
  if (stab_on_flag() && strcmp(cmd, "tv") && strcmp(cmd, "vport")) stabOff(cmd);   // manual vane use wins
  if (!strcmp(cmd, "vport")) {                     // vport [<vane 1-4> <d2|d3|d4|d5>]: swaps with the vane on that pin
    if (a1 && a2) {
      int n = atoi(a1), ch = -1;
      const char *pn = (a2[0] == 'd' || a2[0] == 'D') ? a2 + 1 : a2;     // "d2", "D2" or "2"
      for (int c = 0; c < 4; c++) if (!strcmp(pn, PORT_PIN[c] + 1)) ch = c;
      if (n < 1 || n > 4 || ch < 0) { out("# ERR vport <1-4> <d2|d3|d4|d5>"); return; }
      if (isRunning(state)) { out("# ERR not during a motor run"); return; }
      for (int j = 0; j < 4; j++) if (vport[j] == ch) vport[j] = vport[n - 1];   // swap: stays one pin per vane
      vport[n - 1] = (uint8_t)ch;
    } else if (a1) { out("# ERR vport <1-4> <d2|d3|d4|d5>"); return; }
    outf("# VPORT V1 %s, V2 %s, V3 %s, V4 %s", PORT_PIN[vport[0]], PORT_PIN[vport[1]], PORT_PIN[vport[2]], PORT_PIN[vport[3]]);
    return;
  }
  if (!strcmp(cmd, "vwiggle")) {                   // vwiggle <1-4>: +-10 deg three times on that vane
    int n = a1 ? atoi(a1) : 0;
    if (n < 1 || n > 4) { out("# ERR vwiggle <1-4>"); return; }
    if (isRunning(state)) { out("# ERR not during a motor run"); return; }
    if (!vanes_on) { out("# ERR vanes are off: send vanes on (servo power on?)"); return; }
    vanesNeutral(nullptr);
    for (int i = 0; i < 4; i++) vane_raw[i] = 0;
    v_wig = (uint8_t)(n - 1); vmode = VM_WIGGLE; vt0 = millis();
    outf("# V%d wiggle on %s", n, PORT_PIN[vport[n - 1]]);
    return;
  }
  if (!strcmp(cmd, "tv")) {                        // tv <fx> <fy> [roll]  (vane degrees); works while thrusting
    if (!vanes_on) { out("# ERR vanes are off: send vanes on (servo power on?)"); return; }
    if (!a1 || !a2) { out("# ERR tv <fx> <fy> [roll]"); return; }
    char *a3 = strtok(nullptr, " \t");
    float fx = strtof(a1, nullptr), fy = strtof(a2, nullptr), r = a3 ? strtof(a3, nullptr) : 0;
    if (vmode != VM_HOLD) vanesNeutral("thrust vector");
    for (int i = 0; i < 4; i++) vane_raw[i] = 0;
    float used[3];
    if (stab_on_flag()) {                          // stabilizer flying: this is the trim on top
      float big = fmaxf(fabsf(fx), fabsf(fy)) + fabsf(r);
      if (big > v_lim) { float k = v_lim / big; fx *= k; fy *= k; r *= k; }
      used[0] = fx; used[1] = fy; used[2] = r;
    } else vaneMix(fx, fy, r, used);
    v_tv = true; tv_x = used[0]; tv_y = used[1]; tv_r = used[2];   // quiet: the panel sends this at 10 Hz
    return;
  }
  if (!strcmp(cmd, "vanetest")) {
    if (!a1) { out("# ERR vanetest sweep|steps|stop"); return; }
    if (!strcmp(a1, "stop")) { vanesNeutral("stop"); for (int i = 0; i < 4; i++) vane_raw[i] = 0; out("# VANES neutral"); return; }
    if (isRunning(state)) { out("# ERR not during a motor run"); return; }
    if (!vanes_on) { out("# ERR vanes are off: send vanes on (servo power on?)"); return; }
    if (!strcmp(a1, "sweep")) vmode = VM_SWEEP;
    else if (!strcmp(a1, "steps")) vmode = VM_STEPS;
    else { out("# ERR vanetest sweep|steps|stop"); return; }
    for (int i = 0; i < 4; i++) vane_raw[i] = 0;
    vt0 = millis();
    outf("# VANES test %s, amplitude %ld/10 deg, %s", VM_NAME[vmode], lroundf(v_amp * 10),
         vmode == VM_SWEEP ? "19 s" : "24 s");
    return;
  }
  if (!strcmp(cmd, "jog")) {                       // jog <n|all> <+-us>: nudge the raw pulse
    if (!a1 || !a2) { out("# ERR jog <1-4|all> <+-us>"); return; }
    if (isRunning(state)) { out("# ERR not during a motor run"); return; }
    if (!vanes_on) { out("# ERR vanes are off: send vanes on (servo power on?)"); return; }
    int n = !strcmp(a1, "all") ? 0 : atoi(a1);
    long dus = strtol(a2, nullptr, 10);
    if (n < 0 || n > 4 || dus < -500 || dus > 500) { out("# ERR jog <1-4|all> <-500..500 us>"); return; }
    if (!vc_step) vanesNeutral("manual command");
    for (int i = 0; i < 4; i++) if (!n || n == i + 1) {
      long g = (long)(vane_raw[i] ? vane_raw[i] : vane_us[i]) + dus;
      vane_raw[i] = (uint16_t)(g < RAW_MIN ? RAW_MIN : g > RAW_MAX ? RAW_MAX : g);
    }
    outf("# jog %u %u %u %u us", vane_raw[0] ? vane_raw[0] : vane_us[0], vane_raw[1] ? vane_raw[1] : vane_us[1],
         vane_raw[2] ? vane_raw[2] : vane_us[2], vane_raw[3] ? vane_raw[3] : vane_us[3]);
    return;
  }
  if (!strcmp(cmd, "vane") || !strcmp(cmd, "servo")) {
    int n = a1 ? atoi(a1) : 0;
    if (n < 1 || n > 4 || !a2) { outf("# ERR %s <1-4> <%s>", cmd, !strcmp(cmd, "vane") ? "deg" : "us|off"); return; }
    if (isRunning(state) && strcmp(cmd, "vane")) { out("# ERR raw servo pulses not during a motor run"); return; }
    if (!vanes_on) { out("# ERR vanes are off: send vanes on (servo power on?)"); return; }
    if (!vc_step) vanesNeutral("manual command");
    if (!strcmp(cmd, "vane")) {
      float d = strtof(a2, nullptr);
      if (d > v_lim) d = v_lim;
      if (d < -v_lim) d = -v_lim;
      vane_raw[n - 1] = 0;
      vane_cmd[n - 1] = d;
      outf("# V%d -> %ld/10 deg (%u us)", n, lroundf(d * 10), vaneUs(n - 1, d));
    } else if (!strcmp(a2, "off")) {
      if (vc_step) { out("# ERR calibrating: the vane stays on its raw pulse"); return; }
      vane_raw[n - 1] = 0;
      outf("# V%d back to the vane mapping", n);
    } else {
      long us = strtol(a2, nullptr, 10);
      if (us < RAW_MIN || us > RAW_MAX) { outf("# ERR servo pulse %u..%u us", RAW_MIN, RAW_MAX); return; }
      vane_raw[n - 1] = (uint16_t)us;
      outf("# V%d raw pulse %ld us%s", n, us, vc_step ? "" : " (servo n off = back to mapping)");
    }
    return;
  }
  if (!strcmp(cmd, "vaneall")) {                   // vaneall d1 d2 d3 d4 (a1, a2 + two more tokens); ok while thrusting
    if (!vanes_on) { out("# ERR vanes are off: send vanes on (servo power on?)"); return; }
    char *a3 = strtok(nullptr, " \t"), *a4 = strtok(nullptr, " \t");
    if (!a1 || !a2 || !a3 || !a4) { out("# ERR vaneall <d1> <d2> <d3> <d4>"); return; }
    vanesNeutral("manual command");
    const char *v[4] = {a1, a2, a3, a4};
    for (int i = 0; i < 4; i++) {
      float d = strtof(v[i], nullptr);
      vane_cmd[i] = d > v_lim ? v_lim : d < -v_lim ? -v_lim : d;
      vane_raw[i] = 0;
    }
    out("# VANES set");
  }
}

static void printVaneCal() {
  printVcalJson("VCAL-NOW", vcal);
  outf("# vanes %s @ %u Hz, limit %ld/10 deg, test amp %ld/10 deg, slew %ld deg/s%s", vanes_on ? "on" : "off", cfg.vane_hz,
       lroundf(v_lim * 10), lroundf(v_amp * 10), lroundf(v_slew), vc_step ? " (CALIBRATING)" : "");
}

// ------------------------------------------------------------- stabilizer --
// Holds the vehicle upright with the vanes (`stab on`). 100 Hz.
// Rates: LSM6DSOX gyro (833 Hz, same axes as the BNO055; the BNO's fused gyro runs ~32 ms late,
// measured on the stand, and that delay alone was enough to make the loop oscillate at 1 Hz).
// Tilt: BNO055 quaternion (absolute, from gravity) blended with the LSM gyro integral
// (complementary filter, 0.5 s), so the tilt term isn't late either. `cfg sgyro 0` = BNO only.
// Frames: sensor y runs along the vehicle (sign picked from gravity at `stab on`, vehicle upright),
// the deck is turned `syaw` (default -30 deg) about it so body +x points at vane V1, exactly like
// the plotter's mount settings. Body: +z nose, +x toward V1, +y toward V2.
// Errors:  tx = rotation about body x (nose toward -y is +), ty = rotation about body y (nose toward +x is +),
//          absolute from gravity, minus the `stab level` trim;  roll = gyro-integrated since `stab on`.
// The vanes sit behind the CG, so a side force F at the tail gives torque  tau_y = -L*Fx, tau_x = +L*Fy.
// PD (+I) in vane degrees, through the thrust mixer:
//   fx = +(kp*ty + kd*wy)     fy = -(kp*tx + kd*wx)     roll = rkp*roll + rkd*wz
// i.e. the side-force arrow points the way the nose leans (it pushes the tail under the nose).
// Gains are for hover thrust; with `ssched 1` they scale by hover/actual thrust (0.5..1.5x),
// thrust from the Z-hold model (zmass, ztmax, ztgam, pack voltage).
// Beyond `stilt` (40 deg) the output goes to neutral (handling on the bench / it has fallen).
// The thrust point (`tv`) adds on top as a trim. Telemetry 25 Hz:
//   A,ms,mode,tx,ty,roll (deg x10),wx,wy,wz (dps x10),fx,fy,r (vane deg x10),gain x100
struct StabCfg {
  float kp = 0.4f, kd = 0.20f, ki = 0.0f;        // tilt: vane deg per deg, per deg/s, per deg*s
                                                 // (stand 17 Dec: 1.0/0.15 oscillated at 1 Hz)
  float rkp = 0.15f, rkd = 0.02f, rki = 0.0f;    // roll (low: tiny roll inertia, see README)
  float yaw = -30.0f;                            // deck yaw about the vehicle axis (deg): from above, IMU +x sits 30 deg from V1 toward V2
  float tiltmax = 40.0f;                         // neutral beyond this tilt (deg)
  float glpf = 20.0f;                            // gyro low-pass (Hz); 20 tested best on the stand with the Wire reads
  float imax = 8.0f;                             // integrator limit (vane deg)
  float sign = 1.0f, rsign = 1.0f;               // flip tilt / roll output if the stand shows it backwards
  bool  sched = true;                            // thrust gain schedule
  bool  lsm = true;                              // rates from the LSM6DSOX gyro (else the BNO055)
};
static StabCfg scfg;
static bool     stab_on = false;
static int8_t   s_up = 1;                        // body z = s_up * sensor y
static float    sM[3][3];                        // rows: body x, y, z in sensor coordinates
static float    s_tx0 = 0, s_ty0 = 0;            // `stab level` trim (deg)
static float    s_tx = 0, s_ty = 0, s_tilt = 0, s_roll = 0, s_w[3] = {0, 0, 0};
static float    s_cx = 0, s_cy = 0;              // complementary-filtered tilt (deg, before trim)
static bool     s_cinit = false;
static float    s_ix = 0, s_iy = 0, s_ir = 0, s_out[3] = {0, 0, 0}, s_gs = 1;
static bool     s_tilted = false;
static uint32_t s_last_us = 0, s_last_out = 0;
static uint8_t  s_fail = 0;
static const float R2D = 57.29578f;

static void stabMount() {                        // same construction as the plotter's mountMat()
  float zB[3] = {0, (float)s_up, 0}, x1[3] = {1, 0, 0}, y1[3], xB[3], yB[3];
  y1[0] = zB[1] * x1[2] - zB[2] * x1[1]; y1[1] = zB[2] * x1[0] - zB[0] * x1[2]; y1[2] = zB[0] * x1[1] - zB[1] * x1[0];
  float c = cosf(scfg.yaw / R2D), s = sinf(scfg.yaw / R2D);
  for (int i = 0; i < 3; i++) xB[i] = c * x1[i] + s * y1[i];
  yB[0] = zB[1] * xB[2] - zB[2] * xB[1]; yB[1] = zB[2] * xB[0] - zB[0] * xB[2]; yB[2] = zB[0] * xB[1] - zB[1] * xB[0];
  for (int i = 0; i < 3; i++) { sM[0][i] = xB[i]; sM[1][i] = yB[i]; sM[2][i] = zB[i]; }
}
// one BNO055 read: world-up and gyro in the sensor frame
static bool stabRead(float up[3], float g[3]) {
  uint8_t *b = ctl_bno + 12;                                             // 0x14..; the log also wants 0x08..0x35
  const bool all = imuShared() && scfg.lsm;                             // (then the log reads nothing itself)
  ctl_new = false; ctl_share = all;
  if (!(imu_present & 1) || !(all ? i2cRd(BNO_ADDR, 0x08, ctl_bno, 46) : i2cRd(BNO_ADDR, 0x14, b, 20))) return false;
  for (int i = 0; i < 3; i++) g[i] = le16(b, 2 * i) / 16.0f;            // dps (0x14)
  float w = le16(b, 12) / 16384.0f, x = le16(b, 14) / 16384.0f,         // quaternion (0x20)
        y = le16(b, 16) / 16384.0f, z = le16(b, 18) / 16384.0f;
  float n = w * w + x * x + y * y + z * z;
  if (n < 0.8f || n > 1.2f) return false;                                // fusion not ready / bad read
  up[0] = 2 * (x * z - w * y); up[1] = 2 * (y * z + w * x); up[2] = 1 - 2 * (x * x + y * y);
  return true;
}
static bool stabLsmGyro(float g[3]) {              // LSM6DSOX gyro, sensor frame, dps
  uint8_t *b = ctl_lsm + 2;
  const bool all = ctl_share;
  if (!(imu_present & 2) || !(all ? i2cRd(LSM_ADDR, 0x20, ctl_lsm, 14) : i2cRd(LSM_ADDR, 0x22, b, 6))) return false;
  if (all) { ctl_new = true; ctl_ms = millis(); }
  for (int i = 0; i < 3; i++) g[i] = le16(b, 2 * i) * 0.07f;
  return true;
}
static void toBody(const float v[3], float o[3]) {
  for (int k = 0; k < 3; k++) o[k] = sM[k][0] * v[0] + sM[k][1] * v[1] + sM[k][2] * v[2];
}

// ---- SI torque controller adapter: shared math, existing drivers/calibration ----
static bool finiteNumber(const char *s, float &v) {
  if (!s || !*s) return false;
  char *end; v = strtof(s, &end);
  return end != s && !*end && isfinite(v);
}
static bool indexNumber(const char *s, int lo, int hi, int &v) {
  float f; if (!finiteNumber(s, f) || floorf(f) != f || f < lo || f > hi) return false;
  v = (int)f; return true;
}
static bool torqueCalibrationOk() {
  uint8_t mask = 0;
  for (int i = 0; i < 4; i++) {
    const int p = (int)vcal[i].p - vcal[i].z, m = (int)vcal[i].z - vcal[i].m;
    if (!p || !m || (long)p * m <= 0 || vport[i] > 3 || (mask & (1 << vport[i]))) return false;
    mask |= 1 << vport[i];
  }
  return mask == 15;
}
static void torqueStatus() {
  outf("# TCFG %d %d %d %d %d %d", (int)torque_mode, torque_shadow ? 1 : 0,
       torque_table_ready ? 1 : 0, torque_bias_ok ? 1 : 0, torque_zero_on ? 1 : 0, stab_on ? 1 : 0);
  size_t n; const airx::Key *keys = airx::keys(n);
  for (size_t i = 0; i < n; i++)
    outf("# TPAR %s %ld", keys[i].name, lroundf((torque_cfg.*(keys[i].member)) * 1000000));
  out("# TCFG-END");
}
static void torqueTrip(const char *why) {
  abortRun(why); // standStopVanes() is called by abortRun(), including immediate neutral writes.
}
static void flyDescend(const char *why) {
  if (fs_desc || state != ST_HOLD) return;
  fs_desc = true; fly_ctl = false; fs_t0 = millis(); fly_slew_ms = fs_t0; fly_us_f = thr_us;
  outf("# FLY DESCENT (%s): throttle down %u us/s, attitude loop stays on; `thr` cancels it", why, (unsigned)cfg.fs_rate);
}
// Called every loop pass. Throttle slew (`thr`), the controlled descent, and the flight pack checks.
static void flyService(uint32_t now) {
  if (state != ST_HOLD) return;
  if (fs_desc) {
    float dt = (now - fly_slew_ms) * 1e-3f; fly_slew_ms = now;
    if (dt > 0.2f) dt = 0.2f;
    fly_us_f -= cfg.fs_rate * dt;
    if (fly_us_f <= THR_FLOOR_US + 20 || now - fs_t0 > 12000) { abortRun("controlled descent finished: motor off"); return; }
    escWrite((uint16_t)fly_us_f);
  } else if (fly_ctl && thr_us != fly_target_us) {
    float dt = (now - fly_slew_ms) * 1e-3f; fly_slew_ms = now;
    if (dt > 0.2f) dt = 0.2f;
    const float step = cfg.thr_slew * dt, tgt = fly_target_us;
    if (fly_us_f < tgt) { fly_us_f += step; if (fly_us_f > tgt) fly_us_f = tgt; }
    else                { fly_us_f -= step; if (fly_us_f < tgt) fly_us_f = tgt; }
    escWrite((uint16_t)(fly_us_f + 0.5f));
  }
  if (!fly_on) return;
  if (vpack_valid()) {
    const uint32_t mv = (uint32_t)lroundf(vpack_v * 1000.0f);
    if (mv < cfg.lvc_mv) { if (!fly_lvc_since) fly_lvc_since = now; else if (now - fly_lvc_since > 500) { abortRun("pack critical: motor cut"); return; } }
    else fly_lvc_since = 0;
    if (mv < cfg.lvd_mv) { if (!fly_lvd_since) fly_lvd_since = now; else if (now - fly_lvd_since > 1500) flyDescend("low pack"); }
    else fly_lvd_since = 0;
    if (mv < cfg.lvw_mv && !fly_lvw_warned) { fly_lvw_warned = true; outf("# FLY WARN pack %s V", fx(vpack_v, 2)); }
  } else {                                          // no pack reading means no protection: land
    if (!fly_lvd_since) fly_lvd_since = now; else if (now - fly_lvd_since > 1500) flyDescend("pack reading lost");
  }
}
static void thrCommand(const char *a1) {
  if (state != ST_HOLD) { out("# ERR thr needs a running hold: send `hold 5` first (5 = 1000 us, motor at zero)"); return; }
  char *end; float pc = a1 ? strtof(a1, &end) : -1;
  if (!a1 || end == a1 || *end || !isfinite(pc) || pc < 0 || pc > 100) { out("# ERR thr <throttle 0..100 %>"); return; }
  uint16_t us = (uint16_t)lroundf(THR_FLOOR_US + pc * 10.0f);
  const bool capped = us > cfg.thr_cap_us;
  if (capped) us = cfg.thr_cap_us;
  if (fs_desc) { fs_desc = false; out("# FLY descent cancelled by a throttle command"); }
  fly_ctl = true; fly_target_us = us; fly_us_f = thr_us; fly_slew_ms = millis();
  outf("# THR target %u us (%ld %% throttle)%s", (unsigned)us, lroundf((us - THR_FLOOR_US) / 10.0f), capped ? "  CAPPED at thrcap" : "");
}
static void flyCommand(const char *a1) {
  if (a1 && !strcmp(a1, "off")) { fly_on = false; fs_desc = false; out("# FLY OFF: a lost link or low pack now cuts the motor"); return; }
  if (a1 && !strcmp(a1, "land")) { if (state == ST_HOLD) flyDescend("pilot land"); else out("# ERR not running"); return; }
  if (a1 && !strcmp(a1, "on")) {
    if (state != ST_HOLD) { out("# ERR fly on needs a running hold: on, stab level zero, stab on, torque live, hold 5"); return; }
    if (!stab_on || torque_mode == airx::Legacy || torque_shadow) { out("# ERR fly on needs the stabilizer live: stab on, torque live"); return; }
    if (!vpack_valid()) { out("# ERR fly on needs the pack voltage: cfg vsense 1 (and the divider on A3)"); return; }
    if (!cfg.hb_ms) cfg.hb_ms = 1000;
    fly_on = true; fs_desc = false; fly_lvd_since = fly_lvc_since = 0; fly_lvw_warned = false;
    outf("# FLY ON: link silent %lu ms or pack < %s V -> controlled descent (%u us/s); pack < %s V or tilt past stilt -> motor cut; throttle cap %u us",
         (unsigned long)cfg.fs_hb_ms, fx(cfg.lvd_mv / 1000.0f, 1), (unsigned)cfg.fs_rate, fx(cfg.lvc_mv / 1000.0f, 1), (unsigned)cfg.thr_cap_us);
    return;
  }
  outf("# FLY %s%s, throttle %u us, target %u us, cap %u us, pack %s V", fly_on ? "ON" : "off", fs_desc ? " (DESCENDING)" : "",
       (unsigned)thr_us, (unsigned)fly_target_us, (unsigned)cfg.thr_cap_us, fx(vpack_v, 2));
}
static void torqueService(uint32_t now) {
  const uint32_t tick = micros();
  if (tick - torque_service_us < 10000) return;
  float dt = (tick - torque_service_us) * 1.e-6f; torque_service_us = tick;
  if (dt > .05f) dt = .05f;
  const float target = airx::thrustTarget(thr_us, zprm.tmax, zVfac(), zprm.tgam);
  torque_thrust_N = airx::updateThrust(torque_thrust_N, target, dt, torque_cfg.motorTau);
  if (torque_mode != airx::Legacy && stab_on && !torque_shadow && !fly_on && linkSilent(now, 1000)) {
    noOverride("a lost link always stops the motor");
    torqueTrip("torque controller link timeout"); return;
  }
  if (!torque_zero_on) return;
  if (isRunning(state) || stab_on || thr_us != THR_FLOOR_US) {
    torque_zero_on = false; out("# ERR gyro zero cancelled: motor/controller must stay off"); return;
  }
  float g[3], up[3];
  const bool ok = torque_bias_lsm ? stabLsmGyro(g) : stabRead(up, g);
  if (!ok) { torque_zero_on = false; out("# ERR gyro zero read failed"); return; }
  for (int i = 0; i < 3; i++) {
    if (!isfinite(g[i]) || fabsf(g[i]) > 5) {
      torque_zero_on = false; out("# ERR gyro zero: keep rig still, fan OFF"); return;
    }
    torque_zero_sum[i] += g[i]; torque_zero_sumsq[i] += g[i] * g[i];
  }
  if (++torque_zero_n < 200) return; // two seconds, nonblocking; STOP remains available
  for (int i = 0; i < 3; i++) {
    const float mean = torque_zero_sum[i] / torque_zero_n;
    const float variance = fmaxf(0, torque_zero_sumsq[i] / torque_zero_n - mean * mean);
    if (variance > 6.25f) { torque_zero_on = false; out("# ERR gyro zero: excessive motion/noise"); return; }
  }
  for (int i = 0; i < 3; i++) torque_bias[i] = torque_zero_sum[i] / torque_zero_n;
  torque_bias_ok = true; torque_zero_on = false;
  outf("# TZERO %d %ld %ld %ld", torque_bias_lsm ? 1 : 0, lroundf(torque_bias[0]*1000),
       lroundf(torque_bias[1]*1000), lroundf(torque_bias[2]*1000));
  out("# gyro zero complete (dps x1000 above)");
  torqueStatus();
}
static void torqueCommand(const char *a1) {
  if (!a1 || !strcmp(a1, "status")) { torqueStatus(); return; }
  if (isRunning(state) || stab_on) { out("# ERR stop motor and stabilizer before torque setup"); return; }
  if (!strcmp(a1, "zero")) {
    if (thr_us != THR_FLOOR_US) { out("# ERR motor must be off for gyro zero"); return; }
    torque_bias_lsm = scfg.lsm;
    if (torque_bias_lsm && !(imu_present & 2)) { out("# ERR LSM6DSOX missing"); return; }
    torque_zero_n = 0; torque_bias_ok = false; torque_zero_on = true;
    for (int i = 0; i < 3; i++) torque_zero_sum[i] = torque_zero_sumsq[i] = 0;
    out("# gyro zero started: keep still, fan OFF for 2 seconds"); return;
  }
  if (torque_zero_on) { out("# ERR wait for gyro zero or send stop"); return; }
  if (!strcmp(a1, "legacy")) { torque_mode = airx::Legacy; torque_shadow = true; }
  else if (!strcmp(a1, "physics")) { torque_mode = airx::Physics; torque_shadow = true; }
  else if (!strcmp(a1, "lookup")) { torque_mode = airx::Lookup; torque_shadow = true; }
  else if (!strcmp(a1, "preview")) torque_shadow = true;
  else if (!strcmp(a1, "live")) {
    if (torque_mode == airx::Legacy) { out("# ERR select torque physics or lookup first"); return; }
    if (!airx::valid(torque_cfg) || !torqueCalibrationOk()) { out("# ERR invalid torque/servo calibration"); return; }
    if (!torque_bias_ok || torque_bias_lsm != scfg.lsm) { refuse("# ERR run torque zero for the selected gyro first"); return; }
    if (torque_mode == airx::Lookup && !torque_table_ready) { refuse("# ERR load and commit a complete force table first (example is preview-only)"); return; }
    if (!(imu_present & 1) || (scfg.lsm && !(imu_present & 2))) { refuse("# ERR required IMU missing"); return; }
    torque_shadow = false;
    if (!cfg.hb_ms || cfg.hb_ms > 1000) cfg.hb_ms = 1000;
    out("# torque live selected: outputs only after stab on; independent 1 s deadman active");
  } else { out("# ERR torque legacy|physics|lookup|preview|live|zero|status"); return; }
  torqueStatus();
}
static void torqueTableCommand(const char *a1, const char *a2) {
  if (isRunning(state) || stab_on || torque_zero_on) { out("# ERR stop motor/controller before table upload"); return; }
  if (a1 && !strcmp(a1, "start")) {
    torque_staging.reset(); torque_staging_on = true; out("# TLUT START"); return;
  }
  if (a1 && !strcmp(a1, "cancel")) { torque_staging_on = false; out("# TLUT CANCEL"); return; }
  if (!torque_staging_on) { out("# ERR tlut start first"); return; }
  if (a1 && !strcmp(a1, "commit")) {
    if (!torque_staging.valid()) { out("# ERR table incomplete, nonmonotonic, or nonzero force at neutral"); return; }
    torque_grid = torque_staging; torque_table_ready = true; torque_staging_on = false;
    out("# TLUT COMMIT"); torqueStatus(); return;
  }
  int i, j, k; float f;
  if (a1 && (!strcmp(a1,"t") || !strcmp(a1,"a"))) {
    const bool angle = !strcmp(a1,"a");
    if (!indexNumber(a2,0,angle?6:2,i) || !finiteNumber(strtok(nullptr," \t"),f)
        || (angle ? fabsf(f)>22 : f<=0 || f>100)) { out("# ERR tlut a 0..6 deg | tlut t 0..2 newtons"); return; }
    if (angle) torque_staging.angles[i] = f*booster::kDegToRad;
    else torque_staging.thrust[i] = f;
  } else if (a1 && !strcmp(a1,"f")) {
    if (!indexNumber(a2,1,4,i) || !indexNumber(strtok(nullptr," \t"),0,2,j)
        || !indexNumber(strtok(nullptr," \t"),0,6,k) || !finiteNumber(strtok(nullptr," \t"),f)
        || fabsf(f)>20) { out("# ERR tlut f vane(1..4) thrustRow(0..2) angleCol(0..6) force_N"); return; }
    torque_staging.forces[i-1][j*7+k] = f;
  } else { out("# ERR tlut start|a|t|f|commit|cancel"); return; }
  out("# TLUT POINT");
}
// ---- bank test (`stab test`): scripted lean / roll targets while the stabilizer flies ----
// Lean = where the nose points, in body x/y (seen from above, V1 = +x, V2 = +y); A = `stamp` (5 deg).
//   0-2 s upright | 2-4 lean +x (V1) | 4-6 up | 6-8 +y (V2) | 8-10 up | 10-12 -x (V3) | 12-14 up
//   14-16 -y (V4) | 16-18 up | 18-26 cone: lean A going round twice (4 s per turn) | 26-28 up
//   28-31 roll +R (`sroll`, 20 deg) | 31-34 roll back to 0 | done at 34 s.
// Targets move at no more than 20 deg/s (lean) and 30 deg/s (roll), so a step is a quick ramp, not a kick.
// The stabilizer's D term is on the measured rate, so a moving target doesn't spike the vanes.
static bool     st_on = false;
static uint32_t st_t0 = 0;
static float    st_amp = 5.0f, st_roll = 20.0f;
static float    sp_lx = 0, sp_ly = 0, sp_r = 0;  // current (rate-limited) targets: lean x, lean y, roll
static bool stTarget(float t, float *lx, float *ly, float *r) {
  float A = st_amp; *lx = *ly = *r = 0;
  if (t < 2) return true;
  if (t < 18) {
    int k = (int)((t - 2) / 2);                    // 0..7: lean, up, lean, up ...
    if (k % 2 == 0) { static const int8_t dx[4] = {1, 0, -1, 0}, dy[4] = {0, 1, 0, -1}; *lx = A * dx[k / 2]; *ly = A * dy[k / 2]; }
    return true;
  }
  if (t < 26) { float a = 2 * (float)M_PI * (t - 18) / 4.0f; *lx = A * cosf(a); *ly = A * sinf(a); return true; }
  if (t < 28) return true;
  if (t < 31) { *r = st_roll; return true; }
  return t < 34;
}
// The new command never arms the ESC or starts a Hold. The existing STOP and
// OFF paths stay available, and only the preselected Hold can supply airflow.
static const char *leanCheckBlock() {
  if (state != ST_HOLD) return "needs an existing steady Hold";
  if (!stab_on || torque_mode == airx::Legacy || torque_shadow) return "needs LIVE torque controller ON";
  if (!torque_bias_ok || torque_bias_lsm != scfg.lsm || !vanes_on) return "gyro/vanes not ready";
  const char *why = nullptr;
  if (!canRun(&why)) return why;  // Use the same arming profile as Hold.
  if (!cfg.hb_ms || cfg.hb_ms > 1000) return "check heartbeat";
  if (!booster::finite(torque_thrust_N) || torque_thrust_N < torque_cfg.minThrust || torque_result.lowThrust)
    return "Hold below model range";
  return nullptr;
}
// dir: 1..4 = toward V1..V4. V1/V3 lean along body x (Y-axis gains), V2/V4 along body y (X-axis gains).
static float leanAlong(int dir) {
  const int axis = (dir == 2 || dir == 4) ? 1 : 0;
  const float sign = (dir == 3 || dir == 4) ? -1.0f : 1.0f;
  return sign * (axis == 0 ? s_ty : -s_tx);
}
static int lean_dir = 1;
static void startLeanCheck(uint32_t now, float lean, int dir) {
  if (leanCheck.active || st_on) { out("# ERR test already running"); return; }
  const char *why = leanCheckBlock();
  if (why) { outf("# ERR leancheck: %s", why); return; }
  if (!(lean >= 1 && lean <= 30) || lean + 5 > scfg.tiltmax) {
    out("# ERR leancheck: lean must be 1..30 deg and 5 deg under stilt"); return;
  }
  if (fabsf(s_tx) > 5 || fabsf(s_ty) > 5 || fabsf(sp_lx) > 0.1f || fabsf(sp_ly) > 0.1f) {
    out("# ERR leancheck: start near upright with an upright target"); return;
  }
  lean_dir = dir;
  const bool ax1 = dir == 2 || dir == 4;
  leanCheck.start(now, leanAlong(dir), lean, ax1 ? 1 : 0, (dir == 3 || dir == 4) ? -1.0f : 1.0f);
  outf("# LEANCHECK start: %s deg toward V%d; body %c Kp %s Kd %s; auto-stop in 7 s",
       fx(lean, 1), dir, ax1 ? 'X' : 'Y', fx(ax1 ? torque_cfg.kpx : torque_cfg.kpy, 3), fx(ax1 ? torque_cfg.kdx : torque_cfg.kdy, 3));
}
static void stTick(float dt, uint32_t now) {
  float lx = 0, ly = 0, r = 0;
  if (st_on && !stTarget((now - st_t0) / 1000.0f, &lx, &ly, &r)) { st_on = false; out("# STAB test done"); }
  if (leanCheck.active) { if (leanCheck.axis == 0) lx = leanCheck.sign * leanCheck.target(now); else ly = leanCheck.sign * leanCheck.target(now); }
  if (torque_mode != airx::Legacy) r = 0; // new z controller damps spin; no heading target
  auto mv = [](float &v, float tgt, float step) { float e = tgt - v; v += e > step ? step : e < -step ? -step : e; };
  mv(sp_lx, lx, 20 * dt); mv(sp_ly, ly, 20 * dt); mv(sp_r, r, 30 * dt);
}

static void stabOff(const char *why) {
  if (leanCheck.active) { leanCheck.active = false; out("# LEANCHECK cancelled"); }
  if (!stab_on) return;
  st_on = false; sp_lx = sp_ly = sp_r = 0;
  stab_on = false;
  for (int i = 0; i < 4; i++) vane_cmd[i] = 0;
  if (why) outf("# STAB off: %s", why);
}
static float stabGain() {                        // hover thrust / thrust now, 0.5..2
  if (!scfg.sched) return 1.0f;
  float u = (thr_us - 1000) / 1000.0f;
  float t = zprm.tmax * zVfac() * powf(u > 0.01f ? u : 0.01f, zprm.tgam);
  float g = zprm.mass / (t > 1e-3f ? t : 1e-3f);
  return g < 0.5f ? 0.5f : g > 1.5f ? 1.5f : g;       // capped at 1.5: extra gain at low thrust costs delay margin
}
static void stabTick(uint32_t now) {
  if (!stab_on) return;
  if (leanCheck.active) {
    const char *why = leanCheckBlock();
    if (why) { abortRun(why); return; }
  }
  uint32_t t = micros();
  if (t - s_last_us < 10000) return;             // 100 Hz = the BNO055 fusion rate
  float dt = (t - s_last_us) * 1e-6f;
  if (dt > 0.05f && torque_mode != airx::Legacy && !torque_shadow && !overridden(OF_LATE, "control loop late")) {
    torqueTrip("torque control deadline >50 ms"); return;
  }
  if (dt > 0.05f) dt = 0.05f;
  s_last_us = t;
  gapMark(gap_ctl, t);
  float upS[3], gS[3], u[3], w[3];
  if (!stabRead(upS, gS)) {
    if (overridden(OF_IMU, "IMU read failed: vanes neutral until it reads again")) {
      for (int i = 0; i < 4; i++) vane_cmd[i] = 0;
      return;
    }
    if (torque_mode != airx::Legacy) {
      if (!torque_shadow) torqueTrip("torque BNO055 read failed");
      else { stabOff("preview BNO055 read failed"); vanesNeutral(nullptr); }
      return;
    }
    if (++s_fail >= 5) { stabOff("BNO055 read failed 5 times"); vanesNeutral(nullptr); }
    return;
  }
  s_fail = 0;
  float gL[3];
  if (scfg.lsm) {
    if (stabLsmGyro(gL)) for (int i = 0; i < 3; i++) gS[i] = gL[i];
    else if (torque_mode != airx::Legacy && overridden(OF_IMU, "IMU read failed: vanes neutral until it reads again")) {
      for (int i = 0; i < 4; i++) vane_cmd[i] = 0;
      return;
    }
    else if (torque_mode != airx::Legacy) {
      if (!torque_shadow) torqueTrip("torque LSM6DSOX read failed (no delayed fallback)");
      else { stabOff("preview LSM6DSOX read failed"); vanesNeutral(nullptr); }
      return;
    }
  }
  if (torque_mode != airx::Legacy && torque_bias_ok && torque_bias_lsm == scfg.lsm)
    for (int i = 0; i < 3; i++) gS[i] -= torque_bias[i];
  toBody(upS, u); toBody(gS, w);
  float a = dt / (dt + 1.0f / (2 * (float)M_PI * scfg.glpf));
  for (int i = 0; i < 3; i++) s_w[i] += a * (w[i] - s_w[i]);
  float bx = atan2f(u[1], u[2]) * R2D, by = -atan2f(u[0], u[2]) * R2D;   // BNO tilt (absolute, ~35 ms late)
  if (!s_cinit) { s_cx = bx; s_cy = by; s_cinit = true; }
  const float kc = dt / 0.5f;                                            // pull toward the BNO over 0.5 s
  s_cx += w[0] * dt + kc * (bx - s_cx);
  s_cy += w[1] * dt + kc * (by - s_cy);
  if (fabsf(bx - s_cx) > 10 || fabsf(by - s_cy) > 10) { s_cx = bx; s_cy = by; }   // resync after a jolt
  s_tx = s_cx - s_tx0;
  s_ty = s_cy - s_ty0;
  s_tilt = acosf(u[2] > 1 ? 1 : u[2] < -1 ? -1 : u[2]) * R2D;
  s_roll += w[2] * dt;
  s_gs = stabGain();
  bool tilted = s_tilt > scfg.tiltmax && !overridden(OF_TILT, "tilt limit: still steering");
  if (tilted != s_tilted) {
    s_tilted = tilted;
    if (!(fault_mute & FM_STAB)) outf("# STAB %s (tilt %ld deg)", tilted ? "past stilt: vanes neutral" : "back in range", lroundf(s_tilt));
  }
  float fx = 0, fy = 0, r = 0;
  if (tilted && st_on) { st_on = false; out("# STAB test stopped: past stilt"); }
  stTick(dt, now);
  // errors against the targets: leaning the nose to +x is +ty, to +y is -tx
  const float ex = s_tx + sp_ly, ey = s_ty - sp_lx, er = s_roll - sp_r;
  if (torque_mode != airx::Legacy) {
    if (tilted && !torque_shadow) { torqueTrip("torque tilt limit"); return; }
    const float thrust = torque_shadow ? torque_cfg.previewThrust : torque_thrust_N;
    // Feedforward: a P+D law only holds a lean against the stand's restoring torque by sitting short of it. Adding
    // kff * commanded_lean is the same as shifting the target the P term sees by (kff/kp) * target.
    float exf = ex, eyf = ey;
    if (torque_cfg.kffx > 0 && torque_cfg.kpx > 0.01f) exf = ex - (torque_cfg.kffx / torque_cfg.kpx) * (-sp_ly);
    if (torque_cfg.kffy > 0 && torque_cfg.kpy > 0.01f) eyf = ey - (torque_cfg.kffy / torque_cfg.kpy) * sp_lx;
    if (torque_cfg.koffx != 0 && torque_cfg.kpx > 0.01f) exf -= (torque_cfg.koffx / torque_cfg.kpx) * R2D;   // = a constant torque of koffx N.m (the error is in degrees, koff/kp in rad)
    if (torque_cfg.koffy != 0 && torque_cfg.kpy > 0.01f) eyf -= (torque_cfg.koffy / torque_cfg.kpy) * R2D;
    torque_result = airx::compute(torque_cfg, torque_mode, torque_grid, exf, eyf, s_w, thrust, v_lim);
    if (!torque_result.valid && overridden(OF_MODEL, "torque model out of range: vanes neutral")) {
      for (int i = 0; i < 4; i++) vane_cmd[i] = 0;
      return;
    }
    if (!torque_result.valid) {
      if (!torque_shadow) torqueTrip("torque model invalid/outside thrust calibration");
      else { stabOff("preview model invalid"); vanesNeutral(nullptr); }
      return;
    }
    for (int i = 0; i < 4; i++)
      vane_cmd[i] = torque_shadow || tilted ? 0 : torque_result.mechanical_deg[i];
    const float *d = torque_result.mechanical_deg;
    // Equivalent legacy angle-mixer coordinates for the existing A telemetry/arrow.
    s_out[0] = (d[1]-d[3])*.5f; s_out[1] = (d[2]-d[0])*.5f;
    s_out[2] = (d[0]+d[1]+d[2]+d[3])*.25f;
    s_gs = torque_result.lowThrust ? 0 : torque_result.allocation.allocationScale;
    if (leanCheck.record(now, leanAlong(lean_dir), s_gs)) {
      goOff();  // cut thrust and neutralize vanes before publishing results
      outf("# LEANCHECK result: start %s deg, peak during lean %s deg (target %s)",
           ::fx(leanCheck.initialDeg, 1), ::fx(leanCheck.peakDeg, 1), ::fx(leanCheck.targetDeg, 1));
      outf("# LEANCHECK return: crossed upright by %s deg; final error %s deg; limited %u%%; motor stopped",
           ::fx(leanCheck.pastUprightDeg, 1), ::fx(leanCheck.finalErrorSum / leanCheck.finalCount, 2),
           (unsigned)((100UL * leanCheck.limitedCount + leanCheck.count / 2) / leanCheck.count));
      return;
    }
    if (now - torque_report_ms >= 40) {
      torque_report_ms = now;
      const booster::Output &o = torque_result.allocation;
      outf("B,%lu,%d,%d,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld", (unsigned long)now,
           (int)torque_mode, torque_shadow ? 1 : 0, lroundf(thrust*1000),
           lroundf(o.requestedTorque.x*1000000), lroundf(o.requestedTorque.y*1000000), lroundf(o.requestedTorque.z*1000000),
           lroundf(o.allocatedForce_N[0]*1000), lroundf(o.allocatedForce_N[1]*1000), lroundf(o.allocatedForce_N[2]*1000), lroundf(o.allocatedForce_N[3]*1000),
           lroundf(d[0]*1000), lroundf(d[1]*1000), lroundf(d[2]*1000), lroundf(d[3]*1000), lroundf(s_gs*1000));
    }
  } else if (tilted) { s_ix = s_iy = s_ir = 0; }
  else {
    float G = scfg.sign * s_gs, Gr = scfg.rsign * s_gs;
    fx =  G * (scfg.kp * ey + scfg.kd * s_w[1]) + s_ix;
    fy = -G * (scfg.kp * ex + scfg.kd * s_w[0]) + s_iy;
    r  = Gr * (scfg.rkp * er + scfg.rkd * s_w[2]) + s_ir;
    bool sat = fmaxf(fabsf(fx + tv_x), fabsf(fy + tv_y)) + fabsf(r + tv_r) >= v_lim;
    if (isRunning(state) && !sat) {              // integrate only under thrust, and not into saturation
      s_ix += G * scfg.ki * ey * dt;  s_iy += -G * scfg.ki * ex * dt;  s_ir += Gr * scfg.rki * er * dt;
      s_ix = fminf(fmaxf(s_ix, -scfg.imax), scfg.imax);
      s_iy = fminf(fmaxf(s_iy, -scfg.imax), scfg.imax);
      s_ir = fminf(fmaxf(s_ir, -scfg.imax), scfg.imax);
    }
    fx += tv_x; fy += tv_y; r += tv_r;           // thrust point = trim on top
  }
  if (torque_mode == airx::Legacy) vaneMix(fx, fy, r, s_out);
  if (now - s_last_out >= 40) {
    s_last_out = now;
    char line[140];
    snprintf(line, sizeof line, "A,%lu,%s,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld", (unsigned long)now,
             tilted ? "TILT" : (st_on || leanCheck.active) ? "TEST" : "ON", lroundf(s_tx * 10), lroundf(s_ty * 10), lroundf(s_roll * 10),
             lroundf(s_w[0] * 10), lroundf(s_w[1] * 10), lroundf(s_w[2] * 10),
             lroundf(s_out[0] * 10), lroundf(s_out[1] * 10), lroundf(s_out[2] * 10), lroundf(s_gs * 100),
             lroundf(sp_lx * 10), lroundf(sp_ly * 10), lroundf(sp_r * 10));
    out(line);
  }
}
static void stabStatus() {
  if (torque_mode != airx::Legacy) {
    outf("# torque %s %s: SI PD x/y + z spin damping; old s* gains/trim do not apply",
         torque_mode == airx::Physics ? "physics" : "lookup", torque_shadow ? "PREVIEW (neutral outputs)" : "LIVE");
  }
  outf("# STAB %s, body z = sensor %cy, deck yaw %ld deg, level trim %ld/10 %ld/10 deg", stab_on ? "ON" : "off",
       s_up > 0 ? '+' : '-', lroundf(scfg.yaw), lroundf(s_tx0 * 10), lroundf(s_ty0 * 10));
  outf("# STAB tilt kp %ld/100 kd %ld/100 ki %ld/100, roll kp %ld/100 kd %ld/100 ki %ld/100", lroundf(scfg.kp * 100),
       lroundf(scfg.kd * 100), lroundf(scfg.ki * 100), lroundf(scfg.rkp * 100), lroundf(scfg.rkd * 100), lroundf(scfg.rki * 100));
  outf("# STAB sign %d roll sign %d, sched %s, stilt %ld, gyro %s lpf %ld Hz, imax %ld", (int)scfg.sign, (int)scfg.rsign,
       scfg.sched ? "on" : "off", lroundf(scfg.tiltmax), scfg.lsm && (imu_present & 2) ? "LSM" : "BNO", lroundf(scfg.glpf), lroundf(scfg.imax));
  if (vanes_on && cfg.vane_hz < 300) out("# STAB tip: vanehz 330 cuts ~10 ms of servo delay (if the servos run cool and quiet at 330)");
  if (vpack_valid() && !vpack_plausible())
    outf("# STAB note: pack reads %ld/10 V, not a 6S value: gain schedule assumes 22.4 V", lroundf(vpack_v * 10));
}
static void stabCommand(const char *a1, const char *a2) {
  if (!a1 || !strcmp(a1, "status")) { stabStatus(); return; }
  if (!strcmp(a1, "off")) { if (stab_on) { stabOff("user"); vanesNeutral(nullptr); } else out("# STAB already off"); return; }
  if (!strcmp(a1, "test")) {
    if (a2 && !strcmp(a2, "stop")) { if (st_on) { st_on = false; out("# STAB test stopped: back to upright"); } return; }
    if (!stab_on) { out("# ERR stab test needs the stabilizer on: stab on"); return; }
    st_on = true; st_t0 = millis();
    outf("# STAB test: lean %ld deg to V1, V2, V3, V4, cone x2, roll %ld deg; 34 s", lroundf(st_amp), lroundf(st_roll));
    return;
  }
  if (!strcmp(a1, "on") || !strcmp(a1, "level")) {
    if (torque_zero_on) { out("# ERR wait for gyro zero or send stop"); return; }
    if (torque_mode != airx::Legacy && !torque_shadow &&
        (!torque_bias_ok || torque_bias_lsm != scfg.lsm || !torqueCalibrationOk() || !airx::valid(torque_cfg)
         || (torque_mode == airx::Lookup && !torque_table_ready))) {
      refuse("# ERR torque live prerequisites changed: stop, torque zero, check calibration/model"); return;
    }
    if (!(imu_present & 1)) { refuse("# ERR stabilizer needs the BNO055"); return; }
    if (vc_step) { out("# ERR calibrating vanes: vcal cancel first"); return; }
    float upS[3], gS[3], u[3];
    bool ok = false;
    for (int k = 0; k < 3 && !ok; k++) ok = stabRead(upS, gS);
    if (!ok) { refuse("# ERR no BNO055 attitude yet (fusion starting?): try again"); return; }
    if (!strcmp(a1, "level")) {
      stabMount(); toBody(upS, u);
      float tx = atan2f(u[1], u[2]) * R2D, ty = -atan2f(u[0], u[2]) * R2D;
      if (fabsf(tx) > 15 || fabsf(ty) > 15) { out("# ERR more than 15 deg from upright: level it first"); return; }
      if (a2 && !strcmp(a2, "zero")) {            // absolute: no trim, 0 = true vertical from the BNO055 gravity vector
        s_tx0 = s_ty0 = 0;
        outf("# STAB level trim 0/10 0/10 deg (absolute: vertical is the target; now %ld/10 %ld/10 deg off)", lroundf(tx * 10), lroundf(ty * 10));
        return;
      }
      s_tx0 = tx; s_ty0 = ty;
      outf("# STAB level trim %ld/10 %ld/10 deg (until reset)", lroundf(tx * 10), lroundf(ty * 10));
      return;
    }
    if (fabsf(upS[1]) < 0.8f) { refuse("# ERR vehicle not upright (sensor y is not near vertical): stand it up"); return; }
    s_up = upS[1] > 0 ? 1 : -1;
    stabMount();
    if (!vanes_on) vanesSet(true);
    vanesNeutral("stabilizer");
    for (int i = 0; i < 4; i++) vane_raw[i] = 0;
    s_roll = 0; s_ix = s_iy = s_ir = 0; s_fail = 0; s_tilted = false; s_cinit = false;
    st_on = false; sp_lx = sp_ly = sp_r = 0;
    for (int i = 0; i < 3; i++) s_w[i] = 0;
    s_last_us = micros(); s_last_out = 0;
    stab_on = true;
    stabStatus();
    return;
  }
  out("# ERR stab on|off|level [zero]|test|test stop|status");
}

static bool stab_on_flag() { return stab_on; }

// ----------------------------------------------------------- ToF (base) --
// Two VL53L0X time-of-flight sensors on the base, looking down: height above the ground.
// Both start at I2C 0x29, so each has its XSHUT on a spare pin and they are woken one at a time
// and moved to 0x30 / 0x31. Pins below (PIN_TOF1_XSHUT / PIN_TOF2_XSHUT). One XSHUT wire is enough.
// Init (SPAD / reference calibration) uses the Pololu "VL53L0X" library: install it from the Library
// Manager, or build with USE_VL53 0 (top of the file) to leave the sensors out. Reading is done here with plain registers and
// never waits: each sensor ranges back-to-back (`cfg tofms`, default 33 ms budget = ~30 Hz) and is
// only read when its result is ready.
// Telemetry 25 Hz:  L,ms,d1_mm,s1,d2_mm,s2,h_mm,tilt_deg x10,h_filtered_mm,speed_mm_s,zero1_mm,zero2_mm
//   (h = mean of (reading - zero) over the valid sensors, minus tofoff)
//   s = 0 ok, 1 no target / out of range, 2 sensor error (VL53L0X range status), 3 stale, 9 absent
//   heights are -9999 when nothing is valid (a zeroed height can be slightly negative)
//   h = height: mean of the valid sensors, minus `cfg tofoff` (mm from the sensors down to the feet),
//       times cos(tilt) when the stabilizer is on (tilt in the last field, else -1)
// XSHUT wiring: a pin number, or -1 if that sensor has no XSHUT wire (one wire is enough).
// Your build (22 Dec): ToF 1 XSHUT on D7, ToF 2 none. D7 is the GPS EXTINT line in the M5 plan: if the GPS
// goes in, move this to a spare pin (D9 or D10) and change the number here.
#define PIN_TOF1_XSHUT 7
#define PIN_TOF2_XSHUT -1
#define HAVE_VL53 USE_VL53
static const uint8_t TOF_ADDR[2] = {0x30, 0x31};
static const int8_t TOF_XSHUT[2] = {PIN_TOF1_XSHUT, PIN_TOF2_XSHUT};
static uint8_t  tof_present = 0;                // bit0 ToF1, bit1 ToF2
static uint8_t  tof_addr[2] = {0x30, 0x31};     // 0x29 if XSHUT isn't wired and only one could be used
static uint16_t tof_mm[2] = {0, 0};
static uint8_t  tof_st[2] = {9, 9};
static uint32_t tof_t[2] = {0, 0}, tof_poll = 0, tof_out = 0;
static uint16_t tof_budget_ms = 33;
static int16_t  tof_off_mm = 0;
static bool     tof_stream = true;
static uint16_t tof_hist[2][3];                 // last 3 valid readings per sensor (median)
static uint8_t  tof_n[2] = {0, 0};
static TofTrack tof_disp;                        // display / telemetry: `tofa` (0.35)
static TofTrack tof_ctl;                         // the ToF hold's lighter tracker: `thfa` (0.6)
static float    tof_alpha = 0.35f, tof_gate = 120.0f;
static bool     tof_med = false;                // median of 3 first (`cfg tofmed 1`): smoother, ~35 ms more lag
// per-sensor zero (`tof zero 1|2|both`): the reading on the ground, averaged over 15 valid samples.
// Each sensor's height is (reading - zero), so two sensors mounted at different heights agree.
static int16_t  tof_zero[2] = {0, 0};
static uint8_t  tof_zn[2] = {0, 0};             // samples still to collect (0 = not zeroing)
static uint32_t tof_zsum[2] = {0, 0};
static uint8_t  tof_zcnt[2] = {0, 0};
#if HAVE_VL53
static VL53L0X  tof_dev[2];
#endif

// Never ping a BNO055: see i2cScan().
static bool i2cPing(uint8_t addr) { Wire.beginTransmission(addr); return Wire.endTransmission() == 0; }
// I2C scan: who answers, with the names this build expects
static void i2cScan(const char *tag) {
  char b[200]; int n = snprintf(b, sizeof b, "# %s I2C:", tag); int cnt = 0;
  for (uint8_t a = 0x08; a < 0x78; a++) {
    // An empty write (ping) makes a BNO055 send all zeros until it is reset, so its two possible
    // addresses are probed with a register read instead.
    uint8_t id;
    if (a == 0x28 || a == 0x29 ? !i2cRd(a, 0x00, &id, 1) : !i2cPing(a)) continue;
    const char *nm = a == 0x28 ? "BNO055" : a == 0x29 ? "VL53L0X-or-fin-BNO" : a == 0x30 ? "ToF1" : a == 0x31 ? "ToF2" :
                     a == 0x32 ? "ToF(no-XSHUT)" : a == 0x6A || a == 0x6B ? "LSM6DSOX" : a == 0x1C || a == 0x1E ? "LIS3MDL" :
                     a == 0x42 ? "GPS" : "?";
    n += snprintf(b + n, sizeof b - n, " 0x%02X %s", a, nm); cnt++;
    if (n > (int)sizeof b - 24) break;
  }
  if (!cnt) snprintf(b + n, sizeof b - n, " nothing answers (SDA/SCL/power?)");
  out(b);
}
static bool finProbe() {                          // a BNO055 at 0x29 (bench fin IMU)? chip id 0xA0
  uint8_t id = 0; return i2cRd(0x29, 0x00, &id, 1) && id == 0xA0;
}

// Wake-up / addressing. A VL53L0X always powers up at 0x29 (the address is not stored), so on every
// boot one of them has to be moved while the other is held off with its XSHUT pin:
//   1. hold both XSHUT low; any sensor still answering has no XSHUT wire. If an earlier boot already
//      moved it (MKR reset, sensor kept power), send it back to 0x29 first.
//   2. a sensor at 0x29 now (no XSHUT wire) is started and moved to 0x32; it takes whichever slot is left.
//   3. release D9: whatever appears at 0x29 is ToF1 -> 0x30.  4. release D10: -> ToF2 / 0x31.
// So it works with both XSHUT wires, or with only ONE wired (the other sensor gets moved while the
// wired one is held off). With no XSHUT wire at all only one sensor can work.
static bool tofStart(int i, uint8_t to) {        // a single sensor is at 0x29 right now
#if HAVE_VL53
  VL53L0X &d = tof_dev[i];
  d = VL53L0X();                                  // fresh object: library address 0x29
  d.setTimeout(500);                              // the start-up calibration can take >60 ms (library examples: 500)
  wdtFeed();
  bool ok = d.init();
  wdtFeed();
  if (!ok) {                                      // say why: wrong chip, or it timed out
    uint8_t id = 0;
    bool ans = i2cRd(0x29, 0xC0, &id, 1);         // IDENTIFICATION_MODEL_ID, VL53L0X = 0xEE
    outf("# TOF%d start failed: %s", i + 1, !ans ? "nothing answers at 0x29 any more" :
         id != 0xEE ? "the chip at 0x29 is not a VL53L0X" : d.timeoutOccurred() ? "timed out in calibration" : "init refused");
    if (ans && id != 0xEE) outf("# TOF   (model id 0x%02X; VL53L0X is 0xEE, a BNO055 answers 0xA0 at reg 0x00)", id);
    return false;
  }
  d.setAddress(to);
  d.setMeasurementTimingBudget((uint32_t)tof_budget_ms * 1000);
  d.startContinuous(0);                           // back-to-back ranging
  tof_addr[i] = to;
  tof_present |= 1 << i;
  tof_st[i] = 3;
  return true;
#else
  (void)i; (void)to; return false;
#endif
}
// A sensor that was mid-transfer when the MKR reset (a reflash, a brownout) can hold SDA low for good, and the core's
// Wire has no timeout: the next call then blocks forever. Standard recovery: up to 9 clocks on SCL until SDA is
// released, then a STOP. Returns false if SDA or SCL is still held low (a short, or a sensor that is wedged).
static bool i2cRecover(bool *was_stuck = nullptr) {
  Wire.end();
  pinMode(PIN_WIRE_SDA, INPUT_PULLUP); pinMode(PIN_WIRE_SCL, INPUT_PULLUP);
  delayMicroseconds(20);
  const bool stuck = digitalRead(PIN_WIRE_SDA) == LOW || digitalRead(PIN_WIRE_SCL) == LOW;
  for (int i = 0; i < 9 && digitalRead(PIN_WIRE_SDA) == LOW; i++) {
    pinMode(PIN_WIRE_SCL, OUTPUT); digitalWrite(PIN_WIRE_SCL, LOW); delayMicroseconds(6);
    pinMode(PIN_WIRE_SCL, INPUT_PULLUP);                      delayMicroseconds(6);
  }
  if (digitalRead(PIN_WIRE_SDA) == HIGH) {                      // STOP: SDA low -> high while SCL is high
    pinMode(PIN_WIRE_SDA, OUTPUT); digitalWrite(PIN_WIRE_SDA, LOW); delayMicroseconds(6);
    pinMode(PIN_WIRE_SDA, INPUT_PULLUP);                           delayMicroseconds(6);
  }
  const bool ok = digitalRead(PIN_WIRE_SDA) == HIGH && digitalRead(PIN_WIRE_SCL) == HIGH;
  Wire.begin();
  Wire.setClock(400000);
  if (was_stuck) *was_stuck = stuck;
  return ok;
}
static void tofInit() {
  tof_present = 0;
  {
    bool was = false;
    if (!i2cRecover(&was)) {
      for (int i = 0; i < 2; i++) { tof_st[i] = 9; tof_n[i] = 0; }
      tof_disp.ok = tof_ctl.ok = false;
      out("# TOF skipped: the I2C bus is held low (SDA or SCL shorted, or a sensor is wedged). Check the wiring and power-cycle the stand");
      return;
    }
    if (was) out("# I2C bus was stuck low; freed it with clock pulses");
  }
  // XSHUT is open-drain style: drive LOW to hold a sensor off, release (INPUT) to let the board's own pull-up
  // (2.8 V on most breakouts, not level-shifted) wake it. Never drive it HIGH from the 3.3 V MKR.
  for (int i = 0; i < 2; i++) {
    tof_st[i] = 9; tof_n[i] = 0;
    if (TOF_XSHUT[i] >= 0) { digitalWrite(TOF_XSHUT[i], LOW); pinMode(TOF_XSHUT[i], OUTPUT); digitalWrite(TOF_XSHUT[i], LOW); }
  }
  tof_disp.ok = tof_ctl.ok = false;
  waitMs(5);
  i2cScan("TOF start, ToF1 held off:");             // what is on the bus before anything is moved
  if (finProbe()) {                               // bench fin IMU sits on 0x29: leave the ToF sensors off
    out("# TOF skipped: a BNO055 (fin IMU) answers at 0x29. Unplug it (and reset) to use the ToF sensors");
    return;
  }
#if HAVE_VL53
  static const uint8_t ADDR_U = 0x32;              // the sensor without an XSHUT wire
  const uint8_t old[3] = {TOF_ADDR[0], TOF_ADDR[1], ADDR_U};
  for (int a = 0; a < 3; a++)                     // an unwired sensor left moved by a previous boot
    if (i2cPing(old[a])) { i2cWr(old[a], 0x8A, 0x29); waitMs(2); }
  int unwired = -1;
  if (i2cPing(0x29)) {                            // answers although both XSHUT are low: no XSHUT wire
    wdtFeed();
    if (tofStart(1, ADDR_U)) unwired = 1;         // parked in slot 2 for now
    if (i2cPing(0x29) && !(fault_mute & FM_TOF)) out("# TOF two sensors without XSHUT wires: only one can be used, wire at least one XSHUT");
  }
  wdtFeed();
  if (TOF_XSHUT[0] >= 0) { pinMode(TOF_XSHUT[0], INPUT); waitMs(3); }   // release: wakes up (boot takes 1.2 ms)
  if (i2cPing(0x29)) tofStart(0, TOF_ADDR[0]);
  wdtFeed();
  if (TOF_XSHUT[1] >= 0) { pinMode(TOF_XSHUT[1], INPUT); waitMs(3); }
  if (i2cPing(0x29)) {
    if (unwired == 1 && !(tof_present & 1)) {     // the wired one is on D10 and slot 1 is free: move the record
      tof_addr[0] = ADDR_U; tof_st[0] = 3; tof_present = 1; unwired = 0;
      tofStart(1, TOF_ADDR[1]);
    } else if (unwired != 1) tofStart(1, TOF_ADDR[1]);
    else if (!(fault_mute & FM_TOF)) out("# TOF a third sensor answers at 0x29: ignored");
  }
  wdtFeed();
  outf("# TOF1 %s @0x%02X, TOF2 %s @0x%02X, budget %u ms%s", tof_present & 1 ? "ok" : "MISSING", tof_addr[0],
       tof_present & 2 ? "ok" : "MISSING", tof_addr[1], tof_budget_ms,
       unwired >= 0 ? " (one sensor has no XSHUT wire: fine)" : "");
#else
  out("# TOF built with USE_VL53 0: height sensors off");
#endif
}

// De-noising: the height (mean of the sensors' latest valid readings, offset, tilt) goes through an
// alpha-beta tracker (position + speed), with a spike gate. Optional median of 3 per sensor (`tofmed 1`).
// Simulated (8 mm sensor noise each): steady error 6 -> 4 mm rms, 3% spikes of +600 mm fully rejected,
// lag ~12 mm climbing at 300 mm/s (~25 mm with the median).
//   predict h += v*dt;  r = meas - h;  h += a*r;  v += b*r/dt      (a = `tofa`, default 0.35; b = a*a/(2-a))
// A reading more than `tofgate` (120 mm) off the prediction is ignored, unless 3 in a row agree
// (then it's a real jump and the filter snaps to it). Lag at 30 Hz with a = 0.35 is about 50 ms.
static uint16_t tofMed3(int i) {
  uint16_t a = tof_hist[i][0], b = tof_hist[i][1], c = tof_hist[i][2];
  if (!tof_med || tof_n[i] < 3) return tof_hist[i][(tof_n[i] + 2) % 3];   // latest
  return a > b ? (b > c ? b : (a > c ? c : a)) : (a > c ? a : (b > c ? c : b));
}
static float    th_fa = 0.6f;
static void tofTrack(TofTrack &k, float meas, uint32_t now, float a) {
  float dt = (now - k.t) * 1e-3f;
  if (!k.ok || dt > 0.3f) { k.h = meas; k.v = 0; k.t = now; k.outn = 0; k.ok = true; return; }
  if (dt <= 0) return;
  k.t = now;
  float pred = k.h + k.v * dt, r = meas - pred;
  if (fabsf(r) > tof_gate) {
    if (++k.outn < 3) { k.h = pred; return; }      // spike: coast on the prediction
    k.h = meas; k.v = 0; k.outn = 0; return;       // three in a row: a real jump
  }
  k.outn = 0;
  float b = a * a / (2.0f - a);                    // critically damped alpha-beta
  k.h = pred + a * r;
  k.v += b * r / dt;
}
static void tofFilter(uint32_t now) {            // called on every new valid reading
  float sum = 0; int n = 0;
  for (int i = 0; i < 2; i++) if (tof_st[i] == 0) { sum += (float)tofMed3(i) - tof_zero[i]; n++; }
  if (!n) return;
  float meas = sum / n - tof_off_mm;
  if (stab_on) meas *= cosf(s_tilt / R2D);
  tofTrack(tof_ctl, meas, now, th_fa);
  tofTrack(tof_disp, meas, now, tof_alpha);
}

static void tofTick(uint32_t now) {
  if (!tof_present) return;
  if (now - tof_poll >= 8) {                       // check each sensor ~120 Hz; read only when ready
    tof_poll = now;
    for (int i = 0; i < 2; i++) {
      if (!(tof_present & (1 << i))) continue;
      uint8_t irq;
      if (!i2cRd(tof_addr[i], 0x13, &irq, 1)) { tof_st[i] = 2; continue; }   // RESULT_INTERRUPT_STATUS
      if (!(irq & 0x07)) {
        if (now - tof_t[i] > 4u * tof_budget_ms + 100) tof_st[i] = 3;
        continue;
      }
      uint8_t b[12];
      if (i2cRd(tof_addr[i], 0x14, b, 12)) {       // RESULT_RANGE_STATUS .. range at +10
        uint8_t dev = (b[0] & 0x78) >> 3;
        uint16_t mm = ((uint16_t)b[10] << 8) | b[11];
        tof_mm[i] = mm;
        tof_st[i] = mm >= 8000 ? 1 : dev == 11 ? 0 : (dev == 0 ? 1 : 2);
        tof_t[i] = now;
        if (tof_st[i] == 0) {
          tof_hist[i][tof_n[i] % 3] = mm; tof_n[i]++;
          if (tof_zn[i]) {                         // zeroing: average 15 valid readings
            tof_zsum[i] += mm; tof_zcnt[i]++;
            if (--tof_zn[i] == 0) {
              tof_zero[i] = (int16_t)((tof_zsum[i] + tof_zcnt[i] / 2) / tof_zcnt[i]);
              tof_disp.ok = tof_ctl.ok = false;     // restart the filters on the new zero
              outf("# TOF%d zero %d mm (reads 0 here now)", i + 1, tof_zero[i]);
            }
          }
          tofFilter(now);
        }
      }
      i2cWr(tof_addr[i], 0x0B, 0x01);              // SYSTEM_INTERRUPT_CLEAR
    }
    if (tof_disp.ok && now - tof_disp.t > 300) tof_disp.ok = false;   // nothing valid for 0.3 s
    if (tof_ctl.ok && now - tof_ctl.t > 300) tof_ctl.ok = false;
  }
  if (tof_stream && now - tof_out >= 40) {
    tof_out = now;
    float sum = 0; int n = 0;
    for (int i = 0; i < 2; i++) if (tof_st[i] == 0) { sum += (float)tof_mm[i] - tof_zero[i]; n++; }
    long h = -9999, tilt = -1;
    if (n) {
      float hm = sum / n - tof_off_mm;
      if (stab_on) { hm *= cosf(s_tilt / R2D); tilt = lroundf(s_tilt * 10); }
      h = lroundf(hm);
    }
    char line[110];
    snprintf(line, sizeof line, "L,%lu,%u,%u,%u,%u,%ld,%ld,%ld,%ld,%d,%d", (unsigned long)now,
             tof_mm[0], tof_st[0], tof_mm[1], tof_st[1], h, tilt,
             tof_disp.ok ? lroundf(tof_disp.h) : -9999L, tof_disp.ok ? lroundf(tof_disp.v) : 0L, tof_zero[0], tof_zero[1]);
    out(line);
  }
}
static void tofCommand(const char *a1, const char *a2) {
  if (!a1) {
    outf("# TOF1 %s @0x%02X %u mm (status %u), TOF2 %s @0x%02X %u mm (status %u)", tof_present & 1 ? "ok" : "MISSING",
         tof_addr[0], tof_mm[0], tof_st[0], tof_present & 2 ? "ok" : "MISSING", tof_addr[1], tof_mm[1], tof_st[1]);
    outf("# TOF budget %u ms, offset %d mm, filter a %ld/100 gate %ld mm median %s, height %ld mm, stream %s", tof_budget_ms,
         tof_off_mm, lroundf(tof_alpha * 100), lroundf(tof_gate), tof_med ? "on" : "off", tof_disp.ok ? lroundf(tof_disp.h) : -9999L,
         tof_stream ? "on" : "off");
    return;
  }
  if (!strcmp(a1, "zero")) {                      // tof zero 1|2|both|clear  (default both)
    if (a2 && !strcmp(a2, "clear")) { tof_zero[0] = tof_zero[1] = 0; tof_zn[0] = tof_zn[1] = 0; tof_disp.ok = tof_ctl.ok = false; out("# TOF zeros cleared"); return; }
    if (isRunning(state)) { out("# ERR zero on the ground, not during a run"); return; }
    int w = !a2 || !strcmp(a2, "both") ? 3 : atoi(a2) == 1 ? 1 : atoi(a2) == 2 ? 2 : 0;
    if (!w) { out("# ERR tof zero 1|2|both|clear"); return; }
    for (int i = 0; i < 2; i++) if (w & (1 << i)) {
      if (!(tof_present & (1 << i))) { outf("# TOF%d absent: not zeroed", i + 1); continue; }
      tof_zsum[i] = 0; tof_zcnt[i] = 0; tof_zn[i] = 15;
      outf("# TOF%d zeroing: keep it still (~0.5 s)", i + 1);
    }
    return;
  }
  if (!strcmp(a1, "on"))  { tof_stream = true;  out("# TOF stream on");  return; }
  if (!strcmp(a1, "off")) { tof_stream = false; out("# TOF stream off"); return; }
  if (!strcmp(a1, "init")) {
    if (isRunning(state)) { out("# ERR stop first"); return; }
    tofInit(); return;
  }
  if (!strcmp(a1, "scan")) { i2cScan("now"); return; }
  out("# ERR tof [on|off|init]");
}

// ------------------------------------------------------ ToF height hold --
// `thold [mm]`: holds a height with throttle only, from the filtered ToF height (zero the sensors first).
//  FIND   ramp the throttle (fast to `thstart`, then `thfind` us/s) until the ToF sees lift-off
//         (25 mm above the ground reading and rising). Hover = that throttle minus 0.6 s of ramp (motor lag
//         and detection: the ramp overshoots while lift-off is confirmed). `thff` > 0 skips FIND.
//  HOLD   target moves to the set height at `thrate` mm/s, then:
//            u = hover + g*(kp*e + ki*int(e) - kd*v)    e = target - height (mm), v = climb speed (mm/s)
//         g = (hover - 1000) / 500: the gains are for a hover 500 us above idle and follow the hover found
//         clamped to [thmin, thmax] (the throttle clamp), slew 1500 us/s, integrator +-300 us, no
//         integration while clamped.
//  LAND   (`land`, or after `thtime` s) target moves down at 100 mm/s; 0.5 s below 20 mm -> throttle 1000, done.
// Safety: no valid height for 0.3 s -> hover - 40 us (slow descent), 1.5 s -> abort. Above `thceil` -> hover - 80 us.
// No lift-off at thmax within 1 s -> abort. STOP always works.
// Height for the loop: the ToF height through its own lighter tracker (`thfa` 0.6; the panel's display
// smoothing `tofa` 0.35 is too slow for control: with it a slow fan oscillated in simulation).
// Simulated (firmware code, 1.52 kg, thrust 0.75..1.4x the model, linear or ^1.5, fan lag 0.12..0.2 s,
// two sensors with 8 mm noise): holds within about +-10 mm, first-climb overshoot 20..80 mm.
// Telemetry 25 Hz: H,ms,phase,target_mm,height_mm,speed_mm_s,throttle_us,hover_us,p_us,i_us,d_us
struct THParams {
  float kp = 0.20f, ki = 0.10f, kd = 0.15f;     // us per mm, us per mm*s, us per mm/s
  float umin = 1100, umax = 1800;               // throttle clamp (us)
  float tgt = 250, rate = 150, ceil = 800;      // mm, mm/s, mm
  float start = 1300, find = 120;               // FIND: fast ramp to `start`, then `find` us/s
  float ff = 0;                                 // fixed hover throttle (us); 0 = find it
  float tmax = 60;                              // s, then land
};
static THParams thp;
enum THPhase : uint8_t { TH_FIND, TH_HOLD, TH_LAND, TH_DONE };
static const char *const TH_NAME[] = {"FIND", "HOLD", "LAND", "DONE"};
static uint8_t  th_ph = TH_FIND;
static float    th_u = 1000, th_ff = 0, th_i = 0, th_sp = 0, th_tgt = 250, th_h0 = -1, th_p = 0, th_d = 0;
static uint32_t th_t0 = 0, th_last = 0, th_out = 0, th_lost = 0, th_low = 0, th_top = 0;
static bool     th_ceil_msg = false;

static void thStart(const char *a1) {
  const char *why;
  if (isRunning(state)) { out("# ERR already running: send stop"); return; }
  if (!canRun(&why)) { outf("# ERR %s", why); return; }
  if (!tof_present) { refuse("# ERR ToF hold needs the VL53L0X sensors"); return; }
  if (!tof_ctl.ok) { refuse("# ERR no valid ToF height right now"); return; }
  th_tgt = a1 ? strtof(a1, nullptr) : thp.tgt;
  if (th_tgt < 30 || th_tgt > thp.ceil - 50) { outf("# ERR target 30..%ld mm", lroundf(thp.ceil - 50)); return; }
  if (fabsf(tof_ctl.h) > 60) outf("# note: ToF reads %ld mm on the ground: zero the sensors first (tof zero)", lroundf(tof_ctl.h));
  state = ST_THOLD;
  th_h0 = tof_ctl.h; th_u = 1000; th_i = 0; th_p = th_d = 0; th_t0 = th_last = millis(); th_lost = th_low = th_top = 0;
  th_ceil_msg = false;
  if (thp.ff > 0) { th_ph = TH_HOLD; th_ff = thp.ff; th_sp = tof_ctl.h; th_u = thp.umin; }
  else { th_ph = TH_FIND; th_ff = 0; }
  openRunFile();
  outf("# THOLD START target %ld mm, %s, clamp %ld..%ld us, kp %ld/100 ki %ld/100 kd %ld/100", lroundf(th_tgt),
       thp.ff > 0 ? "hover set" : "finding hover", lroundf(thp.umin), lroundf(thp.umax),
       lroundf(thp.kp * 100), lroundf(thp.ki * 100), lroundf(thp.kd * 100));
}
static void thEnd(const char *why) {
  if (!strncmp(why, "ABORT", 5)) noOverride("a height hold needs its sensors");
  toIdle();
  th_ph = TH_DONE;
  outf("# THOLD %s", why);
}
static void thTick(uint32_t now) {
  if (now - th_last < 20) return;                 // 50 Hz
  float dt = (now - th_last) * 1e-3f;
  if (dt > 0.1f) dt = 0.1f;
  th_last = now;
  bool valid = tof_ctl.ok;                         // the hold's own, lighter tracker (thfa)
  float h = valid ? tof_ctl.h : 0, v = valid ? tof_ctl.v : 0;
  float u = th_u;
  if (!valid) {                                   // lost the ground
    if (!th_lost) th_lost = now;
    if (now - th_lost > 1500) { thEnd("ABORT: no ToF height for 1.5 s"); return; }
  } else th_lost = 0;

  if (th_ph == TH_FIND) {
    u += (th_u < thp.start ? 400.0f : thp.find) * dt;
    if (valid && h > th_h0 + 25 && v > 40) {      // lift-off
      th_ff = th_u - thp.find * 0.6f;             // back-date: motor lag + filter + detection ~0.6 s of ramp
      th_ph = TH_HOLD; th_sp = h; th_i = 0;
      outf("# THOLD lift-off at %ld us: hover %ld us", lroundf(th_u), lroundf(th_ff));
    } else if (u >= thp.umax) {
      u = thp.umax;
      if (!th_top) th_top = now;
      if (now - th_top > 1000) { thEnd("ABORT: no lift-off at the throttle clamp (raise thmax?)"); return; }
    }
    if (th_lost && now - th_lost > 300) u = th_u;   // don't keep ramping blind
  } else if (th_ph == TH_HOLD || th_ph == TH_LAND) {
    if (th_ph == TH_HOLD && (now - th_t0) > thp.tmax * 1000) { th_ph = TH_LAND; out("# THOLD time up: landing"); }
    float goal = th_ph == TH_LAND ? th_h0 - 50 : th_tgt, step = (th_ph == TH_LAND ? 100 : thp.rate) * dt;
    th_sp += (goal - th_sp > step) ? step : (goal - th_sp < -step) ? -step : goal - th_sp;
    if (th_lost && now - th_lost > 300) {
      u = th_ff - 40;                             // blind: sink slowly, integrator frozen
    } else if (valid) {
      float e = th_sp - h;
      // gains are for a hover 500 us above idle; scale by the hover found: a stronger motor hovers
      // lower and has more thrust per us, so it gets proportionally less gain (same loop either way)
      float gs = fminf(fmaxf((th_ff - 1000) / 500.0f, 0.4f), 1.6f);
      th_p = gs * thp.kp * e; th_d = -gs * thp.kd * v;
      float cmd = th_ff + th_p + th_i + th_d;
      bool sat = (cmd > thp.umax && e > 0) || (cmd < thp.umin && e < 0);
      if (!sat) { th_i += gs * thp.ki * e * dt; th_i = fminf(fmaxf(th_i, -300), 300); }
      u = th_ff + th_p + th_i + th_d;
      if (h > thp.ceil) {                         // too high: pull it down whatever the loop says
        u = fminf(u, th_ff - 80);
        if (!th_ceil_msg) { th_ceil_msg = true; if (!(fault_mute & FM_THOLD)) outf("# THOLD above the ceiling (%ld mm): pulling down", lroundf(thp.ceil)); }
      } else th_ceil_msg = false;
    }
    if (th_ph == TH_LAND && valid && h < th_h0 + 20) {
      if (!th_low) th_low = now;
      if (now - th_low > 500) { thEnd("DONE: landed"); return; }
    } else th_low = 0;
  }
  u = fminf(fmaxf(u, th_ph == TH_FIND ? 1000.0f : thp.umin), thp.umax);   // the throttle clamp
  float sl = 1500 * dt;                           // slew
  if (th_ph != TH_FIND) u = fminf(fmaxf(u, th_u - sl), th_u + sl);
  th_u = u;
  escWrite((uint16_t)lroundf(u));
  if (now - th_out >= 40) {
    th_out = now;
    char line[110];
    snprintf(line, sizeof line, "H,%lu,%s,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld", (unsigned long)now, TH_NAME[th_ph],
             lroundf(th_ph == TH_FIND ? th_tgt : th_sp), valid ? lroundf(h) : -9999L, lroundf(v), lroundf(th_u),
             lroundf(th_ff), lroundf(th_p), lroundf(th_i), lroundf(th_d));
    out(line);
  }
}

// ---- ToF guard: in any running `hold` (leanchecks, hovers, flights) a sensor reading far above where it started,
// or a fast climb, means the vehicle has left the stand: start the controlled descent (throttle ramps down, attitude loop
// stays on) instead of letting it climb or cutting it at height. Heights are relative to each sensor's last valid reading
// before the run (the sensors sit at different distances from the floor). `fault off tof` mutes it. thold/zhold keep their own.
static int32_t  tg_base[2] = {-1, -1};
static float    tg_h0 = 0;
static bool     tg_h0_ok = false, tg_was_run = false, tg_armed = false;
static uint32_t tg_bad_since = 0;
static void tgService(uint32_t now) {
  if (!tof_present) return;
  if (state != ST_HOLD) {
    tg_was_run = false; tg_bad_since = 0;
    for (int i = 0; i < 2; i++) if (tof_st[i] == 0 && now - tof_t[i] < 300) tg_base[i] = tof_mm[i];
    if (tof_ctl.ok) { tg_h0 = tof_ctl.h; tg_h0_ok = true; }
    return;
  }
  if (!tg_was_run) {
    tg_was_run = true;
    tg_armed = tg_base[0] >= 0 || tg_base[1] >= 0;
    if (!(fault_mute & FM_TOF)) {
      if (tg_armed) outf("# TOFGUARD armed: base %ld / %ld mm, descent above +%u mm or %u mm/s", (long)tg_base[0], (long)tg_base[1],
                         (unsigned)cfg.tg_ceil_mm, (unsigned)cfg.tg_rate_mms);
      else out("# TOFGUARD NOT armed: no valid ToF reading before the run");
    }
  }
  if (!tg_armed || (fault_mute & FM_TOF) || fs_desc) return;
  float rise = -1e9f; bool any = false;
  for (int i = 0; i < 2; i++)
    if (tg_base[i] >= 0 && tof_st[i] == 0 && now - tof_t[i] < 300) { rise = fmaxf(rise, (float)tof_mm[i] - tg_base[i]); any = true; }
  const char *why = "height";
  bool bad = any && rise > cfg.tg_ceil_mm;
  if (!bad && tof_ctl.ok && tg_h0_ok && tof_ctl.v > cfg.tg_rate_mms && tof_ctl.h - tg_h0 > 60) { bad = true; why = "climb rate"; }
  if (!bad) { tg_bad_since = 0; return; }
  if (!tg_bad_since) { tg_bad_since = now; return; }
  if (now - tg_bad_since < 100) return;
  outf("# TOFGUARD %s: rose %ld mm, climbing %ld mm/s (limits +%u mm, %u mm/s)", why, lroundf(any ? rise : 0), lroundf(tof_ctl.v),
       (unsigned)cfg.tg_ceil_mm, (unsigned)cfg.tg_rate_mms);
  flyDescend("ToF guard");
}

// ------------------------------------------------- fin latency test (bench) --
// TEMPORARY bench test: a second BNO055 at 0x29 (ADR pin high) taped to one vane measures the time from
// the command to the vane actually moving. `lat <vane> [step] [repeats]`.
// The fin BNO055 runs gyro-only (2000 dps, 523 Hz bandwidth) and is read as fast as the bus allows
// (~1-2 kHz). Per step: hold 100 ms (gyro baseline), write the new pulse (buffered: it starts at the
// next PWM frame, so the wait for that frame is measured from the timer), then record 400 ms.
// The rotation axis is found from the data (any mounting works): angle = integral of the gyro projected
// on it. Results per step: frame wait, dead time (command -> moving), servo dead time (frame -> moving),
// 10/50/90 % times, settle (within 5 %), peak rate, angle moved vs commanded, overshoot.
// Sequence (s = step): 0>+s, +s>0, 0>-s, -s>0, 0>+2s, +2s>-2s, -2s>0, x repeats; the vane slew limit is
// bypassed so only the servo is measured. Trace lines (every 4 ms, 0..300 ms):
//   Q,ms,vane,cmd_deg x10,rate_dps x10,angle_deg x10     (angle = start + measured movement)
// 0x29 is also where the VL53L0X sensors start up, so with the fin IMU fitted the ToF sensors are
// skipped for that boot (and unplug the ToF without an XSHUT wire, it sits at 0x29 too).
#define FIN_ADDR 0x29
static bool     fin_present = false;
static const int LAT_N = 520;
static uint16_t lat_t[LAT_N];                    // 0.01 ms since the command
static int16_t  lat_g[LAT_N][3];                 // raw gyro (16 LSB/dps)
static bool     lat_on = false;
static uint8_t  lat_vane = 0, lat_k = 0, lat_reps = 3, lat_rep = 0;
static float    lat_step = 10, lat_from = 0;
static uint32_t lat_next = 0;
static float    lat_ref[3];                      // rotation axis of a positive command, from the first step
static bool     lat_haveref = false;
struct LatStat { float frame, dead, servo, t50, t90, settle, peak, scale; uint8_t mag; bool ok; };
static LatStat  lat_res[7 * 5];
static uint8_t  lat_nres = 0;

static bool finInit() {
  uint8_t id = 0;
  fin_present = i2cRd(FIN_ADDR, 0x00, &id, 1) && id == 0xA0;
  if (!fin_present) return false;
  i2cWr(FIN_ADDR, 0x3D, 0x00); waitMs(25);       // CONFIG mode
  i2cWr(FIN_ADDR, 0x07, 0x01);                   // page 1
  i2cWr(FIN_ADDR, 0x0A, 0x00);                   // GYR_Config_0: 2000 dps, 523 Hz bandwidth
  i2cWr(FIN_ADDR, 0x0B, 0x00);                   // GYR_Config_1: normal
  i2cWr(FIN_ADDR, 0x07, 0x00);                   // page 0
  i2cWr(FIN_ADDR, 0x3D, 0x03); waitMs(20);       // GYRONLY
  out("# FIN IMU (BNO055 @0x29) ok: gyro only, 2000 dps, 523 Hz. Bench latency test: lat <vane> [step] [repeats]");
  return true;
}
static inline bool finGyro(int16_t g[3]) {
  uint8_t b[6];
  if (!i2cRd(FIN_ADDR, 0x14, b, 6)) return false;
  for (int i = 0; i < 3; i++) g[i] = le16(b, 2 * i);
  return true;
}
static float pwmFrameWaitUs() {                  // time until the next TCC0 period starts (buffered CCB lands there)
  TCC0->CTRLBSET.reg = TCC_CTRLBSET_CMD_READSYNC;
  while (TCC0->SYNCBUSY.reg & (TCC_SYNCBUSY_CTRLB | TCC_SYNCBUSY_COUNT)) {}
  uint32_t per = TCC0->PER.reg + 1, cnt = TCC0->COUNT.reg;
  return (per - (cnt % per)) / (float)TICKS_PER_US;
}
static float latSeq(int k, float s) {            // target of step k (k = -1: start position)
  static const float m[8] = {0, 1, 0, -1, 0, 2, -2, 0};
  float v = m[k + 1] * s;
  return v > v_lim ? v_lim : v < -v_lim ? -v_lim : v;
}
// one step, blocking ~0.55 s
static void latStep(float from, float to) {
  int i = lat_vane;
  int16_t g[3];
  float mean[3] = {0, 0, 0}, sq[3] = {0, 0, 0}; int nb = 0;
  uint32_t tb = micros();
  while (micros() - tb < 100000) {               // baseline
    if (finGyro(g)) { for (int a = 0; a < 3; a++) { mean[a] += g[a]; sq[a] += (float)g[a] * g[a]; } nb++; }
    uint32_t tw = micros(); while (micros() - tw < 500) {}
  }
  wdtFeed();
  if (nb < 20) { out("# LAT fin IMU not answering"); lat_on = false; return; }
  for (int a = 0; a < 3; a++) { mean[a] /= nb; sq[a] = sqrtf(fmaxf(sq[a] / nb - mean[a] * mean[a], 0)); }
  float frame = pwmFrameWaitUs() / 1000.0f;
  vane_raw[i] = 0; vane_cmd[i] = vane_pos[i] = to;   // no slew: measure the servo alone
  vanesWrite();
  uint32_t t0 = micros(), t0ms = millis(), last = 0;
  int n = 0;
  while (n < LAT_N) {
    uint32_t dt = micros() - t0;
    if (dt >= 400000) break;
    if (n && dt - last < 760) continue;          // ~1.3 kHz max: 520 samples cover 400 ms
    if (finGyro(lat_g[n])) { lat_t[n] = (uint16_t)(dt / 10); last = dt; n++; }
    if ((n & 63) == 0) wdtFeed();
  }
  wdtFeed();
  if (n < 50) { out("# LAT too few samples"); return; }
  // pass 1: integrate each axis (baseline removed); final angle vector = mean over 360..400 ms
  float th[3] = {0, 0, 0}, fin[3] = {0, 0, 0}; int nf = 0;
  for (int k = 1; k < n; k++) {
    float d = (lat_t[k] - lat_t[k - 1]) * 1e-5f;
    for (int a = 0; a < 3; a++) th[a] += 0.5f * ((lat_g[k][a] + lat_g[k - 1][a]) - 2 * mean[a]) / 16.0f * d;
    if (lat_t[k] >= 36000) { for (int a = 0; a < 3; a++) fin[a] += th[a]; nf++; }
  }
  if (!nf) { for (int a = 0; a < 3; a++) fin[a] = th[a]; nf = 1; } else for (int a = 0; a < 3; a++) fin[a] /= nf;
  float mag = sqrtf(fin[0] * fin[0] + fin[1] * fin[1] + fin[2] * fin[2]);
  float cmdd = to - from;
  char b[200];
  if (mag < 0.5f) {
    snprintf(b, sizeof b, "# LAT V%d %s>%s: no movement seen (%s deg): fin IMU on this vane? servo power?", i + 1, fxs(from, 0), fxs(to, 0), fx(mag, 1));
    out(b); return;
  }
  float ax[3] = {fin[0] / mag, fin[1] / mag, fin[2] / mag};
  float noise = sqrtf(sq[0] * sq[0] * ax[0] * ax[0] + sq[1] * sq[1] * ax[1] * ax[1] + sq[2] * sq[2] * ax[2] * ax[2]) / 16.0f;
  float thr = fmaxf(25.0f, 6 * noise);
  // a positive command should always turn the fin about the same way as on the first step
  float cs = cmdd >= 0 ? 1 : -1;
  if (!lat_haveref) { for (int a = 0; a < 3; a++) lat_ref[a] = ax[a] * cs; lat_haveref = true; }
  bool dir_ok = (ax[0] * lat_ref[0] + ax[1] * lat_ref[1] + ax[2] * lat_ref[2]) * cs > 0;
  // pass 2: rate and angle along that axis (+ = the way it ended up going): onset, 10/50/90 %, peak, settle
  auto wAt = [&](int k) { float r = 0; for (int a = 0; a < 3; a++) r += (lat_g[k][a] - mean[a]) / 16.0f * ax[a]; return r; };
  float t_on = -1, t10 = -1, t50 = -1, t90 = -1, peak = 0, amax = 0, t_set = 0, band = fmaxf(0.05f * mag, 0.5f);
  float an = 0, wprev = wAt(0);
  for (int k = 1; k < n; k++) {
    float wk = wAt(k), aprev = an;
    an += 0.5f * (wk + wprev) * (lat_t[k] - lat_t[k - 1]) * 1e-5f;
    if (t_on < 0 && wk > thr && wprev > thr * 0.5f) t_on = lat_t[k - 1] / 100.0f;
    if (wk > peak) peak = wk;
    if (an > amax) amax = an;
    float *tt[3] = {&t10, &t50, &t90}; const float fr[3] = {0.1f, 0.5f, 0.9f};
    for (int j = 0; j < 3; j++) if (*tt[j] < 0 && an >= fr[j] * mag) {
      float f = an > aprev ? (fr[j] * mag - aprev) / (an - aprev) : 0;
      *tt[j] = (lat_t[k - 1] + f * (lat_t[k] - lat_t[k - 1])) / 100.0f;
    }
    if (fabsf(an - mag) > band) t_set = lat_t[k] / 100.0f;
    wprev = wk;
  }
  float over = amax > mag ? (amax - mag) / mag * 100 : 0;
  float scale = mag / fabsf(cmdd);
  snprintf(b, sizeof b, "# LAT V%d %s>%s: frame %s, dead %s (servo %s), t10 %s t50 %s t90 %s, settle %s ms, "
           "peak %s dps, moved %s/%s deg, over %s%%%s", i + 1, fxs(from, 0), fxs(to, 0), fx(frame, 1), fx(t_on, 1), fx(t_on - frame, 1),
           fx(t10, 0), fx(t50, 0), fx(t90, 0), fx(t_set, 0), fx(peak, 0), fx(mag, 1), fx(fabsf(cmdd), 1), fx(over, 0),
           dir_ok ? "" : "  WRONG DIRECTION vs the first step");
  out(b);
  if (lat_nres < sizeof(lat_res) / sizeof(lat_res[0]))
    lat_res[lat_nres++] = {frame, t_on, t_on - frame, t50, t90, t_set, peak, scale, (uint8_t)lroundf(fabsf(cmdd)), t_on >= 0};
  // pass 3: trace for the plot, every 4 ms up to 300 ms
  float sdir = cs * (dir_ok ? 1 : -1);             // + = the way a positive command should turn it
  an = 0; wprev = wAt(0);
  int k = 0;
  for (uint32_t tt = 0; tt <= 30000; tt += 400) {
    while (k < n - 1 && lat_t[k] < tt) {
      k++; float wk = wAt(k); an += 0.5f * (wk + wprev) * (lat_t[k] - lat_t[k - 1]) * 1e-5f; wprev = wk;
    }
    snprintf(b, sizeof b, "Q,%lu,%d,%ld,%ld,%ld", (unsigned long)(t0ms + tt / 100), i + 1, lroundf((tt == 0 ? from : to) * 10),
             lroundf(wprev * sdir * 10), lroundf((from + sdir * an) * 10));
    out(b);
    if ((tt % 4000) == 0) wdtFeed();
  }
}
static void latSummary() {
  out("# LAT summary (mean, min..max):");
  uint8_t mags[3] = {0, 0, 0}; int nm = 0;
  for (int r = 0; r < lat_nres; r++) { bool seen = false; for (int q = 0; q < nm; q++) if (mags[q] == lat_res[r].mag) seen = true;
    if (!seen && nm < 3) mags[nm++] = lat_res[r].mag; }
  for (int q = 0; q < nm; q++) {
    float s[8] = {0}, lo[8], hi[8]; int c = 0;
    for (int j = 0; j < 8; j++) { lo[j] = 1e9f; hi[j] = -1e9f; }
    for (int r = 0; r < lat_nres; r++) {
      const LatStat &x = lat_res[r];
      if (x.mag != mags[q] || !x.ok) continue;
      float v[8] = {x.frame, x.dead, x.servo, x.t50, x.t90, x.settle, x.peak, x.scale};
      for (int j = 0; j < 8; j++) { s[j] += v[j]; lo[j] = fminf(lo[j], v[j]); hi[j] = fmaxf(hi[j], v[j]); }
      c++;
    }
    if (!c) continue;
    char b[200];
    // two parts, to stay well inside fx()'s rotating buffers
    snprintf(b, sizeof b, "# LAT %u deg steps x%d: dead %s ms (%s..%s), servo %s (%s..%s), frame wait %s, ", mags[q], c,
             fx(s[1] / c, 1), fx(lo[1], 1), fx(hi[1], 1), fx(s[2] / c, 1), fx(lo[2], 1), fx(hi[2], 1), fx(s[0] / c, 1));
    size_t L = strlen(b);
    snprintf(b + L, sizeof b - L, "t90 %s (%s..%s), settle %s, peak %s dps, moved/cmd %s", fx(s[4] / c, 0), fx(lo[4], 0),
             fx(hi[4], 0), fx(s[5] / c, 0), fx(s[6] / c, 0), fx(s[7] / c, 2));
    out(b);
  }
  outf("# LAT servo frames %u Hz (frame wait averages half a frame: try vanehz 330)", cfg.vane_hz);
}
static void latTick(uint32_t now) {
  if (!lat_on || (int32_t)(now - lat_next) < 0) return;
  if (isRunning(state)) { lat_on = false; vanesNeutral("motor run"); out("# LAT stopped: motor run"); return; }
  if (lat_k == 0 && lat_rep == 0 && lat_from == -999) {          // first: go to 0 and settle
    vane_cmd[lat_vane] = vane_pos[lat_vane] = 0; vanesWrite(); lat_from = 0; lat_next = millis() + 600; return;
  }
  float to = latSeq(lat_k, lat_step);
  latStep(lat_from, to);
  if (!lat_on) return;
  lat_from = to;
  if (++lat_k >= 7) { lat_k = 0; lat_rep++; }
  if (lat_rep >= lat_reps) { lat_on = false; latSummary(); vanesNeutral(nullptr); out("# LAT done"); return; }
  lat_next = millis() + 350;
}
static void latCommand(const char *a1, const char *a2) {
  if (!a1) { outf("# LAT fin IMU %s, %s", fin_present ? "present @0x29" : "NOT found (BNO055 with ADR high, then reset)", lat_on ? "running" : "idle"); return; }
  if (!strcmp(a1, "stop")) { if (lat_on) { lat_on = false; vanesNeutral(nullptr); out("# LAT stopped"); } return; }
  if (!strcmp(a1, "init") && isRunning(state)) { out("# ERR stop first"); return; }
  if (!strcmp(a1, "init")) { finInit(); if (!fin_present) out("# LAT no BNO055 at 0x29"); return; }
  int n = atoi(a1);
  char *a3 = strtok(nullptr, " \t");
  if (n < 1 || n > 4) { out("# ERR lat <vane 1-4> [step deg] [repeats] | lat stop | lat init"); return; }
  if (!fin_present) { out("# ERR no fin IMU at 0x29 (lat init after plugging it in)"); return; }
  if (isRunning(state)) { out("# ERR not during a motor run"); return; }
  if (vc_step) { out("# ERR calibrating vanes"); return; }
  stabOff("latency test");
  if (!vanes_on) vanesSet(true);
  vanesNeutral(nullptr);
  for (int i = 0; i < 4; i++) vane_raw[i] = 0;
  lat_vane = (uint8_t)(n - 1);
  lat_step = a2 ? strtof(a2, nullptr) : 10;
  if (lat_step < 1) lat_step = 1;
  if (lat_step * 2 > v_lim) lat_step = v_lim / 2;
  int rp = a3 ? atoi(a3) : 3;
  lat_reps = (uint8_t)(rp < 1 ? 1 : rp > 5 ? 5 : rp);
  lat_k = 0; lat_rep = 0; lat_from = -999; lat_haveref = false; lat_nres = 0; lat_on = true; lat_next = millis();
  char b[140];
  snprintf(b, sizeof b, "# LAT start: V%d, steps %s/%s deg, x%u, servo frames %u Hz (fin IMU must be on V%d)", n, fx(lat_step, 0), fx(2 * lat_step, 0),
           lat_reps, cfg.vane_hz, n);
  out(b);
}

static void standStopVanes(const char *why) {
  torque_zero_on = false;
  vcalCancel(why); stabOff(why); lat_on = false; vanesNeutral(why);
  for (int i = 0; i < 4; i++) vane_raw[i] = 0, vane_cmd[i] = 0, vane_pos[i] = 0;
  if (vanes_on) vanesWrite(); // no slew delay on STOP
  if (torque_mode != airx::Legacy)
    outf("# TCFG %d %d %d %d 0 0", (int)torque_mode, torque_shadow ? 1 : 0,
         torque_table_ready ? 1 : 0, torque_bias_ok ? 1 : 0);
}

// ------------------------------------------------------- fault switches --
static uint32_t fault_hb_saved = 1000;
static void faultList() {
  auto st = [](bool on) { return on ? "on" : "OFF"; };
  char b[160];                                     // longer than outf's buffer
  snprintf(b, sizeof b, "# FAULTS v5dip %s, imu %s, stab %s, thold %s, tof %s, link %s (hb %lu ms)",
           st(!(fault_mute & FM_V5DIP)), st(!(fault_mute & FM_IMU)), st(!(fault_mute & FM_STAB)), st(!(fault_mute & FM_THOLD)),
           st(!(fault_mute & FM_TOF)), st(cfg.hb_ms != 0), (unsigned long)cfg.hb_ms);
  out(b);
  overrideStatus();
}
// fault [on|off <name|all>]   names: v5dip imu stab thold tof link lv   (xdip is the XIAO's own: ignored here)
// "all" = the warning messages only; link (heartbeat abort) and lv (low pack) must be named.
static void faultCommand(const char *a1, const char *n) {
  if (!a1) { faultList(); return; }
  bool on = !strcmp(a1, "on");
  if (!on && strcmp(a1, "off")) { out("# ERR fault [on|off <v5dip|imu|stab|thold|tof|link|lv|all>]"); return; }
  if (!n) { out("# ERR fault on|off <name|all>"); return; }
  bool all = !strcmp(n, "all"), hit = all;
  struct { const char *n; uint8_t bit; } M[] = {{"v5dip", FM_V5DIP}, {"imu", FM_IMU}, {"stab", FM_STAB}, {"thold", FM_THOLD}, {"tof", FM_TOF}};
  for (auto &m : M) if (all || !strcmp(n, m.n)) { if (on) fault_mute &= ~m.bit; else fault_mute |= m.bit; hit = true; }
  // link is a real abort: only switched by name, never by "all"
  if (!strcmp(n, "link")) {                        // heartbeat abort (the XIAO sends hb while the panel is open)
    if (on) { if (!cfg.hb_ms) cfg.hb_ms = fault_hb_saved; } else { if (cfg.hb_ms) fault_hb_saved = cfg.hb_ms; cfg.hb_ms = 0; }
    hit = true;
  }
  if (!strcmp(n, "xdip")) return;                  // the XIAO handles its own 5V DIP line
  if (!hit) { outf("# ERR unknown fault %s (v5dip imu stab thold tof link all)", n); return; }
  faultList();
}

// ---------------------------------------------------------------- commands --
static bool parsePct(const char *s, uint16_t *us) {
  if (!s) return false;
  char *end;
  float p = strtof(s, &end);
  if (end == s || *end || !isfinite(p)) return false;
  long v = lroundf(p * 200.0f);              // % of a 20 ms frame -> µs
  if (v < THR_FLOOR_US || v > THR_CEIL_US) return false;
  *us = (uint16_t)v;
  return true;
}

static void printCfg() {
  char a[12], b[12], c[12];
  outf("# cfg start %s end %s step %s %%", fx2(a, pct50_x100(cfg.start_us)),
       fx2(b, pct50_x100(cfg.end_us)), fx2(c, cfg.step_us / 2));
  outf("# cfg hold %lu ms down %d hb %lu ms arm %lu ms", (unsigned long)cfg.hold_ms,
       cfg.down, (unsigned long)cfg.hb_ms, (unsigned long)cfg.arm_ms);
  outf("# cfg gain %ld/1000 rate %u Hz vanehz %u Hz",
       lroundf(cfg.vb_gain * 1000.0f), cfg.esc_hz, cfg.vane_hz);
  outf("# cfg scale %ld/100 slew %ld/100 per s", lroundf(cfg.prof_scale * 100.0f),
       lroundf(cfg.prof_slew * 100.0f));
  outf("# cfg hxcal %ld/1000 lever %ld/100 sd %s hx711 %d", lroundf(cfg.hx_cal * 1000.0f),
       lroundf(cfg.hx_lever * 100.0f), sd_ok ? "ok" : "none", USE_HX711);
}

static void printStatus() {
  torqueStatus();
  char a[12], b[12];
  outf("# state %s thr %u us (%s %% @50Hz, duty %s %%)", STATE_NAME[state], thr_us,
       fx2(a, pct50_x100(thr_us)), fx2(b, duty_x100(thr_us)));
  outf("# arm sw %s%s vpack %lu mV%s vanes %s", a1_low ? "ON" : "OFF",
       a1_seen_high ? "" : " (not cycled)", (unsigned long)lroundf(vpack_v * 1000.0f),
       !cfg.vsense ? " (sense OFF)" : vpack_valid() ? "" : " (no sense)", vanes_on ? "on" : "off");
  outf("# fw %s reset %s checks %s", FW_VERSION, reset_cause, SAFETY_CHECKS ? "ON" : "OFF");
  if (ovr != OVR_OFF) overrideStatus();
  outf("# 5V rail %lu mV (A2)", (unsigned long)v5_mv);
  imuStatus();
  printVaneCal();
  outf("# LSM lpf code %u, Z vib limit %ld/100 m/s2, lift %ld mm / %ld mm/s", cfg.lsm_lpf,
       lroundf(zprm.vib_max * 100), lroundf(zprm.lift_z * 1000), lroundf(zprm.lift_v * 1000));
  outf("# Z tgt %ld mm hold %ld/10 s ceil %ld mm mass %ld g tmax %ld/100 kgf gam %ld/100 umax %ld/100",
       lroundf(zprm.tgt * 1000), lroundf(zprm.hold_s * 10), lroundf(zprm.ceil_m * 1000), lroundf(zprm.mass * 1000),
       lroundf(zprm.tmax * 100), lroundf(zprm.tgam * 100), lroundf(zprm.umax * 100));
  printCfg();
}

static void printHelp() {
  out("# torque legacy|physics|lookup|preview|live|zero|status");
  out("# cfg t... SI torque gains/model (torque status lists all keys; controller OFF)");
  out("# tlut start|a idx deg|t idx N|f vane row col N|commit|cancel");
  out("# on            start 1000 us pulses (ESC arms)");
  out("# sweep         run staircase start..end");
  out("# profile       run the drop-and-catch curve x scale");
  out("# tare          zero the load cell (IDLE/OFF)");
  out("# imu [on|off|reinit]  IMU status / stream / rescan");
  out("# zhold         height hold on the rail (throttle only)");
  out("# land          Z-hold: descend and land now");
  out("# cfg z...      ztgt zhold zclimb zdesc zceil zmass ztmax");
  out("#               ztgam zkp zkd zki zumax zqa zqb zpre zbump");
  out("# cfg vsense 0|1  thrust model: 22.4 V (default) / A3 reading");
  out("# cfg lsmlpf 0..7  accel low-pass (6 = ~8 Hz)");
  out("#               zvib zliftz zliftv zvibref (vibration/liftoff)");
  out("# hold <pct>    hold one level, e.g. hold 6.5");
  out("# stop | x      back to 1000 us now (also ESC/Ctrl-C byte)");
  out("# off           stop pulses (A5 low)");
  out("# status        state, voltage, config");
  out("# cfg <k> <v>   start end step(%) hold(ms) down(0/1)");
  out("#               scale(0.05-1) slew(/s) hxcal lever imuhz");
  out("#               hb(ms,0=off) arm(ms) gain");
  out("# rate <hz>     ESC frame rate 50..400 (pulse us kept)");
  out("# vanes on|off  servo pulses on (neutral) / off");
  out("# vane <n> <deg>  V1..V4 to a vane angle (+-vlim, default 22)");
  out("# vaneall d1 d2 d3 d4   all four at once");
  out("# vanetest sweep|steps|stop   servo test");
  out("# servo <n> <us>|off  raw pulse (calibration)");
  out("# vanecal       show calibration; cfg vz<n> vp<n> vm<n> (us at 0/+45/-45), vlim");
  out("# vcal start|mark|back|cancel   calibration wizard: zero, +45, -45 on all 4");
  out("# stab on|off|level|status   gyro stabilizer on the vanes");
  out("# stab test [stop]   bank test: lean to each vane, cone, roll (cfg stamp, stroll)");
  out("# tof [on|off|init]   VL53L0X height sensors (cfg tofms, tofoff, tofa, tofgate, tofmed)");
  out("# tof zero [1|2|both|clear]   per-sensor zero on the ground (cfg tofz1, tofz2)");
  out("# i2c   list every I2C address that answers");
  out("# thold [mm]   ToF height hold on throttle (finds hover, then holds); land; thtgt <mm> while holding");
  out("# lat <vane> [step] [reps] | lat stop | lat init   bench: command-to-fin latency with a BNO055 @0x29 on the fin");
  out("# fault [on|off <v5dip|imu|stab|thold|tof|link|lv|all>]   switch warnings / aborts on or off (xdip = XIAO's 5V DIP)");
  out("# timing [reset]         longest gaps in the loop (also printed after every run)");
  out("# override <lv|arm|tilt|imu|model|late ...> | off | status   ignore these for ONE run");
  out("#   cfg thkp thki thkd (gains) thmin thmax (throttle clamp) thtgt thrate thceil thstart thfind thff thtime thfa");
  out("#   cfg skp skd ski srkp srkd srki syaw stilt sglpf simax ssign srsign ssched sgyro");
  out("# jog <n|all> <+-us>   nudge raw servo pulse");
  out("# tv <fx> <fy> [roll]   thrust-vector mixer (vane deg)");
  out("# vport [<n> <d2..d5>]  which pin drives vane n (swaps); vwiggle <n>");
  out("#               vamp (test amplitude) vslew (deg/s)");
  out("# vanehz <hz>   vane frame rate 50..330");
  out("# leancheck [deg] [v1|v2|v3|v4]  7 s restrained-stand lean (default 2 deg toward V1, max 30) and return, report result and stop Hold");
  out("# hb            heartbeat (silent)");
}

static void cmdCfg(char *k, char *v) {
  if (!k) { printCfg(); return; }
  if (isRunning(state)) { out("# ERR stop first"); return; }
  if (!v) { out("# ERR cfg <key> <value>"); return; }
  float checkedValue;
  if (!finiteNumber(v, checkedValue)) { out("# ERR cfg requires a finite numeric value"); return; }
  if (torque_mode != airx::Legacy && stab_on) { out("# ERR stop stabilizer before changing torque-mode settings"); return; }
  if (airx::isKey(k)) {
    if (stab_on || torque_zero_on) { out("# ERR stop stabilizer/gyro zero before torque settings"); return; }
    if (!airx::set(torque_cfg, k, checkedValue)) { out("# ERR torque parameter out of range/inconsistent"); return; }
    outf("# TPAR %s %ld", k, lroundf(checkedValue*1000000)); return;
  }
  uint16_t us;
  long n = strtol(v, nullptr, 10);
  if (!strcmp(k, "start")) {
    if (!parsePct(v, &us) || us >= cfg.end_us) { out("# ERR start: 5..10 % and < end"); return; }
    cfg.start_us = us;
  } else if (!strcmp(k, "end")) {
    if (!parsePct(v, &us) || us <= cfg.start_us) { out("# ERR end: 5..10 % and > start"); return; }
    cfg.end_us = us;
  } else if (!strcmp(k, "step")) {
    long s = lroundf(strtof(v, nullptr) * 200.0f);
    if (s < 10 || s > 1000) { out("# ERR step: 0.05..5 %"); return; }
    cfg.step_us = (uint16_t)s;
  } else if (!strcmp(k, "hold")) {
    if (n < 100 || n > 60000) { out("# ERR hold: 100..60000 ms"); return; }
    cfg.hold_ms = n;
  } else if (!strcmp(k, "down")) {
    cfg.down = (n != 0);
  } else if (!strcmp(k, "hb")) {
    if (n != 0 && (n < 200 || n > 10000)) { out("# ERR hb: 0 or 200..10000 ms"); return; }
    cfg.hb_ms = n;
  } else if (!strcmp(k, "thrcap")) {
    if (n < 1000 || n > 2000) { out("# ERR thrcap: 1000..2000 us"); return; }
    cfg.thr_cap_us = (uint16_t)n;
  } else if (!strcmp(k, "thrslew")) {
    if (n < 20 || n > 1000) { out("# ERR thrslew: 20..1000 us/s"); return; }
    cfg.thr_slew = (uint16_t)n;
  } else if (!strcmp(k, "fsrate")) {
    if (n < 20 || n > 1000) { out("# ERR fsrate: 20..1000 us/s"); return; }
    cfg.fs_rate = (uint16_t)n;
  } else if (!strcmp(k, "tgceil")) {
    if (n < 80 || n > 3000) { out("# ERR tgceil: 80..3000 mm above the pre-run reading"); return; }
    cfg.tg_ceil_mm = (uint16_t)n;
  } else if (!strcmp(k, "tgrate")) {
    if (n < 100 || n > 5000) { out("# ERR tgrate: 100..5000 mm/s"); return; }
    cfg.tg_rate_mms = (uint16_t)n;
  } else if (!strcmp(k, "fshb")) {
    if (n < 500 || n > 10000) { out("# ERR fshb: 500..10000 ms"); return; }
    cfg.fs_hb_ms = n;
  } else if (!strcmp(k, "lvd")) {
    cfg.lvd_mv = n;
  } else if (!strcmp(k, "lvc")) {
    cfg.lvc_mv = n;
  } else if (!strcmp(k, "lvw")) {
    cfg.lvw_mv = n;
  } else if (!strcmp(k, "arm")) {
    if (n < 1000 || n > 20000) { out("# ERR arm: 1000..20000 ms"); return; }
    cfg.arm_ms = n;
  } else if (!strcmp(k, "scale")) {
    float g = strtof(v, nullptr);
    if (g < 0.05f || g > 1.0f) { out("# ERR scale: 0.05..1.0"); return; }
    cfg.prof_scale = g;
  } else if (!strcmp(k, "slew")) {
    float g = strtof(v, nullptr);
    if (g < 0.2f || g > 20.0f) { out("# ERR slew: 0.2..20 per s"); return; }
    cfg.prof_slew = g;
  } else if (!strcmp(k, "hxcal")) {
    float g = strtof(v, nullptr);
    if (g == 0.0f) { out("# ERR hxcal: counts per gram, not 0"); return; }
    cfg.hx_cal = g;
  } else if (!strcmp(k, "lever")) {
    float g = strtof(v, nullptr);
    if (g < 0.1f || g > 10.0f) { out("# ERR lever: 0.1..10"); return; }
    cfg.hx_lever = g;
  } else if (k[0] == 'z' && k[1]) {                // Z-hold settings
    float g = strtof(v, nullptr);
    struct ZKey { const char *key; float *dst; float lo, hi; };
    const ZKey zk[] = {
      {"ztgt", &zprm.tgt, 0.03f, 0.40f},   {"zhold", &zprm.hold_s, 0.2f, 10.0f}, {"zclimb", &zprm.climb, 0.03f, 0.5f},
      {"zdesc", &zprm.desc, 0.03f, 0.5f},  {"zceil", &zprm.ceil_m, 0.05f, 0.45f}, {"zmass", &zprm.mass, 0.3f, 3.0f},
      {"ztmax", &zprm.tmax, 0.5f, 6.0f},   {"ztgam", &zprm.tgam, 0.5f, 3.0f},   {"zkp", &zprm.kp, 0.0f, 50.0f},
      {"zkd", &zprm.kd, 0.0f, 30.0f},      {"zki", &zprm.ki, 0.0f, 20.0f},      {"zumax", &zprm.umax, 0.1f, 0.95f},
      {"zqa", &zprm.qa, 0.01f, 5.0f},      {"zqb", &zprm.qb, 0.0f, 0.1f},       {"zpre", &zprm.pre_s, 0.5f, 10.0f},
      {"zbump", &zprm.bump, 0.5f, 20.0f},  {"zsink", &zprm.sink_rate, 0.005f, 0.2f}, {"zlift", &zprm.lift_acc, 0.1f, 2.0f},
      {"zvib", &zprm.vib_max, 0.1f, 5.0f}, {"zliftz", &zprm.lift_z, 0.003f, 0.1f}, {"zliftv", &zprm.lift_v, 0.01f, 0.5f},
      {"zvibref", &zprm.vib_ref, 0.05f, 2.0f},
    };
    for (const ZKey &e : zk) if (!strcmp(k, e.key)) {
      if (g < e.lo || g > e.hi) { outf("# ERR %s: %ld/1000 .. %ld/1000", k, lroundf(e.lo * 1000), lroundf(e.hi * 1000)); return; }
      *e.dst = g;
      outf("# cfg %s = %ld/1000", k, lroundf(g * 1000));
      return;
    }
    out("# ERR unknown z key");
    return;
  } else if (k[0] == 'v' && (k[1] == 'z' || k[1] == 'p' || k[1] == 'm') && k[2] >= '1' && k[2] <= '4' && !k[3]) {
    // vz<n> / vp<n> / vm<n>: pulse at 0 / +45 / -45 deg for vane n (live; reflash to keep)
    if (vc_step) { out("# ERR calibrating: vcal cancel first"); return; }
    int i = k[2] - '1';
    long g = strtol(v, nullptr, 10);
    if (g < RAW_MIN || g > RAW_MAX) { outf("# ERR %s: %u..%u us", k, RAW_MIN, RAW_MAX); return; }
    (k[1] == 'z' ? vcal[i].z : k[1] == 'p' ? vcal[i].p : vcal[i].m) = (uint16_t)g;
    printVaneCal();
    return;
  } else if (k[0] == 's' && (!strcmp(k + 1, "kp") || !strcmp(k + 1, "kd") || !strcmp(k + 1, "ki") || !strcmp(k + 1, "rkp") ||
             !strcmp(k + 1, "rkd") || !strcmp(k + 1, "rki") || !strcmp(k + 1, "yaw") || !strcmp(k + 1, "tilt") ||
             !strcmp(k + 1, "glpf") || !strcmp(k + 1, "imax") || !strcmp(k + 1, "sign") || !strcmp(k + 1, "rsign") ||
             !strcmp(k + 1, "sched") || !strcmp(k + 1, "gyro") || !strcmp(k + 1, "tamp") || !strcmp(k + 1, "troll"))) {
    // stabilizer: skp skd ski srkp srkd srki (gains), syaw, stilt, sglpf, simax, ssign, srsign, ssched
    float g = strtof(v, nullptr);
    const char *n = k + 1;
    struct { const char *n; float *p; float lo, hi; } T[] = {
      {"kp", &scfg.kp, 0, 10}, {"kd", &scfg.kd, 0, 2}, {"ki", &scfg.ki, 0, 10},
      {"rkp", &scfg.rkp, 0, 10}, {"rkd", &scfg.rkd, 0, 2}, {"rki", &scfg.rki, 0, 10},
      {"yaw", &scfg.yaw, -180, 180}, {"tilt", &scfg.tiltmax, 5, 80}, {"glpf", &scfg.glpf, 2, 45}, {"imax", &scfg.imax, 0, 22},
      {"tamp", &st_amp, 1, 15}, {"troll", &st_roll, 0, 90}};
    bool done = false;
    for (auto &e : T) if (!strcmp(n, e.n)) {
      if (g < e.lo || g > e.hi) { outf("# ERR %s: %ld..%ld", k, lroundf(e.lo), lroundf(e.hi)); return; }
      *e.p = g; done = true;
    }
    if (!done && (!strcmp(n, "sign") || !strcmp(n, "rsign"))) {
      if (g != 1 && g != -1) { outf("# ERR %s: 1 or -1", k); return; }
      (!strcmp(n, "sign") ? scfg.sign : scfg.rsign) = g; done = true;
    }
    if (!done && !strcmp(n, "gyro")) { scfg.lsm = g != 0; done = true; }
    if (!done) { scfg.sched = g != 0; }
    if (!strcmp(n, "yaw")) stabMount();
    stabStatus();
    return;
  } else if (!strcmp(k, "tofms")) {
    long g = strtol(v, nullptr, 10);
    if (g < 20 || g > 200) { out("# ERR tofms: 20..200 ms"); return; }
    tof_budget_ms = (uint16_t)g;
    outf("# TOF budget %u ms: send 'tof init' to apply", tof_budget_ms); return;
  } else if (!strcmp(k, "tofa")) {
    float g = strtof(v, nullptr);
    if (g < 0.05f || g > 1.0f) { out("# ERR tofa: 0.05..1 (1 = no smoothing)"); return; }
    tof_alpha = g; outf("# TOF filter a %ld/100", lroundf(g * 100)); return;
  } else if ((!strcmp(k, "tofz1") || !strcmp(k, "tofz2"))) {
    long g = strtol(v, nullptr, 10);
    if (g < 0 || g > 2000) { outf("# ERR %s: 0..2000 mm", k); return; }
    tof_zero[k[4] - '1'] = (int16_t)g; tof_disp.ok = tof_ctl.ok = false; outf("# TOF%c zero %ld mm", k[4], g); return;
  } else if (k[0] == 't' && k[1] == 'h' && k[2]) {
    // ToF hold: thkp thki thkd thmin thmax thtgt thrate thceil thstart thfind thff thtime
    float g = strtof(v, nullptr);
    struct { const char *n; float *p; float lo, hi; } T[] = {
      {"kp", &thp.kp, 0, 5}, {"ki", &thp.ki, 0, 5}, {"kd", &thp.kd, 0, 5},
      {"min", &thp.umin, 1000, 1900}, {"max", &thp.umax, 1100, 2000}, {"tgt", &thp.tgt, 30, 1100},
      {"rate", &thp.rate, 20, 500}, {"ceil", &thp.ceil, 100, 1200}, {"start", &thp.start, 1000, 1700},
      {"find", &thp.find, 20, 400}, {"ff", &thp.ff, 0, 1900}, {"time", &thp.tmax, 2, 600}, {"fa", &th_fa, 0.2f, 1}};
    for (auto &e : T) if (!strcmp(k + 2, e.n)) {
      if (g < e.lo || g > e.hi) { outf("# ERR %s: %ld..%ld", k, lroundf(e.lo), lroundf(e.hi)); return; }
      *e.p = g;
      if (thp.umin >= thp.umax) { thp.umin = thp.umax - 100; out("# note: thmin moved below thmax"); }
      outf("# THOLD kp %ld/100 ki %ld/100 kd %ld/100, clamp %ld..%ld us, target %ld mm, rate %ld mm/s, ceiling %ld mm, hover %s",
           lroundf(thp.kp * 100), lroundf(thp.ki * 100), lroundf(thp.kd * 100), lroundf(thp.umin), lroundf(thp.umax),
           lroundf(thp.tgt), lroundf(thp.rate), lroundf(thp.ceil), thp.ff > 0 ? "fixed" : "find");
      return;
    }
    outf("# ERR unknown key %s", k); return;
  } else if (!strcmp(k, "tofmed")) {
    tof_med = strtol(v, nullptr, 10) != 0; outf("# TOF median-of-3 %s", tof_med ? "on" : "off"); return;
  } else if (!strcmp(k, "tofgate")) {
    float g = strtof(v, nullptr);
    if (g < 20 || g > 2000) { out("# ERR tofgate: 20..2000 mm"); return; }
    tof_gate = g; outf("# TOF spike gate %ld mm", lroundf(g)); return;
  } else if (!strcmp(k, "tofoff")) {
    long g = strtol(v, nullptr, 10);
    if (g < -500 || g > 500) { out("# ERR tofoff: -500..500 mm"); return; }
    tof_off_mm = (int16_t)g; outf("# TOF offset %d mm", tof_off_mm); return;
  } else if (!strcmp(k, "vlim")) {
    float g = strtof(v, nullptr);
    if (g < 1 || g > VCAL_REF) { out("# ERR vlim: 1..45 deg"); return; }
    v_lim = g; if (v_amp > v_lim) v_amp = v_lim; printVaneCal(); return;
  } else if (!strcmp(k, "vamp")) {
    float g = strtof(v, nullptr);
    if (g < 1 || g > v_lim) { outf("# ERR vamp: 1..%ld deg (vlim)", lroundf(v_lim)); return; }
    v_amp = g; printVaneCal(); return;
  } else if (!strcmp(k, "vslew")) {
    float g = strtof(v, nullptr);
    if (g < 10 || g > 2000) { out("# ERR vslew: 10..2000 deg/s"); return; }
    v_slew = g; printVaneCal(); return;
  } else if (!strcmp(k, "lsmlpf")) {
    if (n < 0 || n > 7) { out("# ERR lsmlpf 0..7 (ODR/4 /10 /20 /45 /100 /200 /400 /800)"); return; }
    cfg.lsm_lpf = (uint8_t)n;
    if (imu_present & 2) i2cWr(LSM_ADDR, 0x17, (uint8_t)(cfg.lsm_lpf << 5));
    static const uint16_t div[8] = {4, 10, 20, 45, 100, 200, 400, 800};
    outf("# LSM accel low-pass ODR/%u = %u Hz", div[cfg.lsm_lpf], (unsigned)(3333 / div[cfg.lsm_lpf]));
    return;
  } else if (!strcmp(k, "vsense")) {      // the low-pack check is separate: `fault on lv`
    cfg.vsense = (n != 0);
    outf("# pack sense %s", cfg.vsense ? "ON (A3 divider)" : "OFF: A3 ignored, thrust model uses 22.4 V");
    return;
  } else if (!strcmp(k, "imuhz")) {
    if (n < 10 || n > 200) { out("# ERR imuhz: 10..200"); return; }
    cfg.imu_hz = (uint16_t)n;
  } else if (!strcmp(k, "gain")) {
    float g = strtof(v, nullptr);
    if (g < 0.8f || g > 1.2f) { out("# ERR gain: 0.8..1.2"); return; }
    cfg.vb_gain = g;
  } else {
    out("# ERR unknown cfg key");
    return;
  }
  printCfg();
}

static void handleLine(char *line) {
  last_rx_ms = millis();
  for (char *p = line; *p; p++) *p = (char)tolower((unsigned char)*p);
  char *cmd  = strtok(line, " \t");
  if (!cmd) return;
  char *arg1 = strtok(nullptr, " \t");
  char *arg2 = strtok(nullptr, " \t");   // handlers get arg1/arg2; only the 3rd argument on comes from strtok()

  if (!strcmp(cmd, "hb")) return;
  if (!strcmp(cmd, "stop") || !strcmp(cmd, "x") || !strcmp(cmd, "s")) { vcalCancel("stop"); stabOff("stop"); lat_on = false; vanesNeutral("stop"); abortRun("user"); return; }
  if (!strcmp(cmd, "off"))    { goOff(); return; }
  if (!strcmp(cmd, "status")) { printStatus(); return; }
  if (!strcmp(cmd, "help") || !strcmp(cmd, "?")) { printHelp(); return; }
  if (!strcmp(cmd, "leancheck")) {
    // leancheck [deg] [v1|v2|v3|v4]; a lone v1..v4 keeps the 2 deg default
    const char *d = (arg1 && arg1[0] == 'v') ? arg1 : arg2;
    const float deg = (arg1 && arg1[0] != 'v') ? (float)atof(arg1) : 2.0f;
    int dir = 1;
    if (d) { if (d[0] == 'v' && d[1] >= '1' && d[1] <= '4' && !d[2]) dir = d[1] - '0'; else { out("# ERR leancheck [deg] [v1|v2|v3|v4]"); return; } }
    startLeanCheck(millis(), deg, dir);
    return;
  }
  if (leanCheck.active) {
    if (arg1 && !strcmp(arg1, "off")) { abortRun("operator off during leancheck"); return; }
    if (!strcmp(cmd, "torque") && arg1 && !strcmp(arg1,"status")) { torqueStatus(); return; }
    if (!strcmp(cmd, "stab") && arg1 && !strcmp(arg1,"status")) { stabStatus(); return; }
    out("# ERR leancheck running: STOP to end early"); return;
  }
  if (!strcmp(cmd, "cfg"))    { cmdCfg(arg1, arg2); return; }
  if (!strcmp(cmd, "torque")) { torqueCommand(arg1); return; }
  if (!strcmp(cmd, "tlut")) { torqueTableCommand(arg1, arg2); return; }
  if (!strcmp(cmd, "sweep"))  { startSweep(); return; }
  if (!strcmp(cmd, "profile")) { startProfile(); return; }
  if (!strcmp(cmd, "thr")) { thrCommand(arg1); return; }
  if (!strcmp(cmd, "fly")) { flyCommand(arg1); return; }
  if (!strcmp(cmd, "zhold")) { zStart(); return; }
  if (!strcmp(cmd, "thold")) { thStart(arg1); return; }
  if (!strcmp(cmd, "thtgt") && state == ST_THOLD) {     // change the target while holding
    float g = arg1 ? strtof(arg1, nullptr) : -1;
    if (g < 30 || g > thp.ceil - 50) { outf("# ERR target 30..%ld mm", lroundf(thp.ceil - 50)); return; }
    th_tgt = g; outf("# THOLD target %ld mm", lroundf(g)); return;
  }
  if (!strcmp(cmd, "land")) {
    if (state == ST_ZHOLD) zc.land();
    else if (state == ST_THOLD) {
      if (th_ph == TH_FIND) thEnd("stopped before lift-off");
      else { th_ph = TH_LAND; out("# THOLD landing"); }
    }
    else out("# ERR not in a height hold");
    return;
  }
  if (!strcmp(cmd, "imu")) {
    if (!arg1) { imuStatus(); return; }
    if (!strcmp(arg1, "on"))  { cfg.imu_stream = true;  out("# IMU stream on"); return; }
    if (!strcmp(arg1, "off")) { cfg.imu_stream = false; out("# IMU stream off"); return; }
    if (!strcmp(arg1, "reinit")) {
      if (isRunning(state)) { out("# ERR stop first"); return; }
      imuInit();                                  // blocks ~0.8 s (watchdog fed)
      return;
    }
    out("# ERR imu [on|off|reinit]");
    return;
  }
  if (!strcmp(cmd, "tare")) {
#if USE_HX711
    if (isRunning(state)) { out("# ERR stop first"); return; }
    tare_sum = 0;
    tare_left = 16;
    out("# TARE: keep the stand still");
#else
    out("# ERR no load cell (build with USE_HX711 1)");
#endif
    return;
  }

  if (!strcmp(cmd, "on")) {
    if (state != ST_OFF && !off_at) { out("# already ON (pulses running)"); return; }
    off_at = 0;
    escPulses(true);
    state = ST_IDLE;
    pulses_since = millis();
    outf("# ON 1000 us @ %u Hz, ESC arming %lu ms", cfg.esc_hz, (unsigned long)cfg.arm_ms);
    return;
  }
  if (!strcmp(cmd, "hold")) {
    uint16_t us;
    if (!parsePct(arg1, &us)) { out("# ERR hold <pct 5..10>"); return; }
    startHold(us);
    return;
  }
  if (!strcmp(cmd, "rate")) {
    long hz = arg1 ? strtol(arg1, nullptr, 10) : 0;
    if (isRunning(state)) { out("# ERR stop first"); return; }
    if (hz < 50 || hz > 400) { out("# ERR rate 50..400"); return; }
    cfg.esc_hz = (uint16_t)hz;
    tccSetRate(TCC1, cfg.esc_hz);
    outf("# ESC rate %u Hz", cfg.esc_hz);
    return;
  }
  if (!strcmp(cmd, "vanes")) {
    if (arg1 && !strcmp(arg1, "on"))       vanesSet(true);
    else if (arg1 && !strcmp(arg1, "off")) vanesSet(false);
    else { out("# ERR vanes on|off"); return; }
    if (!vanes_on) { vcalCancel("vanes off"); stabOff("vanes off"); vanesNeutral("vanes off"); }
    outf("# vanes %s (neutral %u %u %u %u us @ %u Hz)", vanes_on ? "on" : "off", vane_us[0], vane_us[1], vane_us[2], vane_us[3], cfg.vane_hz);
    return;
  }
  if (!strcmp(cmd, "vcal")) { vcalCommand(arg1); return; }
  if (!strcmp(cmd, "stab")) { stabCommand(arg1, arg2); return; }
  if (!strcmp(cmd, "tof")) { tofCommand(arg1, arg2); return; }
  if (!strcmp(cmd, "lat")) { latCommand(arg1, arg2); return; }
  if (!strcmp(cmd, "timing")) { if (arg1 && !strcmp(arg1, "reset")) timingReset(); timingReport(); return; }
  if (!strcmp(cmd, "override")) { overrideCommand(arg1, arg2); return; }
  if (!strcmp(cmd, "fault") || !strcmp(cmd, "faults")) { faultCommand(arg1, arg2); return; }
  if (!strcmp(cmd, "i2c") || !strcmp(cmd, "scan")) { i2cScan("now"); return; }
  if (!strcmp(cmd, "vane") || !strcmp(cmd, "servo") || !strcmp(cmd, "vaneall") || !strcmp(cmd, "vanetest") || !strcmp(cmd, "jog") ||
      !strcmp(cmd, "tv") || !strcmp(cmd, "vport") || !strcmp(cmd, "vwiggle")) {
    // only while the torque controller is steering: with it off, the thrust point is plain manual vane control
    if (!strcmp(cmd, "tv") && torque_mode != airx::Legacy && stab_on) {
      out("# ERR thrust point not used while the torque controller is on: send stab off"); return;
    }
    vaneCommand(cmd, arg1, arg2);
    return;
  }
  if (!strcmp(cmd, "vanecal")) { printVaneCal(); return; }
  if (!strcmp(cmd, "vanehz")) {
    long hz = arg1 ? strtol(arg1, nullptr, 10) : 0;
    if (hz < 50 || hz > 330) { out("# ERR vanehz 50..330"); return; }
    cfg.vane_hz = (uint16_t)hz;
    tccSetRate(TCC0, cfg.vane_hz);
    outf("# vane rate %u Hz", cfg.vane_hz);
    return;
  }
  out("# ERR unknown command (help)");
}

static void pollPort(Stream &s, uint8_t which) {
  LineBuf &lb = rx_buf[which];
  for (int k = 0; k < 256 && s.available(); k++) {   // a flood of input can't hold up the control step
    int c = s.read();
    if (c == 0x03 || c == 0x1B) {            // Ctrl-C / ESC: stop immediately
      last_rx_ms = millis();
      abortRun("break");
      lb.n = 0;
      continue;
    }
    if (c == '\r' || c == '\n') {
      if (lb.n) { lb.b[lb.n] = 0; handleLine(lb.b); lb.n = 0; }
      continue;
    }
    if (lb.n < sizeof(lb.b) - 1) lb.b[lb.n++] = (char)c;
    else lb.n = 0;                            // overlong line: drop it
  }
}

// ---------------------------------------------------------------- sensors --
static void updateArmSwitch(uint32_t now) {
  bool raw = digitalRead(PIN_ARM);           // HIGH = OFF (pull-up)
  if (raw != a1_raw) { a1_raw = raw; a1_change_ms = now; }
  if (now - a1_change_ms >= 20) {            // 20 ms debounce
    a1_low = !a1_raw;
    if (a1_raw) a1_seen_high = true;
  }
}

static void updateVpack(uint32_t now) {
  static uint32_t last = 0;
  if (now - last < 10) return;               // 100 Hz
  last = now;
  float v = analogRead(PIN_VBAT) * (3.3f / 4095.0f) / VDIV_RATIO * cfg.vb_gain;
  vpack_v = (vpack_v == 0.0f) ? v : vpack_v + 0.2f * (v - vpack_v);
}

// 5 V rail on A2, every 2 ms. The minimum is kept between telemetry lines so
// short dips (ESC start-up, Wi-Fi bursts) are not averaged away.
static void updateV5(uint32_t now) {
  static uint32_t last_us = 0, last_dip_ms = 0;
  uint32_t t = micros();
  if (t - last_us < 2000) return;
  last_us = t;
  uint32_t mv = (uint32_t)(analogRead(PIN_V5) * (3300.0f / 4095.0f) / V5_RATIO);
  v5_mv = v5_mv ? (v5_mv * 3 + mv) / 4 : mv;
  if (mv < v5_min_mv) v5_min_mv = mv;
  if (!(fault_mute & FM_V5DIP) && v5_mv > 1000 && mv < V5_DIP_MV && now - last_dip_ms > 1000) {   // >1 V = divider fitted
    last_dip_ms = now;
    outf("# 5V DIP MKR %lu mV", (unsigned long)mv);
  }
}

static void updateLed(uint32_t now) {
  bool on;
  switch (state) {
    case ST_OFF:  on = (now % 1000) < 100; break;   // short blink 1 Hz
    case ST_IDLE: on = (now % 500) < 250;  break;   // 2 Hz
    default:      on = true;               break;   // running: solid
  }
  digitalWrite(PIN_LED, on);
}

static void emitTelemetry(uint32_t now) {
  static uint32_t last = 0;
  uint32_t period = (state == ST_OFF) ? 1000 : 100;
  if (now - last < period) return;
  last = now;
  char a[12];
  uint32_t vmin = (v5_min_mv == 0xFFFF) ? v5_mv : v5_min_mv;
  outf("T,%lu,%s,%u,%u,%u,%s,%lu,%d,%lu,%lu", (unsigned long)now, STATE_NAME[state],
       (state == ST_SWEEP || state == ST_HOLD) ? plan_idx + 1 : 0,
       (state == ST_SWEEP || state == ST_HOLD) ? plan_len : 0, thr_us,
       fx2(a, duty_x100(thr_us)), (unsigned long)lroundf(vpack_v * 1000.0f), a1_low ? 1 : 0,
       (unsigned long)v5_mv, (unsigned long)vmin);
  v5_min_mv = 0xFFFF;
}

// ------------------------------------------------------------------- main --
void setup() {
  airx::demo(torque_grid); // explicitly preview-only until a full table is uploaded/committed
  // A5 first: GPIO output low (the 10k pull-down has held it low through reset).
  PORT->Group[ESC_GRP].OUTCLR.reg = 1u << ESC_PIN;
  PORT->Group[ESC_GRP].DIRSET.reg = 1u << ESC_PIN;
  PORT->Group[ESC_GRP].PINCFG[ESC_PIN].bit.PMUXEN = 0;

  reset_cause = readResetCause();
  pinMode(PIN_LED, OUTPUT);  digitalWrite(PIN_LED, LOW);
  pinMode(PIN_BUZ, OUTPUT);  digitalWrite(PIN_BUZ, LOW);
  pinMode(PIN_ARM, INPUT_PULLUP);
  analogReadResolution(12);

  clockInit();
  tccSetup(TCC1, cfg.esc_hz, 2, THR_FLOOR_US);     // running, but not routed to A5
  tccSetup(TCC0, cfg.vane_hz, 4, VANE_NEUTRAL_US); // running, not routed to vane pins

  Serial.begin(115200);
  Serial1.begin(LINK_BAUD);
  txInit();
  sd_ok = SD.begin(SDCARD_SS_PIN);       // before the watchdog: can take a while without a card
  pinMode(PIN_BNO_RST, OUTPUT);
  digitalWrite(PIN_BNO_RST, HIGH);
  wdtInit(WDT_CONFIG_PER_2K_Val);        // 2 s while the sensors start: a stuck I2C bus resets the MKR, it no longer freezes it silent
  imuInit();                             // ~0.8 s (BNO055 reset + boot)
  if (!strcmp(reset_cause, "WDT"))       // the last boot was reset by the watchdog, quite possibly inside the ToF start-up
    out("# TOF skipped: this boot follows a watchdog reset (a hang in the sensor start-up?). Fix the wiring, then send 'tof init'");
  else
    tofInit();                           // two VL53L0X (skipped if the bench fin IMU is on 0x29)
  finInit();                             // bench: BNO055 at 0x29 on a vane, for `lat`
#if USE_HX711
  hx.begin(0, 1);                        // D0 = DOUT, D1 = SCK
#endif
  wdtInit();                             // back to 250 ms for running

  a1_raw = digitalRead(PIN_ARM);
  a1_change_ms = millis();
  last_rx_ms = millis();

  outf("# BOOT %s, reset=%s, checks %s", FW_VERSION, reset_cause, SAFETY_CHECKS ? "ON" : "OFF");
  out("# type 'help'. Nothing is output until 'on'.");
}

void loop() {
  uint32_t now = millis();
  lap_us = micros();
  gapMark(gap_rx, lap_us);
  pollPort(Serial, 0);                      // commands first, every pass: nothing below may delay a STOP twice
  pollPort(Serial1, 1);
  const uint32_t radio_ms = millis();
  lap("commands");

  static bool was_running = false;
  if (isRunning(state) != was_running) {
    was_running = !was_running;
    if (was_running) timingReset(); else timingReport();
  }

  updateArmSwitch(now);
  updateVpack(now);
  updateV5(now);
  overrideTick(now);

  if (isRunning(state)) {
    if (cfg.hb_ms && linkSilent(now, fly_on ? cfg.fs_hb_ms : cfg.hb_ms)) {   // a lost link always stops: `override` does not cover it
      if (fly_on && state == ST_HOLD) flyDescend("link lost");      // flight: land under attitude control instead of dropping
      else {
        noOverride("a lost link always stops the motor");
        abortRun("link timeout (no hb)");
      }
    }
#if REQUIRE_ARM_SWITCH
    else if (!a1_low && !overridden(OF_ARM, "arm switch")) {
      abortRun("arm switch OFF");
    }
#endif
    else if (cfg.lv_mv && vpack_valid() && vpack_v * 1000.0f < cfg.lv_mv) {
      if (!lv_since) lv_since = now;
      else if (now - lv_since > 1000 && !overridden(OF_LV, "low pack")) abortRun("low voltage");
    } else {
      lv_since = 0;
    }
  }

  lap("run checks");

  if (state == ST_SWEEP && (int32_t)(now - step_deadline) >= 0) {
    plan_idx++;
    if (plan_idx >= plan_len) {
      toIdle();
      out("# SWEEP DONE, back at 1000 us");
    } else {
      escWrite(plan[plan_idx]);
      step_deadline += cfg.hold_ms;           // no drift across steps
      emitStep();
    }
  }

  if (state == ST_PROFILE) profileTick(now);
  if (state == ST_ZHOLD) zTick(now);
  if (state == ST_THOLD) thTick(now);
  latTick(now);
  torqueService(now);
  flyService(now);
  lap("throttle");
  if (!stab_on) gap_ctl.last = 0;
  stabTick(now);                         // before vaneTick: it sets the vane commands
  lap("control");
  vaneTick(now);
  lap("vanes");
  imuPoll(now);
  lap("IMU log");
  tofTick(now);
  tgService(now);
  hxPoll();
  lap("height and load cell");
  bnoRecover(now);                       // BNO055 dropped, silent or missed at boot: restart it while idle
  digitalWrite(PIN_BUZ, (int32_t)(beep_until - now) > 0 ? HIGH : LOW);

  if (off_at && (int32_t)(now - off_at) >= 0) goOff();

  updateLed(now);
  emitTelemetry(now);
  static uint32_t usb_chk_ms = 0;
  if (now - usb_chk_ms >= 100) { usb_chk_ms = now; usb_open = Serial.dtr() || Serial.rts(); }   // `if (Serial)` waits 10 ms
  txPump();
  lap("status");

  // Fed only if commands were checked and, with the stabilizer on, the control step is running. Else: reset, motor off.
  const uint32_t end = millis();
  if (end - radio_ms < 200 && (!stab_on || micros() - s_last_us < 200000)) wdtFeed();
}
