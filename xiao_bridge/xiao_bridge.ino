// =============================================================================
// Seeed XIAO ESP32C3 (or ESP32C6) link for the ESC stand test
//
// Arduino IDE: board "XIAO_ESP32C3" (esp32 core 3.x), Tools > USB CDC On Boot: Enabled.
// The chip is detected at compile time; the same file also builds for XIAO_ESP32C6.
//
// ---- HOW TO CONNECT (ROLE_WIFI, the default) --------------------------------
//   1. Power the XIAO (from the vehicle 5 V bus, or USB on the bench).
//      XIAO ESP32C3: the U.FL antenna MUST be fitted (the C3 has no on-board antenna).
//   2. On the laptop or phone, join Wi-Fi   SSID: EDF-STAND    password: edfstand1
//      ("No internet" is expected; stay connected.)
//   3. Browser control panel:   http://192.168.4.1
//      Live plotter (IMUs etc):  http://192.168.4.1/plot   (stream on port 81, "3D pose" view)
//      Python logger/CLI:       python stand_host.py socket://192.168.4.1:3333
//      Raw TCP terminal:        192.168.4.1 port 3333 (send "cfg hb 0" first)
//
// ---- BROWSER PANEL SAFETY ----------------------------------------------------
//   While the page is open it polls 5x a second, and the XIAO turns those polls
//   into heartbeats for the MKR. If the page stops polling for 0.8 s (tab closed,
//   tab hidden, laptop asleep, Wi-Fi dropped) the XIAO sends STOP to the MKR.
//   Keep the tab visible during a run. The ARM plug is still the real kill.
//
// ---- STATUS LED ---------------------------------------------------------------
//   XIAO ESP32C3 has no user LED: fit an external LED on D10 (GPIO10):
//       D10 -> 470 ohm..1 kohm -> LED anode, LED cathode -> GND
//   XIAO ESP32C6 uses its on-board user LED (GPIO15).
//   slow blink (1 Hz)  starting up  (stays slow if the Wi-Fi network failed to start)
//   fast blink (5 Hz)  network up, waiting for the laptop to connect
//   solid              connected (browser panel open, TCP client open, or radio packets)
//
// ---- 5 V RAIL MONITOR ---------------------------------------------------------
//   XIAO: 5V pad -> 10k -> D1 -> 6.8k -> GND      MKR: VIN -> 10k -> A2 -> 6.8k -> GND
//   Both boards sample their own 5 V and keep the minimum between reports.
//   The panel shows both, logs dips below 4.5 V and restarts (with reason),
//   and "Download CSV" saves everything it has seen.
//
// ---- WIRING TO THE MKR (same pads on C3 and C6) ------------------------------
//   XIAO D6 (TX) -> MKR D13 (RX)      XIAO D7 (RX) <- MKR D14 (TX)
//   XIAO GND     -> MKR GND           XIAO 5V      <- 5 V bus (J-COM pin 3)
//
// ---- ROLES -------------------------------------------------------------------
//   ROLE_WIFI   one board: own Wi-Fi + browser panel (port 80) + TCP pipe (port 3333)
//   ROLE_WIRED  laptop USB <-> this XIAO <-> MKR Serial1
//   ROLE_AIR    two boards, on the vehicle: MKR Serial1 <-> ESP-NOW
//   ROLE_GROUND two boards, at the laptop:  USB <-> ESP-NOW
// =============================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/stream_buffer.h>

#define ROLE_WIRED  0
#define ROLE_AIR    1
#define ROLE_GROUND 2
#define ROLE_WIFI   3
#ifndef ROLE
#define ROLE ROLE_WIFI
#endif

// ---------------------------------------------------------------- board --
#if defined(CONFIG_IDF_TARGET_ESP32C3)
  #define BOARD_NAME      "XIAO ESP32C3"
  #define PIN_UART_TX     21      // D6
  #define PIN_UART_RX     20      // D7
  #define HAS_RF_SWITCH   0       // C3: U.FL only. Never touch GPIO12-17 (flash).
  #define LED_PIN         10      // D10, external LED
  #define LED_ACTIVE_LOW  0       // LED to GND: lights when the pin is HIGH
  #define PIN_V5          3       // D1: 5 V rail sense (10k / 6.8k divider)
#elif defined(CONFIG_IDF_TARGET_ESP32C6)
  #define BOARD_NAME      "XIAO ESP32C6"
  #define PIN_UART_TX     16      // D6
  #define PIN_UART_RX     17      // D7
  #define HAS_RF_SWITCH   1       // GPIO3 = RF switch enable, GPIO14 = antenna select
  #define LED_PIN         15      // on-board user LED
  #define LED_ACTIVE_LOW  1
  #define PIN_V5          1       // D1: 5 V rail sense (10k / 6.8k divider)
#else
  #error "Select board XIAO_ESP32C3 or XIAO_ESP32C6"
#endif

#define LINK_BAUD       921600
#define USE_EXT_ANTENNA 1       // C6 only: 1 = U.FL antenna, 0 = on-board ceramic

// ROLE_WIFI
#define AP_SSID         "EDF-STAND"
#define AP_PASS         "edfstand1"   // WPA2, 8+ characters. Change it.
#define AP_CHANNEL      6
#define TCP_PORT        3333
#define WEB_TIMEOUT_MS  800           // no browser poll for this long = panel gone
#define SSE_PORT        81            // live stream of every MKR line, for /plot
#define SSE_MAX         2             // stream clients at once
#define STOP_ON_LINK_LOSS 1           // 1 = send STOP to the MKR when the panel/TCP client goes away

// ROLE_AIR / ROLE_GROUND
#define ESPNOW_CHANNEL  1
#define NET_ID          0x5A    // change if another rig is nearby

#define STARTUP_SHOW_MS 2000

// 5 V rail monitor: 5V pad -> 10k -> D1 -> 6.8k -> GND
#define V5_RATIO   (6.8f / 16.8f)
#define V5_DIP_MV  4500         // log a "5V DIP" event below this    // hold the slow-blink startup state at least this long

// ------------------------------------------------------------------- LED --
enum LedMode : uint8_t { LED_STARTUP, LED_WAITING, LED_CONNECTED };
static volatile LedMode led_mode = LED_STARTUP;

static void ledWrite(bool on) { digitalWrite(LED_PIN, (on ^ LED_ACTIVE_LOW) ? HIGH : LOW); }

// Runs in its own task so the LED keeps blinking even while setup() blocks.
static void ledTask(void *) {
  pinMode(LED_PIN, OUTPUT);
  bool on = false;
  for (;;) {
    switch (led_mode) {
      case LED_CONNECTED:
        ledWrite(true);
        vTaskDelay(pdMS_TO_TICKS(50));
        break;
      case LED_WAITING:                         // fast: 5 Hz
        on = !on; ledWrite(on);
        vTaskDelay(pdMS_TO_TICKS(100));
        break;
      default:                                  // startup: slow, 1 Hz
        on = !on; ledWrite(on);
        vTaskDelay(pdMS_TO_TICKS(500));
        break;
    }
  }
}

// ---------------------------------------------------------------- common --
static void antennaInit() {
#if HAS_RF_SWITCH
  pinMode(3, OUTPUT);  digitalWrite(3, LOW);                // RF switch on
  delay(100);
  pinMode(14, OUTPUT); digitalWrite(14, USE_EXT_ANTENNA ? HIGH : LOW);
#endif
}

static void uartInit() {
  Serial1.setRxBufferSize(4096);
  Serial1.begin(LINK_BAUD, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);
}

// Tell the MKR to drop to 1000 µs right away (it would also time out on heartbeat).
static void mkrStop() {
  Serial1.write((uint8_t)0x03);
  Serial1.print("stop\n");
}

#if ROLE == ROLE_WIFI
// =============================================================== browser page --
static const char PAGE[] = R"HTML(<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>EDF stand test</title>
<style>
:root{--bg:#0f1115;--card:#171a21;--line:#2a2f3a;--txt:#e7e9ee;--mut:#8b93a3;
--ok:#3fb950;--warn:#d29922;--bad:#f85149;--acc:#58a6ff}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--txt);font:15px/1.4 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif}
main{max-width:860px;margin:0 auto;padding:16px;display:grid;grid-template-columns:minmax(0,1fr);gap:12px}
header{display:flex;justify-content:space-between;align-items:center;gap:8px}
h1{font-size:18px;margin:0}
h2{font-size:13px;margin:0 0 10px;color:var(--mut);font-weight:600;text-transform:uppercase;letter-spacing:.04em}
.pill{padding:3px 10px;border-radius:99px;font-size:13px;background:var(--line);white-space:nowrap}
.pill.ok{background:#1d3b25;color:var(--ok)}.pill.warn{background:#3b3119;color:var(--warn)}.pill.bad{background:#3d1d1c;color:var(--bad)}
.card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:14px}
.hero{display:flex;gap:20px;align-items:baseline;flex-wrap:wrap}
.state{font-size:30px;font-weight:700;min-width:120px}
.ovr{background:#3d1d1c;color:var(--bad);border:1px solid var(--bad);border-radius:8px;padding:8px 12px;margin-bottom:10px;font-weight:700}
.s-OFF{color:var(--mut)}.s-IDLE{color:var(--acc)}.s-SWEEP,.s-HOLD,.s-PROFILE,.s-ZHOLD,.s-THOLD{color:var(--warn)}
.chartwrap{position:relative;margin-top:10px}
.vanewrap{display:flex;gap:16px;flex-wrap:wrap;align-items:flex-start}
#vsvg{width:380px;max-width:100%;flex:0 0 auto}
.vctl{flex:1;min-width:260px;display:grid;grid-template-columns:minmax(0,1fr);gap:8px}
#vports,#vc_jog{overflow-x:auto}
.vs input[type=range]{width:100%;min-width:0;box-sizing:border-box}
.vs{display:grid;grid-template-columns:92px minmax(0,1fr) 110px;gap:8px;align-items:center;font-size:13px}
.vs .lab{color:var(--mut)}.vs .val{font-variant-numeric:tabular-nums;text-align:right}
code{font:12px ui-monospace,Menlo,Consolas,monospace;color:var(--txt)}
#vcalbox{margin-top:12px;padding:12px;border:1px solid #338ced;border-radius:8px;display:grid;gap:10px}
#vcalbox[hidden],#vcres[hidden]{display:none}
.vcstep{font-size:15px}.vcstep b{color:#338ced}
.vj{display:grid;grid-template-columns:92px repeat(2,52px) 84px repeat(2,52px);gap:6px;align-items:center;font-size:13px;margin:3px 0}
.vj .us{text-align:center;font-variant-numeric:tabular-nums}
.vj button{padding:6px 0}
#vcres{margin-top:12px}
#ssvg{width:220px;max-width:100%;flex:0 0 auto}
#tsvg{width:220px;max-width:100%;flex:0 0 auto}
#hsvg{width:320px;max-width:100%;flex:0 0 auto}
#lsvg{width:320px;max-width:100%;flex:0 0 auto}
.tablewrap{overflow-x:auto;margin-top:10px}
.faults{display:flex;flex-wrap:wrap;gap:6px 14px;align-items:center;font-size:13px;margin-bottom:8px}
.faults label{display:inline-flex;flex-direction:row;align-items:center;gap:5px;color:var(--txt)}
.faults .flab{color:var(--mut);font-size:12px;min-width:64px}
.faults button{padding:4px 10px}
table.lat{border-collapse:collapse;width:100%;font-size:12px;font-variant-numeric:tabular-nums}
table.lat th{color:var(--mut);font-weight:500;text-align:right;padding:4px 6px;border-bottom:1px solid #2a2f3a}
table.lat td{text-align:right;padding:4px 6px;border-bottom:1px solid #1c2029}
table.lat th:first-child,table.lat td:first-child{text-align:left}
table.lat td.bad{color:#f2994a;text-align:left}
.tofgrid{display:grid;grid-template-columns:1fr 1fr;gap:10px}
.tofbox{border:1px solid #2a2f3a;border-radius:8px;padding:8px 10px;display:grid;gap:2px}
.tofbox.wide{grid-column:1 / span 2}
.tofbox span{font-size:12px;color:var(--mut)}.tofbox small{color:#5c6575}
.tofbox b{font-size:24px;font-weight:600;font-variant-numeric:tabular-nums}
.tofbox em{font-style:normal;font-size:12px;color:var(--mut)}
.tofz{display:flex;justify-content:space-between;align-items:center;margin-top:4px}.tofz small{color:var(--mut)}.tofz button{padding:4px 12px}.tofbox em.ok{color:#3ecf8e}.tofbox em.bad{color:#f2994a}
.sgrid{display:grid;grid-template-columns:auto 110px auto 90px;gap:4px 10px;font-size:13px;color:var(--mut)}
.sgrid b{color:var(--txt);font-weight:500;font-variant-numeric:tabular-nums;text-align:right}
.sgains{display:grid;grid-template-columns:repeat(3,1fr);gap:6px 10px}
.sgains input,.sgains select{width:100%;box-sizing:border-box}
.pill{font-size:12px;padding:3px 10px;border-radius:99px;border:1px solid #3a4456;color:var(--mut)}
.pill.on{border-color:#3ecf8e;color:#3ecf8e}.pill.warn{border-color:#f2994a;color:#f2994a}
#s_on{background:#3ecf8e;border-color:#3ecf8e;color:#0f1218;font-weight:600}
.tvrow{display:flex;justify-content:space-between;gap:8px;font-size:13px;flex-wrap:wrap}
.tvrow .val{font-variant-numeric:tabular-nums;color:var(--txt)}
#vsvg{touch-action:none;cursor:crosshair}
#vportbox summary{cursor:pointer;font-size:13px;color:var(--mut)}
.vp{display:grid;grid-template-columns:30px 64px 262px 78px 78px 130px max-content;gap:6px;align-items:center;font-size:13px;margin:6px 0}
.vp.head{color:var(--mut);font-size:12px;margin-bottom:0}
.vp input{width:100%;box-sizing:border-box}.vp .zero{display:flex;gap:3px;align-items:center}
.vp .zero input{width:66px}.vp .zero button{padding:4px 6px;min-width:0}
.vp .dir{font-size:12px;color:var(--mut)}.vp .btns{display:flex;gap:4px;flex-wrap:wrap}.vp .btns button{padding:4px 8px}
#vc_mark{background:#338ced;border-color:#338ced;color:#fff;font-weight:600;min-width:96px}
#vc_json{width:100%;box-sizing:border-box;font:12px ui-monospace,Menlo,Consolas,monospace;background:#0f1218;color:var(--txt);border:1px solid #3a4456;border-radius:6px;padding:8px}
.chartwrap svg{width:100%;height:auto;display:block}
.grid{stroke:var(--line);stroke-width:1}.ax{fill:var(--mut);font-size:11px}
.plan{fill:none;stroke:var(--mut);stroke-width:2;stroke-dasharray:6 5}
.cmd{fill:none;stroke:var(--acc);stroke-width:2;stroke-linejoin:round}
.xh{stroke:var(--mut);stroke-width:1}
.tip{position:absolute;top:4px;pointer-events:none;background:#0b0d11;border:1px solid var(--line);border-radius:6px;padding:4px 8px;font-size:12px;white-space:nowrap;display:none;font-variant-numeric:tabular-nums}
.legend{display:flex;gap:16px;font-size:12px;color:var(--mut);margin-top:8px}
.sw{display:inline-block;width:18px;height:0;border-top:2px solid var(--acc);vertical-align:middle;margin-right:6px}
.sw.dash{border-top:2px dashed var(--mut)}
.big{font-size:30px;font-variant-numeric:tabular-nums}.unit{color:var(--mut);font-size:15px}
.bar{height:10px;background:var(--line);border-radius:5px;overflow:hidden;margin-top:12px}
.bar>div{height:100%;width:0;background:var(--warn);transition:width .15s}
.scale{display:flex;justify-content:space-between;color:var(--mut);font-size:12px;margin-top:4px}
.tiles{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-top:14px}
.tile .v.low{color:var(--bad)}
.tile{background:#11141a;border-radius:8px;padding:8px 10px}
.tile .k{color:var(--mut);font-size:12px}.tile .v{font-size:18px;font-variant-numeric:tabular-nums}
button{font:inherit;border:1px solid var(--line);background:#222733;color:var(--txt);border-radius:8px;padding:10px 16px;cursor:pointer}
button:hover{border-color:var(--acc)}button:active{transform:translateY(1px)}
.row{display:flex;gap:8px;flex-wrap:wrap;align-items:center}
#stop{background:var(--bad);border-color:var(--bad);color:#fff;font-weight:700;font-size:22px;padding:20px;width:100%}
label{color:var(--mut);font-size:13px;display:flex;flex-direction:column;gap:3px}
input{font:inherit;background:#11141a;color:var(--txt);border:1px solid var(--line);border-radius:6px;padding:6px 8px}
input[type=number]{width:90px}input[type=range]{flex:1;min-width:160px;padding:0}
#holdv{font-variant-numeric:tabular-nums;min-width:70px}
#log{font:12px/1.55 ui-monospace,Menlo,Consolas,monospace;height:240px;overflow:auto;white-space:pre-wrap;color:var(--mut)}
#log .bad{color:var(--bad)}#log .ok{color:var(--ok)}#log .me{color:var(--acc)}
.note{color:var(--mut);font-size:12px}
@media(max-width:620px){.tiles{grid-template-columns:repeat(2,1fr)}}
</style></head><body><main>
<header><h1>EDF stand test</h1><a href="/plot" style="color:var(--acc);margin-left:auto;margin-right:12px">Plotter →</a><span id="link" class="pill">connecting…</span></header>

<section class="card">
 <div class="hero">
  <div id="state" class="state s-OFF">—</div>
  <div><span id="us" class="big">—</span> <span class="unit">µs</span></div>
  <div><span id="pct" class="big">—</span> <span class="unit">% @50 Hz</span></div>
 </div>
 <div class="bar"><div id="bar"></div></div>
 <div class="scale"><span>5 %</span><span>7.5 %</span><span>10 %</span></div>
 <div class="tiles">
  <div class="tile"><div class="k">Step</div><div id="step" class="v">—</div></div>
  <div class="tile"><div class="k">Pack</div><div id="vb" class="v">—</div></div>
  <div class="tile"><div class="k">Arm switch</div><div id="arm" class="v">—</div></div>
  <div class="tile"><div class="k">True duty</div><div id="duty" class="v">—</div></div>
  <div class="tile"><div class="k">MKR 5 V (min)</div><div id="m5" class="v">—</div></div>
  <div class="tile"><div class="k">XIAO 5 V (min)</div><div id="x5" class="v">—</div></div>
 </div>
</section>

<section class="card">
 <div id="ovr" class="ovr" hidden></div>
 <button id="stop" title="Space or Esc">STOP &nbsp;(Space / Esc)</button>
 <div class="row" style="margin-top:10px">
  <button data-c="on">ON (1000 µs, ESC arms)</button>
  <button data-c="sweep">Start sweep</button>
  <button data-c="off">OFF (no pulses)</button>
  <button data-c="status">Status</button>
  <button id="csv" title="Everything this page has received: status, steps, profile, IMU, Z-hold, vanes, stabilizer, 5 V, events and commands">Download log (CSV, all data)</button>
  <button id="rawlog" title="The same log as raw lines with a timestamp: the exact text the boards sent">Raw lines</button>
  <button id="clrlog">Clear log</button>
 </div>
 <p class="note">STOP drops to 1000 µs (motor stopped, ESC still armed). OFF stops the pulses.
 Closing or reloading this tab, or losing Wi-Fi, stops the motor; switching to another tab does not. A sweep ends by itself; a Hold runs until STOP.
 Always have a way to cut motor power by hand.</p>
</section>

<section class="card">
 <h2>Vanes / servo test</h2>
 <div class="vanewrap">
  <svg id="vsvg" viewBox="-66 -62 432 424" role="img" aria-label="Vanes seen from above, looking down from the nose: V1 right (+x), V2 top (+y), V3 left, V4 bottom, with each vane's deflection"></svg>
  <div class="vctl">
   <div class="row">
    <button id="v_on">Vanes on</button><button id="v_off">Vanes off</button>
    <label>Rate <select id="v_hz"><option>50</option><option>330</option></select> Hz</label>
   </div>
   <div class="tvrow">
    <span><b>Thrust point</b>: drag the dot in the duct</span>
    <span class="val" id="tv_read">—</span>
   </div>
   <div class="vs"><span class="lab">Roll trim</span><input id="tv_roll" type="range" min="-22" max="22" step="0.5" value="0"><span class="val" id="tv_rollv">0.0°</span></div>
   <div class="row">
    <label style="flex-direction:row;gap:6px;align-items:center"><input type="checkbox" id="tv_spring">spring back to centre on release</label>
    <button id="tv_zero">Centre</button>
   </div>
   <div id="vsliders"></div>
   <div class="row">
    <button id="v_zero">All neutral</button>
    <button id="v_sweep">Sweep test</button>
    <button id="v_steps">Step test</button>
    <label>Amplitude <input id="v_amp" type="number" min="1" max="22" step="1" value="22" style="width:60px"> °</label>
   </div>
   <p class="note" id="vstat">vanes off</p>
   <div class="row"><button id="vc_start">Calibrate servos (0 / +45 / −45)</button></div>
  </div>
 </div>
 <details id="vportbox" style="margin-top:12px">
    <summary>Servo setup: pins, direction, zero, ±45° pulses</summary>
    <div id="vports"></div>
    <div class="row">
     <button id="vs_read">Read from MKR</button>
     <button id="vs_line">Make calibration line</button>
     <label>Vane limit °<input id="vs_lim" type="number" min="1" max="45" step="1" value="22" style="width:60px"></label>
     <label>Slew °/s<input id="vs_slew" type="number" min="10" max="2000" step="50" value="1000" style="width:70px"></label>
     <button id="vs_apply">Apply limit/slew</button>
    </div>
    <p class="note"><b>Test +10</b> moves that vane to +10°: looking from above, its trailing edge must turn counter-clockwise.
    If it turns clockwise, press <b>Invert</b> (swaps its +45/−45 pulses). Zero nudges move the whole vane (all three pulses
    together); type in the +45/−45 boxes to change one end. Picking a pin another vane uses swaps the two; the calibration
    stays with the vane. Wiggle: ±10° three times, to find a vane. Everything applies at once and lasts until reset;
    <b>Make calibration line</b> gives the line to paste for a reflash.</p>
   </details>
 <div id="vcalbox" hidden>
  <div class="vcstep" id="vc_banner">—</div>
  <div id="vc_jog"></div>
  <div class="row">
   <button id="vc_mark" class="primary">Mark</button>
   <button id="vc_back">Back</button>
   <button id="vc_cancel">Cancel</button>
  </div>
 </div>
 <div id="vcres" hidden>
  <p class="note" id="vc_res_head">Calibration result: applied now until the MKR resets. Copy it and send it to get the constants reflashed.</p>
  <textarea id="vc_json" rows="3" readonly spellcheck="false"></textarea>
  <div class="row"><button id="vc_copy">Copy</button><span class="note" id="vc_copied"></span></div>
 </div>
 <p class="note">Servo power comes from the separate 6 V UBEC: switch it on first. Direct drive: vane angle = servo angle.
 <b>+</b> turns a vane's trailing edge counter-clockwise seen from the nose (the shaded side in the drawing).
 Sweep: each vane ±amplitude in turn (3 s each), all together, then V1/V3 and V2/V4 opposed (19 s).
 Step test (B3): 0, ±10°, ±amplitude, 1 s each, vane by vane (24 s).</p>
</section>

<section class="card">
 <h2>Height sensors (2 × VL53L0X on the base)</h2>
 <div class="vanewrap">
  <svg id="tsvg" viewBox="0 0 220 240" role="img" aria-label="Side view: the base above the ground with both sensor beams"></svg>
  <div class="vctl">
   <div class="tofgrid">
    <div class="tofbox"><span>ToF 1 <small>(XSHUT D7, 0x30)</small></span><b id="tof1">—</b><em id="tof1s">no data</em>
      <div class="tofz"><small id="tof1z">zero —</small><button id="tofz1">Zero</button></div></div>
    <div class="tofbox"><span>ToF 2 <small>(no XSHUT, 0x32)</small></span><b id="tof2">—</b><em id="tof2s">no data</em>
      <div class="tofz"><small id="tof2z">zero —</small><button id="tofz2">Zero</button></div></div>
    <div class="tofbox wide"><span>Height (filtered)</span><b id="tofh">—</b><em id="tofhs">raw —</em></div>
   </div>
   <div class="row">
    <button id="tof_zb">Zero both</button><button id="tof_zc">Clear zeros</button>
    <button id="tof_init">Re-init sensors</button>
    <label style="flex-direction:row;align-items:center;gap:6px">Budget <select id="tof_ms"><option>20</option><option selected>33</option><option>50</option><option>100</option><option>200</option></select> ms</label>
    <label style="flex-direction:row;align-items:center;gap:6px">Offset <input id="tof_off" type="number" step="1" value="0" style="width:70px"> mm</label>
    <label style="flex-direction:row;align-items:center;gap:6px">Smoothing <select id="tof_a"><option value="1">off</option><option value="0.6">light</option><option value="0.35" selected>normal</option><option value="0.15">heavy</option></select></label>
    <button id="tof_apply">Apply</button>
   </div>
   <p class="note"><b>Zero</b>: with the vehicle standing on the ground, press Zero for each sensor (or Zero both): that sensor's
   reading there becomes its 0 (averaged over half a second), so both read height above the ground even if they sit at
   different heights. Zeros last until reset.
   Filtered height: spikes rejected, then smoothed with a position + speed tracker (normal: about 4 mm noise,
   ~12 mm behind when climbing at 0.3 m/s; heavy is smoother but lags more). Raw = plain mean, no filter.
   Both sensors look down from the base. Height = mean of the sensors reading OK, minus the offset
   (distance from the sensors down to the feet, so it reads 0 on the ground), times cos(tilt) while the stabilizer is on.
   Range about 30–1200 mm (VL53L0X default mode). A longer budget is steadier but slower; it applies on Re-init.
   Status: ok, no target (out of range), error, stale (no new reading), absent.</p>
  </div>
 </div>
</section>

<section class="card">
 <h2>Height hold on the ToF sensors (throttle)</h2>
 <div class="vanewrap">
  <svg id="hsvg" viewBox="0 0 320 160" role="img" aria-label="Height and target over the last 20 seconds"></svg>
  <div class="vctl">
   <div class="sgrid">
    <span>Phase</span><b id="h_ph">—</b><span>Throttle</span><b id="h_u">—</b>
    <span>Height</span><b id="h_h">—</b><span>Hover</span><b id="h_ff">—</b>
    <span>Target</span><b id="h_t">—</b><span>P / I / D</span><b id="h_pid">—</b>
   </div>
   <div class="row">
    <label style="flex-direction:row;align-items:center;gap:6px">Target <input id="h_tgt" type="number" min="30" max="1100" step="10" value="250" style="width:76px"> mm</label>
    <button id="h_go" class="primary">Start hold</button><button id="h_set">Set target</button><button id="h_land">Land</button>
   </div>
   <div class="sgains">
    <label>kp (µs/mm)<input id="h_kp" type="number" step="0.01" value="0.20"></label>
    <label>ki (µs/mm·s)<input id="h_ki" type="number" step="0.01" value="0.10"></label>
    <label>kd (µs per mm/s)<input id="h_kd" type="number" step="0.01" value="0.15"></label>
    <label>Throttle min µs<input id="h_min" type="number" step="10" value="1100"></label>
    <label>Throttle max µs<input id="h_max" type="number" step="10" value="1800"></label>
    <label>Ceiling mm<input id="h_ceil" type="number" step="10" value="800"></label>
   </div>
   <div class="row"><button id="h_apply">Apply settings</button></div>
  </div>
 </div>
 <p class="note">Zero the sensors first, on the ground. <b>Start hold</b>: the throttle ramps up until the ToF sees it lift off,
 takes that throttle as hover, then climbs to the target at 150 mm/s and holds it. Throttle = hover + gain × (kp·error + ki·∫error − kd·speed),
 always clamped between <b>Throttle min</b> and <b>max</b>; the gain follows the hover it found. <b>Land</b> brings it down at
 100 mm/s and cuts to idle on the ground. Lost sensors for 0.3 s: sinks slowly; 1.5 s: abort. Above the ceiling: pulled down.
 STOP always works. Defaults held ±10 mm in simulation for thrust 0.75–1.4× the model.</p>
</section>

<section class="card">
 <h2>Fin latency test (bench, BNO055 @0x29 on a vane)</h2>
 <div class="vanewrap">
  <svg id="lsvg" viewBox="0 0 320 170" role="img" aria-label="Last step: commanded and measured vane angle"></svg>
  <div class="vctl">
   <div class="row">
    <label style="flex-direction:row;align-items:center;gap:6px">Vane <select id="l_v"><option>1</option><option>2</option><option>3</option><option>4</option></select></label>
    <label style="flex-direction:row;align-items:center;gap:6px">Step <input id="l_s" type="number" min="1" max="22" step="1" value="10" style="width:60px"> °</label>
    <label style="flex-direction:row;align-items:center;gap:6px">Repeats <input id="l_r" type="number" min="1" max="5" step="1" value="3" style="width:56px"></label>
    <button id="l_go" class="primary">Run</button><button id="l_stop">Stop</button><button id="l_init">Re-detect fin IMU</button>
   </div>
   <div id="l_sum" class="note">no results yet</div>
  </div>
 </div>
 <div class="tablewrap"><table class="lat"><thead><tr><th>Step</th><th>Frame wait</th><th>Dead time</th><th>Servo dead</th><th>t50</th><th>t90</th><th>Settle</th><th>Peak</th><th>Moved</th><th></th></tr></thead><tbody id="l_tb"></tbody></table></div>
 <p class="note">Temporary bench test. Tape a BNO055 with its ADR pin high (0x29) to the vane under test, power up, then pick that vane and Run.
 Each step: 100 ms still, the new pulse is written (it starts at the next servo frame: <b>frame wait</b>), then the fin gyro is read at ~1.3 kHz for 400 ms.
 <b>Dead time</b> = command → fin starts moving; <b>servo dead</b> = new pulse → moving (the servo itself). t50/t90 = half / 90 % of the way, settle = within 5 %.
 <b>Moved</b> vs commanded checks the calibration. The vane speed limit is bypassed. 0x29 is also the ToF sensors' start-up address: they stay off while the fin IMU is fitted
 (and unplug the ToF without an XSHUT wire). Faster servo frames: vanehz 330 (rate selector in the vanes card).</p>
</section>

<!-- TORQUE-PANEL-BEGIN -->
<section class="card" id="torque_panel">
 <h2>Torque controller · physics / lookup</h2>
 <p class="note">x/y angle PD and z spin damping, in SI units. Uses your existing mount transform, calibrated servo centers and port map. Motor control remains in the main panel. Apply settings only with the motor stopped.</p>
 <div class="row"><label>Conversion <select id="tc_method"><option value="physics">Physics</option><option value="lookup">Lookup</option></select></label>
 <button id="tc_read">Read settings</button><button id="tc_apply">Apply values</button><button id="tc_zero">Zero gyro (fan OFF)</button></div>
 <div class="row"><button id="tc_preview">Preview corrections (neutral outputs)</button><button id="tc_live">Enable stand output</button><button id="tc_off">Stabilizer off</button><button id="tc_legacy">Use legacy</button></div>
 <p class="note" id="tc_state">Read settings to connect. New modes start in preview. Example force tables cannot drive live output until a complete table is supplied.</p>
 <div class="sgains" id="tc_fields"></div>
 <div class="row"><label>ωn rad/s <input id="tc_wn" type="number" value="3" step="0.1" min="0.2" max="10" style="width:65px"></label>
 <label>ζ <input id="tc_zeta" type="number" value="1" step="0.05" min="0.1" max="3" style="width:65px"></label>
 <label>Ix kg·m² <input id="tc_ix" type="number" value="0.0247" step="0.0001" style="width:90px"></label>
 <label>Iy <input id="tc_iy" type="number" value="0.0247" step="0.0001" style="width:90px"></label><button id="tc_calc">Calculate starting x/y gains</button></div>
 <div class="row"><button id="tc_save">Export tuning JSON</button><label>Import tuning <input id="tc_file" type="file" accept=".json"></label></div>
 <p class="note" id="tc_values">Torque/force telemetry appears while the new controller is on. /plot lists torque/* signals.</p>
 <table style="width:100%;font-variant-numeric:tabular-nums"><thead><tr><th>Vane</th><th>Requested force N</th><th>Target vane °</th><th>PWM command μs</th></tr></thead><tbody id="tc_vanes"></tbody></table>
 <details><summary>Measured force table (optional; lookup live mode)</summary>
  <p class="note">Paste one grid shared by all vanes, or four grids. Each must have exactly 7 angles (including zero) × 3 positive thrust levels. Keys: angle_deg, thrust_N, force_N (three rows). Angles are force-positive: with tforce=−1, negate mechanical vane angles. Use signed tangential vehicle forces and only the pre-stall branch. The factory table is synthetic and preview-only.</p>
  <textarea id="tc_table" rows="7" style="width:100%;font-family:monospace" placeholder='{"angle_deg":[-15,-10,-5,0,5,10,15],"thrust_N":[...],"force_N":[[...],[...],[...]]}'></textarea>
  <button id="tc_upload">Upload complete force table</button>
 </details>
</section>
<!-- TORQUE-PANEL-END -->

<section class="card">
 <h2>Stabilizer (gyro → vanes)</h2>
 <div class="vanewrap">
  <svg id="ssvg" viewBox="0 0 220 220" role="img" aria-label="Lean indicator: where the nose leans and where the vanes push"></svg>
  <div class="vctl">
   <div class="row">
    <button id="s_on" class="primary">Stabilize</button><button id="s_off">Off</button>
    <button id="s_level" title="Take the current attitude as upright (within 15°)">Level here</button>
    <span class="pill" id="s_state">off</span>
   </div>
   <div class="sgrid">
    <span>Tilt about x</span><b id="s_tx">—</b><span>Rate x</span><b id="s_wx">—</b>
    <span>Tilt about y</span><b id="s_ty">—</b><span>Rate y</span><b id="s_wy">—</b>
    <span>Roll</span><b id="s_rl">—</b><span>Rate z</span><b id="s_wz">—</b>
    <span>Side force</span><b id="s_f">—</b><span>Roll cmd</span><b id="s_r">—</b>
    <span>Gain ×</span><b id="s_gs">—</b><span></span><b></b>
   </div>
   <div class="sgains">
    <label>Tilt kp<input id="g_kp" type="number" step="0.05" value="0.4"></label>
    <label>kd<input id="g_kd" type="number" step="0.01" value="0.20"></label>
    <label>ki<input id="g_ki" type="number" step="0.05" value="0"></label>
    <label>Roll kp<input id="g_rkp" type="number" step="0.01" value="0.15"></label>
    <label>kd<input id="g_rkd" type="number" step="0.005" value="0.02"></label>
    <label>ki<input id="g_rki" type="number" step="0.05" value="0"></label>
    <label>Tilt sign<select id="g_sign"><option>1</option><option>-1</option></select></label>
    <label>Roll sign<select id="g_rsign"><option>1</option><option>-1</option></select></label>
    <label>Deck yaw °<input id="g_yaw" type="number" step="5" value="-30"></label>
   </div>
   <div class="row"><button id="g_apply">Apply gains</button><span class="note">units: vane ° per °, per °/s, per °·s</span></div>
   <div class="row">
    <button id="st_go">Bank test</button><button id="st_stop">Stop test</button>
    <label>Lean °<input id="st_amp" type="number" min="1" max="15" step="1" value="5" style="width:56px"></label>
    <label>Roll °<input id="st_roll" type="number" min="0" max="90" step="5" value="20" style="width:56px"></label>
    <span class="note" id="st_info"></span>
   </div>
  </div>
 </div>
 <p class="note"><b>Check before thrust</b> (motor off, servo power on): press Stabilize with the vehicle upright, then lean it by hand.
 The <b style="color:#3ecf8e">green arrow</b> (where the vanes push the tail) must point the same way the <b style="color:#f2c94c">yellow dot</b> (where the nose leans) moves.
 If it points the opposite way, the deck yaw or mount is wrong: check the 3D view's V1. Twist it counter-clockwise (seen from the nose): all four vanes should go +.
 First thrust: low throttle, tethered. If it wobbles faster and faster, Off and flip the tilt sign; if it buzzes, halve kp and kd.
 Gains scale with thrust (up to ×1.5 at low thrust). Beyond 40° the vanes go neutral. The thrust point adds on top as trim.<br>
 <b>Bank test</b> (needs Stabilize on, motor at a steady hold): the target (white ring) leans to V1, V2, V3, V4 for 2 s each with
 upright in between, circles twice (8 s), then rolls and comes back. 34 s. The yellow dot should follow the ring.
 Start with lean 5°, roll 20°. Stop test or STOP ends it.</p>
</section>

<section class="card">
 <h2>Height hold on the rail (throttle only)</h2>
 <div class="row">
  <label>Target mm<input id="z_tgt" type="number" min="30" max="400" step="10" value="150"></label>
  <label>Hold s<input id="z_hold" type="number" min="0.2" max="10" step="0.5" value="2"></label>
  <label>Ceiling mm<input id="z_ceil" type="number" min="50" max="450" step="10" value="400"></label>
  <button id="z_apply">Apply</button>
  <button id="z_run">Run Z-hold</button>
  <button id="z_land">Land</button>
  <span id="zstat" class="note">idle</span>
 </div>
 <p class="note">Sequence: spin up, calibrate on the floor (about 6 s, it doesn't move), creep up to liftoff, climb, hold, descend, sink until the landing bump.
 <b>Land</b> brings it down under control; <b>STOP</b> cuts the fan and drops it onto the rail.
 Height comes from the accelerometer alone and drifts: watch the plotter, and read the drift reported at touchdown.</p>
</section>

<section class="card">
 <h2>Simulated drop-and-catch profile</h2>
 <div class="row">
  <label>Scale (cap)<input id="p_scale" type="number" min="0.05" max="1" step="0.05" value="0.5"></label>
  <label>Slew /s<input id="p_slew" type="number" min="0.2" max="20" step="0.1" value="2"></label>
  <button id="p_apply">Apply</button>
  <button id="p_run">Run profile</button>
  <button id="p_csv">Download profile CSV</button>
  <span id="pstat" class="note">idle</span>
 </div>
 <div class="legend"><span><span class="sw dash"></span>Planned × scale</span><span><span class="sw"></span>Command sent</span></div>
 <div class="chartwrap" id="pwrap"><svg id="pchart" viewBox="0 0 800 220" role="img" aria-label="Thrust fraction against time"></svg><div class="tip" id="ptip"></div></div>
 <div id="tcard" style="display:none">
  <div class="legend"><span><span class="sw"></span>Measured thrust (g, load cell)</span></div>
  <div class="chartwrap" id="twrap"><svg id="tchart" viewBox="0 0 800 180" role="img" aria-label="Measured thrust against time"></svg><div class="tip" id="ttip"></div></div>
 </div>
 <p class="note">Thrust fraction 0–1 against time (s). Assumed linear model: pulse = 1000 + 1000 × fraction µs.
 Starts with a 3 s countdown at 1000 µs. STOP aborts at any time. Raise the scale a step at a time.</p>
</section>

<section class="card">
 <h2>Hold one level</h2>
 <div class="row">
  <input id="hold" type="range" min="5" max="10" step="0.1" value="5.5">
  <span id="holdv">5.5 %</span>
  <button id="holdb">Hold</button>
 </div>
</section>

<section class="card">
 <h2>Sweep settings</h2>
 <div class="row">
  <label>Start %<input id="c_start" type="number" min="5" max="10" step="0.05" value="5"></label>
  <label>End %<input id="c_end" type="number" min="5" max="10" step="0.05" value="10"></label>
  <label>Step %<input id="c_step" type="number" min="0.05" max="5" step="0.05" value="0.5"></label>
  <label>Hold ms<input id="c_hold" type="number" min="100" max="60000" step="100" value="1000"></label>
  <label>Step down<input id="c_down" type="checkbox" style="width:20px;height:20px"></label>
  <button id="apply">Apply</button>
 </div>
 <p class="note">Only accepted while IDLE or OFF. The MKR echoes the result in the log.</p>
</section>

<section class="card">
 <h2>Log</h2>
 <div class="faults">
  <span class="flab">Warnings</span>
  <label><input type="checkbox" data-f="v5dip">5 V dips (MKR)</label>
  <label><input type="checkbox" data-f="xdip">5 V dips (XIAO)</label>
  <label><input type="checkbox" data-f="imu" checked>IMU lost</label>
  <label><input type="checkbox" data-f="stab" checked>stabilizer tilt</label>
  <label><input type="checkbox" data-f="thold" checked>height-hold ceiling</label>
  <label><input type="checkbox" data-f="tof" checked>ToF notes</label>
  <button id="clrview">Clear view</button>
 </div>
 <div class="faults">
  <span class="flab">Aborts</span>
  <label title="Stops the motor if the panel / Wi-Fi goes quiet for 1 s"><input type="checkbox" data-f="link">link timeout</label>
  <label title="Refuses to start / stops below the low-pack limit: needs a working pack reading"><input type="checkbox" data-f="lv">low pack</label>
  <span class="note" id="fstate"></span>
 </div>
 <p class="note">Command <b>override tilt</b> (or lv, arm, imu, model, late; several at once is fine): the next run, or the one going now, ignores
 just those faults, once. STOP, OFF, losing Wi-Fi and closing this page always stop the motor. <b>override off</b> cancels it.</p>
 <div id="log"></div>
 <div class="row" style="margin-top:8px">
  <input id="raw" placeholder="raw command, e.g. override tilt" style="flex:1">
  <button id="rawb">Send</button>
 </div>
</section>
</main>
<script>
const $ = id => document.getElementById(id);
const sleep = ms => new Promise(r => setTimeout(r, ms));
// ---- fault / warning switches: unticked = `fault off <name>`; warnings remembered in this browser ----
const FAULT_MSGS = ['v5dip', 'xdip', 'imu', 'stab', 'thold', 'tof'];
const FAULT_RX = {v5dip: /5V DIP MKR/, xdip: /5V DIP XIAO/, imu: /IMU lost/, stab: /STAB (past stilt|back in range)/,
                  thold: /THOLD above the ceiling/, tof: /^# ?TOF (two sensors|a third)/};
function faultHidden(txt) {               // switched-off categories stay out of the log view (the CSV log keeps them)
  for (const n of FAULT_MSGS) {
    const el = document.querySelector(`.faults input[data-f="${n}"]`);
    if (el && !el.checked && FAULT_RX[n].test(txt)) return true;
  }
  return false;
}
// 5 V dips are off until ticked: no 5 V dividers fitted yet (new key, so an older saved list can't turn them on)
const DIPS = ['v5dip', 'xdip'];
function faultsSaved() {
  try {
    const v = localStorage.getItem('faultsOff2');
    return v ? JSON.parse(v) : [...new Set([...DIPS, ...JSON.parse(localStorage.getItem('faultsOff') || '[]')])];
  } catch (e) { return DIPS; }
}
function checkOn(n) { return document.querySelector(`.faults input[data-f="${n}"]`).checked; }
function faultsSave() {
  const off = FAULT_MSGS.filter(n => !document.querySelector(`.faults input[data-f="${n}"]`).checked);
  try { localStorage.setItem('faultsOff2', JSON.stringify(off)); } catch (e) { /* storage blocked: fine */ }
}
function overrideEvent(txt) {              // "# OVERRIDE armed|ACTIVE|off ..." (`override`: the named faults are ignored for one run)
  const m = txt.match(/^# OVERRIDE (armed|ACTIVE|off):?([^;]*)/), el = $('ovr');
  if (/^# BOOT/.test(txt)) { el.hidden = true; return; }
  if (!m) return;
  el.hidden = m[1] === 'off';
  el.textContent = m[1] === 'armed' ? `OVERRIDE ARMED for the next run. Ignored faults:${m[2]}`
                                    : `OVERRIDE ACTIVE for this run. Ignored faults:${m[2]}`;
}
function faultEvent(txt) {                 // "# FAULTS v5dip on, imu OFF, ... link on (hb 1000 ms), lv OFF (0 mV)"
  const m = txt.match(/FAULTS (.*)/); if (!m) return;
  for (const part of m[1].split(',')) {
    const q = part.trim().match(/^(\w+) (on|OFF)/); if (!q) continue;
    if (q[1] !== 'link' && q[1] !== 'lv') continue;   // warnings follow this browser's choice (replayed history may be old)
    const el = document.querySelector(`.faults input[data-f="${q[1]}"]`); if (el) el.checked = q[2] === 'on';
  }
  $('fstate').textContent = /link on/.test(txt) ? '' : 'link timeout off: a dead radio cable will not stop the motor';
}
{
  document.querySelectorAll('.faults input[data-f]').forEach(el => el.addEventListener('change', () => {
    const n = el.dataset.f;
    if ((n === 'link' || n === 'lv') && el.checked &&
        !confirm(n === 'link' ? 'Link timeout on: the motor stops if this page or Wi-Fi goes quiet for 1 s. Turn on?'
                              : 'Low-pack check on: with a wrong pack reading every start will be refused. Turn on?')) { el.checked = false; return; }
    send(`fault ${el.checked ? 'on' : 'off'} ${n}`);
    if (FAULT_MSGS.includes(n)) faultsSave();
  }));
  $('clrview').onclick = () => { $('log').innerHTML = ''; };
  // hide what is already on screen for a category when it's switched off
  document.querySelectorAll('.faults input[data-f]').forEach(el => el.addEventListener('change', () => {
    if (el.checked || !FAULT_RX[el.dataset.f]) return;
    [...$('log').children].forEach(d => { if (FAULT_RX[el.dataset.f].test('# ' + d.textContent.replace(/^\S+\s+/, ''))) d.remove(); });
  }));
  // re-apply the warnings switched off earlier (the boards forget on reset)
  const saved = faultsSaved();
  FAULT_MSGS.forEach(n => { document.querySelector(`.faults input[data-f="${n}"]`).checked = !saved.includes(n); });
  setTimeout(syncFaults, 1800);
}
async function syncFaults() {              // tell the boards this browser's choices, then read theirs
    const off = faultsSaved();
    for (const n of off) { await send('fault off ' + n); await sleep(120); }
    for (const n of DIPS) if (!off.includes(n)) { await send('fault on ' + n); await sleep(120); }   // off by default on the boards
    send('fault');
}
let resyncT = null;
function resync() {                        // a board restarted: it forgot everything, so stop showing the old settings
  clearTimeout(resyncT);
  resyncT = setTimeout(async () => { await syncFaults(); await send('vcal'); await send('torque status'); }, 1500);
}

let since = 0, lastOk = 0, mkrAge = -1, running = false, autoStop = false;
let lastMkrMs = -1, lastXup = -1, lastT = null;
const fmtV = (mv, mn) => (mv / 1000).toFixed(2) + ' (' + (mn / 1000).toFixed(2) + ')';

async function send(c) {
  try {
    const r = await fetch('/api/cmd?c=' + encodeURIComponent(c), {cache: 'no-store'});
    if (!r.ok) log('not sent (60 characters at most): ' + c, 'bad');
  }
  catch (e) { log('send failed: ' + c, 'bad'); }
}
let stops = 0;                             // STOP drops whatever is still queued
async function seq(list) { const n = stops; for (const c of list) { if (n !== stops) return; await send(c); await sleep(150); } }

function log(s, cls) {
  const d = document.createElement('div');
  d.textContent = new Date().toLocaleTimeString() + '  ' + s;
  if (cls) d.className = cls;
  const L = $('log'); L.prepend(d);
  while (L.childNodes.length > 400) L.lastChild.remove();
}
function fmtEvent(s) {
  if (s.startsWith('S,')) { const p = s.split(','); return 'step ' + p[2] + '/' + p[3] + '  ' + p[4] + ' µs  (' + p[5] + ' %)'; }
  return s.replace(/^# ?/, '');
}
function evClass(s) {
  if (/ABORT|ERR|lost|DIP|OVERRIDE (armed|ACTIVE|ignored|can.t)/.test(s)) return 'bad';
  if (/DONE|START|^# ON|BOOT/.test(s)) return 'ok';
  if (s.startsWith('>')) return 'me';
  return '';
}

function show(j) {
  mkrAge = j.tage;
  if (j.t) rec(j.t, 'poll');
  // the XIAO repeats the last vane line for ever: only take it while it is as new as the status line
  const vAge = (j.t || '').split(',')[1] - (j.v || '').split(',')[1];
  if (j.v && Date.now() - vstate.t > 300 && mkrAge >= 0 && mkrAge < 1500 && vAge > -400 && vAge < 400) onVane(j.v);
  autoStop = !!j.ps;
  if (j.xup !== undefined) {
    if (lastXup >= 0 && j.xup < lastXup) { log('XIAO restarted, reset=' + j.xrst, 'bad'); resync(); }
    lastXup = j.xup;
    $('x5').textContent = !checkOn('xdip') ? 'check off' : j.x5 > 1000 ? fmtV(j.x5, j.x5min) : 'no sense';
    $('x5').className = 'v' + (checkOn('xdip') && j.x5 > 1000 && j.x5min < 4500 ? ' low' : '');
  }
  const p = (j.t || '').split(',');
  let m5 = '', m5min = '';
  if (p.length >= 11) {
    m5 = +p[9]; m5min = j.m5min ? Math.min(j.m5min, +p[10]) : +p[10];
    $('m5').textContent = !checkOn('v5dip') ? 'check off' : m5 > 1000 ? fmtV(m5, m5min) : 'no sense';
    $('m5').className = 'v' + (checkOn('v5dip') && m5 > 1000 && m5min < 4500 ? ' low' : '');
  }
  if (p.length >= 9) {
    const ms = +p[1];
    if (lastMkrMs >= 0 && ms + 500 < lastMkrMs) { log('MKR restarted (see its BOOT line for the reason)', 'bad'); resync(); }
    lastMkrMs = ms;
  }
  if (p.length < 9) return;
  const st = p[2], step = p[3], n = +p[4], us = +p[5], duty = p[6], mv = +p[7], arm = p[8];
  $('state').textContent = st; $('state').className = 'state s-' + st;
  $('us').textContent = us; $('pct').textContent = (us / 200).toFixed(2);
  $('bar').style.width = Math.max(0, Math.min(100, (us - 1000) / 10)) + '%';
  $('step').textContent = n > 0 ? step + ' / ' + n : '—';
  $('vb').textContent = !checkOn('lv') ? 'check off' : mv > 5000 ? (mv / 1000).toFixed(2) + ' V' : 'no sense';
  $('arm').textContent = arm === '1' ? 'ON' : 'OFF';
  $('duty').textContent = duty + ' %';
  running = (st === 'SWEEP' || st === 'HOLD' || st === 'PROFILE' || st === 'ZHOLD' || st === 'THOLD');
}

function linkPill() {
  const el = $('link');
  if (Date.now() - lastOk > 1500) { el.textContent = 'XIAO not reachable'; el.className = 'pill bad'; }
  else if (mkrAge < 0 || mkrAge > 1500) { el.textContent = 'XIAO ok · MKR silent'; el.className = 'pill warn'; }
  else { el.textContent = 'MKR live'; el.className = 'pill ok'; return; }
  $('state').textContent = 'NO DATA'; $('state').className = 'state s-OFF';   // the numbers below are the last ones received
}

async function poll() {
  const ctl = new AbortController();
  const to = setTimeout(() => ctl.abort(), 700);
  try {
    const r = await fetch('/api/status?since=' + since, {cache: 'no-store', signal: ctl.signal});
    const j = await r.json();
    lastOk = Date.now();
    if (j.next - 1 < since) since = 0;          // XIAO rebooted: ids restarted
    let dirty = false;
    for (const [id, txt] of j.ev) {
      since = Math.max(since, id);
      rec(txt, 'poll');
      if (txt.startsWith('P,')) { profSample(txt); dirty = true; continue; }
      profEvent(txt);
      vcalEvent(txt);
      latEvent(txt);
      faultEvent(txt);
      overrideEvent(txt);
      if (!faultHidden(txt)) log(fmtEvent(txt), evClass(txt));
    }
    if (dirty) drawProfile();
    show(j);
  } catch (e) { /* shown by the pill */ }
  finally { clearTimeout(to); linkPill(); }
}
(async function loop() { for (;;) { await poll(); await sleep(200); } })();

// ---- profile chart ----
const PROF = [[0,.12],[1.2,.20],[1.6,.50],[2.0,.80],[2.5,.97],[3.5,.97],[4.5,.75],[5.0,.62],
              [6.0,.55],[7.5,.52],[8.0,.56],[8.5,.50],[9.5,.50],[10.3,.48],[10.6,0]];  // keep in step with the MKR table
const T_END = 11.1, CW = 800, CL = 44, CR = 12, CT = 10;
let prof = [], profScale = 0.5;
function profAt(t) {
  if (t <= PROF[0][0]) return PROF[0][1];
  for (let i = 1; i < PROF.length; i++)
    if (t <= PROF[i][0]) { const a = (t - PROF[i-1][0]) / (PROF[i][0] - PROF[i-1][0]); return PROF[i-1][1] + a * (PROF[i][1] - PROF[i-1][1]); }
  return 0;
}
const px = t => CL + (CW - CL - CR) * t / T_END;
function axes(H, B, max, ticks, fmt) {
  const py = v => CT + (H - CT - B) * (1 - v / max);
  let g = '';
  for (const v of ticks) g += `<line class="grid" x1="${CL}" x2="${CW-CR}" y1="${py(v)}" y2="${py(v)}"/><text class="ax" x="${CL-6}" y="${py(v)+4}" text-anchor="end">${fmt(v)}</text>`;
  for (let t = 0; t <= 11; t++) g += `<text class="ax" x="${px(t)}" y="${H-8}" text-anchor="middle">${t}${t === 11 ? ' s' : ''}</text>`;
  return [g, py];
}
const pathOf = (pts) => pts.map((p, i) => (i ? 'L' : 'M') + p[0].toFixed(1) + ' ' + p[1].toFixed(1)).join('');
function drawProfile() {
  let [g, py] = axes(220, 28, 1, [0, .25, .5, .75, 1], v => v);
  const plan = []; for (let t = 0; t <= T_END + 1e-6; t += 0.05) plan.push([px(t), py(profScale * profAt(t))]);
  g += `<path class="plan" d="${pathOf(plan)}"/>`;
  if (prof.length) g += `<path class="cmd" d="${pathOf(prof.map(r => [px(r.t), py(r.cmd)]))}"/>`;
  g += `<line id="pxh" class="xh" x1="-9" x2="-9" y1="${CT}" y2="192"/>`;
  $('pchart').innerHTML = g;
  const th = prof.filter(r => r.g !== null);
  $('tcard').style.display = th.length ? '' : 'none';
  if (th.length) {
    const mx = Math.max(100, ...th.map(r => r.g)) * 1.1;
    const step = Math.pow(10, Math.floor(Math.log10(mx / 4)));
    const tk = []; for (let v = 0; v <= mx; v += step * Math.ceil(mx / 4 / step)) tk.push(v);
    let [g2, py2] = axes(180, 28, mx, tk, v => Math.round(v));
    g2 += `<path class="cmd" d="${pathOf(th.map(r => [px(r.t), py2(Math.max(0, r.g))]))}"/>`;
    g2 += `<line id="txh" class="xh" x1="-9" x2="-9" y1="${CT}" y2="152"/>`;
    $('tchart').innerHTML = g2;
  }
}
function profSample(txt) {
  const p = txt.split(',');   // P,t_ms,target_x1000,cmd_x1000,us,vpack_mV,v5_mV,thrust_g
  if (p.length < 8) return;
  prof.push({t: p[1] / 1000, tgt: p[2] / 1000, cmd: p[3] / 1000, us: +p[4], vb: +p[5], v5: +p[6], g: p[7] === '-' ? null : +p[7]});
  $('pstat').textContent = 'running ' + (p[1] / 1000).toFixed(1) + ' s';
}
function profEvent(txt) {
  let m;
  if ((m = txt.match(/ZHOLD (?:([A-Z]+): )?(.*)/))) $('zstat').textContent = (m[1] ? m[1].toLowerCase() + ': ' : '') + m[2];
  if ((m = txt.match(/PROFILE START scale (\d+)\/100/))) { prof = []; profScale = m[1] / 100; $('pstat').textContent = 'starting'; drawProfile(); }
  else if ((m = txt.match(/PROFILE in (\d)/))) $('pstat').textContent = 'starting in ' + m[1];
  else if (/PROFILE DONE/.test(txt)) $('pstat').textContent = 'done: ' + prof.length + ' samples';
  else if (/ABORT/.test(txt) && /^(running|starting)/.test($('pstat').textContent)) $('pstat').textContent = prof.length ? 'aborted at ' + prof[prof.length - 1].t.toFixed(1) + ' s' : 'aborted before the start';
  if (/^# ABORT/.test(txt) && !/^(idle|done|stopped)/.test($('zstat').textContent)) $('zstat').textContent = 'stopped: ' + txt.replace(/^# ABORT /, '');
}
function hover(wrapId, svgId, xhId, tipId, fmt, rowsFn) {
  const wrap = $(wrapId), tip = $(tipId);
  wrap.addEventListener('mousemove', e => {
    const svg = $(svgId), r = svg.getBoundingClientRect();
    const x = (e.clientX - r.left) * CW / r.width;
    const t = Math.max(0, Math.min(T_END, (x - CL) / (CW - CL - CR) * T_END));
    const rows = rowsFn();
    let best = null;
    for (const s of rows) if (!best || Math.abs(s.t - t) < Math.abs(best.t - t)) best = s;
    const tt = best ? best.t : t;
    const xh = $(xhId); if (xh) { xh.setAttribute('x1', px(tt)); xh.setAttribute('x2', px(tt)); }
    tip.textContent = fmt(tt, best);
    tip.style.display = 'block';
    const left = (px(tt) / CW) * r.width;
    tip.style.left = Math.min(r.width - tip.offsetWidth - 4, Math.max(4, left + 10)) + 'px';
  });
  wrap.addEventListener('mouseleave', () => { tip.style.display = 'none'; const xh = $(xhId); if (xh) xh.setAttribute('x1', -9), xh.setAttribute('x2', -9); });
}
hover('pwrap', 'pchart', 'pxh', 'ptip', (t, s) => 't ' + t.toFixed(2) + ' s · planned ' + (profScale * profAt(t)).toFixed(3) +
      (s ? ' · cmd ' + s.cmd.toFixed(3) + ' (' + s.us + ' µs)' : ''), () => prof);
hover('twrap', 'tchart', 'txh', 'ttip', (t, s) => 't ' + t.toFixed(2) + ' s' + (s ? ' · thrust ' + s.g + ' g · cmd ' + s.cmd.toFixed(3) : ''),
      () => prof.filter(r => r.g !== null));
$('p_apply').onclick = () => { profScale = +$('p_scale').value; drawProfile(); seq(['cfg scale ' + $('p_scale').value, 'cfg slew ' + $('p_slew').value]); };
$('p_scale').oninput = () => { if (!running) { profScale = +$('p_scale').value || profScale; drawProfile(); } };
$('p_run').onclick = () => send('profile');
$('z_apply').onclick = () => seq(['cfg ztgt ' + ($('z_tgt').value / 1000), 'cfg zhold ' + $('z_hold').value, 'cfg zceil ' + ($('z_ceil').value / 1000)]);
$('z_run').onclick = () => send('zhold');
$('z_land').onclick = () => send('land');
$('p_csv').onclick = () => {
  const head = 't_s,planned_frac,cmd_frac,pulse_us,vpack_mV,mkr_5v_mV,thrust_g';
  const body = prof.map(r => [r.t.toFixed(3), r.tgt.toFixed(3), r.cmd.toFixed(3), r.us, r.vb, r.v5, r.g ?? ''].join(',')).join('\n');
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([head + '\n' + body + '\n'], {type: 'text/csv'}));
  a.download = 'profile_' + new Date().toISOString().replace(/[:.]/g, '-') + '.csv';
  a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 1000);
};
drawProfile();

// ---- vanes: duct drawing + controls ----
// Seen down the nose: +x_B to the right (V1), +y_B up (V2), V3 left, V4 down. A vane is a flat
// plate hinged on its radial axis; drawn as its projection, so it opens up as it deflects.
const VANES = [{n: 1, pin: 'D3', ang: 0}, {n: 2, pin: 'D4', ang: 90}, {n: 3, pin: 'D2', ang: 180}, {n: 4, pin: 'D5', ang: 270}];
const vstate = {d: [0, 0, 0, 0], us: [0, 0, 0, 0], mode: 'OFF', t: 0, ports: ''};
// thrust point (vane degrees): side force on the vehicle along body x / y, plus roll trim
const tvs = {x: 0, y: 0, r: 0, drag: false, lastSend: 0, pend: null};
const TV_R = 104;                         // drawing radius (px) that corresponds to vlim
const vdrag = [false, false, false, false];
const onStop = [() => { clearTimeout(tvs.pend); tvs.pend = null; tvs.drag = false; }];   // nothing queued may move a vane after STOP
function drawVanes() {
  const C = 150, R0 = 24, R1 = 112, chord = 34;
  let g = `<circle cx="${C}" cy="${C}" r="122" fill="none" stroke="#2a2f3a" stroke-width="14"/>
           <circle cx="${C}" cy="${C}" r="122" fill="none" stroke="#3a4456" stroke-width="2"/>
           <circle cx="${C}" cy="${C}" r="${R0 - 4}" fill="#222733" stroke="#3a4456"/>
           <text x="${C}" y="${C + 4}" text-anchor="middle" font-size="10" fill="#8b93a3">hub</text>`;
  let L = `<text x="-62" y="-46" font-size="12" fill="#8b93a3">Seen from above (nose toward you)</text>`;   // labels go on after the vanes
  VANES.forEach((V, i) => {
    const a = V.ang * Math.PI / 180, ux = Math.cos(a), uy = -Math.sin(a);      // radial (screen y is down)
    const tx = uy, ty = -ux;              // tangential, counter-clockwise on screen (= +d trailing-edge side)
    const d = vstate.d[i], w = chord * Math.sin(d * Math.PI / 180);               // projected width
    const P = (r, s) => `${(C + ux * r + tx * s).toFixed(1)},${(C + uy * r + ty * s).toFixed(1)}`;
    const col = Math.abs(d) < 0.3 ? '#8b93a3' : d > 0 ? '#338ced' : '#e76624';
    const op = Math.min(1, 0.35 + Math.abs(d) / 22 * 0.65);
    const tgt = {'CAL0': 0, 'CAL+': 45, 'CAL-': -45}[vstate.mode];
    if (tgt !== undefined) {               // calibration target, dashed
      const wt = chord * Math.sin(tgt * Math.PI / 180);
      g += `<polygon points="${P(R0, 0)} ${P(R1, 0)} ${P(R1, wt)} ${P(R0, wt)}" fill="none" stroke="#e7e9ee" stroke-dasharray="4 3" stroke-width="1.2"/>`;
    }
    g += `<polygon points="${P(R0, 0)} ${P(R1, 0)} ${P(R1, w)} ${P(R0, w)}" fill="${col}" fill-opacity="${op}" stroke="${col}" stroke-width="1"/>`;
    g += `<line x1="${C + ux * R0}" y1="${C + uy * R0}" x2="${C + ux * R1}" y2="${C + uy * R1}" stroke="#e7e9ee" stroke-width="2.5" stroke-linecap="round"/>`;

    // number badge on the vane's own outer end; its readings just outside the ring, next to it
    const bx = C + ux * 122, by = C + uy * 122, side = Math.abs(ux) > 0.5, right = ux > 0;
    const X = side ? C + ux * 144 : C, Y = side ? C - 14 : uy < 0 ? C - 172 : C + 157;
    const an = side ? (right ? 'start' : 'end') : 'middle', ax = V.ang % 180 ? '#00a888' : '#e76624';
    const T = (dy, size, fill, t) => `<text x="${X.toFixed(1)}" y="${(Y + dy).toFixed(1)}" text-anchor="${an}" font-size="${size}" fill="${fill}">${t}</text>`;
    const name = ['+x', '+y', '−x', '−y'][i], deg = (d >= 0 ? '+' : '') + d.toFixed(1) + '°', us = (vstate.us[i] || '—') + ' µs';
    L += `<circle cx="${bx.toFixed(1)}" cy="${by.toFixed(1)}" r="16" fill="#e7e9ee" stroke="#0f1218" stroke-width="2"/>
          <text x="${bx.toFixed(1)}" y="${(by + 5).toFixed(1)}" text-anchor="middle" font-size="14" font-weight="700" fill="#0f1218">V${V.n}</text>`;
    L += side ? T(0, 14, ax, name) + T(17, 14, col, deg) + T(33, 12, '#8b93a3', us) + T(48, 12, '#8b93a3', vpin(i))
              : T(0, 14, ax, `${name} <tspan fill="${col}">${deg}</tspan>`) + T(16, 12, '#8b93a3', `${us} · ${vpin(i)}`);
  });
  $('vsvg').innerHTML = g + L + tvLayer(C);
  const why = tvBlocked();
  $('tv_read').style.color = why ? 'var(--warn)' : '';
  $('vsvg').style.cursor = why ? 'not-allowed' : '';
  $('tv_roll').disabled = $('tv_zero').disabled = !!why;
  const busy = vstate.mode === 'STAB' || vstate.mode in VC_TEXT;     // the stabilizer or the wizard is moving the vanes
  VANES.forEach(V => { $('vsl' + V.n).disabled = busy; });
  ['v_sweep', 'v_steps', 'v_zero', 'vc_start'].forEach(id => { $(id).disabled = busy; });
  $('tv_read').textContent = why ? why : vstate.mode === 'TV' || vstate.mode === 'STAB' || tvs.drag
    ? `x ${tvs.x >= 0 ? '+' : ''}${tvs.x.toFixed(1)}°  y ${tvs.y >= 0 ? '+' : ''}${tvs.y.toFixed(1)}°  (${Math.hypot(tvs.x, tvs.y).toFixed(1)}° at ${(Math.atan2(tvs.y, tvs.x) * 180 / Math.PI).toFixed(0)}°)`
    : 'centre';
  VANES.forEach((V, i) => {
    $('vsv' + V.n).textContent = (vstate.d[i] >= 0 ? '+' : '') + vstate.d[i].toFixed(1) + '° · ' + (vstate.us[i] || '—') + ' µs';
    if (!vdrag[i] && vstate.mode !== 'OFF') $('vsl' + V.n).value = vstate.d[i];
  });
  $('vstat').textContent = vstate.mode === 'OFF' ? 'vanes off' : 'mode: ' + vstate.mode.toLowerCase();
}
function vpin(i) { return vstate.ports.length === 4 ? 'D' + vstate.ports[i] : VANES[i].pin; }
function lim() { return vstate.lim || 22; }
function tvLayer(C) {                     // dot + arrow: where the side force points
  const k = TV_R / lim(), X = C + tvs.x * k, Y = C - tvs.y * k, live = vstate.mode === 'TV' || (vstate.mode === 'STAB' && (tvs.x || tvs.y)) || tvs.drag;
  let g = `<circle cx="${C}" cy="${C}" r="${TV_R}" fill="none" stroke="#3a4456" stroke-dasharray="2 4"/>`;
  if (live && Math.hypot(X - C, Y - C) > 3) {
    const ang = Math.atan2(Y - C, X - C), hx = X - 10 * Math.cos(ang), hy = Y - 10 * Math.sin(ang);
    g += `<line x1="${C}" y1="${C}" x2="${hx}" y2="${hy}" stroke="#f2c94c" stroke-width="3"/>
          <polygon points="${X},${Y} ${hx + 6 * Math.sin(ang)},${hy - 6 * Math.cos(ang)} ${hx - 6 * Math.sin(ang)},${hy + 6 * Math.cos(ang)}" fill="#f2c94c"/>`;
  }
  if (typeof sst !== 'undefined' && Date.now() - sst.t < 600 && Math.hypot(sst.f[0], sst.f[1]) > 0.3) {
    const ax = C + sst.f[0] * k, ay = C - sst.f[1] * k, an = Math.atan2(ay - C, ax - C), hx = ax - 9 * Math.cos(an), hy = ay - 9 * Math.sin(an);
    g += `<line x1="${C}" y1="${C}" x2="${hx}" y2="${hy}" stroke="#3ecf8e" stroke-width="3"/>
          <polygon points="${ax},${ay} ${hx + 5 * Math.sin(an)},${hy - 5 * Math.cos(an)} ${hx - 5 * Math.sin(an)},${hy + 5 * Math.cos(an)}" fill="#3ecf8e"/>`;
  }
  g += `<circle cx="${X}" cy="${Y}" r="10" fill="${live ? '#f2c94c' : 'none'}" fill-opacity="${live ? 0.25 : 0}" stroke="${live ? '#f2c94c' : '#8b93a3'}" stroke-width="2"/>`;
  if (!live) g += `<text x="${C}" y="${C + 26}" text-anchor="middle" font-size="9" fill="#8b93a3">${tvBlocked() ? '' : 'drag'}</text>`;
  return g;
}
function tvSend() {                       // at most 10 commands/s while dragging, last one always sent
  const fire = () => { tvs.lastSend = Date.now(); tvs.pend = null; send(`tv ${tvs.x.toFixed(1)} ${tvs.y.toFixed(1)} ${tvs.r.toFixed(1)}`); };
  if (Date.now() - tvs.lastSend > 100) fire(); else if (!tvs.pend) tvs.pend = setTimeout(fire, 100);
}
function tvBlocked() {                    // why the thrust point can't be dragged right now ('' = it can)
  if (mkrAge < 0 || mkrAge > 1500 || Date.now() - lastOk > 1500) return 'no data from the MKR';
  if (vstate.mode === 'OFF' || Date.now() - vstate.t > 1500) return 'vanes are off: press Vanes on';
  if (vstate.mode in VC_TEXT) return 'calibrating the servos';
  if (vstate.mode === 'STAB' && tcLast && tcLast.mode) return 'not used while the torque controller is on: press Stabilizer off';
  return '';
}
function tvPoint(e) {                     // pointer position in drawing units
  const svg = $('vsvg'), pt = svg.createSVGPoint(); pt.x = e.clientX; pt.y = e.clientY;
  return pt.matrixTransform(svg.getScreenCTM().inverse());
}
function tvFromEvent(e) {
  const q = tvPoint(e);
  let x = (q.x - 150) / TV_R * lim(), y = -(q.y - 150) / TV_R * lim();
  const m = Math.hypot(x, y); if (m > lim()) { x *= lim() / m; y *= lim() / m; }
  if (Math.hypot(x, y) < 0.6) x = y = 0;  // snap to centre
  tvs.x = x; tvs.y = y; tvSend();
}
{
  const svg = $('vsvg');
  svg.addEventListener('pointerdown', e => {
    if (tvBlocked()) return;
    const q = tvPoint(e); if (Math.hypot(q.x - 150, q.y - 150) > TV_R + 2) return;   // a click on a label must not move the vanes
    tvs.drag = true; svg.setPointerCapture(e.pointerId); tvFromEvent(e);
  });
  svg.addEventListener('pointermove', e => { if (tvs.drag) tvFromEvent(e); });
  const end = () => { if (!tvs.drag) return; tvs.drag = false; if ($('tv_spring').checked) { tvs.x = tvs.y = 0; tvSend(); } };
  svg.addEventListener('pointerup', end); svg.addEventListener('pointercancel', end);
  svg.addEventListener('dblclick', () => { if (tvBlocked()) return; tvs.x = tvs.y = 0; tvSend(); });
  $('tv_zero').onclick = () => { tvs.x = tvs.y = tvs.r = 0; $('tv_roll').value = 0; $('tv_rollv').textContent = '0.0°'; tvSend(); };
  $('tv_roll').addEventListener('input', () => { tvs.r = +$('tv_roll').value; $('tv_rollv').textContent = tvs.r.toFixed(1) + '°'; tvSend(); });
  // servo setup table: pin, zero, +45 / -45 pulses, direction, invert, test
  let h = `<div class="vp head"><span>Vane</span><span>Pin</span><span>Zero µs</span><span>+45° µs</span><span>−45° µs</span><span>Direction</span><span></span></div>`;
  VANES.forEach(V => { const n = V.n; h += `<div class="vp"><b>V${n}</b>
    <select id="vps${n}">${['D2', 'D3', 'D4', 'D5'].map(x => `<option>${x}</option>`).join('')}</select>
    <span class="zero"><button data-z="${n}" data-d="-10">−10</button><button data-z="${n}" data-d="-1">−1</button>
      <input id="vcz${n}" type="number" step="1" min="500" max="2500"><button data-z="${n}" data-d="1">+1</button><button data-z="${n}" data-d="10">+10</button></span>
    <input id="vcp${n}" type="number" step="1" min="500" max="2500"><input id="vcm${n}" type="number" step="1" min="500" max="2500">
    <span class="dir" id="vcd${n}">—</span>
    <span class="btns"><button id="vci${n}">Invert</button><button id="vct${n}">Test +10</button><button id="vct0${n}">0</button><button id="vpw${n}">Wiggle</button></span></div>`; });
  $('vports').innerHTML = h;
  VANES.forEach(V => {
    const n = V.n;
    $('vps' + n).onchange = e => send('vport ' + n + ' ' + e.target.value.toLowerCase());
    $('vpw' + n).onclick = () => send('vwiggle ' + n);
    $('vct' + n).onclick = () => send('vane ' + n + ' 10');
    $('vct0' + n).onclick = () => send('vane ' + n + ' 0');
    $('vci' + n).onclick = () => { const c = vcfg.cal[n - 1]; if (c) seq(['cfg vp' + n + ' ' + c.m, 'cfg vm' + n + ' ' + c.p]); };
    $('vcp' + n).onchange = e => send('cfg vp' + n + ' ' + Math.round(+e.target.value));
    $('vcm' + n).onchange = e => send('cfg vm' + n + ' ' + Math.round(+e.target.value));
    $('vcz' + n).onchange = e => shiftZero(n, Math.round(+e.target.value) - (vcfg.cal[n - 1] || {}).z);
  });
  $('vports').addEventListener('click', e => { const b = e.target.closest('button[data-z]'); if (b) shiftZero(+b.dataset.z, +b.dataset.d); });
  $('vs_read').onclick = () => send('vcal');
  $('vs_apply').onclick = () => seq(['cfg vlim ' + $('vs_lim').value, 'cfg vslew ' + $('vs_slew').value]);
  $('vs_line').onclick = () => {
    if (!vcfg.cal.every(Boolean)) { send('vcal'); return; }
    const c = vcfg.cal, pins = VANES.map((V, i) => vpin(i));
    $('vc_json').value = `VCAL {"ref":45,"z":[${c.map(x => x.z)}],"p":[${c.map(x => x.p)}],"m":[${c.map(x => x.m)}],"port":[${pins.map(x => '"' + x + '"')}]}`;
    $('vcres').hidden = false; $('vc_copied').textContent = '';
  };
  setTimeout(() => send('vcal'), 1500);    // fill the table once the MKR is reachable
}
function setPorts(ports) {                // port map: V1..V4 pin digits, e.g. 3425 (vane lines, and the VCAL line at page load)
  if (ports === vstate.ports || !/^[2-5]{4}$/.test(ports)) return;
  vstate.ports = ports;
  VANES.forEach((V, i) => {
    $('vps' + V.n).value = vpin(i);
    $('vslab' + V.n).textContent = `V${V.n} (${vpin(i)})`;
    const j = $('vjl' + V.n); if (j) j.textContent = `V${V.n} (${vpin(i)})`;
  });
}
function onVane(line) {
  const p = line.split(','); if (p.length < 11) return;
  const was = vstate.mode;
  vstate.mode = p[2]; vstate.d = [3, 4, 5, 6].map(k => p[k] / 10); vstate.us = [7, 8, 9, 10].map(k => +p[k]); vstate.t = Date.now();
  if (p.length >= 12 && +p[11] !== vstate.lim) {      // operating limit (cfg vlim) -> slider range
    vstate.lim = +p[11];
    VANES.forEach(V => { const el = $('vsl' + V.n); el.min = -vstate.lim; el.max = vstate.lim; });
    $('tv_roll').min = -vstate.lim; $('tv_roll').max = vstate.lim;
  }
  if (p.length >= 13) setPorts(p[12]);
  // with the stabilizer on the thrust point is a trim on top, so keep it; turning the stabilizer on clears it on the board
  if (p[2] !== 'TV' && !(p[2] === 'STAB' && was === 'STAB') && !tvs.drag && (tvs.x || tvs.y || tvs.r) && p[2] !== 'OFF') {   // something else took the vanes
    tvs.x = tvs.y = tvs.r = 0; $('tv_roll').value = 0; $('tv_rollv').textContent = '0.0°';
  }
  vcalShow();
}
// ---- servo calibration wizard: zero, +45, -45 on all four, then a JSON line to reflash ----
const VC_TEXT = {
  'CAL0': ['1/3', 'Jog every vane <b>straight (0°)</b>, then Mark.'],
  'CAL+': ['2/3', 'Jog every vane to <b>+45°</b>: trailing edge counter-clockwise seen from the nose (dashed outline). Then Mark.'],
  'CAL-': ['3/3', 'Jog every vane to <b>−45°</b>: trailing edge clockwise seen from the nose. Then Mark.'],
};
let vcShown = '';
function vcalShow() {
  const m = vstate.mode, on = m in VC_TEXT;
  $('vcalbox').hidden = !on;
  VANES.forEach((V, i) => { const u = $('vju' + V.n); if (u) u.textContent = vstate.us[i] + ' µs'; });
  if (on && vcShown !== m) { vcShown = m; $('vc_banner').innerHTML = 'Step ' + VC_TEXT[m][0] + ': ' + VC_TEXT[m][1]; $('vc_back').disabled = m === 'CAL0'; }
  if (!on) vcShown = '';
}
// current calibration as the MKR reports it ("# VCAL-NOW {...}" after vcal / any cfg change, "# VCAL {...}" after the wizard)
const vcfg = {cal: [null, null, null, null]};
function vcfgFrom(txt) {
  const i = txt.indexOf('{'); if (i < 0 || !/VCAL(-NOW)? \{/.test(txt)) return;
  let j; try { j = JSON.parse(txt.slice(i)); } catch (e) { return; }
  if (j.port) setPorts(j.port.map(q => q[1]).join(''));
  for (let k = 0; k < 4; k++) {
    const c = vcfg.cal[k] = {z: j.z[k], p: j.p[k], m: j.m[k]};
    const set = (id, v) => { const el = $(id); if (el && document.activeElement !== el) el.value = v; };
    set('vcz' + (k + 1), c.z); set('vcp' + (k + 1), c.p); set('vcm' + (k + 1), c.m);
    $('vcd' + (k + 1)).textContent = c.p < c.z ? '+ = shorter pulse' : '+ = longer pulse';
  }
}
function shiftZero(n, d) {               // move zero, +45 and -45 together (keeps the 45° spans)
  const c = vcfg.cal[n - 1]; if (!c || !Number.isFinite(d) || !d) return;
  seq(['cfg vz' + n + ' ' + (c.z + d), 'cfg vp' + n + ' ' + (c.p + d), 'cfg vm' + n + ' ' + (c.m + d), 'vcal']);   // read back: during a run the MKR refuses these
  c.z += d; c.p += d; c.m += d;           // optimistic, the MKR's VCAL-NOW confirms
}
function vcalEvent(txt) {               // "# VCAL {...}" when the wizard finishes
  vcfgFrom(txt);
  const i = txt.indexOf('VCAL {'); if (i < 0) return;
  $('vc_json').value = txt.slice(i);
  $('vcres').hidden = false; $('vc_copied').textContent = '';
}
{
  let h = '';
  VANES.forEach(V => { h += `<div class="vj"><span class="lab" id="vjl${V.n}">V${V.n} (${V.pin})</span>
    <button data-n="${V.n}" data-d="-10">−10</button><button data-n="${V.n}" data-d="-1">−1</button>
    <span class="us" id="vju${V.n}">—</span>
    <button data-n="${V.n}" data-d="1">+1</button><button data-n="${V.n}" data-d="10">+10</button></div>`; });
  h += `<div class="vj"><span class="lab">all four</span>
    <button data-n="all" data-d="-10">−10</button><button data-n="all" data-d="-1">−1</button><span class="us">µs</span>
    <button data-n="all" data-d="1">+1</button><button data-n="all" data-d="10">+10</button></div>`;
  $('vc_jog').innerHTML = h;
  $('vc_jog').addEventListener('click', e => { const b = e.target.closest('button'); if (b) send('jog ' + b.dataset.n + ' ' + b.dataset.d); });
  $('vc_start').onclick = () => { $('vcres').hidden = true; send('vcal start'); };
  $('vc_mark').onclick = () => send('vcal mark');
  $('vc_back').onclick = () => send('vcal back');
  $('vc_cancel').onclick = () => send('vcal cancel');
  $('vc_copy').onclick = () => {        // http page: navigator.clipboard may be missing, fall back to execCommand
    const t = $('vc_json'); t.select();
    const ok = () => { $('vc_copied').textContent = 'copied'; };
    if (navigator.clipboard && window.isSecureContext) navigator.clipboard.writeText(t.value).then(ok, () => { document.execCommand('copy'); ok(); });
    else { document.execCommand('copy'); ok(); }
  };
}
{
  let h = '';
  VANES.forEach(V => { h += `<div class="vs"><span class="lab" id="vslab${V.n}">V${V.n} (${V.pin})</span><input id="vsl${V.n}" type="range" min="-22" max="22" step="0.5" value="0"><span class="val" id="vsv${V.n}">—</span></div>`; });
  $('vsliders').innerHTML = h;
  const lastSend = [0, 0, 0, 0], pend = [null, null, null, null];
  VANES.forEach((V, i) => {
    const el = $('vsl' + V.n);
    el.addEventListener('pointerdown', () => { vdrag[i] = true; });
    el.addEventListener('pointerup', () => { vdrag[i] = false; });
    onStop.push(() => { clearTimeout(pend[i]); pend[i] = null; vdrag[i] = false; });
    const fire = () => { lastSend[i] = Date.now(); pend[i] = null; send('vane ' + V.n + ' ' + el.value); };
    el.addEventListener('input', () => {                 // at most 10 commands/s per vane while dragging
      if (Date.now() - lastSend[i] > 100) fire(); else if (!pend[i]) pend[i] = setTimeout(fire, 100);
    });
    el.addEventListener('change', () => { vdrag[i] = false; fire(); });
  });
  $('v_on').onclick = () => send('vanes on');
  $('v_off').onclick = () => send('vanes off');
  $('v_hz').onchange = () => send('vanehz ' + $('v_hz').value);
  $('v_zero').onclick = () => send('vanetest stop');
  $('v_sweep').onclick = () => seq(['cfg vamp ' + $('v_amp').value, 'vanetest sweep']);
  $('v_steps').onclick = () => seq(['cfg vamp ' + $('v_amp').value, 'vanetest steps']);
  // live vane lines straight from the stream (25 Hz); the status poll is the fallback
  try {
    const ves = new EventSource(location.protocol + '//' + location.hostname + ':' + (new URLSearchParams(location.search).get('sse') || 81) + '/');
    ves.onmessage = e => {
      rec(e.data, 'sse');
      if (e.data.startsWith('V,')) onVane(e.data); else if (e.data.startsWith('A,')) onStab(e.data);
      else if (e.data.startsWith('L,')) onTof(e.data);
      else if (e.data.startsWith('H,')) onHold(e.data);
      else if (e.data.startsWith('Q,')) onLatQ(e.data);
    };
  } catch (e) { /* status poll only */ }
  setInterval(() => { if (Date.now() - vstate.t > 1500) vstate.mode = 'OFF'; drawVanes(); }, 40);
}



// ---- height sensors: L,ms,d1,s1,d2,s2,h,tilt ----
const tof = {t: 0, d: [0, 0], s: [9, 9], h: -1, tilt: -1, hf: -1, v: 0, hok: false, hfok: false, z: [0, 0]};
const TOF_ST = ['ok', 'no target', 'error', 'stale', '', '', '', '', '', 'absent'];
function onTof(line) {
  const p = line.split(','); if (p.length < 8) return;
  tof.t = Date.now(); tof.d = [+p[2], +p[4]]; tof.s = [+p[3], +p[5]]; tof.h = +p[6]; tof.tilt = +p[7];
  tof.hf = p.length >= 10 ? +p[8] : tof.h; tof.v = p.length >= 10 ? +p[9] : 0;
  tof.hok = tof.h > -9000 && tof.h !== -1; tof.hfok = tof.hf > -9000 && !(p.length < 10 && tof.hf === -1);
  if (p.length >= 12) tof.z = [+p[10], +p[11]];
}
function drawTof() {
  const live = Date.now() - tof.t < 1000, MAXMM = 1200, Y0 = 220, k = 190 / MAXMM;
  for (let i = 0; i < 2; i++) {
    const st = live ? tof.s[i] : 9, ok = st === 0;
    $('tof' + (i + 1)).textContent = live && (ok || st === 3) ? tof.d[i] + ' mm' : '—';
    const e = $('tof' + (i + 1) + 's'); e.textContent = live ? TOF_ST[st] || ('status ' + st) : 'no data'; e.className = live ? (ok ? 'ok' : 'bad') : '';
  }
  for (let i = 0; i < 2; i++) $('tof' + (i + 1) + 'z').textContent = live ? 'zero ' + tof.z[i] + ' mm' : 'zero —';
  $('tofh').textContent = live && tof.hfok ? tof.hf + ' mm' : '—';
  $('tofhs').textContent = live ? `raw ${tof.hok ? tof.h + ' mm' : '—'} · speed ${tof.hfok ? (tof.v >= 0 ? '+' : '') + tof.v + ' mm/s' : '—'}`
    + (tof.tilt >= 0 ? ` · tilt-corrected (${(tof.tilt / 10).toFixed(1)}°)` : '') : 'raw —';
  // side view: ground, the base at the measured height, two beams
  let g = `<line x1="10" y1="${Y0}" x2="210" y2="${Y0}" stroke="#8b93a3" stroke-width="2"/>`;
  for (let mm = 0; mm <= MAXMM; mm += 200) {
    const y = Y0 - mm * k;
    g += `<line x1="10" y1="${y}" x2="18" y2="${y}" stroke="#3a4456"/><text x="22" y="${y + 3}" font-size="9" fill="#5c6575">${mm}</text>`;
  }
  const xs = [90, 160];
  for (let i = 0; i < 2; i++) {
    if (!live || tof.s[i] === 9) continue;
    const ok = tof.s[i] === 0, d = Math.min(tof.d[i], MAXMM), yb = Y0 - d * k;
    g += `<line x1="${xs[i]}" y1="${yb}" x2="${xs[i]}" y2="${ok ? Y0 : Math.max(yb + 20, Y0 - 2)}" stroke="${ok ? '#338ced' : '#f2994a'}" stroke-width="2" stroke-dasharray="${ok ? '0' : '3 3'}"/>
          <rect x="${xs[i] - 7}" y="${yb - 6}" width="14" height="6" rx="1" fill="${ok ? '#338ced' : '#f2994a'}"/>
          <text x="${xs[i]}" y="${yb - 10}" text-anchor="middle" font-size="10" fill="#e7e9ee">${i + 1}</text>`;
  }
  if (live && tof.hfok) {
    const yh = Y0 - Math.min(Math.max(tof.hf, 0), MAXMM) * k;
    g += `<line x1="60" y1="${yh}" x2="200" y2="${yh}" stroke="#3ecf8e" stroke-width="2"/><text x="200" y="${yh - 4}" text-anchor="end" font-size="10" fill="#3ecf8e">${tof.hf} mm</text>`;
  }
  if (!live) g += `<text x="125" y="120" text-anchor="middle" font-size="11" fill="#5c6575">no sensor data</text>`;
  $('tsvg').innerHTML = g;
}
{
  $('tof_init').onclick = () => send('tof init');
  $('tof_apply').onclick = () => seq(['cfg tofms ' + $('tof_ms').value, 'cfg tofoff ' + $('tof_off').value, 'cfg tofa ' + $('tof_a').value, 'tof init']);
  $('tof_a').onchange = () => send('cfg tofa ' + $('tof_a').value);
  setInterval(drawTof, 100);
}


// ---- ToF height hold: H,ms,phase,target,height,speed,throttle,hover,p,i,d ----
const hold = {t: 0, ph: '', tgt: 0, h: 0, hv: false, v: 0, u: 0, ff: 0, p: 0, i: 0, d: 0, hist: []};
function onHold(line) {
  const p = line.split(','); if (p.length < 11) return;
  Object.assign(hold, {t: Date.now(), ph: p[2], tgt: +p[3], h: +p[4], hv: +p[4] > -9000, v: +p[5], u: +p[6], ff: +p[7], p: +p[8], i: +p[9], d: +p[10]});
  hold.hist.push([hold.t, hold.hv ? hold.h : null, hold.tgt]);
  while (hold.hist.length && hold.t - hold.hist[0][0] > 20000) hold.hist.shift();
}
function drawHold() {
  const live = Date.now() - hold.t < 1000, set = (id, v) => { $(id).textContent = live ? v : '—'; };
  set('h_ph', hold.ph.toLowerCase()); set('h_u', hold.u + ' µs'); set('h_h', hold.hv ? hold.h + ' mm' : 'no height');
  set('h_ff', hold.ff ? hold.ff + ' µs' : 'finding'); set('h_t', hold.tgt + ' mm'); set('h_pid', `${hold.p} / ${hold.i} / ${hold.d}`);
  // last 20 s: target (dashed) and height
  const W = 320, H = 160, now = Date.now(), pts = hold.hist;
  let top = 400; for (const q of pts) top = Math.max(top, (q[1] || 0) + 50, q[2] + 50);
  const X = t => 30 + (W - 36) * (1 - (now - t) / 20000), Y = mm => H - 18 - (H - 30) * Math.max(0, mm) / top;
  let g = `<line x1="30" y1="${Y(0)}" x2="${W - 6}" y2="${Y(0)}" stroke="#3a4456"/>`;
  for (let mm = 0; mm <= top; mm += top > 800 ? 200 : 100) g += `<text x="26" y="${Y(mm) + 3}" text-anchor="end" font-size="9" fill="#5c6575">${mm}</text>`;
  g += `<text x="${W - 6}" y="${H - 4}" text-anchor="end" font-size="9" fill="#5c6575">last 20 s</text>`;
  if (pts.length > 1) {
    g += `<polyline fill="none" stroke="#8b93a3" stroke-dasharray="4 3" points="${pts.map(q => X(q[0]) + ',' + Y(q[2])).join(' ')}"/>`;
    g += `<polyline fill="none" stroke="#3ecf8e" stroke-width="2" points="${pts.filter(q => q[1] !== null).map(q => X(q[0]) + ',' + Y(q[1])).join(' ')}"/>`;
  } else g += `<text x="${W / 2}" y="${H / 2}" text-anchor="middle" font-size="11" fill="#5c6575">not holding</text>`;
  $('hsvg').innerHTML = g;
}
{
  $('h_go').onclick = () => send('thold ' + $('h_tgt').value);
  $('h_set').onclick = () => send('thtgt ' + $('h_tgt').value);
  $('h_land').onclick = () => send('land');
  $('h_apply').onclick = () => seq([['thkp', 'h_kp'], ['thki', 'h_ki'], ['thkd', 'h_kd'], ['thmax', 'h_max'], ['thmin', 'h_min'], ['thceil', 'h_ceil']]
    .map(([k, id]) => 'cfg ' + k + ' ' + $(id).value));
  $('tofz1').onclick = () => send('tof zero 1');
  $('tofz2').onclick = () => send('tof zero 2');
  $('tof_zb').onclick = () => send('tof zero both');
  $('tof_zc').onclick = () => send('tof zero clear');
  setInterval(drawHold, 100);
}



// ---- fin latency test: "# LAT ..." result lines + Q trace lines ----
const lat = {trace: [], lastQ: 0};
function onLatQ(line) {                    // Q,ms,vane,cmd x10,rate x10,angle x10
  const p = line.split(','); if (p.length < 6) return;
  const t = +p[1];
  if (!lat.trace.length || t - lat.lastQ > 150) lat.trace = [];   // a new step
  lat.lastQ = t; lat.trace.push([t, p[3] / 10, p[5] / 10, p[4] / 10]);
}
function latEvent(txt) {
  let m = txt.match(/LAT V(\d) ([+-]\d+)>([+-]\d+): frame ([\d.-]+), dead ([\d.-]+) \(servo ([\d.-]+)\), t10 ([\d-]+) t50 ([\d-]+) t90 ([\d-]+), settle ([\d-]+) ms, peak ([\d-]+) dps, moved ([\d.]+)\/([\d.]+) deg, over (\d+)%(.*)/);
  if (m) {
    const tr = document.createElement('tr');
    const cells = [`V${m[1]} ${m[2]}→${m[3]}°`, m[4] + ' ms', m[5] + ' ms', m[6] + ' ms', m[8] + ' ms', m[9] + ' ms', m[10] + ' ms', m[11] + ' °/s', `${m[12]} / ${m[13]}°`];
    tr.innerHTML = cells.map(c => `<td>${c}</td>`).join('') + `<td class="bad">${m[15].includes('WRONG') ? 'wrong direction' : (+m[14] > 25 ? 'overshoot ' + m[14] + '%' : '')}</td>`;
    $('l_tb').prepend(tr);
    while ($('l_tb').children.length > 60) $('l_tb').lastChild.remove();
    return;
  }
  if (/LAT start/.test(txt)) { $('l_tb').innerHTML = ''; $('l_sum').textContent = txt.replace(/^#\s*/, ''); }
  else if (/LAT \d+ deg steps/.test(txt)) {
    const prev = $('l_sum').dataset.fresh === '1' ? $('l_sum').innerHTML + '<br>' : '';
    $('l_sum').innerHTML = prev + txt.replace(/^#\s*LAT\s*/, ''); $('l_sum').dataset.fresh = '1';
  } else if (/LAT summary/.test(txt)) { $('l_sum').innerHTML = ''; $('l_sum').dataset.fresh = '1'; }
  else if (/LAT (done|stopped|fin IMU|no movement|too few)/.test(txt) || /FIN IMU|LAT V\d .*no movement/.test(txt)) {
    if (!/done/.test(txt)) { $('l_sum').dataset.fresh = '0'; $('l_sum').textContent = txt.replace(/^#\s*/, ''); }
  }
}
function drawLat() {
  const W = 320, H = 170, tr = lat.trace;
  let g = '';
  if (tr.length < 2) { $('lsvg').innerHTML = `<text x="${W / 2}" y="${H / 2}" text-anchor="middle" font-size="11" fill="#5c6575">last step response shows here</text>`; return; }
  const t0 = tr[0][0], t1 = t0 + 300;
  let lo = Infinity, hi = -Infinity;
  for (const q of tr) { lo = Math.min(lo, q[1], q[2]); hi = Math.max(hi, q[1], q[2]); }
  const pad = Math.max(2, (hi - lo) * 0.15); lo -= pad; hi += pad;
  const X = t => 34 + (W - 40) * (t - t0) / (t1 - t0), Y = a => 10 + (H - 30) * (hi - a) / (hi - lo);
  for (let ms = 0; ms <= 300; ms += 50) g += `<line x1="${X(t0 + ms)}" y1="10" x2="${X(t0 + ms)}" y2="${H - 20}" stroke="#1c2029"/><text x="${X(t0 + ms)}" y="${H - 6}" text-anchor="middle" font-size="9" fill="#5c6575">${ms}</text>`;
  const step = Math.max(1, Math.round((hi - lo) / 5));
  for (let a = Math.ceil(lo / step) * step; a <= hi; a += step) g += `<text x="30" y="${Y(a) + 3}" text-anchor="end" font-size="9" fill="#5c6575">${a}°</text>`;
  g += `<polyline fill="none" stroke="#8b93a3" stroke-dasharray="4 3" points="${tr.map((q, k) => (k ? X(q[0]) + ',' + Y(tr[k - 1][1]) + ' ' : '') + X(q[0]) + ',' + Y(q[1])).join(' ')}"/>`;
  g += `<polyline fill="none" stroke="#338ced" stroke-width="2" points="${tr.map(q => X(q[0]) + ',' + Y(q[2])).join(' ')}"/>`;
  g += `<text x="${W - 6}" y="20" text-anchor="end" font-size="10" fill="#8b93a3">command (dashed) · fin (blue) · ms</text>`;
  $('lsvg').innerHTML = g;
}
{
  $('l_go').onclick = () => send(`lat ${$('l_v').value} ${$('l_s').value} ${$('l_r').value}`);
  $('l_stop').onclick = () => send('lat stop');
  $('l_init').onclick = () => send('lat init');
  setInterval(drawLat, 200);
}

// ---- stabilizer: A,ms,mode,tx,ty,roll,wx,wy,wz,fx,fy,r,gain ----
const sst = {t: 0, mode: 'off', tx: 0, ty: 0, roll: 0, w: [0, 0, 0], f: [0, 0, 0], gs: 1, sp: [0, 0, 0]};
function onStab(line) {
  const p = line.split(','); if (p.length < 13) return;
  sst.t = Date.now(); sst.mode = p[2]; sst.tx = p[3] / 10; sst.ty = p[4] / 10; sst.roll = p[5] / 10;
  sst.w = [p[6] / 10, p[7] / 10, p[8] / 10]; sst.f = [p[9] / 10, p[10] / 10, p[11] / 10]; sst.gs = p[12] / 100;
  sst.sp = p.length >= 16 ? [p[13] / 10, p[14] / 10, p[15] / 10] : [0, 0, 0];
}
const sgn = v => (v >= 0 ? '+' : '') + v.toFixed(1);
function drawStab() {
  const live = Date.now() - sst.t < 600, C = 110, k = 90 / 30;      // 30 deg of lean = 90 px
  let g = '';
  [10, 20, 30].forEach(d => { g += `<circle cx="${C}" cy="${C}" r="${d * k}" fill="none" stroke="#2a2f3a"/>
    <text x="${C + d * k * 0.71 + 2}" y="${C - d * k * 0.71 - 2}" font-size="9" fill="#5c6575">${d}°</text>`; });
  g += `<line x1="${C - 96}" y1="${C}" x2="${C + 96}" y2="${C}" stroke="#2a2f3a"/><line x1="${C}" y1="${C - 96}" x2="${C}" y2="${C + 96}" stroke="#2a2f3a"/>
        <text x="${C + 100}" y="${C + 4}" font-size="10" fill="#e76624">V1</text><text x="${C - 6}" y="${C - 100}" font-size="10" fill="#00a888">V2</text>
        <text x="${C - 114}" y="${C + 4}" font-size="10" fill="#8b93a3">V3</text><text x="${C - 6}" y="${C + 108}" font-size="10" fill="#8b93a3">V4</text>`;
  if (live) {
    // nose lean in body x/y: rotation about +y leans toward +x, rotation about +x leans toward -y
    const lx = sst.ty, ly = -sst.tx, m = Math.hypot(lx, ly), sc = m > 32 ? 32 / m : 1;
    const X = C + lx * sc * k, Y = C - ly * sc * k;
    const fx = sst.f[0], fy = sst.f[1], fm = Math.hypot(fx, fy);
    if (fm > 0.3) {                                   // arrow length: vane degrees, 22 deg = 88 px
      const ax = C + fx * 4, ay = C - fy * 4, an = Math.atan2(ay - C, ax - C), hx = ax - 9 * Math.cos(an), hy = ay - 9 * Math.sin(an);
      g += `<line x1="${C}" y1="${C}" x2="${hx}" y2="${hy}" stroke="#3ecf8e" stroke-width="3"/>
            <polygon points="${ax},${ay} ${hx + 5 * Math.sin(an)},${hy - 5 * Math.cos(an)} ${hx - 5 * Math.sin(an)},${hy + 5 * Math.cos(an)}" fill="#3ecf8e"/>`;
    }
    if (sst.mode === 'TEST' || Math.hypot(sst.sp[0], sst.sp[1]) > 0.05) {     // bank-test target
      g += `<circle cx="${C + sst.sp[0] * k}" cy="${C - sst.sp[1] * k}" r="11" fill="none" stroke="#e7e9ee" stroke-width="2"/>`;
    }
    g += `<circle cx="${X}" cy="${Y}" r="8" fill="#f2c94c" fill-opacity="0.85" stroke="#0f1218"/>`;
  } else g += `<text x="${C}" y="${C + 30}" text-anchor="middle" font-size="11" fill="#5c6575">stabilizer off</text>`;
  $('ssvg').innerHTML = g;
  const st = $('s_state');
  st.textContent = live ? (sst.mode === 'TILT' ? 'past 40°: neutral' : sst.mode === 'TEST' ? 'bank test' : 'stabilizing') : 'off';
  $('st_info').textContent = live && sst.mode === 'TEST'
    ? `target lean ${sgn(sst.sp[0])}, ${sgn(sst.sp[1])}°  roll ${sgn(sst.sp[2])}°` : '';
  st.className = 'pill' + (live ? (sst.mode === 'TILT' ? ' warn' : ' on') : '');
  const set = (id, v) => { $(id).textContent = live ? v : '—'; };
  set('s_tx', sgn(sst.tx) + '°'); set('s_ty', sgn(sst.ty) + '°'); set('s_rl', sgn(sst.roll) + '°');
  set('s_wx', sgn(sst.w[0]) + '°/s'); set('s_wy', sgn(sst.w[1]) + '°/s'); set('s_wz', sgn(sst.w[2]) + '°/s');
  set('s_f', `${sgn(sst.f[0])}, ${sgn(sst.f[1])}`); set('s_r', sgn(sst.f[2]) + '°'); set('s_gs', sst.gs.toFixed(2));
}
{
  $('s_on').onclick = () => send('stab on');
  $('s_off').onclick = () => send('stab off');
  $('s_level').onclick = () => send('stab level');
  $('st_go').onclick = () => seq(['cfg stamp ' + $('st_amp').value, 'cfg stroll ' + $('st_roll').value, 'stab test']);
  $('st_stop').onclick = () => send('stab test stop');
  $('g_apply').onclick = () => {
    const c = [['skp', 'g_kp'], ['skd', 'g_kd'], ['ski', 'g_ki'], ['srkp', 'g_rkp'], ['srkd', 'g_rkd'], ['srki', 'g_rki'],
               ['ssign', 'g_sign'], ['srsign', 'g_rsign'], ['syaw', 'g_yaw']].map(([k, id]) => 'cfg ' + k + ' ' + $(id).value);
    seq(c);
  };
  setInterval(drawStab, 50);
}

function stop() { stops++; onStop.forEach(f => f()); cancelTorqueSequence(); send('stop'); }

// ---- full log: every line the page receives (stream; status poll only while the stream is down) ----
const LOG_MAX = 250000;
const LOG = [];                           // [pc time ms, line]
let logSseMs = 0, logT0 = Date.now(), lastPollT = '';
function rec(line, src) {
  if (!line) return;
  torqueEvent(line);
  const now = Date.now();
  if (src === 'sse') logSseMs = now;
  else {
    if (now - logSseMs < 2000) return;    // the stream has it already
    if (line.startsWith('T,')) { if (line === lastPollT) return; lastPollT = line; }
  }
  if (!LOG.length) logT0 = now;
  LOG.push([now, line]);
  if (LOG.length > LOG_MAX) LOG.splice(0, 10000);
}
setInterval(() => {
  const min = LOG.length ? (LOG[LOG.length - 1][0] - LOG[0][0]) / 60000 : 0;
  $('csv').textContent = `Download log (CSV, all data) · ${LOG.length} lines, ${min.toFixed(1)} min`;
}, 1000);
// column layout: shared columns first, then one block per line type
const I_COLS = [
  ...['x', 'y', 'z'].map(a => ['bno_accel_' + a + '_m_s2', 0.01]), ...['x', 'y', 'z'].map(a => ['bno_gyro_' + a + '_dps', 1 / 16]),
  ['bno_heading_deg', 1 / 16], ['bno_roll_deg', 1 / 16], ['bno_pitch_deg', 1 / 16],
  ...['w', 'x', 'y', 'z'].map(a => ['bno_quat_' + a, 1 / 16384]), ...['x', 'y', 'z'].map(a => ['bno_linacc_' + a + '_m_s2', 0.01]),
  ['bno_temp_C', 1], ['bno_calib_sys_gyro_acc_mag', 'calib'],
  ['lsm_temp_C', 'lsmT'], ...['x', 'y', 'z'].map(a => ['lsm_gyro_' + a + '_dps', 0.07]),
  ...['x', 'y', 'z'].map(a => ['lsm_accel_' + a + '_m_s2', 0.000488 * 9.80665]), ...['x', 'y', 'z'].map(a => ['lis_mag_' + a + '_uT', 100 / 6842]),
];
const COLS = ['pc_time', 't_s', 'type', 'mkr_ms', 'state', 'step', 'nsteps', 'throttle_us', 'duty_pct', 'pack_V', 'arm_sw', 'mkr_5v_V', 'mkr_5v_min_V',
  'xiao_ms', 'xiao_5v_V', 'xiao_5v_min_V',
  'prof_t_ms', 'prof_target', 'prof_cmd', 'thrust_g',
  'z_phase', 'z_set_m', 'z_est_m', 'z_unclamped_m', 'z_speed_m_s', 'z_bias_m_s2', 'z_accel_vert_m_s2', 'z_throttle', 'z_sigma_m',
  'vane_mode', 'v1_deg', 'v2_deg', 'v3_deg', 'v4_deg', 'v1_us', 'v2_us', 'v3_us', 'v4_us', 'vane_limit_deg', 'vane_pins_v1_v4',
  'stab_mode', 'stab_tilt_x_deg', 'stab_tilt_y_deg', 'stab_roll_deg', 'stab_rate_x_dps', 'stab_rate_y_dps', 'stab_rate_z_dps',
  'stab_fx_vdeg', 'stab_fy_vdeg', 'stab_roll_cmd_vdeg', 'stab_gain', 'stab_target_lean_x_deg', 'stab_target_lean_y_deg', 'stab_target_roll_deg',
  'tof1_mm', 'tof1_status', 'tof2_mm', 'tof2_status', 'tof_height_mm', 'tof_tilt_deg', 'tof_height_filt_mm', 'tof_speed_mm_s',
  'tof1_zero_mm', 'tof2_zero_mm', 'th_phase', 'th_target_mm', 'th_height_mm', 'th_speed_mm_s', 'th_throttle_us', 'th_hover_us',
  'th_p_us', 'th_i_us', 'th_d_us', 'fin_vane', 'fin_cmd_deg', 'fin_rate_dps', 'fin_angle_deg',
  'torque_mode','torque_preview','torque_thrust_N','torque_x_Nm','torque_y_Nm','torque_z_Nm','torque_f1_N','torque_f2_N','torque_f3_N','torque_f4_N','torque_v1_deg','torque_v2_deg','torque_v3_deg','torque_v4_deg','torque_scale',
  'imu_present', ...I_COLS.map(c => c[0]), 'text'];
const CI = Object.fromEntries(COLS.map((c, i) => [c, i]));
const r3 = v => Number.isFinite(v) ? +v.toFixed(4) : '';
function decode(line) {                   // -> {column: value}
  const p = line.split(','), o = {}, n = x => +x;
  switch (line[1] === ',' ? line[0] : '') {
    case 'B': Object.assign(o,{type:'B',mkr_ms:p[1],torque_mode:p[2],torque_preview:p[3],torque_thrust_N:r3(p[4]/1000),torque_x_Nm:r3(p[5]/1e6),torque_y_Nm:r3(p[6]/1e6),torque_z_Nm:r3(p[7]/1e6),torque_scale:r3(p[16]/1000)});
              for(let i=0;i<4;i++){o['torque_f'+(i+1)+'_N']=r3(p[8+i]/1000);o['torque_v'+(i+1)+'_deg']=r3(p[12+i]/1000);}break;
    case 'T': Object.assign(o, {type: 'T', mkr_ms: p[1], state: p[2], step: p[3], nsteps: p[4], throttle_us: p[5], duty_pct: p[6],
                pack_V: r3(p[7] / 1000), arm_sw: p[8]});
              if (p.length >= 11) { o.mkr_5v_V = r3(p[9] / 1000); o.mkr_5v_min_V = r3(p[10] / 1000); } break;
    case 'S': Object.assign(o, {type: 'S', mkr_ms: p[1], step: p[2], nsteps: p[3], throttle_us: p[4], duty_pct: p[6]}); break;
    case 'P': Object.assign(o, {type: 'P', prof_t_ms: p[1], prof_target: r3(p[2] / 1000), prof_cmd: r3(p[3] / 1000), throttle_us: p[4],
                pack_V: r3(p[5] / 1000), mkr_5v_V: r3(p[6] / 1000), thrust_g: p[7] === '-' ? '' : p[7]}); break;
    case 'Z': Object.assign(o, {type: 'Z', mkr_ms: p[1], z_phase: p[2], z_set_m: r3(p[3] / 1000), z_est_m: r3(p[4] / 1000),
                z_unclamped_m: r3(p[5] / 1000), z_speed_m_s: r3(p[6] / 1000), z_bias_m_s2: r3(p[7] / 1000), z_accel_vert_m_s2: r3(p[8] / 1000),
                z_throttle: r3(p[9] / 1000), throttle_us: p[10], z_sigma_m: r3(p[11] / 1000)}); break;
    case 'V': Object.assign(o, {type: 'V', mkr_ms: p[1], vane_mode: p[2]});
              for (let k = 1; k <= 4; k++) { o['v' + k + '_deg'] = r3(p[2 + k] / 10); o['v' + k + '_us'] = p[6 + k]; }
              if (p[11] !== undefined) o.vane_limit_deg = p[11];
              if (p[12] !== undefined) o.vane_pins_v1_v4 = p[12].split('').map(d => 'D' + d).join(' '); break;
    case 'A': Object.assign(o, {type: 'A', mkr_ms: p[1], stab_mode: p[2], stab_tilt_x_deg: r3(p[3] / 10), stab_tilt_y_deg: r3(p[4] / 10),
                stab_roll_deg: r3(p[5] / 10), stab_rate_x_dps: r3(p[6] / 10), stab_rate_y_dps: r3(p[7] / 10), stab_rate_z_dps: r3(p[8] / 10),
                stab_fx_vdeg: r3(p[9] / 10), stab_fy_vdeg: r3(p[10] / 10), stab_roll_cmd_vdeg: r3(p[11] / 10), stab_gain: r3(p[12] / 100)});
              if (p.length >= 16) Object.assign(o, {stab_target_lean_x_deg: r3(p[13] / 10), stab_target_lean_y_deg: r3(p[14] / 10), stab_target_roll_deg: r3(p[15] / 10)});
              break;
    case 'L': Object.assign(o, {type: 'L', mkr_ms: p[1], tof1_mm: p[2], tof1_status: TOF_ST[+p[3]] || p[3], tof2_mm: p[4],
                tof2_status: TOF_ST[+p[5]] || p[5], tof_height_mm: +p[6] > -9000 && !(p.length < 10 && +p[6] === -1) ? p[6] : '',
                tof_tilt_deg: +p[7] >= 0 ? r3(p[7] / 10) : ''});
              if (p.length >= 10 && +p[8] > -9000) Object.assign(o, {tof_height_filt_mm: p[8], tof_speed_mm_s: p[9]});
              if (p.length >= 12) Object.assign(o, {tof1_zero_mm: p[10], tof2_zero_mm: p[11]});
              break;
    case 'Q': Object.assign(o, {type: 'Q', mkr_ms: p[1], fin_vane: p[2], fin_cmd_deg: r3(p[3] / 10), fin_rate_dps: r3(p[4] / 10), fin_angle_deg: r3(p[5] / 10)}); break;
    case 'H': Object.assign(o, {type: 'H', mkr_ms: p[1], th_phase: p[2], th_target_mm: p[3], th_height_mm: +p[4] > -9000 ? p[4] : '',
                th_speed_mm_s: p[5], th_throttle_us: p[6], th_hover_us: p[7], th_p_us: p[8], th_i_us: p[9], th_d_us: p[10], throttle_us: p[6]}); break;
    case 'X': Object.assign(o, {type: 'X', xiao_ms: p[1], xiao_5v_V: r3(p[2] / 1000), xiao_5v_min_V: r3(p[3] / 1000)}); break;
    case 'I': Object.assign(o, {type: 'I', mkr_ms: p[1], imu_present: p[2]});
              I_COLS.forEach(([name, k], i) => {
                const raw = p[3 + i]; if (raw === undefined || raw === '') return;
                const v = n(raw);
                o[name] = k === 'calib' ? [v >> 6 & 3, v >> 4 & 3, v >> 2 & 3, v & 3].join(' ') : k === 'lsmT' ? r3(v / 256 + 25) : r3(v * k);
              }); break;
    default:  o.type = line.startsWith('>') ? 'cmd' : line.startsWith('#') ? 'event' : 'other'; o.text = line;
  }
  return o;
}
function dl(name, text, mime) {
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([text], {type: mime}));
  a.download = name + '_' + new Date().toISOString().replace(/[:.]/g, '-') + (mime === 'text/csv' ? '.csv' : '.txt');
  a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 1000);
}
$('csv').onclick = () => {
  const out = [COLS.join(',')], t0 = LOG.length ? LOG[0][0] : 0;
  for (const [ms, line] of LOG) {
    const o = decode(line), row = new Array(COLS.length).fill('');
    row[0] = new Date(ms).toISOString(); row[1] = ((ms - t0) / 1000).toFixed(3);
    for (const k in o) if (k in CI) row[CI[k]] = o[k];
    if (row[CI.text]) row[CI.text] = '"' + String(row[CI.text]).replace(/"/g, '""') + '"';
    out.push(row.join(','));
  }
  dl('stand_all', out.join('\n') + '\n', 'text/csv');
};
$('rawlog').onclick = () => dl('stand_raw', LOG.map(([ms, l]) => new Date(ms).toISOString() + ' ' + l).join('\n') + '\n', 'text/plain');
$('clrlog').onclick = () => { LOG.length = 0; };

// TORQUE-SCRIPT-BEGIN
const tcDefs=[
 ['tkpx','Kp x · N·m/rad',.2223,0,2,.001],['tkdx','Kd x · N·m·s/rad',.1482,0,1,.001],
 ['tkpy','Kp y',.2223,0,2,.001],['tkdy','Kd y',.1482,0,1,.001],['tkdz','Kd z · spin only',.005,0,.1,.0001],
 ['tlever','CG→vane L · m',.170,.02,.5,.001],['trad','Radial lever a · m',.0215,.003,.06,.0005],
 ['trho','Density · kg/m³',1.225,.5,2,.005],['tarea','Vane area · m²',.00105,.0001,.01,.00001],
 ['tslope','Lift slope · /rad',2.46,.1,8,.01],['teta','Flow factor',.9,.05,1,.01],
 ['tvref','Reference speed · m/s',47.5,5,150,.5],['ttref','Reference thrust · N',14.2,1,60,.1],
 ['ttmin','Model min thrust · N',.5,.1,20,.1],['ttmax','Model max thrust · N',60,1,100,.1],
 ['tlimit','Output limit · °',10,1,20,.5],['tlinear','Linear-model range · °',15,1,22,.5],
 ['ttau','Fan lag · s',.12,.01,1,.01],['tpreview','Preview thrust · N',14.2,1,60,.1],
 ['tforce','Mechanical/force sign',-1,-1,1,2]];
let tcEpoch=0,tcBusy=false,tcWaiters=[],tcLast=null;
function cancelTorqueSequence(){tcEpoch++;for(const w of tcWaiters){clearTimeout(w.timer);w.reject(Error('Cancelled'));}tcWaiters=[];}
function tcShow(){if(!tcLast)return;
  tcNote(`Controller: ${['legacy','physics','lookup'][tcLast.mode]} · ${tcLast.on?'ON':'OFF'} · ${tcLast.preview?'PREVIEW':'LIVE selected'} · gyro ${tcLast.bias?'zeroed':'not zeroed'} · lookup ${tcLast.ready?'loaded':'example only'}${tcLast.zero?' · zeroing…':''}`);
  if(!tcLast.on){$('tc_values').textContent='Controller OFF. No active torque/vane correction commands.';$('tc_vanes').innerHTML='';}}
function tcNote(s){$('tc_state').textContent=s;}
function torqueEvent(line){
 if(line.startsWith('# ERR'))for(const w of [...tcWaiters]){clearTimeout(w.timer);w.reject(Error(line));tcWaiters=tcWaiters.filter(x=>x!==w);}
 for(const w of [...tcWaiters])if(w.match(line)){clearTimeout(w.timer);w.resolve(line);tcWaiters=tcWaiters.filter(x=>x!==w);}
 if(line.startsWith('# TPAR ')){const p=line.split(' '),el=$('tc_'+p[2]);if(el)el.value=(+p[3]/1e6).toString();}
 if(line.startsWith('# TCFG ')){const p=line.split(' ');tcLast={mode:+p[2],preview:+p[3],ready:+p[4],bias:+p[5],zero:+p[6],on:+p[7]};tcShow();}
 if(tcLast&&/^# STAB (ON|off)/.test(line)){tcLast.on=line.startsWith('# STAB ON')?1:0;tcShow();}   // `stab on|off` sends no TCFG line
 if(line.startsWith('B,')){const p=line.split(',');if(p.length<17)return;
  $('tc_values').textContent=`${+p[3]?'PREVIEW / no vane correction output':'LIVE'} · modeled thrust ${(p[4]/1000).toFixed(2)} N · requested torque [${p.slice(5,8).map(v=>(v/1e6).toFixed(4)).join(', ')}] N·m · allocation ${(p[16]/1000).toFixed(3)}`;
  $('tc_vanes').innerHTML=[0,1,2,3].map(i=>`<tr><td>V${i+1}</td><td>${(p[8+i]/1000).toFixed(3)}</td><td>${(p[12+i]/1000).toFixed(2)}</td><td>${vstate.us?.[i]??'—'}</td></tr>`).join('');
 }
}
async function tcSend(command,match,timeout=2500){
 let waiter;const ack=new Promise((resolve,reject)=>{waiter={resolve,reject,match,timer:setTimeout(()=>{tcWaiters=tcWaiters.filter(w=>w!==waiter);reject(Error('MKR did not acknowledge: '+command));},timeout)};tcWaiters.push(waiter);});
 ack.catch(()=>{});
 try{const response=await fetch('/api/cmd?c='+encodeURIComponent(command),{cache:'no-store'});if(!response.ok)throw Error('Command HTTP '+response.status);return await ack;}
 catch(e){clearTimeout(waiter.timer);tcWaiters=tcWaiters.filter(w=>w!==waiter);ack.catch(()=>{});throw e;}
}
async function tcJob(job){if(tcBusy){tcNote('Wait for the current operation or press STOP.');return;}tcBusy=true;const epoch=tcEpoch;let changed=false;   // only a job that changed something may switch the stabilizer off when it fails
 const step=async(c,m,t)=>{if(epoch!==tcEpoch)throw Error('Cancelled');if(c!=='torque status')changed=true;const v=await tcSend(c,m,t);if(epoch!==tcEpoch)throw Error('Cancelled');return v;};
 try{await job(step);}catch(e){tcNote(e.message);if(changed&&epoch===tcEpoch)send('stab off');}finally{tcBusy=false;}}
const tcCfg=()=>Object.fromEntries(tcDefs.map(([k])=>[k,+$('tc_'+k).value]));
function tcValidate(values){for(const[k,,def,lo,hi]of tcDefs){const v=values[k];if(!Number.isFinite(v)||v<lo||v>hi)throw Error(k+' out of range');}
 if(![-1,1].includes(values.tforce)||values.tlimit>values.tlinear||values.ttmin>=values.ttmax||values.tpreview<values.ttmin||values.tpreview>values.ttmax)throw Error('Inconsistent force sign, angles or thrust interval');}
function tcStopped(){if(running)throw Error('Stop the motor first.');if(mkrAge<0||mkrAge>1800)throw Error('MKR telemetry is stale.');}
const tcOff=async step=>step('stab off',l=>/^# STAB (off:|already off)/.test(l));
async function tcApply(step,values){tcStopped();tcValidate(values);await tcOff(step);
 for(const[k]of tcDefs)await step('cfg '+k+' '+values[k],l=>{const p=l.split(' ');return p[1]==='TPAR'&&p[2]===k&&Math.abs(+p[3]/1e6-values[k])<.000003;});
 await step('torque status',l=>l==='# TCFG-END');}
function tcDownload(name,data){const a=document.createElement('a'),url=URL.createObjectURL(new Blob([JSON.stringify(data,null,2)],{type:'application/json'}));a.href=url;a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);}
function tcGrids(data){const grids=Array.isArray(data)?data:[data,data,data,data];if(grids.length!==4)throw Error('Need one or four grids.');
 grids.forEach(g=>{if(!g||g.angle_deg?.length!==7||g.thrust_N?.length!==3||g.force_N?.length!==3)throw Error('Each grid needs 7 angles × 3 thrust levels.');
 const a=g.angle_deg,t=g.thrust_N,z=a.indexOf(0);if(z<0||a[0]>=0||a[6]<=0)throw Error('Include zero angle and both signs.');
 if(a.some((v,i)=>!Number.isFinite(v)||Math.abs(v)>22||(i&&v<=a[i-1]))||t.some((v,i)=>!Number.isFinite(v)||v<=0||v>100||(i&&v<=t[i-1])))throw Error('Invalid angle/thrust axes.');
 if(g.force_N.some(r=>r.length!==7||Math.abs(r[z])>1e-5||r.some((v,i)=>!Number.isFinite(v)||Math.abs(v)>20||(i&&v<=r[i-1]))))throw Error('Force rows must increase monotonically and be zero at neutral.');});
 for(const g of grids)if(JSON.stringify(g.angle_deg)!==JSON.stringify(grids[0].angle_deg)||JSON.stringify(g.thrust_N)!==JSON.stringify(grids[0].thrust_N))throw Error('All four grids must share angle and thrust axes.');return grids;}
{
 $('tc_fields').innerHTML=tcDefs.map(([k,label,v,lo,hi,step])=>`<label>${label}<input id="tc_${k}" type="number" value="${v}" min="${lo}" max="${hi}" step="${step}"></label>`).join('');
 $('tc_read').onclick=()=>tcJob(async step=>{await step('torque status',l=>l==='# TCFG-END');});
 $('tc_apply').onclick=()=>{const values=tcCfg();tcJob(step=>tcApply(step,values));};
 $('tc_zero').onclick=()=>tcJob(async step=>{tcStopped();await tcOff(step);await step('torque zero',l=>l.startsWith('# TZERO '),4500);});
 $('tc_preview').onclick=()=>{const method=$('tc_method').value;tcJob(async step=>{tcStopped();await tcOff(step);await step('torque '+method,l=>l.startsWith('# TCFG '));await step('torque preview',l=>l.startsWith('# TCFG '));await step('stab on',l=>l.startsWith('# STAB ON'));});};
 $('tc_live').onclick=()=>{const method=$('tc_method').value;tcJob(async step=>{tcStopped();await tcOff(step);await step('torque '+method,l=>l.startsWith('# TCFG '));await step('torque live',l=>l.startsWith('# TCFG ')&&l.split(' ')[3]==='0');await step('stab on',l=>l.startsWith('# STAB ON'));});};
 $('tc_off').onclick=()=>{cancelTorqueSequence();send('stab off');};
 $('tc_legacy').onclick=()=>tcJob(async step=>{tcStopped();await tcOff(step);await step('torque legacy',l=>l.startsWith('# TCFG '));});
 $('tc_calc').onclick=()=>{const w=+$('tc_wn').value,z=+$('tc_zeta').value,ix=+$('tc_ix').value,iy=+$('tc_iy').value;
  if(![w,z,ix,iy].every(v=>Number.isFinite(v)&&v>0)){tcNote('Frequency, damping and inertia must be positive.');return;}
  $('tc_tkpx').value=(ix*w*w).toFixed(6);$('tc_tkdx').value=(2*ix*z*w).toFixed(6);$('tc_tkpy').value=(iy*w*w).toFixed(6);$('tc_tkdy').value=(2*iy*z*w).toFixed(6);tcNote('Starting gains calculated. Apply values while stopped.');};
 $('tc_save').onclick=()=>{try{const values=tcCfg();tcValidate(values);tcDownload('airx-torque.json',{parameters:values,method:$('tc_method').value});}catch(e){tcNote(e.message);}};
 $('tc_file').onchange=async()=>{try{const f=$('tc_file').files[0];if(!f)return;const d=JSON.parse(await f.text());tcValidate(d.parameters);if(!['physics','lookup'].includes(d.method))throw Error('Invalid method');for(const[k]of tcDefs)$('tc_'+k).value=d.parameters[k];$('tc_method').value=d.method;tcNote('Imported locally. Apply values to send to MKR.');}catch(e){tcNote(e.message);}};
 $('tc_upload').onclick=()=>{let grids;try{tcStopped();grids=tcGrids(JSON.parse($('tc_table').value));}catch(e){tcNote(e.message);return;}
  tcJob(async step=>{await tcOff(step);await step('tlut start',l=>l==='# TLUT START');
   for(let j=0;j<7;j++)await step('tlut a '+j+' '+grids[0].angle_deg[j],l=>l==='# TLUT POINT');
   for(let j=0;j<3;j++)await step('tlut t '+j+' '+grids[0].thrust_N[j],l=>l==='# TLUT POINT');
   for(let i=0;i<4;i++)for(let j=0;j<3;j++)for(let k=0;k<7;k++)await step(`tlut f ${i+1} ${j} ${k} ${grids[i].force_N[j][k]}`,l=>l==='# TLUT POINT');
   await step('tlut commit',l=>l==='# TLUT COMMIT');tcNote('Complete force table committed in RAM. Re-upload after reset.');});};
 setTimeout(()=>$('tc_read').click(),2200);
}
// TORQUE-SCRIPT-END

$('stop').onclick = stop;
document.querySelectorAll('button[data-c]').forEach(b => b.onclick = () => send(b.dataset.c));
$('hold').oninput = () => { $('holdv').textContent = (+$('hold').value).toFixed(1) + ' %'; };
$('holdb').onclick = () => send('hold ' + (+$('hold').value).toFixed(2));
$('apply').onclick = () => {
  const s = $('c_start').value, e = $('c_end').value;
  seq(['cfg start 5', 'cfg end ' + e, 'cfg start ' + s, 'cfg step ' + $('c_step').value,
       'cfg hold ' + $('c_hold').value, 'cfg down ' + ($('c_down').checked ? 1 : 0)]);
};
function sendRaw() { const v = $('raw').value.trim(); if (v) { send(v); $('raw').value = ''; } }
$('rawb').onclick = sendRaw;
$('raw').onkeydown = e => { if (e.key === 'Enter') sendRaw(); };

document.addEventListener('keydown', e => {
  const typing = (e.target.tagName === 'TEXTAREA' && !e.target.readOnly) || (e.target.tagName === 'INPUT' && e.target.type !== 'range' && e.target.type !== 'checkbox');
  if (e.key === 'Escape' || (e.key === ' ' && !typing)) { e.preventDefault(); stop(); }
});
// Switching tabs keeps the motor running; losing Wi-Fi, closing or reloading the page stops it. Browsers slow a hidden
// page's timers to 1 s or worse, too slow for the XIAO's 0.8 s limit, so while hidden a worker (not slowed) sends the
// heartbeat. While visible only poll() does: a page that hangs in front of you still stops the motor.
let bgBeat = null;
try {
  bgBeat = new Worker(URL.createObjectURL(new Blob([`let until = 0, busy = false;
    onmessage = e => { until = e.data; beat(); };
    async function beat() {
      if (busy || Date.now() > until) return;
      busy = true;
      const c = new AbortController(), t = setTimeout(() => c.abort(), 600);
      try { await fetch('${location.origin}/api/hb', {cache: 'no-store', signal: c.signal}); } catch (e) {}
      clearTimeout(t); busy = false;
    }
    setInterval(beat, 200);`], {type: 'text/javascript'})));
} catch (e) { /* no worker: a hidden page then stops the motor after 0.8 s */ }
function beatNow() { if (bgBeat) bgBeat.postMessage(document.hidden ? 8.64e15 : Date.now() + 1500); }   // overlap while poll() picks up again
document.addEventListener('visibilitychange', beatNow);
if (document.hidden) beatNow();
window.addEventListener('pagehide', () => { if (autoStop) navigator.sendBeacon('/api/cmd?c=stop'); });
</script></body></html>
)HTML";

// ================================================================ plot page --
// PlotJuggler-style live plotter. Reads the Server-Sent Events stream on SSE_PORT.
static const char PLOT_PAGE[] = R"PLOT(<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>EDF plotter</title>
<style>
:root{--bg:#0f1115;--card:#171a21;--line:#2a2f3a;--txt:#e7e9ee;--mut:#8b93a3;--acc:#58a6ff;--bad:#f85149}
*{box-sizing:border-box}
html,body{height:100%;margin:0}
body{background:var(--bg);color:var(--txt);font:13px/1.35 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif;display:flex;flex-direction:column}
header{display:flex;gap:8px;align-items:center;padding:8px 12px;border-bottom:1px solid var(--line);flex-wrap:wrap}
header h1{font-size:15px;margin:0 6px 0 0}
a{color:var(--acc)}
button,select,input{font:inherit;color:var(--txt);background:#222733;border:1px solid var(--line);border-radius:6px;padding:4px 10px}
button{cursor:pointer}button:hover{border-color:var(--acc)}
button.on{border-color:var(--acc);color:var(--acc)}
#stop{background:var(--bad);border-color:var(--bad);color:#fff;font-weight:700}
#status{margin-left:auto;color:var(--mut);max-width:40ch;overflow:hidden;text-overflow:ellipsis;white-space:nowrap}
#conn{padding:2px 9px;border-radius:99px;font-size:12px;background:var(--line)}
#conn.ok{background:#1d3b25;color:#3fb950}#conn.bad{background:#3d1d1c;color:var(--bad)}
#main{flex:1;display:flex;min-height:0}
#side{width:290px;border-right:1px solid var(--line);display:flex;flex-direction:column;min-height:0}
#filter{margin:8px;background:#11141a}
#tree{flex:1;overflow:auto;padding:0 4px 8px}
.grp{color:var(--mut);padding:8px 6px 2px;font-size:12px;text-transform:uppercase;letter-spacing:.04em}
.sig{display:flex;justify-content:space-between;gap:8px;padding:3px 6px 3px 14px;border-radius:5px;cursor:grab;user-select:none}
.sig:hover{background:#222733}
.sig .val{color:var(--mut);font-variant-numeric:tabular-nums;white-space:nowrap}
#plots{flex:1;display:flex;flex-direction:column;min-width:0;padding:6px;gap:6px}
.plot{flex:1;position:relative;background:var(--card);border:1px solid var(--line);border-radius:8px;min-height:90px}
.plot.active{border-color:#3b4a66}.plot.drop{border-color:var(--acc)}
.plot canvas{position:absolute;inset:0;width:100%;height:100%;cursor:crosshair}
.legend{position:absolute;left:54px;top:5px;right:110px;display:flex;flex-wrap:wrap;gap:2px 14px;font-size:12px}
.li{cursor:pointer;display:flex;align-items:center;gap:6px;font-variant-numeric:tabular-nums;background:rgba(23,26,33,.85);border-radius:4px;padding:0 3px}
.li i{width:14px;border-top:2px solid;display:inline-block}
.li .v{color:var(--mut)}
.li:hover .n{text-decoration:line-through}
.pbtn{position:absolute;right:6px;top:4px;display:flex;gap:4px}
.pbtn button{padding:0 7px;font-size:12px}
.empty{position:absolute;inset:0;display:flex;align-items:center;justify-content:center;color:var(--mut);pointer-events:none}
.hint{color:var(--mut);font-size:12px;padding:6px 10px;border-top:1px solid var(--line)}
#posepane{width:400px;border-left:1px solid var(--line);display:flex;flex-direction:column;min-height:0;padding:6px;gap:6px}
#posepane.hide{display:none}
#posebox{flex:1;position:relative;background:var(--card);border:1px solid var(--line);border-radius:8px;min-height:200px}
#posecv{position:absolute;inset:0;width:100%;height:100%;cursor:grab}
#posero{position:absolute;left:8px;top:6px;font-size:12px;line-height:1.55;font-variant-numeric:tabular-nums;pointer-events:none}
#posero b{font-weight:600;color:var(--txt)}#posero span{color:var(--mut)}
#posesrc{position:absolute;left:8px;bottom:6px;right:8px;font-size:11px;color:var(--mut);pointer-events:none}
.posectl{display:flex;flex-wrap:wrap;gap:6px;align-items:center;font-size:12px}
.posectl input,.posectl select{padding:2px 6px;width:auto}
@media(max-width:1100px){#posepane{width:320px}}
@media(max-width:760px){#side{width:180px}}
</style></head><body>
<header>
 <h1>EDF plotter</h1>
 <a href="/">← control panel</a>
 <button id="pause" title="P">Pause</button>
 <label>Window <select id="win"><option>2</option><option>5</option><option selected>10</option><option>30</option><option>60</option><option>120</option></select> s</label>
 <button id="addp">+ Plot</button>
 <button id="posebtn" title="3D view of the vehicle's orientation">3D pose</button>
 <button id="csv" title="The signals in the plots (all of them if nothing is plotted)">Export CSV</button>
 <button id="csvall" title="Every signal received: use this for tuning logs">Export all</button>
 <button id="clr">Clear data</button>
 <button id="stop" title="Esc / Space">STOP</button>
 <span id="conn">connecting</span>
 <span id="status"></span>
</header>
<div id="main">
 <aside id="side">
  <input id="filter" placeholder="Filter signals…">
  <div id="tree"></div>
  <div class="hint">Drag a signal onto a plot, or click it to add it to the highlighted plot. Click a legend entry to remove it.
  Wheel: zoom time. Drag: pan (pauses). Double-click: back to live.</div>
 </aside>
 <section id="plots"></section>
 <aside id="posepane" class="hide">
  <div id="posebox"><canvas id="posecv"></canvas><div id="posero"></div><div id="posesrc"></div></div>
  <div class="posectl">
   <button id="pose_level" title="Treat the current orientation as upright, heading 0">Level here</button>
   <button id="pose_unlevel">Clear level</button>
   <button id="pose_view">Reset view</button>
  </div>
  <div class="posectl">
   <button id="dr_reset" title="Zero the dead-reckoned position here">Reset position</button>
   <label>Leash <select id="dr_leash" title="Bleeds off velocity: keeps drift bounded on long airborne periods, but under-reports climbs and makes stop-start motion drift. Off by default: the ground model re-zeroes at every landing."><option value="0" selected>off</option><option value="10">10 s</option><option value="4">4 s</option><option value="1.5">1.5 s</option></select></label>
   <label><input id="dr_zupt" type="checkbox" checked style="width:auto"> ZUPT</label>
   <label title="Grounded (on the stand/rail floor) = not moving: position held. Airborne once thrust is on and real motion is felt; stays airborne if the thrust is cut, until it has landed and is still."><input id="dr_thr" type="checkbox" checked style="width:auto"> ground model</label>
   <label title="Accelerations this close to the learned bias are treated as zero (stops noise and bias creep integrating)">Deadband <select id="dr_db"><option value="0">off</option><option value="0.05">0.05</option><option value="0.1" selected>0.1</option><option value="0.2">0.2</option></select> m/s²</label>
   <label><input id="dr_trail" type="checkbox" checked style="width:auto"> trail</label>
  </div>
  <div class="posectl">
   <label>Vehicle axis = sensor <select id="pose_up"><option>+y</option><option>-y</option><option>+z</option><option>-z</option><option>+x</option><option>-x</option></select></label>
   <label>Deck yaw <input id="pose_yaw" type="number" step="5" value="-30" style="width:56px">°</label>
  </div>
 </aside>
</div>
<script>
const $ = id => document.getElementById(id);
// Categorical palette (dark), fixed order, max 8 curves per plot.
const COLORS = ['#338ced', '#e76624', '#00a888', '#d28e05', '#e24d8b', '#0aac23', '#9887ef', '#eb6263'];
const BUF_S = 130;                       // seconds of history kept per signal
const STATE = {OFF: 0, IDLE: 1, SWEEP: 2, HOLD: 3, PROFILE: 4, ZHOLD: 5, THOLD: 6};
const ZPH = {SPIN: 0, CAL: 1, PRELOAD: 2, LIFT: 3, CLIMB: 4, HOLD: 5, DESC: 6, SINK: 7, SETTLE: 8, BLIND: 9, DONE: 10};

// I line fields after "I,ms,present": [name, scale, unit]. Keep in step with the MKR firmware.
const XYZ = (base, k, u) => ['x', 'y', 'z'].map(a => [base + a, k, u]);
const I_FIELDS = [
  ...XYZ('bno055/accel/', 0.01, 'm/s²'),
  ...XYZ('bno055/gyro/', 1 / 16, '°/s'),
  ['bno055/euler/heading', 1 / 16, '°'], ['bno055/euler/roll', 1 / 16, '°'], ['bno055/euler/pitch', 1 / 16, '°'],
  ...['w', 'x', 'y', 'z'].map(a => ['bno055/quat/' + a, 1 / 16384, '']),
  ...XYZ('bno055/lin_accel/', 0.01, 'm/s²'),
  ['bno055/temp', 1, '°C'], ['bno055/calib', 'calib', ''],
  ['lsm6dsox/temp', 'lsmT', '°C'],
  ...XYZ('lsm6dsox/gyro/', 0.07, '°/s'),
  ...XYZ('lsm6dsox/accel/', 0.000488 * 9.80665, 'm/s²'),
  ...XYZ('lis3mdl/mag/', 100 / 6842, 'µT'),
];

const sig = new Map();                   // name -> {t:[], v:[], h, unit}
let t0 = null, lastMkrMs = null, lastMkrRecv = 0;
let paused = false, viewEnd = 0, win = 10, hoverT = null;
let plots = [], active = 0, treeDirty = true, lines = 0, rate = 0;

function add(name, t, v, unit) {
  if (!Number.isFinite(v)) return;
  let s = sig.get(name);
  if (!s) { s = {t: [], v: [], h: 0, unit}; sig.set(name, s); treeDirty = true; }
  s.t.push(t); s.v.push(v);
  while (s.h < s.t.length && t - s.t[s.h] > BUF_S) s.h++;
  if (s.h > 20000) { s.t.splice(0, s.h); s.v.splice(0, s.h); s.h = 0; }
}
function mkrTime(ms) {
  if (lastMkrMs !== null && ms + 1000 < lastMkrMs) clearData('MKR restarted: data cleared');
  if (t0 === null) t0 = ms;
  lastMkrMs = ms; lastMkrRecv = performance.now();
  return (ms - t0) / 1000;
}
function estTime() {
  return lastMkrMs === null ? null : (lastMkrMs - t0 + (performance.now() - lastMkrRecv)) / 1000;
}
// latest fan command, for the dead-reckoning thrust model
const thr = {known: false, offSince: null};
function notePulse(t, us) {
  if (t === null) return;
  thr.known = true;
  if (us <= 1050) { if (thr.offSince === null) thr.offSince = t; }
  else thr.offSince = null;
}
function onLine(line) {
  lines++;
  const p = line.split(',');
  if (p[0] === 'B' && p.length>=17) {
    const t=mkrTime(+p[1]);add('torque/mode',t,+p[2],'0 legacy 1 physics 2 lookup');add('torque/preview',t,+p[3],'');add('torque/thrust_N',t,p[4]/1000,'N');
    ['x','y','z'].forEach((a,i)=>add('torque/request_'+a,t,p[5+i]/1e6,'N·m'));
    for(let i=0;i<4;i++){add('torque/force_V'+(i+1),t,p[8+i]/1000,'N');add('torque/target_V'+(i+1),t,p[12+i]/1000,'°');}
    add('torque/allocation_scale',t,p[16]/1000,'');
  } else if (p[0] === 'I') {
    const t = mkrTime(+p[1]);
    queueMicrotask(() => derivePose(t));
    I_FIELDS.forEach((f, i) => {
      const raw = p[3 + i];
      if (raw === undefined || raw === '') return;
      const r = +raw;
      if (f[1] === 'calib') {
        add('bno055/calib/sys', t, r >> 6 & 3, ''); add('bno055/calib/gyro', t, r >> 4 & 3, '');
        add('bno055/calib/accel', t, r >> 2 & 3, ''); add('bno055/calib/mag', t, r & 3, '');
      } else if (f[1] === 'lsmT') add(f[0], t, r / 256 + 25, f[2]);
      else add(f[0], t, r * f[1], f[2]);
    });
  } else if (p[0] === 'T' && p.length >= 9) {
    const t = mkrTime(+p[1]);
    add('stand/state', t, STATE[p[2]] ?? -1, '0 off 1 idle 2 sweep 3 hold 4 profile 5 zhold');
    add('stand/throttle_us', t, +p[5], 'µs'); add('stand/duty_pct', t, +p[6], '%');
    notePulse(t, p[2] === 'OFF' ? 1000 : +p[5]);
    add('stand/pack_V', t, +p[7] / 1000, 'V'); add('stand/arm_switch', t, +p[8], '');
    if (p.length >= 11) { add('stand/mkr_5v_V', t, +p[9] / 1000, 'V'); add('stand/mkr_5v_min_V', t, +p[10] / 1000, 'V'); }
  } else if (p[0] === 'P' && p.length >= 8) {
    const t = estTime(); if (t === null) return;
    add('profile/target', t, +p[2] / 1000, ''); add('profile/cmd', t, +p[3] / 1000, '');
    add('profile/pulse_us', t, +p[4], 'µs');
    notePulse(t, +p[4]);
    if (p[7] !== '-') add('profile/thrust_g', t, +p[7], 'g');
  } else if (p[0] === 'Z' && p.length >= 12) {
    // Z,ms,phase,zsp_mm,z_mm,zfree_mm,v_mm_s,bias_mm_s2,avert_mm_s2,u_x1000,pulse_us,sigma_z_mm
    const t = mkrTime(+p[1]);
    add('zhold/height_set_m', t, p[3] / 1000, 'm'); add('zhold/height_est_m', t, p[4] / 1000, 'm');
    add('zhold/height_unclamped_m', t, p[5] / 1000, 'm'); add('zhold/speed_est_m_s', t, p[6] / 1000, 'm/s');
    add('zhold/accel_bias_mg', t, p[7] / 9.80665, 'mg'); add('zhold/accel_vert_m_s2', t, p[8] / 1000, 'm/s²');
    add('zhold/throttle', t, p[9] / 1000, ''); add('zhold/pulse_us', t, +p[10], 'µs');
    notePulse(t, +p[10]);
    zstate.phase = p[2]; zstate.t = t;
    add('zhold/sigma_height_m', t, p[11] / 1000, 'm'); add('zhold/phase', t, ZPH[p[2]] ?? -1, '');
  } else if (p[0] === 'L' && p.length >= 8) {
    // height sensors: L,ms,d1,s1,d2,s2,h,tilt   (a distance is only plotted while its status is ok)
    const t = mkrTime(+p[1]);
    if (+p[3] === 0) add('tof/1_mm', t, +p[2], 'mm');
    if (+p[5] === 0) add('tof/2_mm', t, +p[4], 'mm');
    add('tof/1_status', t, +p[3], ''); add('tof/2_status', t, +p[5], '');
    if (+p[6] > -9000 && !(p.length < 10 && +p[6] === -1)) add('tof/height_mm', t, +p[6], 'mm');
    if (p.length >= 10 && +p[8] > -9000) { add('tof/height_filt_mm', t, +p[8], 'mm'); add('tof/speed_mm_s', t, +p[9], 'mm/s'); }
  } else if (p[0] === 'Q' && p.length >= 6) {
    // bench fin latency trace: Q,ms,vane,cmd x10,rate x10,angle x10
    const t = mkrTime(+p[1]);
    add('fin/cmd_deg', t, p[3] / 10, '°'); add('fin/angle_deg', t, p[5] / 10, '°'); add('fin/rate_dps', t, p[4] / 10, '°/s');
  } else if (p[0] === 'H' && p.length >= 11) {
    // ToF height hold: H,ms,phase,target,height,speed,throttle,hover,p,i,d
    const t = mkrTime(+p[1]);
    add('thold/target_mm', t, +p[3], 'mm'); if (+p[4] > -9000) add('thold/height_mm', t, +p[4], 'mm');
    add('thold/speed_mm_s', t, +p[5], 'mm/s'); add('thold/throttle_us', t, +p[6], 'µs'); add('thold/hover_us', t, +p[7], 'µs');
    add('thold/p_us', t, +p[8], 'µs'); add('thold/i_us', t, +p[9], 'µs'); add('thold/d_us', t, +p[10], 'µs');
  } else if (p[0] === 'A' && p.length >= 13) {
    // stabilizer: A,ms,mode,tx,ty,roll,wx,wy,wz,fx,fy,r,gain
    const t = mkrTime(+p[1]);
    add('stab/tilt_about_x_deg', t, p[3] / 10, '°'); add('stab/tilt_about_y_deg', t, p[4] / 10, '°'); add('stab/roll_deg', t, p[5] / 10, '°');
    add('stab/rate_x_dps', t, p[6] / 10, '°/s'); add('stab/rate_y_dps', t, p[7] / 10, '°/s'); add('stab/rate_z_dps', t, p[8] / 10, '°/s');
    add('stab/fx_vdeg', t, p[9] / 10, '°'); add('stab/fy_vdeg', t, p[10] / 10, '°'); add('stab/roll_cmd_vdeg', t, p[11] / 10, '°');
    add('stab/gain_x', t, p[12] / 100, '');
    if (p.length >= 16) {
      add('stab/target_lean_x_deg', t, p[13] / 10, '°'); add('stab/target_lean_y_deg', t, p[14] / 10, '°'); add('stab/target_roll_deg', t, p[15] / 10, '°');
      add('stab/lean_x_deg', t, p[4] / 10, '°'); add('stab/lean_y_deg', t, -p[3] / 10, '°');   // nose lean, to compare with the target
    }
  } else if (p[0] === 'V' && p.length >= 11) {
    // V,ms,mode,d1..d4 (deg x10),us1..us4
    const t = mkrTime(+p[1]);
    for (let k = 1; k <= 4; k++) { add('vanes/v' + k + '_deg', t, p[2 + k] / 10, '°'); add('vanes/v' + k + '_us', t, +p[6 + k], 'µs'); }
  } else if (p[0] === 'X' && p.length >= 4) {
    const t = estTime(); if (t === null) return;
    add('xiao/5v_V', t, +p[2] / 1000, 'V'); add('xiao/5v_min_V', t, +p[3] / 1000, 'V');
  } else if (line.startsWith('#') || line.startsWith('>')) {
    $('status').textContent = line.replace(/^# ?/, '');
    $('status').title = line;
  }
}
function clearData(msg) {
  if (typeof drReset === 'function') drReset();
  thr.known = false; thr.offSince = null;
  sig.clear(); t0 = null; lastMkrMs = null; treeDirty = true;
  if (msg) $('status').textContent = msg;
}

// ---- stream ----
const ssePort = new URLSearchParams(location.search).get('sse') || 81;
let es = null, lastMsg = 0;
function connect() {
  es = new EventSource(location.protocol + '//' + location.hostname + ':' + ssePort + '/');
  es.onmessage = e => { lastMsg = performance.now(); onLine(e.data); };
}
connect();
setInterval(() => {
  rate = lines; lines = 0;
  const c = $('conn');
  if (es.readyState === 1 && performance.now() - lastMsg < 1500) { c.textContent = 'live · ' + rate + ' lines/s'; c.className = 'ok'; }
  else if (es.readyState === 1) { c.textContent = 'XIAO ok · no MKR data'; c.className = ''; }
  else { c.textContent = 'not connected'; c.className = 'bad'; }
}, 1000);

// ---- signal tree ----
const fmt = v => v === undefined ? '—' : Math.abs(v) >= 1000 ? v.toFixed(0) : Math.abs(v) >= 100 ? v.toFixed(1) : v.toFixed(3);
function lastVal(s) { return s.t.length > s.h ? s.v[s.v.length - 1] : undefined; }
function buildTree() {
  treeDirty = false;
  const f = $('filter').value.toLowerCase(), groups = {};
  for (const n of [...sig.keys()].sort()) {
    if (f && !n.toLowerCase().includes(f)) continue;
    const g = n.split('/')[0];
    (groups[g] = groups[g] || []).push(n);
  }
  let h = '';
  for (const g in groups) {
    h += `<div class="grp">${g}</div>`;
    for (const n of groups[g]) h += `<div class="sig" draggable="true" data-n="${n}" title="${n} (${sig.get(n).unit || 'no unit'})"><span>${n.slice(g.length + 1)}</span><span class="val" data-v="${n}"></span></div>`;
  }
  $('tree').innerHTML = h || '<div class="grp">waiting for data…</div>';
}
$('filter').oninput = buildTree;
$('tree').addEventListener('dragstart', e => { const n = e.target.closest('.sig'); if (n) e.dataTransfer.setData('text/plain', n.dataset.n); });
$('tree').addEventListener('click', e => { const n = e.target.closest('.sig'); if (n && plots[active]) addCurve(plots[active], n.dataset.n); });

// ---- plots ----
function save() { try { localStorage.setItem('edfplot', JSON.stringify({win, plots: plots.map(p => p.sigs), pose: poseOn, poseUp: $('pose_up').value, poseYaw: +$('pose_yaw').value,
  drLeash: $('dr_leash').value, drZupt: $('dr_zupt').checked, drTrail: $('dr_trail').checked,
  drThr: $('dr_thr').checked, drDb: $('dr_db').value})); } catch (e) {} }
function setActive(i) { active = i; plots.forEach((p, k) => p.el.classList.toggle('active', k === i)); }
function addCurve(P, n) {
  if (P.sigs.includes(n)) return;
  if (P.sigs.length >= COLORS.length) { $('status').textContent = 'Max ' + COLORS.length + ' curves per plot: add another plot'; return; }
  P.sigs.push(n); buildLegend(P); save();
}
function buildLegend(P) {
  P.lg.innerHTML = P.sigs.map((n, i) => `<span class="li" data-n="${n}" title="click to remove"><i style="border-color:${COLORS[i]}"></i><span class="n">${n}</span><span class="v" data-i="${i}"></span></span>`).join('');
  P.em.style.display = P.sigs.length ? 'none' : '';
}
function addPlot(sigs) {
  const el = document.createElement('div');
  el.className = 'plot';
  el.innerHTML = '<canvas></canvas><div class="legend"></div><div class="pbtn"><button data-a="clear" title="Remove all curves">clear</button><button data-a="del" title="Remove this plot">×</button></div><div class="empty">Drag signals here, or click one in the list</div>';
  $('plots').appendChild(el);
  const P = {sigs: [], el, cv: el.querySelector('canvas'), lg: el.querySelector('.legend'), em: el.querySelector('.empty')};
  plots.push(P);
  (sigs || []).forEach(n => P.sigs.push(n));
  buildLegend(P);
  el.addEventListener('mousedown', () => setActive(plots.indexOf(P)));
  el.addEventListener('dragover', e => { e.preventDefault(); el.classList.add('drop'); });
  el.addEventListener('dragleave', () => el.classList.remove('drop'));
  el.addEventListener('drop', e => { e.preventDefault(); el.classList.remove('drop'); const n = e.dataTransfer.getData('text/plain'); if (n) { addCurve(P, n); setActive(plots.indexOf(P)); } });
  P.lg.addEventListener('click', e => { const li = e.target.closest('.li'); if (li) { P.sigs = P.sigs.filter(x => x !== li.dataset.n); buildLegend(P); save(); } });
  el.querySelector('.pbtn').addEventListener('click', e => {
    const a = e.target.dataset.a;
    if (a === 'clear') { P.sigs = []; buildLegend(P); }
    if (a === 'del' && plots.length > 1) { el.remove(); plots.splice(plots.indexOf(P), 1); setActive(0); }
    save();
  });
  // time navigation
  let drag = null;
  P.cv.addEventListener('mousemove', e => {
    const r = P.cv.getBoundingClientRect(), x = e.clientX - r.left;
    const g = geom(r.width, r.height), [s0] = span();
    if (drag) {
      if (!paused) setPaused(true);
      viewEnd = drag.end - (x - drag.x) / g.pw * win;
    }
    hoverT = s0 + (x - g.L) / g.pw * win;
  });
  P.cv.addEventListener('mouseleave', () => { hoverT = null; drag = null; });
  P.cv.addEventListener('mousedown', e => { const [, s1] = span(); drag = {x: e.clientX - P.cv.getBoundingClientRect().left, end: s1}; });
  window.addEventListener('mouseup', () => { drag = null; });
  P.cv.addEventListener('dblclick', () => setPaused(false));
  P.cv.addEventListener('wheel', e => {
    e.preventDefault();
    const [, s1] = span();
    if (paused && hoverT !== null) { const frac = (s1 - hoverT) / win; win = Math.min(BUF_S, Math.max(0.5, win * (e.deltaY > 0 ? 1.15 : 1 / 1.15))); viewEnd = hoverT + frac * win; }
    else win = Math.min(BUF_S, Math.max(0.5, win * (e.deltaY > 0 ? 1.15 : 1 / 1.15)));
    syncWin(); save();
  }, {passive: false});
  setActive(plots.length - 1);
  save();
  return P;
}
function syncWin() {
  const sel = $('win');
  let opt = [...sel.options].find(o => +o.value === +win.toFixed(1));
  if (!opt) { opt = sel.querySelector('option[data-c]') || sel.appendChild(Object.assign(document.createElement('option'), {})); opt.dataset.c = 1; opt.value = win; opt.textContent = win.toFixed(1); }
  sel.value = opt.value;
}
function setPaused(v) {
  if (v && !paused) viewEnd = span()[1];   // freeze at the current live end (read before pausing)
  paused = v;
  $('pause').textContent = v ? 'Live' : 'Pause';
  $('pause').classList.toggle('on', v);
}
function span() {
  const end = paused ? viewEnd : (estTime() ?? 0);
  return [end - win, end];
}
const geom = (w, h) => ({L: 50, R: 10, T: 26, B: 20, pw: w - 60, ph: h - 46});
function lowerBound(a, h, x) { let lo = h, hi = a.length; while (lo < hi) { const m = (lo + hi) >> 1; if (a[m] < x) lo = m + 1; else hi = m; } return lo; }
function valueAt(s, t) { const i = lowerBound(s.t, s.h, t); const k = i >= s.t.length ? s.t.length - 1 : (i > s.h && t - s.t[i - 1] < s.t[i] - t ? i - 1 : i); return k >= s.h ? s.v[k] : undefined; }
function niceTicks(lo, hi, n) {
  const span = hi - lo, raw = span / Math.max(1, n), mag = Math.pow(10, Math.floor(Math.log10(raw)));
  let step = [1, 2, 5, 10].map(m => m * mag).find(s => s >= raw) || mag * 10;
  const count = st => Math.floor(hi / st + 1e-9) - Math.ceil(lo / st - 1e-9) + 1;
  while (count(step) < 3) {                          // always at least three labelled lines
    const m = step / Math.pow(10, Math.floor(Math.log10(step) + 1e-9));
    step = m >= 5 ? step * 0.4 : m >= 2 ? step * 0.5 : step * 0.5;
  }
  const out = []; for (let v = Math.ceil(lo / step - 1e-9) * step; v <= hi + step * 1e-9; v += step) out.push(+v.toFixed(10));
  return [out, step];
}
const tickFmt = (v, step) => step >= 1 ? v.toFixed(0) : v.toFixed(Math.min(6, Math.ceil(-Math.log10(step))));

function drawPlot(P, s0, s1) {
  const dpr = window.devicePixelRatio || 1, r = P.cv.getBoundingClientRect();
  const W = Math.round(r.width * dpr), H = Math.round(r.height * dpr);
  if (P.cv.width !== W || P.cv.height !== H) { P.cv.width = W; P.cv.height = H; }
  const ctx = P.cv.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, r.width, r.height);
  const g = geom(r.width, r.height);
  if (g.pw < 20 || g.ph < 20) return;
  // y range from the visible data
  let lo = Infinity, hi = -Infinity;
  for (const n of P.sigs) {
    const s = sig.get(n); if (!s) continue;
    for (let i = Math.max(s.h, lowerBound(s.t, s.h, s0) - 1); i < s.t.length && s.t[i] <= s1 + 0.05; i++) { const v = s.v[i]; if (v < lo) lo = v; if (v > hi) hi = v; }
  }
  if (!Number.isFinite(lo)) { lo = 0; hi = 1; }
  if (hi - lo < 1e-4 * Math.max(1, Math.abs(lo), Math.abs(hi))) { const m = (hi + lo) / 2; lo = m - 0.5; hi = m + 0.5; }   // flat signal: don't zoom into rounding noise
  const pad = (hi - lo) * 0.06; lo -= pad; hi += pad;
  const X = t => g.L + (t - s0) / win * g.pw, Y = v => g.T + (1 - (v - lo) / (hi - lo)) * g.ph;
  ctx.font = '11px system-ui, sans-serif'; ctx.lineWidth = 1;
  const [yt, ys] = niceTicks(lo, hi, Math.max(2, Math.floor(g.ph / 36)));
  ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
  for (const v of yt) { const y = Math.round(Y(v)) + 0.5; ctx.strokeStyle = '#2a2f3a'; ctx.beginPath(); ctx.moveTo(g.L, y); ctx.lineTo(g.L + g.pw, y); ctx.stroke(); ctx.fillStyle = '#8b93a3'; ctx.fillText(tickFmt(v, ys), g.L - 6, y); }
  const [xt, xs] = niceTicks(s0, s1, Math.max(2, Math.floor(g.pw / 90)));
  ctx.textAlign = 'center'; ctx.textBaseline = 'alphabetic';
  for (const t of xt) { const x = Math.round(X(t)) + 0.5; ctx.strokeStyle = '#20242d'; ctx.beginPath(); ctx.moveTo(x, g.T); ctx.lineTo(x, g.T + g.ph); ctx.stroke(); ctx.fillStyle = '#8b93a3'; ctx.fillText(tickFmt(t, xs) + (t === xt[xt.length - 1] ? ' s' : ''), x, r.height - 5); }
  ctx.save();
  ctx.beginPath(); ctx.rect(g.L, g.T - 1, g.pw, g.ph + 2); ctx.clip();
  ctx.lineWidth = 2; ctx.lineJoin = 'round';
  P.sigs.forEach((n, k) => {
    const s = sig.get(n); if (!s) return;
    ctx.strokeStyle = COLORS[k]; ctx.beginPath();
    let col = null, mn = 0, mx = 0, last = 0, started = false;
    for (let i = Math.max(s.h, lowerBound(s.t, s.h, s0) - 1); i < s.t.length; i++) {
      const c = Math.round(X(s.t[i])), y = Y(s.v[i]);
      if (c === col) { if (y < mn) mn = y; if (y > mx) mx = y; last = y; continue; }
      if (col !== null) { ctx.lineTo(col, mn); ctx.lineTo(col, mx); ctx.lineTo(col, last); }
      if (!started) { ctx.moveTo(c, y); started = true; }
      col = c; mn = mx = last = y;
      if (s.t[i] > s1) break;
    }
    if (col !== null) { ctx.lineTo(col, mn); ctx.lineTo(col, mx); ctx.lineTo(col, last); }
    ctx.stroke();
  });
  if (hoverT !== null && hoverT >= s0 && hoverT <= s1) {
    const x = Math.round(X(hoverT)) + 0.5;
    ctx.strokeStyle = '#c9d1d9'; ctx.lineWidth = 1; ctx.setLineDash([4, 4]);
    ctx.beginPath(); ctx.moveTo(x, g.T); ctx.lineTo(x, g.T + g.ph); ctx.stroke(); ctx.setLineDash([]);
  }
  ctx.restore();
}

// ================================================================ 3D pose view --
// pose/* signals, rocket convention, named by SENSOR axis (vehicle axis = the "Vehicle axis" setting,
// sensor y on this vehicle; x and z are radial). Signs are right-handed about the sensor axes.
//   tilt_about_<i>/<j>: from the direction of gravity in the sensor frame, so absolute (no drift,
//                       no gimbal problem below 90 deg) and available from the LSM6DSOX alone.
//   roll_about_<k>:     twist about the vehicle axis from the BNO055 quaternion, relative to the
//                       reference taken by "Level here" (or the first sample after the page opened).
//   tilt_total:         angle between the vehicle axis and vertical.
// "Level here" also zeroes the two tilts (absorbs a small mounting misalignment).
// Don't use bno055/euler/*: the BNO's Euler angles assume sensor z is up.
let autoSignDone = false, rollRef = null, tiltOff = [0, 0];
function axisInfo() {
  const up = $('pose_up').value, k = 'xyz'.indexOf(up[1]), sg = up[0] === '-' ? -1 : 1;
  return {k, i: (k + 1) % 3, j: (k + 2) % 3, sg, name: 'xyz'};
}
function upInSensor(t) {                             // world up, as a unit vector in the sensor frame
  const q = ['w', 'x', 'y', 'z'].map(a => sampleAt('bno055/quat/' + a, t));
  if (q.every(v => v !== undefined) && Math.hypot(...q) > 0.5) { const R = qmat(qnorm(q)); return {u: [R[2][0], R[2][1], R[2][2]], q: qnorm(q)}; }
  const a = ['x', 'y', 'z'].map(c => sampleAt('lsm6dsox/accel/' + c, t));
  if (a.every(v => v !== undefined) && Math.hypot(...a) > 3) return {u: unit(a), q: null};
  return null;
}
function rocketAngles(t) {
  const U = upInSensor(t); if (!U) return null;
  const A = axisInfo(), deg = 180 / Math.PI, u = U.u.map(v => v * A.sg);
  const res = {
    tilt_i: Math.atan2(u[A.j], u[A.k]) * deg - tiltOff[0],      // about radial axis i
    tilt_j: Math.atan2(-u[A.i], u[A.k]) * deg - tiltOff[1],     // about radial axis j
    total: Math.acos(Math.max(-1, Math.min(1, u[A.k]))) * deg, A, q: U.q,
  };
  if (U.q) {
    if (!rollRef) rollRef = U.q;
    const d = qmul(qconj(rollRef), U.q);                      // rotation since the reference, sensor frame
    let r = 2 * Math.atan2(d[1 + A.k], d[0]) * deg;          // right-handed about the sensor axis
    r = ((r + 540) % 360) - 180;
    res.roll = r;
  }
  return res;
}
function derivePose(t) {
  if (!autoSignDone && !userPicked) autoSign(t);
  drStep(t);
  const r = rocketAngles(t); if (!r) return;
  const n = r.A.name;
  add('pose/tilt_about_' + n[r.A.i] + '_deg', t, r.tilt_i, '°');
  add('pose/tilt_about_' + n[r.A.j] + '_deg', t, r.tilt_j, '°');
  add('pose/tilt_total_deg', t, r.total, '°');
  if (r.roll !== undefined) add('pose/roll_about_' + n[r.A.k] + '_deg', t, r.roll, '°');
}
// ---- dead-reckoned displacement (dr/*) ----
// World-frame linear acceleration = BNO055 gravity-removed accel (bno055/lin_accel, sensor frame)
// rotated by the BNO055 quaternion (and "Level here"). One Kalman filter per world axis:
// state [position, velocity, accel bias]; velocity is a leaky integrator with time constant
// "Leash" (Ornstein-Uhlenbeck); zero-velocity updates when the vehicle is still also learn the bias.
// Position is NOT observable from an IMU: this drifts. Reset it with "Reset position".
const DR = {qa: 0.25, qb: 0.002, rz: 1e-4, still_gyro: 3.0, still_acc: 0.25, still_n: 25};
const dr = {lastT: null, ax: [0, 1, 2].map(() => ({p: 0, v: 0, b: 0, P: [[1e-6, 0, 0], [0, 1e-6, 0], [0, 0, 0.05 * 0.05]]})), win: [], still: false,
            alp: [0, 0, 0], hold: [0, 0, 0], state: 'GND', liftN: 0, stillN: 0, events: [], rb: []};
const zstate = {phase: null, t: null};               // latest Z-hold phase from the MKR
const DR_LP_TAU = 0.1;                               // input smoothing (s)
function drReset() {
  dr.hold = [0, 0, 0]; dr.alp = [0, 0, 0]; dr.state = 'GND'; dr.liftN = 0; dr.stillN = 0; dr.rb = [];
  dr.ax.forEach(k => { k.p = 0; k.v = 0; k.P = [[1e-6, 0, 0], [0, 1e-6, 0], [0, 0, Math.max(k.P[2][2], 1e-4)]]; });
  dr.lastT = null;
}
function kf1Predict(k, a, dt, leash) {
  const al = leash > 0 ? Math.exp(-dt / leash) : 1, ac = a - k.b;
  k.p += k.v * dt + 0.5 * ac * dt * dt;
  k.v = al * k.v + ac * dt;
  const F = [[1, dt, -0.5 * dt * dt], [0, al, -dt], [0, 0, 1]];
  const FP = F.map(r => [0, 1, 2].map(j => r[0] * k.P[0][j] + r[1] * k.P[1][j] + r[2] * k.P[2][j]));
  const N = FP.map(r => [0, 1, 2].map(j => r[0] * F[j][0] + r[1] * F[j][1] + r[2] * F[j][2]));
  const g0 = 0.5 * dt * dt, g1 = dt, q2 = DR.qa * DR.qa;
  N[0][0] += g0 * g0 * q2; N[0][1] += g0 * g1 * q2; N[1][0] += g0 * g1 * q2; N[1][1] += g1 * g1 * q2; N[2][2] += DR.qb * DR.qb * dt;
  k.P = N;
}
function kf1Meas(k, idx, val, r) {                   // scalar measurement of state idx
  const S = k.P[idx][idx] + r, K = [k.P[0][idx] / S, k.P[1][idx] / S, k.P[2][idx] / S];
  const y = val - [k.p, k.v, k.b][idx];
  k.p += K[0] * y; k.v += K[1] * y; k.b += K[2] * y;
  const row = [k.P[idx][0], k.P[idx][1], k.P[idx][2]];
  k.P = k.P.map((r2, i) => r2.map((v, j) => v - K[i] * row[j]));
}
function kf1Zupt(k) {                                // measurement: velocity = 0
  const S = k.P[1][1] + DR.rz, K = [k.P[0][1] / S, k.P[1][1] / S, k.P[2][1] / S], y = -k.v;
  k.p += K[0] * y; k.v += K[1] * y; k.b += K[2] * y;
  const row = [k.P[1][0], k.P[1][1], k.P[1][2]];
  k.P = k.P.map((r, i) => r.map((v, j) => v - K[i] * row[j]));
}
function drStep(t) {
  const q = ['w', 'x', 'y', 'z'].map(a => sampleAt('bno055/quat/' + a, t));
  const la = ['x', 'y', 'z'].map(a => sampleAt('bno055/lin_accel/' + a, t));
  if (!q.every(v => v !== undefined) || !la.every(v => v !== undefined) || Math.hypot(...q) < 0.5) return;
  let qq = qnorm(q); if (poseTare) qq = qmul(qconj(poseTare.q), qq);
  const aw = mv(qmat(qq), la);                       // world-frame linear acceleration
  const gy = ['x', 'y', 'z'].map(a => sampleAt('lsm6dsox/gyro/' + a, t));
  const gmag = gy.every(v => v !== undefined) ? Math.hypot(...gy) : Math.hypot(...['x', 'y', 'z'].map(a => sampleAt('bno055/gyro/' + a, t) || 0));
  dr.win.push(gmag < DR.still_gyro && Math.hypot(...aw) < DR.still_acc); if (dr.win.length > DR.still_n) dr.win.shift();
  dr.still = dr.win.length === DR.still_n && dr.win.every(Boolean);
  if (dr.lastT === null || t - dr.lastT > 0.2 || t <= dr.lastT) { dr.lastT = t; return; }
  const dt = t - dr.lastT; dr.lastT = t;
  const leash = +$('dr_leash').value, zupt = $('dr_zupt').checked, db = +$('dr_db').value;
  // ---- flight state: GROUNDED (held) or AIRBORNE (integrate, even with the thrust cut) ----
  const model = $('dr_thr').checked;
  const thrOn = !thr.known || thr.offSince === null;                      // unknown = could be on
  const zph = (zstate.t !== null && t - zstate.t < 0.5) ? zstate.phase : null;
  const AIR = ['CLIMB', 'HOLD', 'DESC', 'SINK', 'BLIND'], GND = ['SPIN', 'CAL', 'PRELOAD', 'LIFT', 'DONE'];
  // motion above the learned bias, on the smoothed input (liftoff detector, as in Z-hold)
  const up = dr.alp[2] - dr.ax[2].b, side = Math.hypot(dr.alp[0] - dr.ax[0].b, dr.alp[1] - dr.ax[1].b);
  dr.liftN = (thrOn && (up > 0.3 || side > 0.5)) ? dr.liftN + 1 : 0;
  dr.rb.push([dt, dr.alp.map((v, i) => v - dr.ax[i].b)]); if (dr.rb.length > 60) dr.rb.shift();
  dr.stillN = dr.still ? dr.stillN + 1 : 0;
  let next = dr.state;
  if (!model) next = 'AIR';
  else if (zph && AIR.includes(zph)) next = 'AIR';
  else if (zph && GND.includes(zph)) next = 'GND';
  else if (dr.state === 'GND' && dr.liftN >= 10) next = 'AIR';             // 0.1 s of real motion with thrust on
  else if (dr.state === 'AIR' && ((!thrOn && dr.stillN >= 50) || dr.stillN >= 150)) next = 'GND';   // settled
  if (next !== dr.state) {
    if (next === 'GND' && model) {                                         // landed: back on the floor it started from
      dr.ax[2].p = 0;
      dr.ax.forEach(k => { k.v = 0; k.P[0][0] = Math.max(k.P[0][0], 1e-6); });
      dr.events.push([t, 'landed']);
    } else if (next === 'AIR') {
      dr.events.push([t, 'airborne']);
      if (model && !zph) {                         // back-integrate from where the motion began (<= 0.6 s ago)
        let s0 = dr.rb.length;
        while (s0 > 0) { const a = dr.rb[s0 - 1][1]; if (a[2] > 0.05 || Math.hypot(a[0], a[1]) > 0.1) s0--; else break; }
        const v = [0, 0, 0], q = [0, 0, 0];
        for (let n = s0; n < dr.rb.length; n++) { const [h, a] = dr.rb[n]; for (let i = 0; i < 3; i++) { q[i] += v[i] * h + 0.5 * a[i] * h * h; v[i] += a[i] * h; } }
        dr.ax.forEach((k, i) => { k.p = dr.hold[i] + q[i]; k.v = v[i]; });
      }
    }
    dr.hold = dr.ax.map(k => k.p);
    dr.state = next;
  }
  const grounded = model && dr.state === 'GND';
  dr.ax.forEach((k, i) => {
    dr.alp[i] += (aw[i] - dr.alp[i]) * Math.min(1, dt / DR_LP_TAU);    // smoothed input
    let a = dr.alp[i];
    if (db > 0 && Math.abs(a - k.b) < db) a = k.b;                       // deadband around the bias
    if (model && !grounded && i === 2 && k.p <= 0.001 && a - k.b > 2.0) { a = k.b; k.v = Math.max(k.v, 0); }  // floor jolt = touchdown
    kf1Predict(k, a, dt, leash);
    if (grounded && !thrOn) {                                            // at rest, fan off: learn the bias
      kf1Meas(k, 1, 0, 1e-6);                                             // velocity 0
      kf1Meas(k, 0, dr.hold[i], 1e-8);                                    // position held
      k.b += (aw[i] - k.b) * Math.min(1, dt / 1.0);                       // the mean input is the bias
    } else if (grounded) {                                                // fan on, still on the floor: hold,
      k.p = dr.hold[i]; k.v = 0;                                          //   but leave the bias alone so a real
    } else if (zupt && dr.still) kf1Zupt(k);                              //   liftoff isn't absorbed into it
  });
  if (model && dr.ax[2].p < 0) { dr.ax[2].p = 0; if (dr.ax[2].v < 0) dr.ax[2].v = 0; }   // floor
  const [X, Y, Z] = dr.ax;
  add('dr/x_m', t, X.p, 'm'); add('dr/y_m', t, Y.p, 'm'); add('dr/z_m', t, Z.p, 'm');
  add('dr/speed_m_s', t, Math.hypot(X.v, Y.v, Z.v), 'm/s');
  add('dr/sigma_m', t, Math.sqrt(Math.max(X.P[0][0], Y.P[0][0], Z.P[0][0])), 'm');
  add('dr/still', t, dr.still ? 1 : 0, '');
  add('dr/airborne', t, dr.state === 'AIR' ? 1 : 0, '');
  while (dr.events.length) { const [et, ev] = dr.events.shift(); $('status').textContent = 'dead reckoning: ' + ev + ' at ' + et.toFixed(2) + ' s'; }
  add('dr/accel_world_x', t, aw[0], 'm/s²'); add('dr/accel_world_y', t, aw[1], 'm/s²'); add('dr/accel_world_z', t, aw[2], 'm/s²');
}

// First data, no saved choice: if gravity is mostly along sensor y, pick the sign that points the
// vehicle axis up (assumes the vehicle starts roughly upright).
function autoSign(t) {
  const a = ['x', 'y', 'z'].map(c => sampleAt('lsm6dsox/accel/' + c, t));
  if (a.some(v => v === undefined)) return;
  autoSignDone = true;
  const up = $('pose_up').value;
  if (up[1] !== 'y' || Math.abs(a[1]) < 7) return;
  const want = a[1] > 0 ? '+y' : '-y';
  if (want !== up) { $('pose_up').value = want; $('status').textContent = 'Vehicle axis set to sensor ' + want + ' from gravity (vehicle assumed upright)'; save(); }
}

// Orientation from the BNO055 quaternion (falls back to LSM6DSOX gravity: tilt only).
// Body frame: +Z along the vehicle axis (nose), +X toward vane V1. The sensor deck is
// mounted with "Vehicle axis = sensor ..." along the body axis and turned "Deck yaw"
// about it (30° per the wiring handoff). "Level here" takes the current orientation
// as upright with heading 0. Height comes from zhold/height_est_m when present.
// Draws at the crosshair time when hovering a plot, else at the view's end.
let poseOn = false, poseTare = null, userPicked = false;
const cam = {az: -0.95, el: 0.32, dist: 1.35, tz: 0.3, fx: 0, fy: 0, fz: 0};
const qmul = (a, b) => [a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3], a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],
                        a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1], a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]];
const qconj = q => [q[0], -q[1], -q[2], -q[3]];
const qnorm = q => { const n = Math.hypot(...q) || 1; return q.map(x => x / n); };
function qmat(q) {
  const [w, x, y, z] = q;
  return [[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)], [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)], [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]];
}
const mmul = (A, B) => A.map(r => [0, 1, 2].map(j => r[0]*B[0][j] + r[1]*B[1][j] + r[2]*B[2][j]));
const mv = (M, v) => [M[0][0]*v[0]+M[0][1]*v[1]+M[0][2]*v[2], M[1][0]*v[0]+M[1][1]*v[1]+M[1][2]*v[2], M[2][0]*v[0]+M[2][1]*v[1]+M[2][2]*v[2]];
const mT = M => [[M[0][0], M[1][0], M[2][0]], [M[0][1], M[1][1], M[2][1]], [M[0][2], M[1][2], M[2][2]]];
const cross = (a, b) => [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]];
const dot = (a, b) => a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
const unit = a => { const n = Math.hypot(...a) || 1; return a.map(x => x / n); };
// body -> sensor rotation from the mount settings
function mountMat() {
  const up = $('pose_up').value, sgn = up[0] === '-' ? -1 : 1, ax = 'xyz'.indexOf(up[1]);
  const zS = [0, 0, 0]; zS[ax] = sgn;                         // body Z in sensor frame
  const ref = ax === 0 ? [0, 1, 0] : [1, 0, 0];               // a sensor axis not along body Z
  const xS1 = unit(cross(zS, cross(ref, zS)));                // ref with its body-axis part removed
  const yS1 = cross(zS, xS1);
  const yaw = (+$('pose_yaw').value || 0) * Math.PI / 180;    // deck turned about the body axis
  const xS = xS1.map((v, i) => Math.cos(yaw) * v + Math.sin(yaw) * yS1[i]);
  const yS = cross(zS, xS);
  return [[xS[0], yS[0], zS[0]], [xS[1], yS[1], zS[1]], [xS[2], yS[2], zS[2]]];   // columns = body axes in sensor frame
}
function sampleAt(name, t) { const s = sig.get(name); return s ? valueAt(s, t) : undefined; }
// world-from-body rotation at time t, and where it came from
function poseAt(t) {
  const q = ['w', 'x', 'y', 'z'].map(a => sampleAt('bno055/quat/' + a, t));
  let Rws = null, src = '';
  if (q.every(v => v !== undefined) && Math.hypot(...q) > 0.5) {
    let qq = qnorm(q);
    if (poseTare) qq = qmul(qconj(poseTare.q), qq);
    Rws = qmat(qq); src = 'BNO055 quaternion' + (poseTare ? ', levelled' : '');
  } else {
    const a = ['x', 'y', 'z'].map(c => sampleAt('lsm6dsox/accel/' + c, t));
    if (a.every(v => v !== undefined) && Math.hypot(...a) > 3) {
      const g = unit(a);                                      // world up, in sensor frame
      const xB = mountMat().map(r => r[0]);                   // body x in the sensor frame
      const xr = unit(xB.map((v, i) => v - dot(xB, g) * g[i]));   // heading pinned to the body x axis
      const yr = cross(g, xr);
      Rws = [xr, yr, g];                                      // rows = world axes in sensor frame
      src = 'LSM6DSOX gravity: tilt only, no heading';
    }
  }
  if (!Rws) return null;
  const R = mmul(Rws, mountMat());                            // world <- sensor <- body
  const hz = sampleAt('zhold/height_est_m', t);
  const dx = sampleAt('dr/x_m', t), dy = sampleAt('dr/y_m', t), dz = sampleAt('dr/z_m', t);
  const hasDR = dx !== undefined;
  // height: Z-hold estimate when running (it has the floor and touchdown to correct it), else DR
  const pos = [hasDR ? dx : 0, hasDR ? dy : 0, hz !== undefined ? Math.max(0, hz) : hasDR ? dz : 0];
  return {R, src, pos, h: pos[2], hasH: hz !== undefined, hasDR};
}
// Vane k (0..3 = V1..V4, at 0/90/180/270 deg) deflected by d degrees about its radial hinge line
// (mid-chord, z = -0.025 m): a right-handed rotation about the outward radial axis.
function vaneFace(k, d) {
  const a = k * Math.PI / 2, ca = Math.cos(a), sa = Math.sin(a), zh = -0.025, dr = d * Math.PI / 180;
  const P = (r, z) => { const s = -(z - zh) * Math.sin(dr), zz = zh + (z - zh) * Math.cos(dr); return [r * ca - s * sa, r * sa + s * ca, zz]; };
  return [P(0.008, 0.02), P(0.062, 0.02), P(0.062, -0.07), P(0.008, -0.07)];
}
// simple vehicle model (schematic proportions, metres): duct + body + nose + 4 vanes
const VEH = (() => {
  const F = [], N = 16, ring = (r, z) => [...Array(N)].map((_, i) => [r * Math.cos(2*Math.PI*i/N), r * Math.sin(2*Math.PI*i/N), z]);
  const band = (a, b, col) => { for (let i = 0; i < N; i++) { const j = (i + 1) % N; F.push({p: [a[i], a[j], b[j], b[i]], c: col, closed: true}); } };
  const duct0 = ring(0.068, 0.0), duct1 = ring(0.068, 0.13), body0 = ring(0.058, 0.13), body1 = ring(0.058, 0.50);
  band(duct0, duct1, '#2a3140');
  for (let i = 0; i < N; i++) { const j = (i + 1) % N; F.push({p: [duct1[i], duct1[j], body0[j], body0[i]], c: '#2a3140', closed: true}); }
  band(body0, body1, '#3a4456');
  const tip = [0, 0, 0.62];
  for (let i = 0; i < N; i++) F.push({p: [body1[i], body1[(i + 1) % N], tip], c: '#4a5a76', closed: true});
  ['#e76624', '#8b93a3', '#8b93a3', '#8b93a3'].forEach((c, k) => {         // V1 (+X) highlighted
    F.push({p: vaneFace(k, 0), c, closed: false, vane: k + 1});
  });
  return F;
})();
function drawPose() {
  if (!poseOn) return;
  const cv = $('posecv'), dpr = window.devicePixelRatio || 1, r = cv.getBoundingClientRect();
  const W = Math.round(r.width * dpr), H = Math.round(r.height * dpr);
  if (cv.width !== W || cv.height !== H) { cv.width = W; cv.height = H; }
  const ctx = cv.getContext('2d'); ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  const w = r.width, h = r.height; ctx.clearRect(0, 0, w, h);
  const [, s1] = span(), t = hoverT !== null ? hoverT : s1;
  const P = poseAt(t);
  // camera follows the vehicle (smoothed)
  if (P) { cam.fx += (P.pos[0] - cam.fx) * 0.15; cam.fy += (P.pos[1] - cam.fy) * 0.15; cam.fz += (P.pos[2] - cam.fz) * 0.15; }
  const ce = Math.cos(cam.el), eye = [cam.fx + cam.dist * ce * Math.cos(cam.az), cam.fy + cam.dist * ce * Math.sin(cam.az), cam.fz + cam.tz + cam.dist * Math.sin(cam.el)];
  const tgt = [cam.fx, cam.fy, cam.fz + cam.tz], fw = unit(tgt.map((v, i) => v - eye[i])), rt = unit(cross(fw, [0, 0, 1])), upv = cross(rt, fw);
  const f = Math.min(w, h) * 1.25;
  const proj = p => { const d = p.map((v, i) => v - eye[i]); const zc = dot(d, fw); return [w / 2 + f * dot(d, rt) / zc, h * 0.55 - f * dot(d, upv) / zc, zc]; };
  const line = (a, b, col, lw, dash) => { const A = proj(a), B = proj(b); if (A[2] <= 0.01 || B[2] <= 0.01) return; ctx.strokeStyle = col; ctx.lineWidth = lw; ctx.setLineDash(dash || []); ctx.beginPath(); ctx.moveTo(A[0], A[1]); ctx.lineTo(B[0], B[1]); ctx.stroke(); ctx.setLineDash([]); };
  // ground grid and world axes
  const gx = Math.round(cam.fx * 10) / 10, gyy = Math.round(cam.fy * 10) / 10;
  for (let k = -5; k <= 5; k++) { line([gx + k / 10, gyy - 0.5, 0], [gx + k / 10, gyy + 0.5, 0], '#20242d', 1); line([gx - 0.5, gyy + k / 10, 0], [gx + 0.5, gyy + k / 10, 0], '#20242d', 1); }
  line([-0.04, 0, 0], [0.04, 0, 0], '#8b93a3', 1.5); line([0, -0.04, 0], [0, 0.04, 0], '#8b93a3', 1.5);   // start / reset point
  const lbl = (p, s, col) => { const A = proj(p); ctx.fillStyle = col; ctx.font = '11px system-ui'; ctx.fillText(s, A[0] + 3, A[1] - 3); };
  line([0, 0, 0], [0.32, 0, 0], '#e7666680', 1.5); lbl([0.33, 0, 0], 'X', '#8b93a3');
  line([0, 0, 0], [0, 0.32, 0], '#00a88880', 1.5); lbl([0, 0.33, 0], 'Y', '#8b93a3');
  const hasRail = P && P.hasH;
  if (hasRail) {
    line([-0.1, 0, 0], [-0.1, 0, 0.6], '#5b6478', 3); line([-0.13, 0, 0.5], [-0.07, 0, 0.5], '#f85149', 2);
    const A = proj([-0.13, 0, 0.5]); ctx.fillStyle = '#8b93a3'; ctx.font = '11px system-ui'; ctx.textAlign = 'right';
    ctx.fillText('rail top stop 500 mm', A[0] - 6, A[1] + 4); ctx.textAlign = 'left';
  }
  if (!P) {
    ctx.fillStyle = '#8b93a3'; ctx.font = '13px system-ui'; ctx.textAlign = 'center';
    ctx.fillText('waiting for IMU data…', w / 2, h / 2); ctx.textAlign = 'left';
    $('posero').innerHTML = ''; $('posesrc').textContent = '';
    return;
  }
  const R = P.R, off = P.pos;
  const toW = v => { const q = mv(R, v); return [q[0] + off[0], q[1] + off[1], q[2] + off[2]]; };
  // shadow
  if ($('dr_trail').checked && P.hasDR) {           // last 6 s of the dead-reckoned path
    const sx = sig.get('dr/x_m'), sy = sig.get('dr/y_m'), sz = sig.get('dr/z_m');
    const i0 = Math.max(sx.h, lowerBound(sx.t, sx.h, t - 6)), i1 = lowerBound(sx.t, sx.h, t);
    const hz = P.hasH ? sig.get('zhold/height_est_m') : null;
    ctx.lineWidth = 1.5; let prev = null;
    for (let i = i0; i <= Math.min(i1, sx.t.length - 1); i += 2) {
      const zz = hz ? Math.max(0, valueAt(hz, sx.t[i])) : sz.v[i];
      const A = proj([sx.v[i], sy.v[i], zz]);
      if (prev && A[2] > 0.01) { ctx.strokeStyle = `rgba(210,142,5,${0.15 + 0.85 * (sx.t[i] - (t - 6)) / 6})`; ctx.beginPath(); ctx.moveTo(prev[0], prev[1]); ctx.lineTo(A[0], A[1]); ctx.stroke(); }
      prev = A;
    }
  }
  { const c = proj([P.pos[0], P.pos[1], 0]), rr = proj([P.pos[0] + 0.09, P.pos[1], 0]); ctx.fillStyle = 'rgba(0,0,0,0.35)'; ctx.beginPath(); ctx.ellipse(c[0], c[1], Math.abs(rr[0] - c[0]) + 6, (Math.abs(rr[0] - c[0]) + 6) * 0.35, 0, 0, 2 * Math.PI); ctx.fill(); }
  if (P.h > 0.003) line([P.pos[0], P.pos[1], 0], [P.pos[0], P.pos[1], P.h], '#c9d1d980', 1, [3, 4]);
  // faces: transform, cull, shade, sort far to near
  const light = unit([0.4, -0.6, 0.8]), faces = [];
  const vdeg = [1, 2, 3, 4].map(k => sampleAt('vanes/v' + k + '_deg', t) || 0);
  for (const F of VEH) {
    if (F.vane) F.p = vaneFace(F.vane - 1, vdeg[F.vane - 1]);
    const pw = F.p.map(toW), n = unit(cross(pw[1].map((v, i) => v - pw[0][i]), pw[2].map((v, i) => v - pw[0][i])));
    const cen = [0, 1, 2].map(i => pw.reduce((s, p) => s + p[i], 0) / pw.length);
    const toEye = eye.map((v, i) => v - cen[i]);
    if (F.closed && dot(n, toEye) < 0) continue;
    const pp = pw.map(proj); if (pp.some(q => q[2] <= 0.01)) continue;
    const lam = 0.45 + 0.55 * Math.abs(dot(n, light));
    faces.push({pp, d: dot(cen.map((v, i) => v - eye[i]), fw), c: F.c, lam, vane: F.vane});
  }
  faces.sort((a, b) => b.d - a.d);
  const shade = (hex, k) => { const c = parseInt(hex.slice(1, 7), 16); return `rgb(${Math.round((c >> 16) * k)},${Math.round((c >> 8 & 255) * k)},${Math.round((c & 255) * k)})`; };
  for (const F of faces) {
    ctx.fillStyle = shade(F.c, F.lam); ctx.strokeStyle = 'rgba(0,0,0,0.25)'; ctx.lineWidth = 0.5;
    ctx.beginPath(); F.pp.forEach((q, i) => i ? ctx.lineTo(q[0], q[1]) : ctx.moveTo(q[0], q[1])); ctx.closePath(); ctx.fill(); ctx.stroke();
  }
  // body axes
  const o = toW([0, 0, 0.3]);
  line(o, toW([0.2, 0, 0.3]), '#e76624', 2); lbl(toW([0.21, 0, 0.3]), 'x_B (V1)', '#e76624');
  line(o, toW([0, 0.2, 0.3]), '#00a888', 2); lbl(toW([0, 0.21, 0.3]), 'y_B', '#00a888');
  line(toW([0, 0, 0.62]), toW([0, 0, 0.78]), '#338ced', 2); lbl(toW([0, 0, 0.79]), 'z_B', '#338ced');
  // readouts (ZYX: heading about world Z, then pitch, then roll)
  const deg = 180 / Math.PI, tilt = Math.acos(Math.max(-1, Math.min(1, R[2][2]))) * deg;
  const yaw = Math.atan2(R[1][0], R[0][0]) * deg, pitch = Math.asin(Math.max(-1, Math.min(1, -R[2][0]))) * deg, roll = Math.atan2(R[2][1], R[2][2]) * deg;
  void yaw; void pitch; void roll;
  const ra = rocketAngles(t), nm = ra ? ra.A.name : 'xyz';
  const rl = ra && ra.roll !== undefined ? ra.roll.toFixed(1) + '°' : '—';
  $('posero').innerHTML = `<b>Tilt ${tilt.toFixed(1)}°</b> <span>from vertical</span>` + (ra ?
    `<br>tilt about ${nm[ra.A.i]} ${ra.tilt_i.toFixed(1)}° · about ${nm[ra.A.j]} ${ra.tilt_j.toFixed(1)}°<br>roll about ${nm[ra.A.k]} ${rl}` : '') +
    (P.hasDR ? `<br>displacement x ${(P.pos[0] * 1000).toFixed(0)} · y ${(P.pos[1] * 1000).toFixed(0)} · z ${(P.pos[2] * 1000).toFixed(0)} mm` +
      `<br><span>dead-reckoned, ±${((sampleAt('dr/sigma_m', t) || 0) * 1000).toFixed(0)} mm (1σ) · ${(sampleAt('dr/speed_m_s', t) || 0).toFixed(2)} m/s` +
      `${sampleAt('dr/airborne', t) ? ' · <b>airborne</b>' : ' · grounded: held'}${P.hasH ? ' · height from Z-hold' : ''}</span>` :
     P.hasH ? `<br>height ${(P.h * 1000).toFixed(0)} mm <span>(estimate)</span>` : '');
  $('posesrc').textContent = P.src + ' · t ' + t.toFixed(2) + ' s' + (hoverT !== null ? ' (crosshair)' : paused ? ' (paused)' : '') +
    (sig.has('vanes/v1_deg') ? ' · vanes ' + vdeg.map(v => (v >= 0 ? '+' : '') + v.toFixed(1)).join(' ') + '°' : '');
}
function setPose(on) {
  poseOn = on; $('posepane').classList.toggle('hide', !on); $('posebtn').classList.toggle('on', on); save();
}
$('posebtn').onclick = () => setPose(!poseOn);
$('pose_view').onclick = () => Object.assign(cam, {az: -0.95, el: 0.32, dist: 1.35});
$('pose_level').onclick = () => {
  const [, s1] = span(), t = hoverT !== null ? hoverT : s1;
  tiltOff = [0, 0]; rollRef = null; drReset();
  { const r = rocketAngles(t); if (r) { tiltOff = [r.tilt_i, r.tilt_j]; rollRef = r.q || null; } }
  const g = ['x', 'y', 'z'].map(c => sampleAt('lsm6dsox/accel/' + c, t));
  if (g.every(v => v !== undefined)) {
    const zB = mountMat().map(r => r[2]), c = dot(unit(g), zB);
    if (c < -0.8) $('status').textContent = 'Heads up: the vehicle axis setting points DOWN (gravity says so). Flip the sign if the vehicle is upright.';
  }
  const q = ['w', 'x', 'y', 'z'].map(a => sampleAt('bno055/quat/' + a, t));
  if (q.every(v => v !== undefined) && Math.hypot(...q) > 0.5) {
    // tare so that the current BODY orientation becomes upright with heading 0
    const M = mountMat(), qs = qnorm(q);
    const Rws = qmat(qs), Rwb = mmul(Rws, M);
    // world' = Rwb^T world  =>  quaternion of Rwb^T applied before qs
    const m = mT(Rwb), tr = m[0][0] + m[1][1] + m[2][2];
    let qc;
    if (tr > 0) { const S = Math.sqrt(tr + 1) * 2; qc = [0.25 * S, (m[2][1] - m[1][2]) / S, (m[0][2] - m[2][0]) / S, (m[1][0] - m[0][1]) / S]; }
    else if (m[0][0] > m[1][1] && m[0][0] > m[2][2]) { const S = Math.sqrt(1 + m[0][0] - m[1][1] - m[2][2]) * 2; qc = [(m[2][1] - m[1][2]) / S, 0.25 * S, (m[0][1] + m[1][0]) / S, (m[0][2] + m[2][0]) / S]; }
    else if (m[1][1] > m[2][2]) { const S = Math.sqrt(1 + m[1][1] - m[0][0] - m[2][2]) * 2; qc = [(m[0][2] - m[2][0]) / S, (m[0][1] + m[1][0]) / S, 0.25 * S, (m[1][2] + m[2][1]) / S]; }
    else { const S = Math.sqrt(1 + m[2][2] - m[0][0] - m[1][1]) * 2; qc = [(m[1][0] - m[0][1]) / S, (m[0][2] + m[2][0]) / S, (m[1][2] + m[2][1]) / S, 0.25 * S]; }
    poseTare = {q: qconj(qnorm(qc))};                         // applied as conj(q) * q_now
  }
};
$('pose_unlevel').onclick = () => { poseTare = null; tiltOff = [0, 0]; rollRef = null; drReset(); };
$('dr_reset').onclick = drReset;
['dr_leash', 'dr_zupt', 'dr_trail', 'dr_thr', 'dr_db'].forEach(id => $(id).onchange = save);
$('pose_up').onchange = () => { userPicked = true; tiltOff = [0, 0]; rollRef = null; save(); }; $('pose_yaw').onchange = save;
{
  const cv = $('posecv'); let drag = null;
  cv.addEventListener('mousedown', e => { drag = {x: e.clientX, y: e.clientY, az: cam.az, el: cam.el}; cv.style.cursor = 'grabbing'; });
  window.addEventListener('mouseup', () => { drag = null; cv.style.cursor = 'grab'; });
  window.addEventListener('mousemove', e => {
    if (!drag) return;
    cam.az = drag.az - (e.clientX - drag.x) * 0.008;
    cam.el = Math.max(-0.2, Math.min(1.45, drag.el + (e.clientY - drag.y) * 0.008));
  });
  cv.addEventListener('wheel', e => { e.preventDefault(); cam.dist = Math.max(0.6, Math.min(4, cam.dist * (e.deltaY > 0 ? 1.1 : 1 / 1.1))); }, {passive: false});
}

function frame() {
  const [s0, s1] = span();
  for (const P of plots) drawPlot(P, s0, s1);
  drawPose();
  requestAnimationFrame(frame);
}
// legend values and tree values at 10 Hz (at the crosshair if there is one)
setInterval(() => {
  if (treeDirty) buildTree();
  for (const P of plots) P.lg.querySelectorAll('.v').forEach(el => {
    const s = sig.get(P.sigs[+el.dataset.i]);
    const v = s ? (hoverT !== null ? valueAt(s, hoverT) : lastVal(s)) : undefined;
    el.textContent = fmt(v) + (s && s.unit && s.unit.length < 6 ? ' ' + s.unit : '');
  });
  document.querySelectorAll('#tree .val').forEach(el => { const s = sig.get(el.dataset.v); el.textContent = s ? fmt(lastVal(s)) : ''; });
}, 100);

// ---- controls ----
$('pause').onclick = () => setPaused(!paused);
$('win').onchange = () => { win = +$('win').value; save(); };
$('addp').onclick = () => addPlot([]);
$('clr').onclick = () => clearData('data cleared');
function stop() { fetch('/api/cmd?c=stop').catch(() => {}); }
$('stop').onclick = stop;
document.addEventListener('keydown', e => {
  const typing = e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT';
  if (e.key === 'Escape' || (e.key === ' ' && !typing)) { e.preventDefault(); stop(); }
  else if ((e.key === 'p' || e.key === 'P') && !typing) setPaused(!paused);
});
function exportCsv(all) {
  const names = [...new Set(plots.flatMap(p => p.sigs))].filter(n => sig.has(n));
  const use = (all || !names.length) ? [...sig.keys()] : names;
  const rows = ['signal,t_s,value'];
  for (const n of use) { const s = sig.get(n); for (let i = s.h; i < s.t.length; i++) rows.push(n + ',' + s.t[i].toFixed(3) + ',' + s.v[i]); }
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([rows.join('\n') + '\n'], {type: 'text/csv'}));
  a.download = (all ? 'all_' : 'plot_') + new Date().toISOString().replace(/[:.]/g, '-') + '.csv';
  a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 1000);
}
$('csv').onclick = () => exportCsv(false);
$('csvall').onclick = () => exportCsv(true);

// ---- start: restore the last layout, or a default one ----
let saved = null;
try { saved = JSON.parse(localStorage.getItem('edfplot')); } catch (e) {}
if (saved && saved.poseUp) { $('pose_up').value = saved.poseUp; userPicked = true; }
if (saved && saved.poseYaw !== undefined) $('pose_yaw').value = saved.poseYaw;
if (saved && saved.drLeash !== undefined) { $('dr_leash').value = saved.drLeash; $('dr_zupt').checked = saved.drZupt !== false; $('dr_trail').checked = saved.drTrail !== false; }
if (saved && saved.drDb !== undefined) { $('dr_thr').checked = saved.drThr !== false; $('dr_db').value = saved.drDb; }
if (saved && Array.isArray(saved.plots) && saved.plots.length) { win = saved.win || 10; saved.plots.forEach(s => addPlot(s)); }
else {
  addPlot(['pose/tilt_about_x_deg', 'pose/tilt_about_z_deg', 'pose/tilt_total_deg']);
  addPlot(['pose/roll_about_y_deg']);
  addPlot(['lsm6dsox/gyro/x', 'lsm6dsox/gyro/y', 'lsm6dsox/gyro/z']);
  addPlot(['lsm6dsox/accel/x', 'lsm6dsox/accel/y', 'lsm6dsox/accel/z']);
  addPlot(['stand/throttle_us']);
}
syncWin(); setActive(0); buildTree();
setPose(!!(saved && saved.pose));
requestAnimationFrame(frame);
</script></body></html>
)PLOT";

// ============================================================ Wi-Fi / TCP / web --
static WiFiServer server(TCP_PORT);
static WiFiClient client;
static bool had_client = false;
static WebServer web(80);

// Lines from the MKR: latest telemetry line, plus a ring of recent events.
#define EV_N 128          // room for 50 Hz profile lines between polls
struct Ev { uint32_t id; char txt[168]; };   // fits the VCAL calibration line (~150 chars)
static Ev ev[EV_N];
static uint32_t ev_next_id = 1;
static char last_t[84] = "";
static char last_v[96] = "";                 // latest vane line (V,...)
static uint32_t last_t_ms = 0;
static char mk_line[256];
static uint8_t mk_n = 0;

static uint32_t web_poll_ms = 0, last_hb_ms = 0;
static bool web_seen = false;

// 5 V monitoring
static uint32_t x5_mv = 0, x5_min = 0xFFFF;   // XIAO's own 5 V: smoothed, min since last poll
static uint32_t m5_min = 0xFFFF;              // MKR 5 V: min over T lines since last poll
static const char *xiao_reset = "?";

static const char *resetReasonStr() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return "POWERON";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_PANIC:    return "PANIC";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      return "WDT";
    case ESP_RST_SW:       return "SW";
    case ESP_RST_EXT:      return "EXT";
    default:               return "OTHER";
  }
}

static void pushEvent(const char *s);

// ---- live stream (Server-Sent Events on SSE_PORT) ----
// Every complete line from the MKR, plus the XIAO's own events and 5 V, is sent as
// "data: <line>". Lines are batched and written every 40 ms; a client that
// can't keep up is dropped (the browser reconnects by itself).
static WiFiServer sse_server(SSE_PORT);
static WiFiClient sse_cl[SSE_MAX];
static String sse_buf;
static uint32_t sse_flush_ms = 0, sse_ka_ms = 0;
static uint32_t x5_min_sse = 0xFFFF;

static bool sseAny() {
  for (int i = 0; i < SSE_MAX; i++) if (sse_cl[i] && sse_cl[i].connected()) return true;
  return false;
}

static void sseLine(const char *line) {
  if (!sseAny() || sse_buf.length() > 12000) return;     // nobody listening, or stalled
  sse_buf += "data: ";
  sse_buf += line;
  sse_buf += "\n\n";
}

static void sseService() {
  if (sse_server.hasClient()) {
    WiFiClient c = sse_server.accept();
    int slot = -1;
    for (int i = 0; i < SSE_MAX; i++) if (!sse_cl[i] || !sse_cl[i].connected()) { slot = i; break; }
    if (slot < 0) { sse_cl[0].stop(); slot = 0; }       // full: replace the oldest
    c.setNoDelay(true);
    c.print("HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nCache-Control: no-cache\r\n"
            "Access-Control-Allow-Origin: *\r\nConnection: keep-alive\r\n\r\nretry: 1000\n\n");
    sse_cl[slot] = c;
  }
  uint32_t now = millis();
  for (int i = 0; i < SSE_MAX; i++)                       // discard the request headers
    if (sse_cl[i] && sse_cl[i].connected()) while (sse_cl[i].available()) sse_cl[i].read();

  static uint32_t x_ms = 0;                               // XIAO 5 V at 10 Hz
  if (now - x_ms >= 100 && sseAny()) {
    x_ms = now;
    char b[48];
    snprintf(b, sizeof b, "X,%lu,%lu,%lu", (unsigned long)now, (unsigned long)x5_mv,
             (unsigned long)(x5_min_sse == 0xFFFF ? x5_mv : x5_min_sse));
    x5_min_sse = 0xFFFF;
    sseLine(b);
  }
  if (sse_buf.length() == 0) {
    if (now - sse_ka_ms > 2000 && sseAny()) { sse_ka_ms = now; sse_buf = ": ka\n\n"; }
    else return;
  }
  if (now - sse_flush_ms < 40 && sse_buf.length() < 4000) return;
  sse_flush_ms = sse_ka_ms = now;
  for (int i = 0; i < SSE_MAX; i++) {
    if (!sse_cl[i] || !sse_cl[i].connected()) continue;
    size_t w = sse_cl[i].write((const uint8_t *)sse_buf.c_str(), sse_buf.length());
    if (w != sse_buf.length()) sse_cl[i].stop();          // too slow: drop, it will reconnect
  }
  sse_buf = "";
}

// Events from the XIAO itself go to the panel log and the stream.
static void xiaoEvent(const char *line) {
  pushEvent(line);
  sseLine(line);
}

static bool x_dip_on = false;                // no 5 V divider fitted yet. `fault off xdip` (or all) stops the XIAO's 5V DIP line
static void sampleV5() {
  static uint32_t last_us = 0, last_dip_ms = 0;
  uint32_t t = micros();
  if (t - last_us < 1000) return;            // 1 kHz
  last_us = t;
  uint32_t mv = (uint32_t)(analogReadMilliVolts(PIN_V5) / V5_RATIO);
  x5_mv = x5_mv ? (x5_mv * 3 + mv) / 4 : mv;
  if (mv < x5_min) x5_min = mv;
  if (mv < x5_min_sse) x5_min_sse = mv;
  if (x_dip_on && x5_mv > 1000 && mv < V5_DIP_MV && millis() - last_dip_ms > 1000) {   // >1 V = divider fitted
    last_dip_ms = millis();
    char b[48];
    snprintf(b, sizeof b, "# 5V DIP XIAO %lu mV", (unsigned long)mv);
    xiaoEvent(b);
  }
}

static void pushEvent(const char *s) {
  Ev &e = ev[ev_next_id % EV_N];
  e.id = ev_next_id++;
  strncpy(e.txt, s, sizeof(e.txt) - 1);
  e.txt[sizeof(e.txt) - 1] = 0;
}

static void mkrByte(char c) {
  if (c == '\r') return;
  if (c == '\n') {
    mk_line[mk_n] = 0;
    if (mk_n) {
      sseLine(mk_line);                                   // everything goes to /plot
      if (mk_line[0] == 'V' && mk_line[1] == ',') {
        strncpy(last_v, mk_line, sizeof(last_v) - 1);       // vanes: latest state for the panel
        last_v[sizeof(last_v) - 1] = 0;
      } else if ((mk_line[0] == 'B' || mk_line[0] == 'I' || mk_line[0] == 'Z' || mk_line[0] == 'A' || mk_line[0] == 'L' || mk_line[0] == 'H' || mk_line[0] == 'Q') && mk_line[1] == ',') {
        // IMU and Z-hold lines: stream only (too fast for the panel log)
      } else if (mk_line[0] == 'T' && mk_line[1] == ',') {
        strncpy(last_t, mk_line, sizeof(last_t) - 1);
        last_t[sizeof(last_t) - 1] = 0;
        last_t_ms = millis();
        int commas = 0;
        for (const char *q = mk_line; *q; q++) commas += (*q == ',');
        if (commas >= 10) {                                 // T line carries v5 and v5min
          uint32_t vmin = strtoul(strrchr(mk_line, ',') + 1, nullptr, 10);
          if (vmin && vmin < m5_min) m5_min = vmin;
        }
      } else {
        pushEvent(mk_line);
      }
    }
    mk_n = 0;
    return;
  }
  if (mk_n < sizeof(mk_line) - 1) mk_line[mk_n++] = c;
}

static void jsonEsc(String &out, const char *s) {
  for (; *s; s++) {
    char c = *s;
    if (c == '"' || c == '\\') { out += '\\'; out += c; }
    else if ((uint8_t)c >= 0x20 && (uint8_t)c < 0x7F) out += c;
  }
}

// The pages are 55-70 KB. web.send(code, type, text) first copies the whole page into a String on the
// heap, and on the ESP32-C3 with Wi-Fi running a 70 KB block is often not available: the browser then
// gets an empty page while ping and Wi-Fi look fine. So: headers with the length, then the bytes
// straight from flash in 1.4 KB pieces, no copy.
static void sendPage(const char *page, size_t len, const char *what) {
  web.sendHeader("Cache-Control", "no-store");
  web.setContentLength(len);
  web.send(200, "text/html; charset=utf-8", "");
  auto &c = web.client();                         // WiFiClient (core 2.x) or NetworkClient (core 3.x)
  size_t off = 0;
  uint32_t t0 = millis(), stall = millis();
  while (off < len && c.connected() && millis() - stall < 3000) {
    size_t n = len - off; if (n > 1436) n = 1436;
    size_t w = c.write((const uint8_t *)page + off, n);
    if (w) { off += w; stall = millis(); } else delay(2);
  }
  Serial.printf("# web %s: sent %u of %u bytes in %lu ms, free heap %u, largest block %u\n", what, (unsigned)off,
                (unsigned)len, (unsigned long)(millis() - t0), (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap());
}
static void handleRoot() { sendPage(PAGE, sizeof(PAGE) - 1, "panel"); }

static void handleStatus() {
  web_poll_ms = millis();
  web_seen = true;
  uint32_t since = web.hasArg("since") ? strtoul(web.arg("since").c_str(), nullptr, 10) : 0;
  uint32_t oldest = ev_next_id > EV_N ? ev_next_id - EV_N : 1;
  uint32_t from = since + 1 > oldest ? since + 1 : oldest;

  String s;
  s.reserve(3000);
  s += "{\"t\":\"";
  jsonEsc(s, last_t);
  s += "\",\"tage\":";
  s += last_t_ms ? (long)(millis() - last_t_ms) : -1L;
  s += ",\"tcp\":";
  s += had_client ? "true" : "false";
  s += ",\"v\":\"";
  jsonEsc(s, last_v);
  s += "\"";
  s += ",\"x5\":";
  s += (unsigned long)x5_mv;
  s += ",\"x5min\":";
  s += (unsigned long)(x5_min == 0xFFFF ? x5_mv : x5_min);
  s += ",\"m5min\":";
  s += (unsigned long)(m5_min == 0xFFFF ? 0 : m5_min);
  s += ",\"xup\":";
  s += (unsigned long)millis();
  s += ",\"xrst\":\"";
  s += xiao_reset;
  s += "\"";
  x5_min = 0xFFFF;
  m5_min = 0xFFFF;
  s += ",\"ps\":";
  s += STOP_ON_LINK_LOSS ? "true" : "false";
  s += ",\"next\":";
  s += (unsigned long)ev_next_id;
  s += ",\"ev\":[";
  bool first = true;
  for (uint32_t id = from; id < ev_next_id; id++) {
    const Ev &e = ev[id % EV_N];
    if (e.id != id) continue;
    if (!first) s += ',';
    first = false;
    s += '[';
    s += (unsigned long)id;
    s += ",\"";
    jsonEsc(s, e.txt);
    s += "\"]";
  }
  s += "]}";
  web.sendHeader("Cache-Control", "no-store");
  web.send(200, "application/json", s);
}

static void handleCmd() {
  String c = web.arg("c");
  c.replace("\r", "");
  c.replace("\n", "");
  c.trim();
  if (c.length() == 0 || c.length() > 60) { web.send(400, "text/plain", "bad command"); return; }
  web_poll_ms = millis();
  web_seen = true;
  if (c.startsWith("fault ")) {                // the XIAO's own switch rides along; the MKR gets the line too
    bool on = c.startsWith("fault on ");
    if (c.endsWith(" xdip") || c.endsWith(" all")) {
      x_dip_on = on;
      xiaoEvent(on ? "# XIAO 5V DIP messages on" : "# XIAO 5V DIP messages off");
    }
  }
  Serial1.print(c);
  Serial1.print('\n');
  String echo = "> " + c;
  xiaoEvent(echo.c_str());
  web.send(200, "text/plain", "ok");
}

static bool wifiInit() {
  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP(AP_SSID, AP_PASS, AP_CHANNEL, 0, 1)) {   // visible, max 1 station
    Serial.println("ERROR: Wi-Fi network did not start");
    return false;
  }
  server.begin();
  server.setNoDelay(true);
  web.on("/", HTTP_GET, handleRoot);
  web.on("/api/status", HTTP_GET, handleStatus);
  web.on("/plot", HTTP_GET, []() { sendPage(PLOT_PAGE, sizeof(PLOT_PAGE) - 1, "plot"); });
  web.on("/api/hb", []() { web_poll_ms = millis(); web_seen = true; web.send(200, "text/plain", "ok"); });   // hidden panel
  web.on("/api/cmd", handleCmd);                            // GET, or POST from sendBeacon
  web.onNotFound([]() { web.send(404, "text/plain", "not found"); });
  web.begin();
  xiao_reset = resetReasonStr();
  char b[64];
  snprintf(b, sizeof b, "# XIAO BOOT %s, reset=%s", BOARD_NAME, xiao_reset);
  pushEvent(b);
  sse_server.begin();
  sse_server.setNoDelay(true);
  Serial.printf("%s: AP %s  ->  http://%s  (tcp port %d)\n", BOARD_NAME, AP_SSID,
                WiFi.softAPIP().toString().c_str(), TCP_PORT);
  return true;
}

static void wifiLoop() {
  web.handleClient();
  sampleV5();
  sseService();
  uint32_t now = millis();

  // Browser panel heartbeat: polls keep the MKR's heartbeat fed; silence = STOP.
  bool web_active = web_seen && (now - web_poll_ms < WEB_TIMEOUT_MS);
  if (web_active && now - last_hb_ms >= 200) {
    Serial1.print("hb\n");
    last_hb_ms = now;
  }
  if (web_seen && !web_active) {
    web_seen = false;
#if STOP_ON_LINK_LOSS
    mkrStop();
    xiaoEvent("# browser panel lost -> STOP sent (always: override does not cover it)");
#endif
  }

  // TCP pipe on port 3333. A new connection replaces the old one.
  if (server.hasClient()) {
    WiFiClient nc = server.accept();
    if (client) { client.stop(); if (STOP_ON_LINK_LOSS) mkrStop(); }
    client = nc;
    client.setNoDelay(true);
    had_client = true;
    Serial.println("tcp client connected");
  }
  if (had_client && !client.connected()) {                  // laptop gone: stop now
    client.stop();
    had_client = false;
    if (STOP_ON_LINK_LOSS) {
      mkrStop();
      xiaoEvent("# tcp client lost -> STOP sent");
    }
  }

  uint8_t tmp[256];
  int n;
  if (had_client && (n = client.available()) > 0) {
    n = client.read(tmp, min(n, 256));
    if (n > 0) Serial1.write(tmp, n);
  }
  if ((n = Serial1.available()) > 0) {
    n = Serial1.readBytes(tmp, min(n, 256));
    for (int i = 0; i < n; i++) mkrByte((char)tmp[i]);
    if (had_client) client.write(tmp, n);
  }

  led_mode = (had_client || web_active) ? LED_CONNECTED : LED_WAITING;
}
#endif

#if ROLE == ROLE_AIR || ROLE == ROLE_GROUND
// --------------------------------------------------------------- ESP-NOW --
static const uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static StreamBufferHandle_t rx_sb;
static uint8_t tx_seq = 0;
static volatile uint32_t last_peer_ms = 0;

static void onRecv(const esp_now_recv_info_t *info, const uint8_t *d, int len) {
  (void)info;
  if (len < 3 || d[0] != NET_ID || d[1] == ROLE) return;
  last_peer_ms = millis();
  xStreamBufferSend(rx_sb, d + 3, len - 3, 0);
}

static void radioSend(const uint8_t *p, size_t n) {
  uint8_t f[250];
  if (n > sizeof(f) - 3) n = sizeof(f) - 3;
  f[0] = NET_ID; f[1] = ROLE; f[2] = tx_seq++;
  memcpy(f + 3, p, n);
  for (int tries = 0; tries < 5; tries++) {
    if (esp_now_send(BCAST, f, n + 3) == ESP_OK) return;
    delay(1);
  }
}

static bool espnowInit() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ERROR: ESP-NOW did not start");
    return false;
  }
  esp_now_register_recv_cb(onRecv);
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BCAST, 6);
  peer.channel = ESPNOW_CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  esp_now_add_peer(&peer);
  rx_sb = xStreamBufferCreate(8192, 1);
  return true;
}

static void pumpToRadio(Stream &src) {
  static uint8_t buf[240];
  static size_t n = 0;
  static uint32_t last_byte_us = 0;
  bool flush = false;
  while (src.available() && n < sizeof buf) {
    int c = src.read();
    buf[n++] = (uint8_t)c;
    last_byte_us = micros();
    if (c == '\n' || c == 0x03 || c == 0x1B || n >= 200) { flush = true; break; }
  }
  if (n && (flush || micros() - last_byte_us > 3000)) { radioSend(buf, n); n = 0; }
}

static void pumpFromRadio(Stream &dst) {
  uint8_t tmp[256];
  size_t n = xStreamBufferReceive(rx_sb, tmp, sizeof tmp, 0);
  if (n) dst.write(tmp, n);
}
#endif

// ----------------------------------------------------------------- main --
static bool link_ok = false;

void setup() {
  xTaskCreate(ledTask, "led", 2048, nullptr, 1, nullptr);  // slow blink from now on
  uint32_t t0 = millis();

  Serial.begin(115200);                 // USB CDC (baud ignored)
#if ROLE != ROLE_GROUND
  uartInit();
#endif

  while (millis() - t0 < STARTUP_SHOW_MS) delay(10);       // let the startup blink show

#if ROLE == ROLE_WIFI
  antennaInit();
  link_ok = wifiInit();
#elif ROLE == ROLE_AIR || ROLE == ROLE_GROUND
  antennaInit();
  link_ok = espnowInit();
#else
  link_ok = true;
#endif
  if (link_ok) led_mode = LED_WAITING;  // fast blink: up, waiting for the laptop
  // If it failed, the LED stays on slow blink.
}

void loop() {
  if (!link_ok) { delay(100); return; }

#if ROLE == ROLE_WIFI
  wifiLoop();
#elif ROLE == ROLE_WIRED
  led_mode = Serial ? LED_CONNECTED : LED_WAITING;          // USB port open on the laptop
  uint8_t tmp[256];
  int n;
  if ((n = Serial.available()) > 0)  { n = Serial.readBytes(tmp, min(n, 256));  Serial1.write(tmp, n); }
  if ((n = Serial1.available()) > 0) { n = Serial1.readBytes(tmp, min(n, 256)); Serial.write(tmp, n); }
#else
  led_mode = (last_peer_ms && millis() - last_peer_ms < 1000) ? LED_CONNECTED : LED_WAITING;
#if ROLE == ROLE_AIR
  pumpToRadio(Serial1);
  pumpFromRadio(Serial1);
#else
  pumpToRadio(Serial);
  pumpFromRadio(Serial);
#endif
#endif
}
