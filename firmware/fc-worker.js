// Betaflight (firmware/dist) as a program of its own, in a Web Worker.
//
// SPDX-License-Identifier: GPL-3.0-or-later
//
// A simulator drives it the way a real flight controller is driven: sensor
// readings and radio channels go in, motor outputs, UART bytes, beeper tones
// and saved settings come out. Nothing else is shared; the simulator never
// calls into the firmware. Like Betaflight's own SITL build talking to an
// external simulator over UDP, only here the link is a message channel plus
// a small shared buffer, so the simulator can run in lockstep with the
// firmware at its physics rate.
//
// Messages (postMessage), simulator -> worker:
//   {type: "boot", channel, wasmUrl, eeprom, rcRateHz}
//       channel: the SharedArrayBuffer below; eeprom: Uint8Array or null
//   {type: "reboot"}            boot again with the settings the firmware left
// worker -> simulator:
//   {type: "booted", motorCount, eeprom, flagNames}   (also after "reboot")
//   {type: "rebooted", why}
//   {type: "log", line}
//   {type: "error", message}
//
// Lockstep requests go through the channel (a SharedArrayBuffer):
//   Int32 words 0..15: [0] state: 0 idle, 1 request waiting, 2 reply ready
//                      [1] request code  [2] request bytes  [3] reply bytes
//                      [4] reply UART bytes  [5] reply EEPROM bytes
//   Float64 values from byte 64 (VALUES, 512 of them): numbers in and out
//   Bytes from byte 64 + 4096 (BYTES): UART data in, UART data and EEPROM out
// Requests (numbers in VALUES unless said otherwise):
//   RUN  1: in  [untilUs, baroM or NaN, battery volts and amps or NaN NaN, rc count, rc us..., erpm count, erpm...,
//               gyro FRD rad/s x3, specific force FRD m/s^2 x3, attitude quat wxyz x4]
//           out [ok (0: the firmware reset itself; send "reboot"), timeUs, armed,
//                arming-disable flags, motor count, motor outputs 0..1...]
//           plus what the UARTs sent: BYTES as [port, length (u32 LE), data]...
//           plus the EEPROM, after the UART bytes, if it changed
//   WRITE 2: request bytes in BYTES are [port, data...]: fed into that UART;
//           out [bytes accepted]
//   SOUNDS 3: out [count, (us, hz, source) x count]
//   EEPROM 4: out [] plus the EEPROM in BYTES if it changed since last told
import createBetaflight from "./dist/betaflight.mjs";
import { BetaflightFC } from "./betaflight.js";

const VALUES = 64, BYTES = 64 + 4096;
const RUN = 1, WRITE = 2, SOUNDS = 3, EEPROM = 4;

let fc = null;
let ctrl, f64, u8;
let busy = false; // booting: the channel isn't served
let uartOut = []; // [port, bytes] since the last reply
let eepromOut = null; // settings to hand back with the next reply

function log(line) {
  postMessage({ type: "log", line });
}

function flagNames() {
  const m = fc.m;
  const names = [];
  for (let b = 0; b < 32; b++) names.push(m.UTF8ToString(m._bf_arming_disable_flag_name(b)));
  return names;
}

function listenUarts() {
  for (let p = 0; p < fc.uartCount; p++) fc.onUart(p, (bytes) => uartOut.push([p, bytes]));
}

// Reply bytes: the UART output, then the EEPROM if there is a new one
function packBytes() {
  let o = BYTES;
  for (const [port, bytes] of uartOut) {
    if (o + 5 + bytes.length > u8.length) break; // more than fits: the rest is lost, like a UART overrun
    u8[o] = port;
    new DataView(u8.buffer).setUint32(o + 1, bytes.length, true);
    u8.set(bytes, o + 5);
    o += 5 + bytes.length;
  }
  uartOut = [];
  ctrl[4] = o - BYTES;
  if (eepromOut && o + eepromOut.length <= u8.length) {
    u8.set(eepromOut, o);
    ctrl[5] = eepromOut.length;
    eepromOut = null;
  } else ctrl[5] = 0;
}

function handle(code) {
  let n = 0;
  if (code === RUN) {
    let i = 0;
    const untilUs = f64[i++];
    const baro = f64[i++];
    if (!Number.isNaN(baro)) fc.setBaro(baro);
    const volts = f64[i++], amps = f64[i++];
    if (!Number.isNaN(volts)) fc.setBattery(volts, amps);
    const rc = [];
    for (let k = f64[i++]; k > 0; k--) rc.push(f64[i++]);
    if (rc.length) fc.setRc(rc);
    const erpm = [];
    for (let k = f64[i++]; k > 0; k--) erpm.push(f64[i++]);
    if (erpm.length) fc.setEscErpm(erpm);
    fc.setImu([f64[i], f64[i + 1], f64[i + 2]], [f64[i + 3], f64[i + 4], f64[i + 5]], [f64[i + 6], f64[i + 7], f64[i + 8], f64[i + 9]]);
    const ok = fc.runUntilSync(untilUs);
    const out = 0;
    f64[out] = ok ? 1 : 0;
    f64[out + 1] = fc.timeUs;
    f64[out + 2] = ok && fc.armed ? 1 : 0;
    f64[out + 3] = ok ? fc.m._bf_arming_disable_flags() >>> 0 : 0;
    const m = ok ? fc.motors() : [];
    f64[out + 4] = m.length;
    for (let k = 0; k < m.length; k++) f64[out + 5 + k] = m[k];
    n = 5 + m.length;
  } else if (code === WRITE) {
    const len = ctrl[2];
    f64[0] = fc.write(u8[BYTES], u8.subarray(BYTES + 1, BYTES + len));
    n = 1;
  } else if (code === SOUNDS) {
    const ev = fc.soundEvents();
    const out = 0;
    f64[out] = ev.length;
    for (let k = 0; k < ev.length; k++) {
      f64[out + 1 + 3 * k] = ev[k].us;
      f64[out + 2 + 3 * k] = ev[k].hz;
      f64[out + 3 + 3 * k] = ev[k].source;
    }
    n = 1 + 3 * ev.length;
  } else if (code === EEPROM) {
    fc.checkEeprom();
  }
  ctrl[3] = n;
  packBytes();
}

// Serve lockstep requests. Spin for a moment after each one (the next comes
// within microseconds while the simulator steps), sleep on the channel when
// it goes quiet, and let other messages in now and then.
const yieldTask = (() => {
  const ch = new MessageChannel();
  const queue = [];
  ch.port1.onmessage = () => queue.shift()();
  return () => new Promise((r) => { queue.push(r); ch.port2.postMessage(0); });
})();
let serving = false;
async function serve() {
  if (serving) return;
  serving = true;
  for (;;) {
    if (!busy && Atomics.load(ctrl, 0) === 1) {
      try {
        handle(ctrl[1]);
      } catch (err) {
        // Answer anyway, as a reset, so the simulator never waits on a dead link
        f64[0] = 0;
        ctrl[3] = 0;
        ctrl[4] = ctrl[5] = 0;
        postMessage({ type: "error", message: String((err && err.message) || err) });
      }
      Atomics.store(ctrl, 0, 2);
      Atomics.notify(ctrl, 0);
      const until = performance.now() + 2;
      while (Atomics.load(ctrl, 0) !== 1 && performance.now() < until);
      continue;
    }
    Atomics.wait(ctrl, 0, Atomics.load(ctrl, 0), 4);
    if (Atomics.load(ctrl, 0) !== 1 || busy) await yieldTask();
  }
}

onmessage = async (e) => {
  const msg = e.data || {};
  try {
    if (msg.type === "boot") {
      busy = true;
      ctrl = new Int32Array(msg.channel, 0, 16);
      f64 = new Float64Array(msg.channel, VALUES, 512);
      u8 = new Uint8Array(msg.channel);
      fc = new BetaflightFC(createBetaflight, {
        wasmUrl: msg.wasmUrl,
        eeprom: msg.eeprom,
        rcRateHz: msg.rcRateHz,
        log,
        onEepromChange: (bytes) => (eepromOut = bytes),
      });
      await fc.boot();
      listenUarts();
      eepromOut = null;
      busy = false;
      postMessage({ type: "booted", motorCount: fc.motorCount, eeprom: fc.eeprom, flagNames: flagNames() });
      serve();
    } else if (msg.type === "reboot") {
      busy = true;
      const why = fc.pendingReboot || "reboot";
      await fc.reboot(); // keeps the UART listeners
      busy = false;
      postMessage({ type: "rebooted", why });
    }
  } catch (err) {
    busy = false;
    postMessage({ type: "error", message: String((err && err.message) || err) });
  }
};
