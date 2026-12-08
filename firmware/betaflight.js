// JavaScript side of the Betaflight WASM build (firmware/dist).
//
// SPDX-License-Identifier: GPL-3.0-or-later
//
// Runs inside the firmware's worker (fc-worker.js), and in the Node test
// scripts in dev/.
//
// One BetaflightFC is one flight controller. It boots the unmodified firmware,
// keeps its EEPROM across reboots (Betaflight reboots after "save", for
// example), and exposes the simulator interface: IMU in, RC channels in,
// motor outputs out, and the UARTs as byte streams.

import { mergeEeprom } from "./eeprom-merge.js";

const enc = new TextEncoder();

export class BetaflightFC {
  // createModule: the default export of firmware/dist/betaflight.mjs
  // options.wasmUrl: where betaflight.wasm is (a URL in the browser, a path in Node)
  // options.eeprom: Uint8Array with a saved EEPROM, or null for defaults
  // options.onEepromChange(bytes): called with the EEPROM when the firmware has changed it
  // options.onReboot(): called after the firmware rebooted itself
  // options.log(line): firmware console output
  // options.rcRateHz: radio link frame rate (default 500, like ELRS 500 Hz;
  //   Betaflight rejects frames less than 800 us apart)
  constructor(createModule, options = {}) {
    this.createModule = createModule;
    this.options = options;
    this.eeprom = options.eeprom ? new Uint8Array(options.eeprom) : null;
    this.uartListeners = new Map(); // port -> [fn(bytes)]
    this.timeUs = 0;
    this.reboots = 0;
    this.rcPeriodUs = 1e6 / (options.rcRateHz || 500);
    this.rc = null;
  }

  async boot(keepDefaults = false) {
    const { wasmUrl, log } = this.options;
    this.m = await this.createModule({
      locateFile: (p) => (p.endsWith(".wasm") && wasmUrl ? wasmUrl : p),
      print: (s) => log && log(s),
      printErr: (s) => log && log(s),
    });
    const m = this.m;
    this.eepromPtr = m._bf_eeprom_ptr();
    this.eepromSize = m._bf_eeprom_size();
    if (this.eeprom) m.HEAPU8.set(this.eeprom.subarray(0, this.eepromSize), this.eepromPtr);
    this.timeUs = 0;
    this.nextRcUs = 0;
    this.lastImu = null;
    m._bf_init();
    this.motorPtr = m._bf_motor_buffer() >> 2;
    this.motorCount = m._bf_motor_count();
    this.uartPtr = m._bf_uart_buffer();
    this.uartCount = m._bf_uart_count();
    this.rcPtr = m._bf_rc_buffer() >> 1;
    this.erpmPtr = m._bf_esc_erpm_buffer ? m._bf_esc_erpm_buffer() >> 2 : -1;
    this.soundsRead = 0; // a new instance starts its sound events from 0
    this.eepromSnapshot = this.readEeprom();
    // A firmware update that adds settings makes Betaflight start over from
    // defaults; put the quad's own settings back and boot again with them
    if (this.eeprom && !keepDefaults) {
      const merged = mergeEeprom(this.eeprom, this.eepromSnapshot);
      if (merged) {
        this.options.log && this.options.log(`[sim] firmware update: kept ${merged.kept} settings groups, ${merged.reset} new or changed ones start from defaults`);
        this.eeprom = merged.eeprom;
        await this.boot(true);
        this.eepromSnapshot = null; // report the merged settings to be stored
      }
    }
    return this;
  }

  readEeprom() {
    return this.m.HEAPU8.slice(this.eepromPtr, this.eepromPtr + this.eepromSize);
  }

  // Gyro rad/s and specific force m/s^2 in FRD; attitude quaternion body->world NWU
  setImu(gyro, accel, quat = [1, 0, 0, 0]) {
    this.lastImu = [gyro, accel, quat];
    this.m._bf_set_imu(gyro[0], gyro[1], gyro[2], accel[0], accel[1], accel[2], quat[0], quat[1], quat[2], quat[3]);
  }

  // The ESCs' electrical RPM (motor RPM x pole pairs), in Betaflight's motor
  // order. With bidirectional DShot on, the ESCs report it back every frame.
  setEscErpm(erpm) {
    if (this.erpmPtr < 0) return;
    const f = this.m.HEAPF32;
    for (let i = 0; i < erpm.length; i++) f[this.erpmPtr + i] = erpm[i];
  }

  setBaro(altitudeM) {
    this.m._bf_set_baro(altitudeM);
  }

  // The battery the flight controller measures: pack voltage and current
  // draw, read through its ADC as on a real board (see target.h)
  setBattery(volts, amps) {
    this.m._bf_set_battery(volts, amps);
  }

  // channels: microseconds, AETR1234 order (Betaflight's default channel map).
  // The latest values go out with the next radio frame.
  setRc(channels) {
    this.rc = channels;
  }

  sendRcFrame() {
    if (!this.rc) return;
    const h = this.m.HEAPU16;
    for (let i = 0; i < this.rc.length; i++) h[this.rcPtr + i] = this.rc[i];
    this.m._bf_rc_commit(this.rc.length);
  }

  // Run to timeUs, delivering radio frames on their schedule
  advance(timeUs) {
    while (this.nextRcUs <= timeUs) {
      if (this.nextRcUs > this.timeUs) this.m._bf_run_until_us(this.nextRcUs);
      this.sendRcFrame();
      this.nextRcUs += this.rcPeriodUs;
    }
    this.m._bf_run_until_us(timeUs);
  }

  // Motor outputs 0..1, in Betaflight's motor order
  motors() {
    return this.m.HEAPF32.subarray(this.motorPtr, this.motorPtr + this.motorCount);
  }

  // Tones the firmware has sounded since the last call, oldest first: the FC's
  // beeper as Betaflight switches it, and the ESCs' beacon tones (the WASM
  // platform, wasm_platform.c and dshot_wasm.c). [{ us, hz, source }]: us is
  // the firmware's 32-bit microsecond clock, hz 0 is off, source 0 the
  // beeper, 1 the ESCs.
  soundEvents() {
    const m = this.m;
    if (!m._bf_sound_events) return [];
    const count = m._bf_sound_event_count() >>> 0;
    const RING = 64;
    if (count - this.soundsRead > RING) this.soundsRead = count - RING; // fell behind: the oldest are gone
    const out = [];
    if (count === this.soundsRead) return out;
    const p = m._bf_sound_events() >> 2;
    const u32 = new Uint32Array(m.HEAPU8.buffer);
    for (; this.soundsRead < count; this.soundsRead++) {
      const i = p + (this.soundsRead % RING) * 3;
      out.push({ us: u32[i], hz: u32[i + 1], source: u32[i + 2] });
    }
    return out;
  }

  get armed() {
    return this.m._bf_is_armed() === 1;
  }

  armingDisabledBy() {
    const f = this.m._bf_arming_disable_flags() >>> 0;
    const names = [];
    for (let b = 0; b < 32; b++) if (f & (1 << b)) names.push(this.m.UTF8ToString(this.m._bf_arming_disable_flag_name(b)));
    return names;
  }

  // Run the firmware until its clock reaches timeUs. Handles a reboot by
  // booting a new instance with the EEPROM the firmware left.
  async runUntil(timeUs) {
    try {
      this.advance(timeUs);
      this.timeUs = timeUs;
    } catch (e) {
      if (!String(e && e.message).includes("BF_RESET") && !String(e && e.message).includes("BF_FAILURE")) throw e;
      this.drainUarts();
      this.eeprom = this.readEeprom();
      this.checkEeprom(true);
      this.reboots++;
      await this.boot();
      this.options.onReboot && this.options.onReboot(String(e.message));
      return;
    }
    this.drainUarts();
  }

  // Synchronous variant for tight loops; returns false if the FC rebooted
  // (call reboot() then, outside the loop)
  runUntilSync(timeUs) {
    try {
      this.advance(timeUs);
      this.timeUs = timeUs;
      this.drainUarts();
      return true;
    } catch (e) {
      if (!String(e && e.message).includes("BF_")) throw e;
      this.pendingReboot = String(e.message);
      this.drainUarts();
      this.eeprom = this.readEeprom();
      this.checkEeprom(true);
      return false;
    }
  }

  async reboot() {
    this.reboots++;
    await this.boot();
    this.options.onReboot && this.options.onReboot(this.pendingReboot || "reboot");
    this.pendingReboot = null;
  }

  // Call now and then (e.g. once per frame): reports a changed EEPROM
  checkEeprom(force = false) {
    const now = force ? this.eeprom : this.readEeprom();
    const old = this.eepromSnapshot;
    let changed = !old || old.length !== now.length;
    if (!changed) for (let i = 0; i < now.length; i++) if (now[i] !== old[i]) { changed = true; break; }
    if (changed) {
      this.eepromSnapshot = now.slice();
      this.options.onEepromChange && this.options.onEepromChange(this.eepromSnapshot);
    }
  }

  // UARTs (0 = UART1). write() feeds bytes into the FC; onUart() receives its output.
  write(port, data) {
    const bytes = typeof data === "string" ? enc.encode(data) : data;
    let off = 0;
    while (off < bytes.length) {
      const chunk = bytes.subarray(off, off + 4096);
      this.m.HEAPU8.set(chunk, this.uartPtr);
      const n = this.m._bf_uart_rx(port, chunk.length);
      if (n <= 0) break; // FC receive buffer full; the rest is lost like on a real UART overrun
      off += n;
    }
    return off;
  }

  onUart(port, fn) {
    if (!this.uartListeners.has(port)) this.uartListeners.set(port, []);
    this.uartListeners.get(port).push(fn);
  }

  drainUarts() {
    for (const [port, fns] of this.uartListeners) {
      for (;;) {
        const n = this.m._bf_uart_tx(port);
        if (!n) break;
        const bytes = this.m.HEAPU8.slice(this.uartPtr, this.uartPtr + n);
        for (const fn of fns) fn(bytes);
      }
    }
  }
}
