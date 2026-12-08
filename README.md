# JuicyFlick Betaflight

The Betaflight parts of [JuicyFlick Sim](https://sim.juicyflick.com), a browser FPV simulator:
the real Betaflight flight controller firmware compiled to WebAssembly, and the hosted
Betaflight Configurator that tunes it. This repository is the complete corresponding source
for those parts, under the GNU GPL v3 (see [LICENSE](LICENSE)).

Betaflight's own source is not changed. The pieces here are added around it:

| Path | What it is |
|---|---|
| `firmware/wasm-target/` | A WASM platform target for Betaflight's SIMULATOR platform: timing, IMU, barometer, radio, DShot ESCs with telemetry, UARTs, beeper and EEPROM, exposed to JavaScript. Copied into a pristine Betaflight checkout at build time. |
| `firmware/build.sh` | Builds the firmware with Emscripten into `firmware/dist/`. |
| `firmware/dist/` | The built firmware (`betaflight.mjs`, `betaflight.wasm`). |
| `firmware/betaflight.js` | JavaScript wrapper: boots the firmware, feeds it sensor readings and radio frames, reads motor outputs, UARTs, beeper tones and EEPROM. |
| `firmware/fc-worker.js` | Runs the firmware as a program of its own in a Web Worker. A simulator talks to it only through the message protocol described at the top of the file. |
| `configurator/build.sh` | Builds the Betaflight Configurator, unmodified, from its upstream release, and adds one script to its page. |
| `configurator/virtual-serial.js` | That script: a virtual USB serial port connected to the simulated flight controller, auto-connect, no offline mode, and only the tabs that apply to a simulated quad. |
| `setup.sh` | Fetches the exact upstream versions this was built from (Betaflight 2026.12.1, Betaflight Configurator 2026.12.1, Emscripten 7.0.3) into `third_party/`. |

## Building

```bash
./setup.sh
firmware/build.sh
configurator/build.sh
```

## Using the firmware from a simulator

Start `firmware/fc-worker.js` as a module worker, give it a `SharedArrayBuffer` (the page must be
cross-origin isolated: `Cross-Origin-Opener-Policy: same-origin` and
`Cross-Origin-Embedder-Policy: require-corp`), and step it in lockstep with your physics: each
request hands it the latest IMU, barometer, radio channels and ESC RPM and runs it to a given
time; the reply carries the motor outputs, arming state, UART output and any saved settings.
The protocol is documented in the worker's header.

## Licenses

Betaflight and the Betaflight Configurator are GPLv3 (or later); so is everything in this
repository. Betaflight: <https://github.com/betaflight/betaflight>.
Betaflight Configurator: <https://github.com/betaflight/betaflight-configurator>.
