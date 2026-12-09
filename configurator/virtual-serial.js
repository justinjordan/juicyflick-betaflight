// Virtual USB port for the hosted Betaflight Configurator, plus the game's
// defaults for it: auto-connect, no offline mode, and only the tabs that
// apply to the simulated quad.
//
// SPDX-License-Identifier: GPL-3.0-or-later (like the Configurator it runs in;
// see configurator/LICENSE)
//
// Loaded by a <script> tag added to the hosted copy of the Configurator's
// index.html (see configurator/build.sh); the Configurator's own code is not
// changed. It adds a serial port to the Web Serial API (navigator.serial) that
// is connected to the simulated flight controller running in the sim page,
// through a same-origin BroadcastChannel. To the Configurator it is a
// Betaflight board on USB (an STM32 virtual COM port). Real serial ports keep
// working alongside it.
//
// Channel messages (all carry the sim's id as `sim` where it matters):
//   port -> sim:  hello | open {sim} | data {sim, bytes} | close {sim}
//   sim -> port:  present {sim} | opened {sim} | data {sim, bytes} | unplug {sim}
(function () {
  "use strict";

  // No offline mode. The Configurator registers a service worker that caches
  // the whole app (and then announces it in a popup, which can swallow the
  // click on Save); hosted inside the sim there's nothing to gain from it, and
  // a cached copy would also outlive a deploy. Hide the API before the
  // Configurator's scripts run, and drop the copy earlier visits installed.
  const sw = navigator.serviceWorker;
  if (sw) {
    const here = new URL(".", location.href).href;
    sw.getRegistrations()
      .then((regs) => regs.filter((r) => r.scope.startsWith(here)).forEach((r) => r.unregister()))
      .catch(() => {});
    if (window.caches) {
      caches.keys().then((keys) => keys.filter((k) => /workbox|precache/.test(k)).forEach((k) => caches.delete(k))).catch(() => {});
    }
    delete Navigator.prototype.serviceWorker;
  }

  const CHANNEL = "fpvsim-serial";
  const PRESENCE_TIMEOUT_MS = 2500;
  const INFO = Object.freeze({ usbVendorId: 0x0483, usbProductId: 0x5740 }); // STM32 VCP

  const real = navigator.serial || null;
  const channel = new BroadcastChannel(CHANNEL);
  const serial = new EventTarget();

  let simId = null; // the sim this port is plugged into
  let lastSeen = 0;
  let port = null; // current VirtualPort while plugged in

  class VirtualPort extends EventTarget {
    constructor(sim) {
      super();
      this.sim = sim;
      this.readable = null;
      this.writable = null;
      this.isOpen = false;
      this.unplugged = false;
    }

    getInfo() {
      return { ...INFO };
    }

    open(options) {
      if (this.unplugged) return Promise.reject(new DOMException("The device has been lost.", "NetworkError"));
      if (this.isOpen) return Promise.reject(new DOMException("The port is already open.", "InvalidStateError"));
      void options; // a USB virtual COM port ignores the baud rate
      return new Promise((resolve, reject) => {
        const timer = setTimeout(() => {
          channel.removeEventListener("message", onReply);
          reject(new DOMException("Failed to open serial port.", "NetworkError"));
        }, 3000);
        const onReply = (e) => {
          if (e.data && e.data.type === "opened" && e.data.sim === this.sim) {
            clearTimeout(timer);
            channel.removeEventListener("message", onReply);
            this.isOpen = true;
            this.makeStreams();
            resolve();
          }
        };
        channel.addEventListener("message", onReply);
        channel.postMessage({ type: "open", sim: this.sim });
      });
    }

    makeStreams() {
      const self = this;
      this.readable = new ReadableStream({
        start(controller) {
          self.readController = controller;
        },
        cancel() {
          self.readController = null;
        },
      });
      this.writable = new WritableStream({
        write(chunk) {
          if (!self.isOpen) throw new DOMException("The device has been lost.", "NetworkError");
          const bytes = chunk instanceof ArrayBuffer ? new Uint8Array(chunk) : new Uint8Array(chunk.buffer, chunk.byteOffset, chunk.byteLength);
          channel.postMessage({ type: "data", sim: self.sim, bytes: bytes.slice() });
        },
      });
    }

    receive(bytes) {
      if (this.readController) {
        try {
          this.readController.enqueue(new Uint8Array(bytes));
        } catch {}
      }
    }

    endStreams(error) {
      if (this.readController) {
        try {
          error ? this.readController.error(error) : this.readController.close();
        } catch {}
        this.readController = null;
      }
    }

    async close() {
      if (!this.isOpen) return;
      this.isOpen = false;
      channel.postMessage({ type: "close", sim: this.sim });
      this.endStreams();
      this.readable = null;
      this.writable = null;
    }

    unplug() {
      this.unplugged = true;
      const wasOpen = this.isOpen;
      this.isOpen = false;
      if (wasOpen) this.endStreams(new DOMException("The device has been lost.", "NetworkError"));
    }
  }

  function plugIn(sim) {
    simId = sim;
    port = new VirtualPort(sim);
    const p = port;
    // Like a USB device appearing: the event's target is the port
    setTimeout(() => {
      if (port === p) redispatch(p, "connect");
    }, 0);
  }

  // Events must have the port as their target; dispatch them on the port and
  // forward to navigator.serial listeners with that target.
  function redispatch(p, type) {
    const ev = new Event(type);
    for (const fn of listeners[type]) {
      try {
        fn.call(serial, Object.defineProperty(ev, "target", { value: p, configurable: true }));
      } catch (e) {
        console.error(e);
      }
    }
  }

  function unplug() {
    if (!port) return;
    const p = port;
    port = null;
    simId = null;
    p.unplug();
    p.dispatchEvent(new Event("disconnect"));
    redispatch(p, "disconnect");
  }

  channel.addEventListener("message", (e) => {
    const m = e.data || {};
    if (m.type === "present") {
      if (!port) plugIn(m.sim);
      if (m.sim === simId) lastSeen = performance.now();
    } else if (m.type === "data" && port && m.sim === simId && m.from === "sim") {
      lastSeen = performance.now(); // traffic also shows the sim is still there
      port.receive(m.bytes);
    } else if (m.type === "unplug" && m.sim === simId) {
      unplug();
    }
  });
  // A quiet sim isn't necessarily gone: browsers slow timers in background
  // pages (to once a minute after a while), so its announcements can come far
  // apart. Ask it directly, since messages still arrive right away, and
  // unplug only if that question also goes unanswered.
  let askedAt = 0;
  setInterval(() => {
    if (!port) return;
    const now = performance.now();
    if (now - lastSeen <= PRESENCE_TIMEOUT_MS) return void (askedAt = 0);
    if (!askedAt) {
      askedAt = now;
      channel.postMessage({ type: "hello" });
    } else if (now - askedAt > PRESENCE_TIMEOUT_MS && lastSeen < askedAt) unplug();
  }, 500);
  channel.postMessage({ type: "hello" });

  // navigator.serial with the virtual port added
  const listeners = { connect: new Set(), disconnect: new Set() };
  const fake = {
    async getPorts() {
      const realPorts = real ? await real.getPorts() : [];
      if (!port) {
        // give a sim that is already open a moment to answer the hello
        await new Promise((r) => setTimeout(r, 150));
      }
      return port ? [port, ...realPorts] : realPorts;
    },
    async requestPort(options) {
      if (real) return real.requestPort(options);
      if (port) return port;
      throw new DOMException("No port selected by the user.", "NotFoundError");
    },
    addEventListener(type, fn, opts) {
      if (listeners[type]) listeners[type].add(fn);
      if (real) real.addEventListener(type, fn, opts);
    },
    removeEventListener(type, fn, opts) {
      if (listeners[type]) listeners[type].delete(fn);
      if (real) real.removeEventListener(type, fn, opts);
    },
    dispatchEvent(ev) {
      return serial.dispatchEvent(ev);
    },
    set onconnect(fn) {
      this.addEventListener("connect", fn);
    },
    set ondisconnect(fn) {
      this.addEventListener("disconnect", fn);
    },
  };
  Object.defineProperty(navigator, "serial", { value: fake, configurable: true });
  console.info("[fpvsim] virtual USB port for the simulator installed");

  // The Configurator auto-connects when a board is plugged in while it runs,
  // but the sim's quad is "plugged in" before the Configurator has started
  // listening. So for the first seconds after it loads, announce the plug-in
  // again until the port has been opened once. After that it's the pilot's:
  // a Disconnect stays disconnected (until the next reboot replugs it, like USB).
  const loadedAt = performance.now();
  let openedOnce = false;
  const replug = setInterval(() => {
    if (openedOnce || (port && port.isOpen)) openedOnce = true;
    if (openedOnce || performance.now() - loadedAt > 15000) return clearInterval(replug);
    if (port && listeners.connect.size) redispatch(port, "connect");
  }, 1000);

  // First-visit defaults, in the Configurator's own settings store (each key
  // is a {key: value} record in localStorage). Only where nothing is stored
  // yet: whatever the pilot changes in Options stays.
  //   autoConnect: connect to the simulated FC as soon as it is there
  //   firstRun: skip the Options dialog a first launch opens
  //   analyticsOptOut: don't send Betaflight usage statistics from inside the game
  const DEFAULTS = { autoConnect: true, firstRun: true, analyticsOptOut: true };
  for (const [key, value] of Object.entries(DEFAULTS)) {
    try {
      if (localStorage.getItem(key) === null) localStorage.setItem(key, JSON.stringify({ [key]: value }));
    } catch {}
  }

  // Tabs for hardware the simulated quad doesn't have, or that would cut the
  // link to the game: flashing firmware, UART setup (the Configurator talks to
  // the sim over UART1), GPS, OSD, video transmitter, LED strip, servos,
  // Blackbox logging and its viewer, flight plans, autotune. They're hidden
  // from the sidebar, not removed: the Configurator itself is unchanged.
  // Matched by label, in the Configurator's own translations.
  const HIDDEN_TABS = [
    "tabFirmwareFlasher", "tabPreflight", "tabFlightPlan", "tabPorts", "tabGPS", "tabOsd", "tabVtx",
    "tabLedStrip", "tabServos", "tabOnboardLogging", "tabBlackboxViewer", "tabLogging", "tabAutotune",
  ];
  const hiddenLabels = new Set();
  async function loadLabels(lang) {
    for (const code of [lang, lang.replace("-", "_"), lang.split(/[-_]/)[0]]) {
      try {
        const r = await fetch(`./locales/${code}/messages.json`);
        if (!r.ok) continue;
        const m = await r.json();
        for (const k of HIDDEN_TABS) if (m[k] && m[k].message) hiddenLabels.add(m[k].message.trim());
        return;
      } catch {}
    }
  }
  function trimSidebar() {
    for (const li of document.querySelectorAll("li[data-menu-item]")) {
      const hide = hiddenLabels.has(li.textContent.trim());
      if (hide !== (li.style.display === "none")) li.style.display = hide ? "none" : "";
    }
  }
  let labelsFor = null;
  async function refreshLabels() {
    const lang = document.documentElement.getAttribute("lang") || "en";
    if (lang === labelsFor) return;
    labelsFor = lang;
    hiddenLabels.clear();
    await loadLabels("en");
    if (lang !== "en") await loadLabels(lang);
    trimSidebar();
  }
  let queued = false;
  new MutationObserver(() => {
    if (queued) return;
    queued = true;
    setTimeout(() => {
      queued = false;
      refreshLabels();
      trimSidebar();
    }, 30);
  }).observe(document.documentElement, { childList: true, subtree: true, attributes: true, attributeFilter: ["lang"] });
})();
