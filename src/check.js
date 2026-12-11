// GyroGhost Setup Check — reads a Betaflight CLI `diff all` (or `dump`) and flags common setup mistakes before the first flight.
// Pure text parsing, no flight controller connection. Values that are missing from a diff are Betaflight defaults.
var GGCheck = (function () {
  "use strict";

  // Mode permanent IDs, as printed on `aux` lines (src/main/msp/msp_box.c)
  const M = { ARM: 0, ANGLE: 1, HORIZON: 2, BEEPER: 13, BLACKBOX: 26, FAILSAFE: 27, AIRMODE: 28, BBERASE: 31, TURTLE: 35, PREARM: 36, PIT: 39, PARALYZE: 45, RESCUE: 46, BEEPERMUTE: 52 };
  const MODE_NAMES = { 0: "ARM", 1: "ANGLE", 2: "HORIZON", 3: "ALTHOLD", 4: "ANTI GRAVITY", 5: "MAG", 6: "HEADFREE", 11: "POS HOLD", 13: "BEEPER", 19: "OSD DISABLE", 26: "BLACKBOX", 27: "FAILSAFE", 28: "AIR MODE", 31: "BLACKBOX ERASE", 35: "FLIP OVER AFTER CRASH", 36: "PREARM", 39: "VTX PIT MODE", 40: "USER1", 41: "USER2", 42: "USER3", 43: "USER4", 45: "PARALYZE", 46: "GPS RESCUE", 47: "ACRO TRAINER", 49: "LAUNCH CONTROL", 52: "BEEPER MUTE", 53: "READY", 55: "CHIRP" };
  // Serial function bits (src/main/io/serial.h)
  const F_GPS = 2, F_RX = 64;
  // OSD element is visible when any of the 3 OSD profile bits (11..13) is set
  const OSD_VISIBLE = 0x3800;

  function parse(text) {
    const p = { set: Object.create(null), features: Object.create(null), modes: [], serial: [], version: null, target: null, board: null, isDump: false, isBF: false, other: null, lines: 0 };
    String(text || "").split(/\r?\n/).forEach((raw) => {
      const line = raw.trim();
      if (!line) return;
      p.lines++;
      let m;
      if ((m = /^#\s*(INAV|EmuFlight|Cleanflight|ArduPilot)\b/i.exec(line))) { p.other = m[1]; return; }
      if ((m = /^#\s*Betaflight\s*\/\s*(\S+)\s*\(([^)]*)\)\s*(\d+\.\d+(?:\.\d+)?)/i.exec(line))) { p.isBF = true; p.target = m[1]; p.version = m[3]; return; }
      if (/^#\s*dump\b/i.test(line)) { p.isDump = true; return; }
      if (line[0] === "#") return;
      if ((m = /^board_name\s+(\S+)/i.exec(line))) { p.board = m[1]; return; }
      if ((m = /^feature\s+(-?)(\S+)/i.exec(line))) { p.features[m[2].toUpperCase()] = !m[1]; return; }
      if ((m = /^aux\s+(\d+)\s+(\d+)\s+(\d+)\s+(\d+)\s+(\d+)/i.exec(line))) {
        const mode = { idx: +m[1], id: +m[2], ch: +m[3], lo: +m[4], hi: +m[5] };
        p.modes = p.modes.filter((x) => x.idx !== mode.idx);
        if (mode.hi > mode.lo) p.modes.push(mode);
        return;
      }
      if ((m = /^serial\s+(\S+)\s+(\d+)/i.exec(line))) {
        const id = /^\d+$/.test(m[1]) ? (+m[1] < 20 ? "UART" + (+m[1] + 1) : "port " + m[1]) : m[1].toUpperCase();
        p.serial = p.serial.filter((s) => s.id !== id);
        p.serial.push({ id, fn: +m[2] });
        return;
      }
      if ((m = /^set\s+(\w+)\s*=\s*(.*)$/i.exec(line))) { p.set[m[1].toLowerCase()] = m[2].trim(); return; }
    });
    p.isBF = p.isBF || Object.keys(p.set).length > 0 || p.modes.length > 0;
    return p;
  }

  const chName = (ch) => "AUX" + (ch + 1) + " (CH" + (ch + 5) + ")";
  const modeName = (id) => MODE_NAMES[id] || ("#" + id);
  const overlap = (a, b) => a.ch === b.ch && a.lo < b.hi && b.lo < a.hi;
  const up = (v) => String(v == null ? "" : v).toUpperCase();
  const visible = (p, name) => p.set[name] != null && (parseInt(p.set[name], 10) & OSD_VISIBLE) !== 0;

  function run(text) {
    const p = parse(text);
    const out = [];
    const add = (lvl, k, ...a) => out.push({ lvl, k, a });
    if (p.other) return { p, items: [{ lvl: "bad", k: "cOther", a: [p.other] }] };
    if (!p.isBF || p.lines < 3) return { p, items: [{ lvl: "bad", k: "cNotDiff", a: [] }] };

    // firmware
    if (p.version) {
      const [maj, min] = p.version.split(".").map(Number);
      add("info", "cFw", p.version, p.board || p.target || "?");
      if (maj < 4 || (maj === 4 && min < 4)) add("warn", "cFwOld", p.version);
    } else add("warn", "cNoVer");

    const has = (id) => p.modes.filter((x) => x.id === id);

    // ARM switch
    const arm = has(M.ARM);
    if (!arm.length) add("bad", "cNoArm");
    else {
      const a = arm[0];
      if (a.lo <= 900 && a.hi >= 2100) add("bad", "cArmAlways", chName(a.ch));
      else add("good", "cArm", chName(a.ch), "\u2066" + a.lo + "–" + a.hi + "\u2069");
      const crsf = up(p.set.serialrx_provider) === "CRSF";
      if (crsf && a.ch !== 0) add("warn", "cArmElrs", chName(a.ch));
      // dangerous modes sharing the ARM switch position
      const risky = [M.BEEPER, M.FAILSAFE, M.RESCUE, M.PARALYZE, M.BBERASE, M.TURTLE, M.PIT];
      p.modes.filter((x) => risky.includes(x.id) && arm.some((y) => overlap(x, y))).forEach((x) => add("warn", "cOverlap", modeName(x.id), chName(x.ch)));
    }
    if (has(M.PARALYZE).length) add("warn", "cParalyze");

    // receiver
    const rxPort = p.serial.find((s) => s.fn & F_RX);
    const prov = p.set.serialrx_provider;
    if (rxPort) add("good", "cRx", rxPort.id, prov ? up(prov) : "");
    else if (p.set.rx_spi_protocol && up(p.set.rx_spi_protocol) !== "NONE") add("good", "cRxSpi", up(p.set.rx_spi_protocol));
    else if (p.isDump) add("bad", "cNoRx");
    else add("warn", "cRxUnknown");

    // failsafe
    const proc = up(p.set.failsafe_procedure || "DROP");
    const gpsPort = p.serial.find((s) => s.fn & F_GPS);
    if (proc === "GPS-RESCUE" && !gpsPort) add("bad", "cRescueNoGps");
    else if (proc === "GPS-RESCUE") add("good", "cFsRescue", gpsPort.id);
    else if (proc === "AUTO-LAND") add("info", "cFsLand");
    else add("good", "cFsDrop");
    const fsDelay = p.set.failsafe_delay != null ? +p.set.failsafe_delay : 15;
    if (fsDelay > 20) add("warn", "cFsDelay", (fsDelay / 10).toFixed(1));

    // beeper + turtle
    if (has(M.BEEPER).length) add("good", "cBeeper", chName(has(M.BEEPER)[0].ch));
    else add("warn", "cNoBeeper");
    const proto = up(p.set.motor_pwm_protocol || "DSHOT600");
    const dshot = /^DSHOT/.test(proto);
    if (has(M.TURTLE).length) { if (!dshot) add("warn", "cTurtleNoDshot", proto); else add("good", "cTurtle", chName(has(M.TURTLE)[0].ch)); }
    else if (dshot) add("info", "cNoTurtle");

    // motors
    if (proto === "DISABLED") add("bad", "cProtoOff");
    else if (proto === "BRUSHED") add("info", "cBrushed");
    else if (!dshot) add("warn", "cProtoOld", proto);
    else add("good", "cProto", proto);
    if (dshot) {
      const bidir = up(p.set.dshot_bidir || "OFF") === "ON";
      const poles = p.set.motor_poles != null ? +p.set.motor_poles : 14;
      if (bidir) add("good", "cBidir", poles);
      else add("info", "cNoBidir");
    }
    if (p.features.MOTOR_STOP) add("warn", "cMotorStop");
    if (up(p.set.runaway_takeoff_prevention) === "OFF") add("warn", "cRunaway");

    // self-level modes need a calibrated accelerometer
    const level = p.modes.filter((x) => x.id === M.ANGLE || x.id === M.HORIZON);
    if (level.length) {
      const accOff = up(p.set.acc_hardware) === "NONE";
      const cal = (p.set.acc_calibration || "").split(",").map((s) => +s.trim());
      if (accOff) add("bad", "cAccOff", modeName(level[0].id));
      else if (cal.length === 4 && cal[3] === 1) add("good", "cAccCal", modeName(level[0].id));
      else add("warn", "cAccNoCal", modeName(level[0].id));
    } else add("info", "cNoAngle");

    // OSD
    const osdUsed = Object.keys(p.set).some((k) => /^osd_.*_pos$/.test(k) && k !== "osd_warnings_pos" && visible(p, k));
    if (osdUsed) {
      if (visible(p, "osd_avg_cell_voltage_pos") || visible(p, "osd_vbat_pos")) add("good", "cOsdBat");
      else add("warn", "cOsdNoBat");
      if (visible(p, "osd_link_quality_pos") || visible(p, "osd_rssi_pos") || visible(p, "osd_rssi_dbm_pos") || visible(p, "osd_rsnr_pos")) add("good", "cOsdLink");
      else add("warn", "cOsdNoLink");
    } else add("info", "cNoOsd");

    // blackbox, for Step Response / Noise Lab
    const bb = up(p.set.blackbox_device);
    if (bb === "NONE") add("info", "cNoBb");
    else if (bb) add("good", "cBb", bb);

    const order = { bad: 0, warn: 1, good: 2, info: 3 };
    out.sort((x, y) => order[x.lvl] - order[y.lvl]);
    return { p, items: out };
  }

  const EXAMPLE = [
    "# diff all",
    "",
    "# version",
    "# Betaflight / STM32F7X2 (S7X2) 4.5.1 Nov 18 2024 / 05:21:27 (77d01ba3b) MSP API: 1.46",
    "",
    "# config: YES",
    "board_name SPEEDYBEEF7V3",
    "manufacturer_id SPBE",
    "",
    "# feature",
    "feature MOTOR_STOP",
    "",
    "# serial",
    "serial UART2 64 115200 57600 0 115200",
    "",
    "# aux",
    "aux 0 0 1 1700 2100 0 0",
    "aux 1 1 2 900 1300 0 0",
    "aux 2 35 3 1700 2100 0 0",
    "",
    "# master",
    "set acc_calibration = 0,0,0,0",
    "set serialrx_provider = CRSF",
    "set dshot_bidir = OFF",
    "set motor_pwm_protocol = DSHOT600",
    "set osd_vbat_pos = 2433",
    "set osd_crosshairs_pos = 2253",
    "set blackbox_device = SPIFLASH",
    "",
    "profile 0",
    "",
    "rateprofile 0",
    "",
    "# end the command batch",
    "batch end",
  ].join("\n");

  return { parse, run, EXAMPLE };
})();
