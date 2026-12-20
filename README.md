# GyroGhost Lab

Free FPV tools for Betaflight and EdgeTX in one site. The home page lists every tool, one under the other; click a tool to open it. The web tools run in your browser, so your logs never leave your device.

- **Step Response** – see how your quad reacts to stick input and whether your PIDs are tuned.
- **Noise Lab** – see where your noise comes from and whether your filters are catching it.
- **Setup Check** – paste your `diff all` and catch setup mistakes before the first flight.
- **GG Link** – an ExpressLRS link monitor widget for EdgeTX colour radios (live LQ / RSSI, flight summary, flight log), plus a reader for its `GGLink.csv` flight log.
- **ESC Guide** – enter your motors and frame, get starting ESC settings (Bluejay, AM32, BLHeli_32) and Betaflight CLI lines, with a source for every value.

**Open GyroGhost Lab:** https://gyroghost.github.io/step-response/
**Open Step Response:** https://gyroghost.github.io/step-response/#step-response
**Open Noise Lab:** https://gyroghost.github.io/step-response/#noise-lab
**Open Setup Check:** https://gyroghost.github.io/step-response/#setup-check
**Open GG Link:** https://gyroghost.github.io/step-response/#gglink
**Open ESC Guide:** https://gyroghost.github.io/step-response/#esc-guide

## What it does

- Reads `.BBL` / `.BFL` blackbox logs directly (every flight inside a file shows up as its own log)
- Plots the step response for Roll, Pitch and Yaw, one big chart per axis, with a ±sd band
- Overlays as many logs as you want, each in its own color, so you can compare before and after a tune change
- Shows Peak, Overshoot, Delay, Rise and Settling for every axis, with a quick read (Good / Overshoot / Soft)
- Pulls the PID, D min, Feedforward and TPA values from the log header and highlights what changed between logs
- Lets you trim a log (start / end second) to cut out takeoff and landing
- Separate view for normal stick moves (< 500°/s) and fast moves (> 500°/s)
- Feedforward check: measures how far the gyro trails your stick on fast moves (lag) and how far it overshoots when a move ends, then tells you if FF looks low, high or good (Betaflight 4.x logs)
- Checks every log for logging artefacts (missing time, corrupt frames, very low logging rate) and warns you, so you don't tune off a broken log
- English and Arabic UI

## Noise Lab

- Throttle vs frequency noise maps for Roll, Pitch and Yaw, before and after filtering, side by side on one colour scale
- **Gyro** view: `gyroUnfilt` (before filters) vs the filtered gyro the PIDs see
- **D-term** view: D-term input (rate of change of the filtered gyro, before the D-term filters) vs the logged D-term output. The two are lined up at 10–50 Hz, where the D filters pass almost everything, so the difference is what the filters removed
- Motor RPM lines (1×, 2×, 3×…) from logged eRPM and the `motor_poles` header: motor Hz = eRPM × 100 / 60 / (poles / 2), same as Betaflight. Needs Bidirectional DShot
- Finds the loudest noise peak above 80 Hz on each axis and tells you if it follows the motors (RPM filter territory) or not (frame, loose parts, props), and how much the filters take off
- Hover a map to read frequency, throttle, level before / after and the nearest motor harmonic
- Shows the eRPM, RPM filter and logging rate status, and warns when the logging rate is too low to see high noise
- **Throttle Histogram**: how much of the flight was spent at each 1% of throttle, with mean ± SD, median, middle 50%, time below 20% and at 80% and up. Hover a bar to read its time. It also tells you which throttle rows of the noise maps have too little data to trust
- **Filter delay**: measures how many ms the gyro filters and the D-term filters delay the signal, per axis, straight from the log. Needs `gyroUnfilt` in the log (Betaflight 4.3+)

Throttle is read from `setpoint[3]` (the throttle the mixer uses, after throttle curve and throttle limit), divided by 10, the same as Blackbox Explorer, PIDtoolbox and blackbox_analyzer. Logs without it fall back to `rcCommand[3]`, read correctly for both the old 1000–2000 µs scale and the 0–1 scale Betaflight 2026.12 uses (`rc_command_scale` header), including high-resolution logging. The histogram is time-weighted and skips logging gaps.

Maps use a Hann-windowed FFT over about 0.25 s windows (50% overlap), averaged per 2% throttle. Windows that touch a logging gap are skipped.

Filter delay compares the signal before and after the filters (`gyroUnfilt` vs the filtered gyro, and D-term input vs `axisD`). It takes the cross-spectrum over about 0.5 s windows and fits the slope of its phase between 5 and 50 Hz, where stick moves and real rotation live. That slope is the group delay, so it's the delay your quad actually feels, not the delay at the noise frequencies. Results with low coherence are hidden.

## Setup Check

Paste the output of `diff all` from the Betaflight CLI (or drop a saved `.txt`). It reads the text only, no flight controller connection, and flags:

- No ARM switch, ARM always on, or ARM not on AUX1 with an ExpressLRS (CRSF) receiver
- Risky modes sharing the ARM switch position (Beeper, Failsafe, GPS Rescue, Paralyze, Turtle, Pit mode, Blackbox erase)
- No Serial RX port, GPS Rescue without a GPS port, long failsafe delay
- No Beeper or Turtle mode, old or disabled motor protocol, Bidirectional DShot / RPM filter and `motor_poles`
- `MOTOR_STOP` on, Runaway Takeoff Prevention off
- Angle / Horizon without a calibrated accelerometer
- No battery voltage or Link Quality on the OSD, Blackbox off
- Old firmware

Settings missing from a diff are Betaflight defaults, so a few checks can only say "check it". A hand checklist (props off, motor direction, receiver, failsafe test) sits under the results. Mode IDs and serial function bits come from the Betaflight source (`msp_box.c`, `serial.h`).

## How Step Response works

The step response is estimated with Wiener deconvolution over 1 s windows of setpoint and gyro, the same method as [Plasmatree's PID-Analyzer](https://github.com/Plasmatree/PID-Analyzer). Windows with almost no stick input (< 20°/s) or a response that never settles near 1 are dropped. The curve is the mean of the windows that are left, and the shaded band is ±1 standard deviation, like PIDtoolbox. N is the number of windows used.

A dashed curve means N < 15, so there wasn't much stick input on that axis. Flights with too little input on every axis are hidden when you load them.

Logs from Betaflight 4.x use the logged `setpoint`. Older logs without it get the setpoint rebuilt from gyro + P-term, like PID-Analyzer does.

**Feedforward:** only fast stick moves are used (setpoint changing faster than 3000°/s²). Lag is the time shift that best lines the gyro up with the setpoint. Overshoot is the median of how far the gyro goes past the new rate in the 60 ms after a fast move ends. High lag means FF is low. Lag near 0 or below with overshoot means FF is high. Overshoot with normal lag usually points at P or D. It needs the real logged setpoint, so it only runs on Betaflight 4.x logs. The thresholds are a starting point, compare logs before and after a change.

**Log health:** if the blackbox can't write fast enough, frames get dropped and the gyro trace gets fake straight-line jumps across the gap. The tool finds those holes in the log's timestamps (anything longer than 2.5× the normal frame interval and at least 1.5 ms), counts corrupt frames, and leaves out every 1 s window that touches a gap. More than 0.5% missing or 0.2% corrupt shows a warning, more than 5% or 2% marks the log as not reliable. Fix it by erasing the flash, lowering the blackbox rate, or using a faster SD card.

**Tip:** fly with real stick moves on every axis. A hover-only log gives a flat, noisy curve.

## Build

The page is a single `index.html`. To rebuild it:

```sh
npm install
npm run fetch-parser   # clones Betaflight Blackbox Explorer at a pinned commit
npm run build          # writes index.html
```

- `src/page.src.html` – page, styles and UI
- `src/core.js` – log loading and step response math
- `src/check.js` – Setup Check (diff all parser and checks)
- `src/noise.js` – Noise Lab maps, eRPM harmonics and findings
- `src/example.json` – the example curves shown on first load

## Credits & license

- Log decoding uses the parser from [Betaflight Blackbox Explorer](https://github.com/betaflight/blackbox-log-viewer) (GPL-3.0)
- Step response method from [PID-Analyzer](https://github.com/Plasmatree/PID-Analyzer) by Plasmatree
- Noise Lab idea inspired by [blackbox_analyzer](https://github.com/nerdCopter/blackbox_analyzer) by nerdCopter (written from scratch, no code shared)
- Example logs are PID-Analyzer's public sample logs

Licensed under GPL-3.0. See [LICENSE](LICENSE).
