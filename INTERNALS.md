# gps — internals

Maintainer reference. The [README](README.md) is the operator guide (keys,
settings, standby semantics); this document is for changing the task without
breaking the parse or the clock discipline. It is self-authoritative.

## Task shape

One FreeRTOS task, **core 0, prio 1, 6 KB PSRAM stack**, `itsPoll` as the single
wait point. No PPS/interrupt line is supported: the task drains the UART on a
≤1 s cadence (the receiver's natural 1 Hz output) and publishes a full `gps.*`
snapshot every publish period. A ≤60 s heartbeat (rtc.present refresh +
ntp-staleness reconcile) runs regardless of whether the receiver is up.

**Autobaud** (on enable): try 38400 then 9600, lock on the first checksum-valid
recognized NMEA sentence, infer the model from the baud that worked (38400 →
u-blox MIA-M10Q, 9600 → Quectel L76K — the ship defaults). This is a
ship-default distinguisher, not a true probe; a receiver reconfigured off its
default baud is mis-identified (out of scope). Each candidate sends a `0xFF`
wake edge first, so a u-blox in software backup is revived within the 1.5 s
listen window. A PM no-light-sleep lock is held across autobaud only: the UART
runs on the APB clock and the detect loop blocks in `uart_read_bytes`, so
tickless idle would gate the UART mid-listen and read the receiver as absent at
every baud; a locked-on receiver tolerates light sleep.

**Parse.** `nmeaApply` folds RMC / GGA / GSA / GSV / VTG into a working
`GpsFix`, matching the last 3 chars of the talker token so any GP/GN/GL/GA/GB
prefix works. `gps.sats_view` is summed across constellations — each talker's
in-view count counted once (on its first GSV) and zeroed per epoch in
`drainUart`; `gps.snr` is the best C/N0 this epoch, not a running max.

**Fix cadence / power.** On the u-blox M10, `s.gps.interval` drives the
receiver itself via one `UBX-CFG-VALSET`: `CFG-RATE-MEAS` to the period and
`CFG-PM-OPERATEMODE` to `FULL` (interval 0) or `PSMCT` (1–10) — the chip
low-power-tracks between fixes. `OPERATEMODE` goes last in the VALSET because
u-blox requires it set after its dependent keys. The L76K speaks no UBX PSM, so
for it the interval is only a publish throttle. Settings are written to the RAM
layer and re-sent on every (re-)enable and on a live interval change.

**Standby (on disable).** With no power switch to cut, the task commands the
chip into its deepest UART-reachable state, then drops the UART:

- **u-blox M10** — `UBX-RXM-PMREQ` software backup (`backup|force`, wakeup
  `uartrx`). Real low power, wakes on a UART RX edge → re-enable revives it
  automatically.
- **L76K** — a CASIC AT6558 core: `$PCAS12,65535` standby, with `$PMTK225,4`
  sent alongside for a 9600-baud MTK-core unit — each chipset silently
  discards the other's dialect, which cuts both ways: the wrong one alone is a
  no-op and the chip keeps tracking at ~20 mA behind a `gps.state` that says
  standby. PCAS12 runs a **timer** (65535 s ceiling), so the task re-arms it
  at `kCasicRearmUs` (half the ceiling) for as long as the receiver sits
  disabled or parked on a live rail — FORCE pulse first, since a mid-standby
  CASIC is deaf to the UART. Without a FORCE pin the task sets
  `s_needsPowerCycle` and publishes `gps.state = power-cycle to wake` on
  re-enable; the timer's own expiry also brings the chip back. A reboot clears
  the flag (fresh power = fresh chip).

Standby only holds if nothing edges the receiver afterwards, hence
`gpsParkPins()` after every UART teardown: TX driven at idle (low with the rail
cut, so nothing back-feeds), held through light sleep with `gpio_sleep_sel_dis`
— pin isolation would float it every nap, and a u-blox in software backup wakes
on any RX edge. FORCE_ON is released to input with both pulls off after its
wake pulse; the GPIO reset state's pull-up would hold an L76K in forced
full-power mode. `s_asleep` tracks whether the chip is known to be in backup:
it is what lets a boot with `enable=0` run one rescue autobaud+standby (the
board raised the rail before storage was readable, so the chip boots tracking)
without re-probing on every later config write.

## Clock discipline

Unless `s.gps.ignore_clock` is set, GPS is a clock authority. The model:

- While the system clock is **invalid** (< `kValidEpoch` = 2025-01-01) the task
  accepts *any* valid GPS date+time — no satellites/position required, since the
  receiver streams time before it locks. Once valid it re-disciplines only from a
  real positioned fix.
- True UTC now = fix epoch + the NMEA sub-second field + a static per-model
  **pipeline lag** (70 ms u-blox @ 38400, 260 ms L76K @ 9600 — no PPS to measure
  it) + the time elapsed since the sentence was parsed. `settimeofday` steps only
  when the residual is ≥ `kStepThreshUs` (250 ms — below that is serial jitter),
  always stepping a still-invalid clock. `newlib` ships no `timegm`, so
  `utcToEpoch` converts directly (Howard Hinnant days-from-civil).
- Ownership is published as `sys.time.ext` (1 = a local authority owns the
  clock); NTP subscribes and parks SNTP while set. Going through storage keeps
  GPS free of any compile-time dependency on net — with no net staged there is
  simply no subscriber. GPS holds ownership while the clock is valid *and* GPS
  time was seen within the staleness window, then hands it back: **3 days** with
  an RTC to hold time, but only **1 hour** without one (the RC-oscillator clock
  drifts hard). `clockOwnershipReconcile` mirrors the last decision to write only
  on change.
- `logTimeUpdate` scales the log level to the correction magnitude
  (< 100 ms verbose, < 5 s debug, < 60 s info, else warn).

### RTC coupling (storage-bus only)

No compile-time dependency on spangap-rtc, in either direction:

- `rtc.present` (read, cached at heartbeat cadence) sizes the ntp-staleness
  window above. Absent = 0 = no RTC.
- `sys.time.disciplined` (written) is bumped on **every** discipline pass —
  stepped or within tolerance — because it means "a live authority just
  validated the system clock", which is what an RTC keeper defers to. It is a
  monotonic per-boot counter (a local variable, never a read-increment of the
  key — storage writes apply asynchronously and a read may see the previous
  value).

## Pitfalls

- **Clock ownership is published, not called.** GPS never links net; it
  claims/releases the clock through `sys.time.ext` on the storage bus. If you
  add a clock consumer, subscribe to that key — don't add a direct dependency.
  The same goes for the RTC coupling: `rtc.present` / `sys.time.disciplined`,
  never a link against spangap-rtc.
- **Bump `sys.time.disciplined` from every discipline pass, not just steps.**
  A within-tolerance pass still proves the clock is being validated; bumping
  only on steps would let an RTC keeper fight a live GPS over sub-second
  residuals.
- **The interval clamp (0–10) is the M10's PSMCT range.** Don't widen it
  without checking `CFG-PM-*` semantics; the settings slider mirrors it.
- **`gpsUartUninstall` revokes the TX pin's GPIO reservation by hand.**
  `uart_release_pin()` (`esp_driver_uart/src/uart.c`) accumulates `BIT64(pin)`
  into a `uint32_t` `released_io_mask`, so the bit truncates away for any pin
  ≥ 32 and `esp_gpio_revoke()` never runs on it. Left alone, every
  `uart_set_pin()` after the first finds the TX pin reserved and logs
  `uart: GPIO <n> is not usable, maybe used by others` — cosmetic, since the pad
  is configured and `ESP_OK` returned either way, but once per autobaud
  candidate. Drop the revoke and the warning comes back on any board whose GPS
  TX sits above 31.
- **Absence is one line: `GPS not detected`.** A board with an unpopulated
  header autobauds through every candidate at each enable, so the no-receiver
  path has to stay quiet — one warn, then `gps.state` carries it.
