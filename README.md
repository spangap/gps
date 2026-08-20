# gps — generic GNSS receiver straddle

**gps** drives one UART-attached GNSS receiver: it autobauds and
identifies the chip on enable, parses every NMEA fix it can, republishes a full
snapshot into ephemeral `gps.*` on a configurable cadence, tunes the receiver's
own fix rate where the chip supports it, commands it into standby on disable,
and disciplines the system clock from GPS time. The straddle owns the UART and
the parse; a board contributes only Kconfig pin values and stages the straddle
when the receiver is soldered on.

The wire, end to end:

```
enable:   host → GPS   0xFF 0xFF                  wake edge (revives a u-blox in backup)
          GPS  → host  $GxRMC/$GxGGA/…*hh         NMEA 8N1 stream — first checksum-valid
                                                  sentence locks the baud & names the model
tune:     host → GPS   UBX-CFG-VALSET             fix cadence (u-blox M10 only)
running:  GPS  → host  RMC GGA GSA GSV VTG        drained ≤1 Hz, folded into one fix,
                                                  published to gps.* per interval
disable:  host → GPS   UBX-RXM-PMREQ (M10)        software backup, wakes on UART RX
                       $PMTK225,4    (L76K)       deep backup, power-cycle-only wake
```

The task is a pure consumer/producer of storage: frontends (CLI, Settings,
anything else) read `gps.*` and toggle `s.gps.enable`; nothing links against it.

## Board wiring (`CONFIG_GPS_*`)

This straddle **defines** the Kconfig knobs (`esp-idf/Kconfig`); a board sets
their values in its `straddle.yaml` `kconfig:` block (a non-buildable board's
`sdkconfig.defaults` is ignored), gated `when: spangap/gps`, and lists
`spangap/gps` in `additional_installs:`.

| Symbol | Default | Meaning |
|---|---|---|
| `CONFIG_GPS_UART_NUM` | `1` | UART peripheral the receiver is wired to |
| `CONFIG_GPS_RX_PIN` | `-1` | host RX ← receiver TX; `-1` = not wired (task reports `not wired`) |
| `CONFIG_GPS_TX_PIN` | `-1` | host TX → receiver RX; `-1` = read-only (no wake/standby/rate commands) |
| `CONFIG_GPS_FORCE_PIN` | `-1` | L76K FORCE_ON line; `-1` = not wired, and an L76K in deep backup then needs a power cycle |
| `CONFIG_GPS_PPS_PIN` | `-1` | pulse-per-second input; wired, it replaces the guessed pipeline lag with a measurement |
| `CONFIG_GPS_POWER_PIN` | `-1` | GPIO gating the receiver's supply; `-1` = none, or a switch the board owns through `gpsBoardPower()` |
| `CONFIG_GPS_POWER_ACTIVE_HIGH` | `y` | polarity of that GPIO |
| `CONFIG_GPS_POWER_KEEPS_BACKUP` | `n` | the board's switch leaves V_BCKP alive, so a cut supply still hot-starts |

**The receiver's supply**, where a board owns one. Two ways to say so, and a
board says it one way or the other: `CONFIG_GPS_POWER_PIN` for a plain GPIO, or
by defining the weak `gpsBoardPower(bool)` hook where the switch is not a pin at
all — the T-Beam Supreme's receiver hangs off a PMU rail, which no pin number
can express. With neither, "off" is the deepest standby the chip itself offers.

Cutting the supply is reserved for **off**, never for duty cycling: a receiver
that loses its ephemeris pays a 30 s cold start at full power to have saved tens
of microamps. Even on disable it happens only when `s.gps.power_off` is set, and
that row only exists where the board declared `CONFIG_GPS_POWER_KEEPS_BACKUP` —
i.e. where V_BCKP survives the cut and the receiver still hot-starts.

**PPS**, where `CONFIG_GPS_PPS_PIN` names the line: an ISR stamps the edge with
`esp_timer`, and since that edge is the top of the second the next time-bearing
sentence names, the clock is disciplined against a pulse instead of against a
guess at how long the serial path took. The static per-model lag below is then
only a fallback — and the real lag is published as `gps.lag_ms`, measured. The
step threshold drops from 250 ms (the serial jitter floor) to 2 ms with a pulse
to work from. Pulses are trusted only while the fix is valid, since receivers
emit them before lock with useless accuracy.

One hardware assumption remains, stated rather than configurable: **the task
drains on a ≤1 s cadence** (the receiver's natural 1 Hz output rate anyway)
rather than waking on data.

## Autobaud & chip detection

On enable the task tries **38400 then 9600**, locking on the first
checksum-valid NMEA sentence, and infers the model from the baud that worked:

| Chip | Default baud | Notes |
|---|---|---|
| u-blox **MIA-M10Q** | 38400 | speaks UBX as well as NMEA; UART-wakeable software backup |
| Quectel **L76K** | 9600 | CASIC/`$PCAS` command set; no PMTK power-down without the FORCE pin |

This is a ship-default distinguisher, not a true probe — a receiver
reconfigured to a non-default baud would be mis-identified, which is out of
scope. The detected model and baud are published to `gps.model` / `gps.baud`.
Each autobaud candidate sends a wake edge (`0xFF`) before listening, so a
u-blox sitting in software backup is revived before detection (its ~0.5–1 s
restart is covered by the 1.5 s listen window).

## Configuration (`s.gps.*`, persisted)

| Key | Default | Meaning |
|---|---|---|
| `s.gps.enable` | `1` | gate: 1 runs the receiver, 0 puts the chip in standby and tears down the UART |
| `s.gps.interval` | `5` | fix cadence: `0` = continuous tracking (full power, 1 Hz), `1`–`10` = PSM cyclic tracking (PSMCT) period in seconds |
| `s.gps.ignore_clock` | `0` | 1 = never set the system clock from GPS |
| `s.gps.imu_assist` | `1` | track only while the device is moving (only where [imu](../imu) is staged) |
| `s.gps.quiet_min` | `10` | minutes of stillness before the receiver is parked |
| `s.gps.power_off` | `0` | cut the receiver's supply when disabled (only where the board's switch keeps its backup rail) |

`s.gps.interval` drives the receiver's own update rate on the u-blox MIA-M10Q:
one `UBX-CFG-VALSET` sets `CFG-RATE-MEAS` to the period and
`CFG-PM-OPERATEMODE` to `FULL` (interval 0) or `PSMCT` (1–10). In PSMCT the
chip low-power-tracks between fixes — roughly halving VCC draw at 1 Hz, less at
longer periods. The Quectel L76K speaks no UBX PSM, so there the interval is
only a publish throttle and the chip keeps running at 1 Hz. Either way the UART
is drained at ≤1 Hz so the RX buffer can't overflow, and the publish cadence
follows the interval (continuous publishes every 1 s).

Note: u-blox PSM doesn't cover BeiDou B1C and won't process SBAS — neither is
enabled in the default constellation set, so this only matters if that config
changes.

## Motion assist — don't track a device that isn't moving

A parked node spends ~7 mA asking where it is, and the answer does not change.
Where [imu](../imu) is staged, `s.gps.imu_assist` (on by default) puts the
receiver into its own standby after `s.gps.quiet_min` minutes without a motion
event, and brings it back the moment there is one:

```
imu.moving 0 for quiet_min ──► standby, UART down, last fix kept, gps.state = "parked (still)"
imu.moving 1 / imu.motion++ ──► wake, resume tracking (hot start — the rail never went)
```

The log names both edges, because "why did my GPS stop" and "did it notice me
pick it up" are the two questions this feature invites:

```
I (…) gps: still for 10 min — GPS parked (keeping last fix)
I (…) gps: motion detected — GPS resuming
```

Four rules keep it from being clever at the wrong moment:

- **Fail open.** No `imu.present`, or nothing published to `imu.*` for a minute
  (it heartbeats every 10 s), and the assist behaves as though the device were
  moving. A dead accelerometer costs battery, never position.
- **Never park before the first fix.** A node that boots stationary still needs
  its position once.
- **Never park a receiver we could not wake.** An L76K's deep backup is left
  only by its FORCE_ON pin, so on a board that doesn't wire one, parking is
  skipped rather than risking a fix that never returns.
- **Park is not off.** `s.gps.enable` is untouched, the supply is never cut
  here, and the chip keeps its ephemeris — which is what makes coming back a
  hot start rather than a 30 s cold one.

## System clock from GPS

Unless `s.gps.ignore_clock` is set, GPS is a clock authority:

- While the system clock is **invalid** (pre-2025) the task accepts *any* valid
  GPS date+time — no satellites/position required, since the receiver streams
  time before it locks. Once valid it re-disciplines only from a real
  positioned fix.
- True UTC now = fix epoch + the NMEA sub-second field + a static per-model
  **pipeline lag** (70 ms u-blox @ 38400, 260 ms L76K @ 9600 — no PPS to
  measure it) + the time elapsed since the sentence was parsed. `settimeofday`
  steps only when the residual is ≥ 250 ms (below that is serial jitter),
  always stepping a still-invalid clock. `sys.time.valid` is published either
  way — the same flag NTP raises — so time-gated logic works on a GPS-only
  device with no network.
- Clock **ownership** is published as `sys.time.ext` (1 = a local authority
  owns the clock); NTP subscribes and parks SNTP while set. Going through
  storage keeps GPS free of any compile-time dependency on net — with no net
  staged there is simply no subscriber. GPS holds ownership while the clock is
  valid *and* GPS time was seen within the staleness window, then hands it
  back: **3 days** with an RTC to hold time, **1 hour** without one (the
  RC-oscillator clock drifts hard).

### RTC interplay (storage-bus only)

There is no compile-time coupling to [spangap-rtc](../spangap-rtc); the
contract is two ephemeral keys:

- **`rtc.present`** (read) — published by spangap-rtc after its probe; picks
  the staleness window above. Absent reads as 0 = no RTC.
- **`sys.time.disciplined`** (written) — a per-boot counter bumped on **every**
  discipline pass, stepped or within tolerance: "a live authority just
  validated the system clock against its source". spangap-rtc subscribes,
  mirroring the system clock to the chip while the bumps are fresh and keeping
  the clock *from* the chip once they go stale. Any future clock authority
  (not just GPS) may bump the same key.

## Published state (`gps.*`, ephemeral)

Republished as one atomic snapshot every publish period. Lat/lon/alt/etc. are
strings (the storage API has no float type); ints are ints.

| Key | Unit / format | Source |
|---|---|---|
| `gps.model` | string | inferred chip, or `detecting...` / `not detected` / `not wired` / `-` |
| `gps.baud` | int | locked baud (0 when not running) |
| `gps.state` | string | `off` / `detecting` / `not wired` / `not detected` / `standby` / `power-cycle to wake` / `acquiring` / `fix` |
| `gps.fix` | `none` / `2D` / `3D` | GSA fix type |
| `gps.quality` | int | GGA fix-quality indicator |
| `gps.lat` `gps.lon` | decimal degrees (6 dp) | RMC/GGA; empty until first position |
| `gps.alt` | m above MSL (1 dp) | GGA |
| `gps.geoid` | m (1 dp) | GGA geoid separation |
| `gps.speed` | km/h (1 dp) | RMC (knots×1.852) / VTG |
| `gps.course` | deg (1 dp) | RMC / VTG track made good |
| `gps.sats_used` | int | GGA satellites used in the solution |
| `gps.sats_view` | int | sum of per-constellation GSV in-view counts |
| `gps.hdop` `gps.vdop` `gps.pdop` | dilution (2 dp) | GSA |
| `gps.snr` | dBHz | best C/N0 seen this epoch (GSV) |
| `gps.utc` | `YYYY-MM-DD HH:MM:SS` | RMC date + time, UTC |
| `gps.fix_age` | seconds, `-1` = never | time since the last *valid* RMC fix |

### Reading a fix correctly

`gps.lat`/`gps.lon` hold the **last-known** position and are *not* cleared when
the fix is lost — `gps.fix_age` is the staleness gate. A snapshot showing a
position with `gps.fix = none` and a growing `gps.fix_age` means "we had a fix
N seconds ago, here's where, but it's stale now". `gps.fix_age = -1` means no
fix has ever been acquired this session (the position fields are empty).

`gps.sats_view` is summed across constellations (GP/GL/GA/GB…), counting each
talker's reported total once (on its first GSV message) and reset per 1 Hz
epoch; `gps.snr` is likewise the best carrier-to-noise this epoch, not a
running maximum.

## Standby (on disable)

With no power switch, "disable" commands the detected chip into its deepest
reachable low-power state over the UART, then drops the UART:

- **u-blox M10** — `UBX-RXM-PMREQ` software backup (flags `backup|force`,
  wakeup source `uartrx`). Real low power, and it **wakes on a UART RX edge**,
  so re-enabling revives it automatically (autobaud's wake byte does it). No
  user action needed.
- **L76K** — `$PMTK225,4` **deep backup**. The documented `$PCAS` set has no
  UART-wakeable standby; its low-power wake is the FORCE_ON pin. Where the board
  wires it (`CONFIG_GPS_FORCE_PIN` — the T-Beam Supreme's GPIO 7), re-enabling
  pulses that pin HIGH for 20 ms and then releases it, and the chip comes back
  like the u-blox does; held high instead of pulsed it would force full power
  and there would be no standby to come back from. Where the board doesn't wire
  it, this is a deliberate trade (chosen over no standby at all): real power
  saving, but **the only way back is a power cycle**. The task records that in a
  RAM flag; on re-enable it doesn't fumble the serial — it publishes
  `gps.state = power-cycle to wake`. A real reboot clears the flag (fresh
  power = fresh chip) and the next enable autobauds normally. The L76K's other
  backup variants also need the FORCE pin to wake.

> Caveat: the L76K deep-backup command relies on the chip accepting
> `$PMTK225,4` (Meshtastic drives L76K backup the same way). If a unit ignores
> PMTK entirely, the command is a silent no-op — the chip keeps running and the
> "power-cycle to wake" status is misleading for that unit. The u-blox path is
> unambiguous.

## CLI

| Command | Effect |
|---|---|
| `gps` | print status (state, model, baud, interval, position, fix, sats, DOP, UTC, plus PPS / supply / assist where those exist) |
| `gps on` / `gps off` | set `s.gps.enable` |

## Settings

The straddle contributes a **GPS** section to the System settings page
(declarative, from `straddle.yaml`): `Enable` (→ `s.gps.enable`),
`Interval (s)` slider (→ `s.gps.interval`, 0–10, where 0 = continuous and 1–10
= PSMCT period), and a readout of `Status` (→ `gps.state`, where the
"power-cycle to wake" and "parked (still)" messages appear) and `Model`
(→ `gps.model`).

Two rows exist only in builds that can honour them, gated at generation time so
the key is absent from storage rather than present and inert:

| Row | Gate | Key |
|---|---|---|
| `IMU assisted` + `Quiet time (min)` | `CONFIG_STRADDLE_IMU` | `s.gps.imu_assist`, `s.gps.quiet_min` |
| `Unpower when off` | `CONFIG_GPS_POWER_KEEPS_BACKUP` | `s.gps.power_off` |

The assist rows gate on the imu straddle being **staged**, not on the sensor
answering. The accelerometer is soldered to the boards that have one, so
`imu.present` describes a fault rather than a variant, and hiding the control
when the part is broken would take the evidence off the screen with it — the
fault belongs in `imu.state`, which reads "not present".

## Task shape

One FreeRTOS task, core 0, prio 1, 6 KB PSRAM stack, `itsPoll` as the single
wait point (config changes + a ≤1 s drain backstop while running). A once-a-
minute heartbeat refreshes the `rtc.present` cache and reconciles
`sys.time.ext` ownership whether or not the receiver is up.

## Scope & possible extensions

NMEA-only by choice. The richer per-fix fields the MIA-M10Q can give
(`hAcc`/`vAcc` accuracy estimates, velocity vector) need UBX `NAV-PVT` parsing —
M10-only, a future branch. Other deferred items, each a separate subsystem:
**AGPS** (u-blox AssistNow Online/Autonomous for faster TTFF), **PPS input**
(for boards that route it — would replace the static pipeline-lag estimate),
and **WiFi-positioning** (BSSID scan → a geolocation API for a coarse fix or an
AGPS seed; the receiver itself can't ingest BSSIDs).
