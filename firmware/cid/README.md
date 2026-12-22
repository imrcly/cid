# CID firmware

Firmware for the CID cave-survey instrument (nRF52840 laser rangefinder + dual
magnetometer + IMU clinometer). One firmware image with a runtime **FIELD / TEST**
mode switch; every module builds on `src/board.h` and `src/errors.h`. The
application (`src/main.cpp`) wires the drivers, the shot pipeline, the display and
the SAP6 BLE link into the survey flow and the power-on self-test.

## Locked decisions

- **Platform — Adafruit nRF52 Arduino core on PlatformIO.** `platform = nordicnrf52`,
  `framework = arduino`, custom board **`cid_mainboard`** (Raytac MDBT50Q-P1MV2 /
  nRF52840), SoftDevice **S140 6.1.1**. Chosen to match the UF2-bootloader +
  BLE-OTA-DFU plan. USB CDC (`Serial`) is on by default (`USE_TINYUSB`, set in
  the platform builder `.../frameworks/arduino/adafruit.py:221-229`).
- **One image, runtime mode switch.** `mode::Mode { FIELD, TEST }` (`src/mode.h`).
  FIELD = survey UI; TEST = raw sensor streams / console. No reflash in a cave.
  The instrument always **boots FIELD** (field-safe — never come up mid-cave stuck
  in TEST), so the mode is deliberately *not* persisted; the display **units** are,
  via a `storage::saveBlob("units")` blob loaded in `setup()`.
- **Display — Adafruit_ST7789 + GFX → Waveshare 2inch ST7789V 240×320 colour panel
  (portrait), hardware SPI.** Declared in `lib_deps`; driven by `src/ui/display.cpp` (colour shot /
  messages / status / checklist screens, full re-init on every rail re-power).
  Hardware SPI on **NRF_SPIM3** (SCK P0.24, MOSI P0.23, DC P0.21). CS is tied at the panel (`cs=-1`); **RST is
  firmware-driven on P0.19** (`rst=-1` in the driver — `on()` pulses a fast
  datasheet-timed hardware reset each re-power, and holds RST low while the rail
  is gated so the panel can't back-power). Backlight P0.22, rail gate **DISP_EN**
  P1.00. SPIM3 is the dedicated 32 MHz instance and shares
  no base address with the TWIM I²C buses.
- **Board.** One build, `cid_mainboard`, for the main board marked "CID MAIN v1".
- **LFCLK — internal RC (`USE_LFRC`).** The board has **no 32.768 kHz crystal**, so
  the low-frequency clock must come from the internal RC oscillator.
  `variants/cid_mainboard/variant.h` defines `USE_LFRC`, which is the single
  switch consumed by both clock paths:
  - non-SoftDevice: `cores/nRF5/wiring.c:46-56` → `NRF_CLOCK->LFCLKSRC = RC`,
    then `TASKS_LFCLKSTART` (runs in `init()`, before `setup()`).
  - SoftDevice: `libraries/Bluefruit52Lib/src/bluefruit.cpp:302-310` →
    `nrf_clock_lf_cfg_t{ .source = NRF_CLOCK_LF_SRC_RC, .rc_ctiv = 16,
    .rc_temp_ctiv = 2 }` (Nordic-recommended RC calibration).
  - If neither `USE_LFRC`/`USE_LFXO` is defined the core `#error`s (wiring.c:53,
    bluefruit.cpp:312). A stock external-crystal (`USE_LFXO`) config hangs at
    boot on this hardware. (Using RC also frees P0.00/P0.01 — the XL1/XL2 pins —
    for GPIO; the board uses **P0.00 = BUZZER** since the routing remap.)
- **Regulator — LDO, DC/DC OFF.** No LC filter is fitted; enabling `DCDCEN`
  inhibits operation including SWD (firmware-pins.md). The Adafruit core **never
  enables DC/DC**: the only code that touches the POWER peripheral is USB init,
  `libraries/Adafruit_TinyUSB_Arduino/src/arduino/ports/nrf/Adafruit_TinyUSB_nrf.cpp:125`
  — `nrfx_power_config_t pwr_cfg = {0}` (so `dcdcen = 0`) passed to
  `nrfx_power_init`, which writes `DCDCEN` from that field
  (`.../nrfx/drivers/src/nrfx_power.c:113`). There is **no** `sd_power_dcdc_mode_set`
  or `DCDCEN = 1` anywhere in the core or Bluefruit. As belt-and-suspenders,
  `variant.cpp initVariant()` also asserts `NRF_POWER->DCDCEN = 0` / `DCDCEN0 = 0`
  at the earliest point. Direct register writes are ignored once a SoftDevice is
  enabled, so `Sap6Link::begin()` re-asserts LDO through the SoftDevice with
  `sd_power_dcdc_mode_set(NRF_POWER_DCDC_DISABLE)` (`sap6_link.cpp:288`).

## Layout

```
firmware/cid/
  platformio.ini              one env: cid_mainboard (XIAO proto env deferred)
  boards/cid_mainboard.json   custom board: S140, LDO, MDBT50Q, USB CDC
  variants/cid_mainboard/
    variant.h                 USE_LFRC, pin counts, 2× Wire, Serial1, SPI (ST7789 display)
    variant.cpp               identity pin map + initVariant() (LDO assert, LED)
  src/board.h                 every net from firmware-pins.md (single source of truth)
  src/errors.{h,cpp}          human-readable error/event ring (no error codes)
  src/mode.h                  FIELD/TEST runtime mode (boots FIELD; not persisted)
  src/power.{h,cpp}           VBAT gauge, CHG_STAT, low-battery warnings
  src/drivers/                mmc5983ma, asm330lhhx, m88b_laser, keypad, buzzer
  src/core/                   shot + heading (tilt-comp) + cal (on-device calibration)
                              + calhealth (|B|/|G|/dip drift monitor)
  src/storage/                storage (LittleFS blob store + boot_id) + shotlog (P4 log)
  src/selftest.{h,cpp}        survey-verify checklist (boot + on-demand + aimed)
  src/ui/display.{h,cpp}      ST7789 colour screens (shot / messages / status / checklist)
  src/ble/                    sap6_link (TopoDroid SAP6 link) + identity
  src/main.cpp                application: verify-at-boot → FIELD survey + CAL/Verify MENU + TEST
```

**Pin-map convention:** the Arduino pin number *equals* the raw nRF52840 GPIO
number (P0.xx → xx, P1.xx → 32 + xx). So every constant in `board.h` matches the
pin in `main-board/firmware-pins.md` by inspection, and `analogRead(PIN_VBAT_SENSE)`
(P0.04) resolves to AIN2 automatically (verified: `wiring_analog_nRF52.c:240-244`
switches on the nRF pin number). Drivers use `board.h` names only — no raw pin
numbers, and the I²C/UART pins are reached through `Wire` / `Wire1` / `Serial1`.

- `Wire`  = TWIM0 = **bus A** (SDA P0.01 / SCL P0.27): compass A 0x30, IMU (ASM330LHHX) 0x6A
- `Wire1` = TWIM1 = **bus B** (SDA P0.15 / SCL P0.13): compass B 0x30 (display moved to SPI)

## Build

```
cd firmware/cid
pio run -e cid_mainboard
```

First run downloads the platform + Adafruit core + toolchain (minutes). Verified
here with PlatformIO Core 6.1.19 / platform nordicnrf52 10.12.0 / core 1.7.0, full
clean build of the integrated application:

```
RAM:   18.2% (45312 / 248832 bytes)
Flash: 30.3% (247228 / 815104 bytes)
[SUCCESS]   (0 warnings, exit 0)
```

These are the fully-wired-application figures with the wave-3b modules linked in:
`main.cpp` now links Adafruit_GFX + ST7789, the Bluefruit/SoftDevice glue, the shot
pipeline and every driver, **plus the on-device calibration solver (with automatic
outlier rejection), the flash shot-log + blob store, the cal-health monitor, the
survey-verify self-test, the gyro tilt cross-check and the thermal-transient
watcher**. The S140 SoftDevice itself is flashed separately and is **not** counted
here.

**Windows long-path note:** the Adafruit core builds FreeRTOS into deep output
paths (`.pio/build/.../FrameworkArduino/freertos/Source/…`). On a very long
project path the assembler can fail with
`can't create …croutine.c.o: No such file or directory` (MAX_PATH). If that
happens, keep the checkout path short or relocate the build dir
(`PLATFORMIO_BUILD_DIR=C:/pio` or `build_dir` in `platformio.ini`). The
`firmware/cid` path builds cleanly as-is.

## Checks (no hardware)

```
py -3 firmware/cid/test/run_host_checks.py   # pure-math self-check vectors
py -3 firmware/cid/test/check_pins.py        # board.h + bootloader pins vs the live netlist
py -3 firmware/cid/test/render_screens.py    # shot + menu screens at 240x320 -> screens-240x320.png
```

`check_pins.py` exports the netlist with `kicad-cli` and reads `board.h` through the
PlatformIO `arm-none-eabi-gcc` preprocessor; `main.cpp` static_asserts tie the
variant's Wire/Wire1/Serial1/SPI/LED/A0 pins to `board.h`.

## Flash

- **First flash (blank module) — SWD.** The Raytac module's factory test code expects
  a 32 kHz crystal (MDBT50Q datasheet p.35), so it does not run on this board; flash
  over SWD first. With a Raspberry Pi Pico debugprobe (CMSIS-DAP) + OpenOCD/pyOCD
  (`firmware/bootloader/flash-bootloader.ps1 -EraseAll`), flash the **Adafruit UF2
  bootloader built for internal-RC LFCLK** plus the S140 SoftDevice. A stock LFXO
  bootloader hangs on this crystal-less board — the bootloader itself must be the RC
  variant.
- **Thereafter — UF2 drag-drop** (double-tap reset, or hold **ESC** while powering on
  → `CIDBOOT` mass-storage drive, copy the UF2) **or BLE OTA DFU** (hold **ESC + SHOT**
  at power-on).
- **Debug port (APPROTECT).** nRF52840 build codes Fxx and later close SWD after every
  reset unless `UICR.APPROTECT = HwDisabled` and firmware writes `APPROTECT.DISABLE`
  each boot (PS v1.11 §4.8.2). `initVariant()` programs an erased UICR word to
  HwDisabled and writes DISABLE on every boot, so SWD is open while the application
  runs (from the second boot on); a UICR word already set to Enabled is left alone.
- The app image is linked **above** the S140 region (`nrf52840_s140_v6.ld`); the
  bootloader + SoftDevice must be present because the application now starts BLE.
- **App-region budget.** The board JSON's `maximum_size = 815104` (0xC7000) is the
  app region between the end of the S140 v6.1.1 SoftDevice (0x27000) and the
  bootloader settings page (0xFF000), set conservatively to leave headroom below
  the bootloader.

## Build status / module map

**Waves 1–3b + wave B integrated; full application build green** (`pio run -e
cid_mainboard`, 0 warnings). Everything below is wired into `src/main.cpp`.

1. **Drivers** (on `board.h` + `errors.h`): MMC5983MA ×2 (I²C, SET/RESET),
   ASM330LHHX IMU, JRT M88B laser (binary protocol + power sequence), ST7789V colour
   display (SPI), keypad + buzzer + LED, power (VBAT gauge, CHG_STAT, display/laser gating).
2. **Shot pipeline + heading math:** still-gate, quiet-bus sequencing (display powered
   off during the averaged magnetic read), Welford averaging; tilt-compensated
   azimuth (DT0058) + gradiometer steel flag. Each magnetometer now runs through its
   **own** calibration (`cal::correctMagA` / `correctMagB`), so the steel flag
   compares two correctly-calibrated vectors. The capture window also integrates the
   IMU gyro and cross-checks it against the accel's gravity motion (DT0060's
   gyro-aided-tilt idea): tilt motion the gyro can't explain flags the shot
   (*"Tilt reading moved more than the motion sensor saw"*), and the die
   temperature is averaged per shot for the thermal log.
3. **BLE:** byte-exact TopoDroid **SAP6** link — advertise → notify shots → ACK /
   retransmit FIFO (join-spec P1–P3). Remote-command handlers (measure / laser /
   cal-start-stop) are forward-compat (stock TopoDroid sends none). OTA DFU rides
   the Adafruit bootloader.
4. **Storage (join-spec P4/P5):** each accepted shot's exact transmitted float32
   bytes + quality flags **+ die temperature** are appended to an on-flash log
   (37 B record v2) **before** the BLE frame is sent, keyed by `device_seq`, under
   this power cycle's strictly-increasing `boot_id`. The temp stays in the flash
   record + CSV only — the SAP6 BLE frame is byte-locked by the TopoDroid protocol.
   The blob store holds the calibration and the display-units setting.
5. **On-device calibration:** COMPLETE (ellipsoid hard/soft-iron + Heeb laser-bore
   solve, 14×4 shots, **automatic outlier rejection** — a group whose removal
   improves the fit ≥ 0.2° is dropped, max 3, and the verdict says so) and FAST
   per-subsystem (compass / tilt / laser) tune-ups, with a plain-English session
   UI. The solved affine lives in the cal hooks, so `core/heading.h`'s mount
   matrices stay identity.
6. **Cal-health monitor:** |B| / |G| / dip-angle drift, fed after every accepted
   shot; disambiguates cal drift from nearby metal via the dual-compass gradiometer.
7. **Survey-verify self-test:** a 12-line readiness checklist at boot and on demand
   (plain-English, verdict = worst severity), plus an aimed variant from the aim phase.
8. **Survey quality layer** (`src/core/survey.{h,cpp}`): live leg grouping on the shot
   stream — multi-shot agreement (running mean + count badge), fore/back closure
   detection + grading, and worst-shot warning carry-forward. RAM-only; resets on a
   mode switch, on entering calibration, and at power-up.
9. **LRUD cross-section** (`src/core/lrud.{h,cpp}`): groups a station's wall shots into
   Left / Right / Up / Down slots, auto-classifying each by geometry against the leg
   bearing (multiple values per direction for undercuts/ledges; off-perpendicular
   shots kept as splays; manual re-tag). RAM-only, resets with the leg layer.
10. **Application** (`src/main.cpp`): power-on self-test → survey-verify readiness
   screen; FIELD survey UI with a CAL / Verify / **LRUD** / **Power-off** MENU; TEST
   bench console with a **laser-dot toggle**. Every dormant self-check (12 of them)
   runs in TEST mode, and the SAP6 power-off command performs a real System-OFF.

**Remaining (professor / field):**

- **BLE log export** — the flash shot-log reader exists (`shotlog::Reader` /
  `shotlog::dumpCsv`, exposed in TEST); the over-BLE export path is not wired.
- **Battery critical (FAIL) in the self-test** — `power::poll()` already raises a
  FAULT sentence at 3.25 V, but the survey-verify battery line only WARNs; a FAIL
  there needs a critical-voltage constant exposed from `power.h`.
- **Bench tuning** — the pointer-hold auto-off, the shot-quality thresholds (incl.
  the gyro tilt cross-check's 1.5°), the laser-SQ gate, the leg-agreement endpoint
  radius (10 cm floor / 1.5 % scale), the fore-back closure bands, the **LRUD
  classification bands**, the cal auto-drop 0.2° improvement bar and the thermal
  thresholds (0.5 °C/min settling gate, 5 °C FAST-mag prompt) are all provisional
  pending bench and field numbers; the System-OFF **sleep current** and the laser
  rail's magnetic contribution (the TEST laser-dot check) are the remaining
  laser/power bench numbers.

Flash + bootloader bring-up is unchanged — see **Flash** above.

## Operation

The instrument **boots into FIELD** mode and, after the power-on self-test, runs the
**survey-verify** checklist and lands on its readiness screen (verdict on top, one
line per subsystem). Press any key to leave it for the **shot screen** — a large
colour DIST → AZ → INC readout on the 2.0″ 240×320 ST7789V panel, colour-coded by shot
health (green good / amber caution / red warning), over a status strip carrying BLE,
battery and the active **distance reference**. A USB-serial terminal at 115200 baud
shows the same log and, in TEST mode, the bench console.

### Keypad — FIELD mode

| Key | Action |
|---|---|
| **SHOT** (press) | 1st press: **aim** — laser rail + aiming dot on. 2nd press (short): **measure + capture** (laser range → hold-still gate → averaged dual-compass + accel read → azimuth / inclination / roll), **log to flash before transmit**, then queue the shot to TopoDroid. |
| **SHOT** (hold ~1.5 s while the dot is lit) | **Pointer hold** — latch the dot for sketching (no measurement); auto-off after 60 s. Hold again to restart the timer; a short press measures (ending the hold). |
| **ESC** | Cancel aiming / switch a held dot off. |
| **UP / DOWN** | Toggle distance units, feet ⇄ metres (persists across reboot). |
| **MENU** (short press) | Cycle the survey screens: **shot → messages → MENU → shot**. |
| **MENU** (short press, *while aiming*) | Run an **aimed device check** — the lit laser takes one measurement into the survey-verify report. |
| **MENU** (hold ~1.5 s) | Switch to **TEST** mode. |

The **MENU** screen is the actions launcher: **UP/DOWN** move the highlight, **SHOT**
selects, **ESC** / **MENU** returns to the shot screen. Its rows are *Full
calibration*, *Quick compass / tilt / laser tune-up*, *Distance reference*, *Verify
device*, *LRUD station*, *Power off*, and *Back to survey*.

**Pointer hold (sketching).** With the dot lit, holding **SHOT** ~1.5 s latches it so
a caver can keep the dot on a wall point while drawing the passage — the normal
shot/status screens stay usable, and the status strip counts down in plain English
("Laser dot: 45 s"). The dot switches itself off after 60 s unless re-armed: the
M88B's pointer-on current draw is unpublished (bounded worst-case ~300 mA against the
1800 mAh cell), so the timer stands guard until a bench measurement pins the real
number (`POINTER_HOLD_MS` in `main.cpp`). ESC, the timer, or any capture ends the hold
— a capture's magnetic quiet window always wins.

### Leg quality — multi-shot agreement and fore/back closure

Survey accuracy comes from the **protocol**, not single-shot precision: repeated
forward shots and front/back (fore/back) closure crush random error and catch
blunders, magnetic anomalies and clino zero-error. CID watches the shot stream and
tells you **now** — on the status strip and in the messages log — when a leg smells
wrong, while re-shooting still costs seconds. Nothing changes about the shots
themselves: every individual shot is still logged to flash and queued to TopoDroid
exactly as before. This layer only groups and grades on top, and it is **RAM-only**
(a live aid — the durable record is the shot log), so it resets on a mode switch, on
entering calibration, and at power-up.

- **Repeated shots (multi-shot agreement).** Consecutive shots that re-shoot the same
  leg are grouped by a **Cartesian endpoint gate**: each shot's endpoint
  (unit(az,inc) × dist) must land within max(10 cm, 1.5 % of the leg) of the group's
  mean endpoint. One physically-meaningful radius replaces the earlier az/inc/dist
  window triple — it scales with leg length (BCRA ±0.5° ≈ 0.87 %·d lateral) and is
  immune to the near-vertical azimuth singularity (az noise grows ~1/cos(inc) but
  its endpoint displacement shrinks by the same factor, so steep repeats no longer
  falsely split). The **running mean is what the shot screen shows**, with a count
  (`3 shots agree - mean shown.`). A shot that breaks an already-established leg is
  flagged (`Shot differs from the last 2 - check aim or re-shoot.`) and is **not**
  folded into the mean.
- **Fore/back closure.** When you shoot the leg back the other way, CID recognises the
  back-shot (bearing ~180° round, inclination negated, distance equal) and shows the
  closure error with the actual numbers and a grade — `Good leg - fore/back closes 0.3
  deg az, 0.1 deg inc.` or `Poor leg - fore/back off 1.8 deg az, 0.2 deg inc -
  re-shoot.`. The corrected (fore/back-averaged) values are shown; a poor leg is
  flagged, never discarded. The good/poor bands follow **BCRA Grade 6 (±0.5°)**
  against the device's ~0.1° repeatability. A shot that looks like a back-shot but
  whose **distance** disagrees is taken as a new leg pointing backward — but CID does
  **not** stay silent about it. That same shape could instead be a real back-shot whose
  distance was *blundered* (the very blunder the closure check exists to catch), so CID
  flags the mismatch (`Back-shot? distance off 0.4 m - check target or new leg.`) and
  keeps the safe **new-leg** default, letting you re-shoot or confirm rather than have a
  blundered back-shot silently misread as a fresh leg.
- **Quality carried forward.** If any shot a leg was built from tripped a quality flag
  (nearby steel, weak laser return, an unsteady read), the leg keeps showing that
  caution — a leg built from a flagged shot still says so.

All the tolerances and closure bands are named constants at the top of
`src/core/survey.cpp`, each marked provisional pending field tuning.

### LRUD — passage cross-section

At a survey station the passage **cross-section** is recorded by shooting the walls
in **Left → Right → Up → Down** order. Open **MENU → LRUD station** *after* you have
shot the leg — LRUD classifies each wall shot against that **leg bearing**; with no
live leg yet it says *"Shoot the survey leg first, then open the LRUD station."* and
sends you back. Each wall shot is a normal shot — same aim/measure, same quality
gating — and it still goes to the flash log and the TopoDroid queue **unchanged**;
LRUD only **groups and labels** it on top (RAM-only, like the leg layer, and it
resets on a mode switch / calibration / power-up).

- **SHOT** — aim, then measure a wall shot (two taps, as on the shot screen). The
  shot is **auto-classified** into L / R / U / D by its geometry relative to the leg:
  a near-horizontal shot ~90° to the **left** of the direction of travel is **Left**,
  ~90° to the **right** is **Right** (the ordinary "left / right of the way you're
  walking" sense); a near-vertical shot is **Up** (bore up) or **Down**. The screen
  shows the four slots filling in, e.g. `L 0.0/1.2 m` — **more than one value per
  direction** is normal (undercuts and ledges), so nothing is crammed into four fixed
  fields. Distances follow the current unit setting.
- **Off-perpendicular shots are kept as splays.** A shot that is not close to a wall
  direction — an oblique bearing, a mid-steep angle, or one fired down the passage —
  is **not** force-fit: it is filed as an unclassified **splay** and the screen says
  *"Not near perpendicular - kept as splay."*.
- **UP / DOWN — re-tag** the shot you just took, cycling its label
  **L → R → U → D → splay** (UP) or the reverse (DOWN) — for when auto-classify
  guessed wrong, or to place a splay by hand.
- A wall shot that tripped a quality flag (nearby steel, weak return, unsteady read)
  shows that caution on the LRUD screen, exactly like a normal shot.
- **ESC** — leave the station and return to the shot screen (the leg itself is
  untouched, so you can carry straight on to the next leg).

The classification bands (how far off perpendicular / level a shot may be and still
bin as L/R/U/D) are named constants at the top of `src/core/lrud.cpp`, each marked
provisional pending field tuning.

### Power off

**MENU → Power off** asks to confirm (**SHOT** = power off, **ESC** = cancel), then
puts the nRF52 into **System-OFF**, the deep sleep that draws the least current.
Everything is brought down in order first — laser rail, display, buzzer, BLE — so the
cluster is quiet on the way out. **Hold nothing — press SHOT to wake:** the **SHOT**
button is armed as the wake source (its internal pull-up, active-low), and waking is
a **full reboot into FIELD** (the field-safe boot — a mid-cave power-cycle always
resumes surveying). A TopoDroid master can trigger the same shutdown over BLE (the
SAP6 power-off command). *(Actual sleep current is a bench measurement — [BENCH].)*

### Calibration (from the FIELD MENU)

Calibration runs entirely on-device — no external reference, no computer. Every step
is a plain-English prompt with a progress bar; **ESC** asks to confirm, then cancels.
On the result screen: **SHOT** = accept + save, **ESC** = discard, and for a full
calibration **DOWN** = re-measure the shots it flagged as worst.

- **Full calibration** — 14 target directions × 4 rolls = **56 aimed shots**. For each
  group the prompt names a direction; aim the lit dot at *one fixed target* and press
  **SHOT** for each of four rolls (normal / quarter / upside-down / three-quarter),
  keeping the same target. The device solves the ellipsoid + laser-bore alignment
  (~0.2 s), then **auto-rejects outliers** (BRIC4/5-style: if re-solving without the
  worst 4-shot group improves the residual ≥ 0.2°, the group is dropped — at most 3,
  disclosed in the verdict: *"Left out group 7 - its shots looked off."*), reports a
  grade + typical error, and can flag up to three kept shots to redo. Starting a full
  calibration while the device is still warming up or cooling (> ~0.5 °C/min on the
  IMU die) raises a settling warning first — a temperature transient baked into the
  56 shots becomes calibration drift. The laser bore itself becomes the reference
  frame — no jig, no known bearings.
- **Quick compass tune-up** (FAST) — wave the instrument in a slow figure-8, rolling
  as you go, until the bar fills (~30–56 samples auto-collected at ~7 Hz); refreshes
  the hard-iron offset only. **SHOT** finishes early once there is enough. Needs a
  full calibration first. CID **asks for this on its own** when the IMU die has
  moved more than ~5 °C from the temperature the offsets were fitted at (stored in
  the cal blob) — the entrance-survey scenario: a device calibrated at car
  temperature drifts its offsets as it acclimates to the cave, and the offsets are
  exactly what FAST-mag refits. Cal-health's |B|/|G|/dip monitor stays the backstop.
- **Quick tilt tune-up** (FAST) — lay it flat (screen up), **SHOT**; flip it fully
  upside down, **SHOT**. Two-point accelerometer-offset refresh.
- **Quick laser tune-up** (FAST) — set the known reference distance with **UP/DOWN**,
  aim at that target, **SHOT**. Stores a CID-side distance offset (the module itself
  is never written); accepts only within ±100 mm.

### Distance reference

The **distance reference** is the physical datum every leg length is measured *from*,
layered on top of that laser offset. **MENU → Distance reference** edits it:

- **Flat back** (default) — the instrument's flat back rests on the station; the
  stored laser offset already trims the aperture-to-back gap, so the reported leg is
  the true station-to-target distance.
- **Spike** — a rigid spike of known length reaches a recessed station, so its length
  is **added to every reported leg**. **SHOT** toggles flat-back ⇄ spike; **UP/DOWN**
  nudge the spike length in 1 cm steps (0.02–1.00 m). The choice persists (its own
  `"distref"` blob) and applies to the leg screen, the flash log and the TopoDroid
  queue alike — the correction is added to `shot::ShotResult.dist_m` at the reporting
  sites (`captureAndPublish` / `captureWallShot`), never on the calibration path.

A wrong reference is a **constant per-leg error**, so CID makes it loud: the shot
screen's status strip shows the active datum (amber when a spike is fitted), and the
survey-verify checklist calls it out (a fitted spike is a **WARN** line — *"is the
spike fitted?"*).

### Survey verify

The **survey-verify** self-test runs the whole checklist over every subsystem
(storage, both compasses + their agreement, tilt, calibration, distance reference,
cal-health, laser, battery, Bluetooth, display) and shows a readiness screen — verdict first, then a
plain sentence per check. It runs **at boot**, on demand from **MENU → Verify device**
(no laser shot), and as an **aimed** variant by tapping **MENU while aiming** (one
real laser measurement to the aimed target). Cal-health also speaks up on its own
after a shot if |B| / |G| / dip consistency drifts — telling cal drift apart from
nearby metal via the two independently-calibrated compasses.

### Keypad — TEST mode

| Key | Action |
|---|---|
| **SHOT** | Fire one laser range; print distance + signal quality (SQ — *lower = stronger*) over USB. |
| **UP** | Run the storage **smoke test** (real-flash blob + record round-trip). |
| **DOWN** | Dump the **shot-log as CSV** over USB. |
| **MENU** | Toggle the **laser aiming dot** on/off — the bench laser-field check: watch the live compass columns shift with the dot lit vs dark. |
| **ESC** | Return to **FIELD** mode (the laser rail is switched fully off on the way out). |

### TEST-mode console (USB serial, 115200)

On entry, TEST mode **runs every dormant self-check** (12 of them) — magnetometer &
IMU conversions, the laser frame parser, the SAP6 protocol, the shot math
(DT0058 / Welford), the survey quality logic, the **LRUD classification**, the
UI/keypad/power logic, the shot-log records, the calibration math, the cal-health
logic and the survey-self-test aggregation — printing each as a
plain sentence over USB and a pass/fail summary on the display. It then streams a live
bench console at ~2 Hz: labeled columns of compass A/B (µT), accelerometer (g) and
battery (V). Single-char USB commands are also accepted: **`l`** laser range, **`s`**
storage smoke test, **`d`** dump shot-log CSV, **`p`** toggle the laser aiming dot,
**`r`** dump the last full-calibration's per-shot residuals as CSV (all 56, with
auto-dropped shots marked — the bench data behind the residual-structure evaluation),
**`?`** help. The SAP6 BLE link stays live throughout — and toggling the dot
(**`p`** or **MENU**) while watching the compass columns is the bench measurement of
the laser rail's magnetic contribution at the sensor cluster.

### Persistence

Written to the LittleFS store on internal flash (`src/storage`, region 0xED000 + 28 KB):
- **Calibration** (`"cal"` blob, v2) — the solved affine + laser offset **+ the die
  temperature the offsets were fitted at** (drives the FAST-mag temperature prompt),
  CRC-checked; loaded at boot and installed into the heading hooks. (v1 blobs are
  not read — pre-production, no fielded device holds one.)
- **Display units** (`"units"` blob) — feet/metres, saved on every toggle.
- **Distance reference** (`"distref"` blob) — flat back vs spike + the spike length,
  saved on every change (kept out of the CRC-guarded `"cal"` blob, like the units).
- **Shot log** (`/shots/<boot_id>`) — every captured shot's exact transmitted float32
  bytes + flags + die temperature (37 B record v2), written **before** the BLE frame
  is sent (join-spec P4). The temperature never rides the BLE frame — SAP6 is
  byte-locked by the TopoDroid protocol.

The **operating mode is not persisted** — the instrument always boots FIELD, the
field-safe default (a battery pull mid-cave must resume surveying, never come up in
TEST).

## Open issues

- **The ST7789 must be fully re-initialized on every display re-power.** `PIN_DISP_EN`
  (active-LOW, P1.00) gates the panel rail off during the
  averaged magnetic read to kill the module's switching field. The bus-B pull-ups
  (R20–R23) live on the always-on +3V3, and the display has moved off bus B onto SPI,
  so **compass B stays readable with the display off** — but the ST7789 loses its
  state, so `src/ui/display.cpp on()` pulses a fast datasheet-timed hardware reset on
  `PIN_DISP_RST` (P0.19, held low while the rail is off) and then runs the full
  `init()` (SWRESET + SLPOUT, ~200 ms) each time the rail is re-gated on, which is
  the per-shot re-power cost.
- **Flash persistence is wired** — calibration, display units, and the per-shot log
  all live in the LittleFS store. The operating mode stays RAM-only *by design*:
  booting FIELD after a battery pull is the field-safe default (see
  *Operation → Persistence*).
- **XIAO prototype env deferred.** Only the main-board envs exist; the Seeed XIAO
  nRF52840 bring-up env will be added later.
- **SPI drives the ST7789 display** (NRF_SPIM3: SCK P0.24, MOSI P0.23, DC P0.21;
  the variant parks MISO on NC P0.16 — the panel is write-only). SPIM3 is the
  dedicated 32 MHz instance and shares no base address with TWIM0/TWIM1, so it never
  contends with the compass buses. The SPI clock (32 MHz primary, 16 MHz fallback) is
  a bench-tune for flex-cable signal integrity — see the BENCH cards.
