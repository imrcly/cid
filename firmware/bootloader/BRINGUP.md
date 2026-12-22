# CID board bring-up — first power & first flash

Board-arrival-day checklist, written for the bench. Work top to bottom; every step
has an **If this fails** line. The nRF ships **blank** (no UF2 drive), so the first
flash is over **SWD** with a Raspberry Pi Pico debugprobe; everything after is
USB-C UF2 / BLE OTA.

**You need:** the assembled CID board · a charged LiPo (BT1) or the M11 USB-C charge
lead · a Raspberry Pi Pico flashed with **debugprobe** (CMSIS-DAP) + 3 jumper wires ·
a PC with this repo, **PlatformIO**, and **OpenOCD or pyOCD** · a multimeter · a
serial terminal (115200).

> **Keep the nRF DC/DC OFF the whole time.** It's firmware-enforced (LDO mode), but
> never mod an inductor onto REG0 / enable `DCDCEN` — with no LC filter fitted it can
> kill SWD access (schematic-spec.md). The board **self-powers at 3.3 V**; the Pico
> must **not** power it.

---

## ① Before first power — visual + rail checks

1. **Visual:** no solder bridges on the fine-pitch parts — MDBT50Q module, BQ24075
   (VQFN-16), ADP151 / AP2112K LDOs, ASM330LHHX (U3), the two MMC5983MAs. Connectors
   J1–J5 and BT1 seated, correct polarity.
2. **Power up** from the LiPo (BT1) **or** USB (M11 lead). Nothing should get warm.
3. **Measure the rails** (meter black on GND at TP3 or any J-shell GND):

   | Rail | Where | Expected | Notes |
   |---|---|---|---|
   | **+SYS** | BQ24075 OUT | **3.4 – 4.4 V** | tracks the cell / USB |
   | **+3V3** | ADP151 out (MCU/mags/IMU/display) | **≈ 3.30 V** (3.24–3.37) | main logic rail |
   | **+3V3_LASER** | AP2112K out (J3 pin 4) | **0 V at rest** | gated OFF by R7 until firmware drives `LASER_EN`; a laser POST briefly powers it during boot |

**If this fails:** +3V3 low/absent → check the cell is **> 3.4 V** (ADP151 drops out
near VBAT 3.4 V), LDO orientation, USB present. +SYS absent → BQ24075 orientation / CE
not floating (CE must be tied or driven). +3V3_LASER already high at rest → `LASER_EN`
stuck (R7 pulldown missing / short).

## ② Wire the Pico debugprobe (SWD)

Pico running **debugprobe** firmware. Wire **3 lines only** to the CID SWD header
**J2** (1×5, 1.27 mm: VTref · SWDIO · SWDCLK · RESET · GND):

| Pico | → | CID J2 |
|---|---|---|
| **GP2** | → | **SWCLK** |
| **GP3** | → | **SWDIO** |
| **GND** | → | **GND** |

Do **not** wire the Pico to **VTref** or any board rail. VTref is the target's 3.3 V
*sense output* for level-shifting debuggers, **not a power input**; the CID self-powers.
Keep the CID powered from BT1/USB while flashing.

**If this fails:** probe not found later → confirm the Pico enumerates as *CMSIS-DAP* /
*Picoprobe*, GP2/GP3 not swapped, common ground solid, and the target is actually
powered (measure +3V3).

## ③ Flash the bootloader (SWD)

From `firmware/bootloader/`, first flash of a **blank** module (mass-erase clears the
nRF52840 **APPROTECT** that blocks SWD):

```powershell
# Windows
.\flash-bootloader.ps1 -EraseAll
```
```sh
# macOS / Linux / Git-Bash
./flash-bootloader.sh --erase-all
```

The script auto-detects **OpenOCD** (`interface/cmsis-dap.cfg` + `target/nrf52.cfg`)
or **pyOCD** (`-t nrf52840`). Expected output (OpenOCD path):

```
Bootloader image : ...\build\cid_mainboard_bootloader-0.11.0_s140_6.1.1.hex
Flash tool       : OpenOCD (...)
  ** MASS ERASE REQUESTED ... **         (type ERASE to confirm)
Mass-erasing (OpenOCD nrf5 mass_erase)...
Programming + verify + reset...
** Programming Finished **
** Verified OK **
Done. Unplug the Pico, then power-cycle the CID board.
```

**If this fails:** *"Neither OpenOCD nor pyOCD…"* → install one (`pip install pyocd`,
or OpenOCD). *SWD init / "could not halt"* → almost always APPROTECT: make sure you
used `-EraseAll`; else check wiring, drop the clock (`-Speed 400`), confirm the target
is powered. *No hex in `build/`* → it isn't built yet (see `README.md` → Build status);
pass `-HexFile <path>`.

## ④ Verify the UF2 volume over USB-C

Plug the USB-C (M11) lead into a PC. A mass-storage drive **`CIDBOOT`** should mount,
containing `INFO_UF2.TXT`, `INDEX.HTM`, `CURRENT.UF2`. Open `INFO_UF2.TXT` — it should
name the CID board and `SoftDevice: S140 6.1.1`.

**If this fails:** no drive → **double-tap RESET** (J2 RESET), or **hold ESC while
powering on**, to force the bootloader. Still nothing → the cable is charge-only, or
USB **D+/D−** aren't landing (J1 is now the M11 pigtail's 6-pin JST-SH: 1 VBUS ·
2 CC1 · 3 CC2 · 4 D− · 5 D+ · 6 GND, CC1/CC2 each a 5.1 kΩ Rd → GND board-side). A
blank drive but present → bootloader is up; proceed.

## ⑤ Flash the application

Build the app:
```sh
cd firmware/cid
pio run -e cid_mainboard        # main board v1 (silkscreen "CID MAIN v1")
# -> .pio/build/cid_mainboard/firmware.hex   (app, linked above S140 at 0x26000)
#    .pio/build/cid_mainboard/firmware.zip   (adafruit-nrfutil DFU package)
```

Then flash it, either way:

- **Auto (recommended):** `pio run -e cid_mainboard -t upload` — PlatformIO does the
  **1200 bps-touch** to reset the running app into DFU, then flashes over the CDC port
  via adafruit-nrfutil. (On the very first app flash there's no app to touch-reset yet,
  so enter the bootloader first — step ④ — then upload.)
- **Manual UF2 drag-drop:** convert the hex to UF2 and drop it on `CIDBOOT`:
  ```sh
  python ~/.platformio/packages/framework-arduinoadafruitnrf52/tools/uf2conv/uf2conv.py \
      .pio/build/cid_mainboard/firmware.hex -c -f 0xADA52840 -o firmware.uf2
  # copy firmware.uf2 onto the CIDBOOT drive
  ```
  The drive dismounts and the board reboots into the app.

**If this fails:** upload can't find the port → the board must be showing `CIDBOOT`
(or the app's CDC port) first; re-enter the bootloader (step ④). Build error
`can't create …croutine.c.o` → Windows MAX_PATH; set `PLATFORMIO_BUILD_DIR=C:/pio`
(README.md → Windows long-path note).

## ⑥ First boot — expected display + CDC output

Open a 115200 terminal on the CID CDC port and power-cycle. Expected CDC banner:

```
==============================================
 CID cave-survey instrument
 nRF52840 / Raytac MDBT50Q-P1MV2
 Integrated firmware  (FIELD / TEST modes)
 LFCLK: internal RC     Regulator: LDO
==============================================
```

Then power-on self-test INFO lines, roughly:
`Log storage ready - survey session 1.` · `Compass A (MMC5983MA, bus A) online.` ·
`Compass B (MMC5983MA, bus B) online.` · `Motion sensor (ASM330LHHX, bus A) online.` ·
a laser POST line · the display readiness line (`Display ready (ST7789V, 240x320
SPI).` — SPI has no bus address to probe; `ui::addressStatus()`) ·
`No stored calibration - azimuths are raw until you calibrate.` · then
`Boot complete. MENU cycles survey/messages/menu; hold MENU ~1.5 s = TEST mode.`

The **display** then shows the **survey-verify readiness screen**: a verdict on top, one
plain line per subsystem. On a **fresh, uncalibrated** board the verdict is
**"Usable with warnings - read the list"** — because *Calibration* reports
**"Not calibrated - azimuths will be raw sensor readings."** (a WARN). **This is
expected, not a fault.** Everything else should read OK:

`Log storage OK` · `Compass A OK (field NN.N uT)` · `Compass B OK (field NN.N uT)` ·
`Compasses agree - no metal nearby.` · `Tilt sensor OK (1.0xx g).` ·
`Not calibrated …` (WARN) · a cal-health "still collecting" note ·
`Laser OK.` · `Battery X.X V (NN%).` · a Bluetooth `advertising` line ·
`Display ready (ST7789V, 240x320 SPI).`

Press any key to leave the readiness screen for the shot screen.

**If this fails:** a subsystem line reading FAIL names the culprit and the fix
("… did not respond - check its I2C wiring", "Laser did not respond - check its
connector and the battery", etc.). Blank display but CDC fine → step ⑧ (display
bullet / J5 harness). No CDC at all → the app didn't flash (redo ⑤) or the
terminal is on the wrong port.

## ⑦ TEST mode — 12 self-checks + bench console

Hold **MENU ~1.5 s**. The CDC prints:

```
========== TEST MODE : self-checks ==========
Magnetometer conversions self-check passed.
IMU conversions self-check passed.
Laser frame parser self-check passed.
SAP6 protocol self-check passed.
Shot math (DT0058/Welford) self-check passed.
Survey quality logic self-check passed.
LRUD classification self-check passed.
UI / keypad / power logic self-check passed.
Shot-log records self-check passed.
Calibration math self-check passed.
Cal-health logic self-check passed.
Survey self-test logic self-check passed.
Self-test: 12 of 12 checks passed.
```

Then a ~2 Hz bench console:
`A[uT] .. .. ..  | B[uT] .. .. ..  | acc[g] .. .. ..  | Vbat X.XX V`

TEST keys: **SHOT** = one laser range (`… m  SQ=…  (SQ: lower = stronger return)`) ·
**UP** = storage smoke test · **DOWN** = dump shot-log CSV · **MENU** = toggle the laser
aiming dot (watch its field contribution on the live compass columns) · **ESC** = back
to FIELD. USB single-chars `l` / `s` / `d` / `p` / `?` do the same (`p` = laser dot).
Sanity: compass |B| ≈ 25–65 µT, |accel| ≈ 1 g, `Vbat` matches your meter.

**If this fails:** a self-check that says **FAILED** is a firmware regression (a good
build is **12 of 12**) — reflash / rebuild. A *live* value wrong (one compass reads
`read-fail`, accel off) is sensor/bus wiring, not logic — check that bus (A = SDA
P0.01 / SCL P0.27, B = SDA P0.15 / SCL P0.13).

## ⑧ Known gotchas (expected behaviour — don't chase these)

- **SWD closes after the bootloader flash on a build-code-F chip** — nRF52840 build
  codes Fxx and later re-protect the debug port on every reset (PS v1.11 §4.8.2). The
  bootloader never reopens it; the application does in `initVariant()` (it programs
  `UICR.APPROTECT = HwDisabled` on its first boot, so SWD is open from its second boot
  on). Until then, "could not halt" after a reset is expected: use `-EraseAll` again, or
  load the app over UF2 first.
- **DC/DC stays OFF** — enforced in `variants/cid_mainboard/variant.cpp initVariant()`
  and re-asserted through the SoftDevice (`sd_power_dcdc_mode_set(DISABLE)`). Do **not**
  enable `DCDCEN`; on this LC-less board it can disable SWD.
- **No display address probe (SPI is write-only)** — the firmware reports
  `Display ready (ST7789V, 240x320 SPI).` once `tft.init()` has run
  (`ui::addressStatus()`); SPI has no bus address and no read-back path (MISO
  unused), so a dead panel can't be detected in firmware. A blank panel with a
  healthy CDC (ready line still printed) → check the J5 harness/soldering, not
  the code.
- **Laser POST then OFF** — `m88b::begin()` powers the module up for a proof-of-life,
  then powers it **down** (idle = rail OFF by design). A dark laser after boot is
  **correct**; it lights on the first SHOT aim.
- **USB blocks shots** — with USB plugged, its input current (charging or not) biases
  the compass, so shots and calibration samples are refused and self-test says
  *"…unplug USB before taking shots."* **Unplug to survey.**
- **LFCLK = internal RC** (no 32 kHz crystal) — bootloader and app both use RC. If a
  stock **LFXO** bootloader/app is ever flashed by mistake, it **hangs at boot**.
- **First app upload has nothing to touch-reset** — enter the bootloader (step ④) before
  the very first `-t upload`.
- **Shot-log and calibration data are v2 formats, with no v1 reader** — shot-log
  records are a fixed 37 B with a trailing `temp_centi_c` (i16, hundredths of °C;
  `storage/shotlog.h`), and the calibration blob is 176 B with a `cal_temp_c` field
  (`core/cal.h`). Any PC-side parser (CSV importer, log/blob reader) must target v2
  — there is deliberately no v1 migration path. A pre-v2 dev unit's stored
  calibration reads back as **"Not calibrated"** the first time it boots v2
  firmware (the version byte no longer matches); that's expected, not a fault —
  just run one recalibration.
