# CID bootloader — RC-LFCLK UF2 (Adafruit nRF52 bootloader)

The first-flash bootloader for the CID main board (nRF52840 / Raytac
MDBT50Q-P1MV2). It is the **stock Adafruit nRF52 UF2 bootloader** built with a
CID **board config** — plus the S140 6.1.1 SoftDevice merged in. Once this is on
the chip, every later update is USB‑C UF2 drag‑drop or BLE OTA DFU; no SWD.

- **Upstream:** https://github.com/adafruit/Adafruit_nRF52_Bootloader
- **Pinned source:** tag **`0.11.0`**, commit
  **`c67f0bcf0fa8e841426335b1bbde91cda6ca1f50`**
- **SoftDevice:** **S140 6.1.1** (the Makefile default for nRF52840 — matches the
  application, which links against `nrf52840_s140_v6.ld`, app region above the SD).

## Why "RC‑LFCLK", and why the board config needs no clock define

The CID board has **no 32.768 kHz crystal** — the XL1/XL2 pins (P0.00/P0.01) are
repurposed (P0.00 = buzzer, P0.01 = `I2C_A_SDA`). A bootloader/SoftDevice that waits on an
external low‑frequency crystal (LFXO) **hangs at boot** on this hardware.

The important finding: **the Adafruit bootloader already uses the internal RC
oscillator for the LF clock on every board — it is not board‑selectable, so there
is nothing to switch on and no way to get it wrong in the board config.** Verified
in the pinned source, both clock paths:

- **Non‑SoftDevice path** — `src/boards/boards.c`, `board_init()`:
  ```c
  // Use Internal OSC to compatible with all boards
  NRF_CLOCK->LFCLKSRC = CLOCK_LFCLKSRC_SRC_RC;   // boards.c:76
  NRF_CLOCK->TASKS_LFCLKSTART = 1UL;             // boards.c:77
  ```
- **SoftDevice path** — `src/main.c`, `ble_stack_init()`:
  ```c
  // Enable Softdevice, Use Internal OSC to compatible with all boards  // main.c:363
  nrf_clock_lf_cfg_t clock_cfg = {
      .source       = NRF_CLOCK_LF_SRC_RC,       // main.c:365
      .rc_ctiv      = 16,
      .rc_temp_ctiv = 2,
      .accuracy     = NRF_CLOCK_LF_ACCURACY_250_PPM
  };
  ```

There is **no `Xtal` / `LFXO` LF‑clock selection anywhere in `src/`** (grep‑verified
across the whole source tree at the pinned commit). So the "RC‑LFCLK bootloader"
this board needs *is* the stock bootloader — you just build it for a CID board
config. The RC calibration params (`rc_ctiv = 16`, `rc_temp_ctiv = 2`) are the same
values the CID **application** uses in `Bluefruit52Lib/bluefruit.cpp`, so bootloader
and app agree on the LF clock. (This mirrors the app‑side `USE_LFRC` rationale in
`firmware/cid/variants/cid_mainboard/variant.h`.)

## Board config files (`board/cid_mainboard/`)

Drop‑in for the upstream tree at `src/boards/cid_mainboard/`. Modelled on
`raytac_mdbt50q_rx` (same MDBT50Q‑P1MV2 module), adapted to the CID pin map
(`main-board/firmware-pins.md` / `firmware/cid/src/board.h`):

| File | Purpose |
|---|---|
| `board.h` | LED pin/polarity, DFU buttons, USB IDs, UF2 strings |
| `board.mk` | `MCU_SUB_VARIANT = nrf52840` (Make build) |
| `board.cmake` | `set(MCU_VARIANT nrf52840)` (CMake build) |
| `pinconfig.c` | UF2 CF2 bootloader‑config block (nRF52840 flash/RAM/family + VID/PID) |

What differs from the raytac reference, and why:

- **LED — P0.20, active‑HIGH** (`LED_STATE_ON 1`). CID's status LED D3 is driven
  HIGH‑to‑light (R11 2 k series, R13 100 k off‑at‑reset). The raytac board sinks
  its LED (`LED_STATE_ON 0`); CID sources it, so the polarity is flipped.
- **DFU buttons mapped to the CID keypad** (active‑LOW → `BUTTON_PULL = PULLUP`) —
  see next section.
- **Identity strings** — `Optical Dynamics` / `CID`, UF2 volume `CIDBOOT`, product
  `CID Cave Survey Instrument`.
- **USB VID/PID `0x239A:0x010B`** — mirrors the app board JSON
  (`firmware/cid/boards/cid_mainboard.json`, which already lists `0x010B`). The app
  CDC is `0x810B`; the bootloader is the same PID with the `0x8000` bit cleared —
  the standard Adafruit bootloader↔app pairing. A vendor‑owned VID/PID is a later
  cosmetic change (like the SAP6 device‑name flip), not a functional one.

### DFU entry & button mapping (the documented choice)

DFU entry decision in `src/main.c` (≈ lines 258–282):

- **Double‑tap RESET** (`DFU_DBL_RESET_MAGIC` + reset‑pin reason) — the primary,
  pin‑independent path.
- **USB 1200 bps‑touch auto‑reset** — the app sets a GPREGRET magic and resets into
  DFU; this is how `adafruit-nrfutil` / UF2 uploaders enter DFU with no button
  (`use_1200bps_touch` is set in the app board JSON).
- **`BUTTON_DFU` held at power‑on** → forces **USB UF2 + CDC** DFU.
  `dfu_start = dfu_start || button_pressed(BUTTON_DFU);` — note this does **not**
  require a reset‑pin reason, so it also fires on a battery/power‑cycle. That makes
  it the reliable no‑PC, no‑reset‑button recovery path for a sealed instrument.
- **`BUTTON_DFU` + `BUTTON_DFU_OTA` held together** → forces **BLE OTA** DFU
  (`_ota_dfu = ... || (button_pressed(BUTTON_DFU) && button_pressed(BUTTON_DFU_OTA))`).

Mapping (both buttons are optional `#ifdef`s; we define both to give a bench and a
wireless recovery path):

| Bootloader button | CID key | Pin | Gesture → mode |
|---|---|---|---|
| `BUTTON_DFU` | **ESC** | P0.07 | hold at power‑on → USB UF2/CDC DFU |
| `BUTTON_DFU_OTA` | **SHOT** | P0.26 | hold **ESC + SHOT** at power‑on → BLE OTA DFU |

**Why ESC is the primary DFU key.** It is the only keypad key with **no power‑on
and no press‑and‑hold role in the application**: in FIELD, ESC only cancels aiming,
whereas MENU‑hold = TEST mode, SHOT‑hold = pointer‑hold, and UP/DOWN toggle units.
So "hold ESC through a power‑cycle" is an unambiguous, collision‑free
"enter firmware update" gesture, and — critically for a cave instrument — a normal
battery re‑insert with **no** key held boots straight to FIELD (the project's
field‑safe default; a battery pull mid‑cave must resume surveying, never strand the
unit in a bootloader drive). OTA is deliberately a two‑key chord so it can't be hit
by accident.

## Build

Built in WSL on this workstation (see **Build status** below). The exact steps:

### Prerequisites
- **ARM GCC ≥ 9.x** on `PATH` as `arm-none-eabi-gcc` (the upstream README's stated
  floor; the Makefile also carries a gcc‑11 IPA‑modref workaround).
- **GNU `make`**.
- **Python 3** with **IntelHex** (`pip install intelhex`) and **adafruit‑nrfutil**
  (`pip install adafruit-nrfutil`) — used to merge the SoftDevice and build the DFU
  `.zip`.

### Steps
```sh
# 1. Get the pinned upstream source + submodules (nrfx, tinyusb, sdk, softdevice…)
git clone https://github.com/adafruit/Adafruit_nRF52_Bootloader.git
cd Adafruit_nRF52_Bootloader
git checkout c67f0bcf0fa8e841426335b1bbde91cda6ca1f50   # tag 0.11.0
git submodule update --init                              # REQUIRED: pulls S140 6.1.1 hex, nrfx, tinyusb

# 2. Add the CID board config (from this repo)
cp -r <cid>/firmware/bootloader/board/cid_mainboard src/boards/cid_mainboard

# 3. Build (SD_NAME=s140, SD_VERSION=6.1.1 default for nRF52840)
make BOARD=cid_mainboard all
```

### Artifacts (land in `_bin/cid_mainboard/` and `_build/build-cid_mainboard/`)
- **`cid_mainboard_bootloader-0.11.0_s140_6.1.1.hex`** — bootloader **+ S140 6.1.1**
  merged. **This is the first‑flash image** (SWD, blank chip) — see
  `flash-bootloader.ps1` / `BRINGUP.md`.
- **`update-cid_mainboard_bootloader-0.11.0_nosd.uf2`** — bootloader **self‑update**
  UF2 (drag‑drop onto the `CIDBOOT` drive to update the bootloader later; contains
  no SoftDevice).
- `cid_mainboard_bootloader-0.11.0_nosd.hex` — bootloader‑only hex (no SD).
- `..._s140_6.1.1.zip` — signed‑style DFU package (`adafruit-nrfutil` serial DFU).

On a successful build, copy the **merged `.hex`** and the **`update…uf2`** into
`firmware/bootloader/build/` with a note of the source commit (`c67f0bcf`) and the
`arm-none-eabi-gcc --version` used.

## Build status — BUILT (in WSL)

Built from the pinned source (`c67f0bcf`, tag 0.11.0) in **WSL2 Ubuntu 24.04**:
`arm-none-eabi-gcc` **13.2.1** (Ubuntu `15:13.2.rel1-2`), GNU Make 4.3, Python 3.12
venv with `intelhex` + `adafruit-nrfutil` 0.5.3.post16 (the venv's `bin` must also be
on `PATH`: the Makefile calls `adafruit-nrfutil` by name for the zip). Bootloader
FLASH 33580 B / 38 KB = 86.3%.

The merged first‑flash hex, self‑update UF2 and serial‑DFU zip are committed in
`build/` with provenance — source commit, toolchain, sha256s, and the verified
flash regions (MBR + S140 at 0x0/0x1000, bootloader at 0xF4000, config block at
0xFD800, UICR words) — see `build/README.md`. `firmware/cid/test/check_pins.py`
checks the LED and DFU-button pins in `board.h` against the schematic.

## Debug access (APPROTECT)

The bootloader does not touch APPROTECT. On nRF52840 build codes Fxx and later the
debug port closes after every reset unless `UICR.APPROTECT = HwDisabled` and firmware
writes `APPROTECT.DISABLE = SwDisable` each boot (PS v1.11 section 4.8.2). The CID
application does both in `initVariant()` (`firmware/cid/variants/cid_mainboard/variant.cpp`),
so SWD works while the application runs; during the bootloader it stays closed.
`-EraseAll` (CTRL‑AP ERASEALL) always reopens it until the next reset.

## Layout

```
firmware/bootloader/
  README.md                 this file
  board/cid_mainboard/      the drop-in board config (-> src/boards/cid_mainboard/)
    board.h  board.mk  board.cmake  pinconfig.c
  flash-bootloader.ps1      SWD flash via Pico debugprobe (Windows-first)
  flash-bootloader.sh       …the POSIX twin
  BRINGUP.md                board-arrival-day bench checklist
  build/                    built artifacts + provenance (see build/README.md)
```
