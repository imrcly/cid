# CID pre-prod respin — Schematic Edit Guide (SPI display + USB-C)

> Actionable net-by-net checklist to take the capture from the current I²C-OLED /
> M8-pigtail state → **SPI display + on-board USB-C (CC pulldowns)**. Source of truth
> = the `.kicad_sch` sheets. Created 2026-07-10. **All edits are on `mcu.kicad_sch`
> (the MCU sheet); Power / Sensor-Cluster sheets are untouched.**
>
> **Path taken: EDIT GUIDE (not a direct `.kicad_sch` edit).** The two connector
> pin-count changes (J5 4→8, J1 4→6) re-center the generic connector symbol (every
> pin Y-position shifts), and J1's VBUS / D± / GND pins connect by *wires* into dense
> USB circuitry (USBLC6 U5, VBUS `PWR_FLAG`, MP→GND). Re-placing pins + re-routing +
> relocating GND/MP/junction elements is exactly what KiCad's interactive editor does
> reliably (snap-to-pin, auto-junction, live ERC); raw S-expression surgery on the
> 233 KB file risks silent net-merges/shorts. Every coordinate below was derived and
> verified against the live schematic, so the guide is unambiguous either way.
>
> **Baseline ERC (current capture): 0 errors** (1 pre-existing *excluded* warning —
> BZ1 footprint link). Target after edits: still 0 errors.

## Summary of the change-set (independently re-derived, LOCKED)
1. **J5 display: 4-pin I²C → 8-pin SPI** (SCK/MOSI/DC/BLK + gated VCC + 2×GND + RST).
   Remove the OLED from I²C **bus B** (bus B keeps only MMC_B @0x30).
2. **Net/rail renames:** `OLED_EN → DISP_EN` (P1.11), `+3V3_OLED → +3V3_DISP`
   (Q1 switched rail). Q1 / R27 / R28 / C16 gate circuit **unchanged**.
3. **J1 USB: 4-pin M8 pigtail → 6-pin USB-C** (add CC1/CC2 + 2× 5.1 kΩ Rd → GND).
   Keep USBLC6 on D±; SMAJ5.0A VBUS TVS — see ⚠ in §3.
4. **J4 keypad: UNCHANGED.**

---

## 1. Net renames — do these first (global on the MCU sheet)

Eeschema → click each label → `F2` (or **Tools ▸ Edit Text & Graphics Properties**,
filter = Net Labels):

| Old net | New net | Where (all on `mcu.kicad_sch`) |
|---|---|---|
| `OLED_EN` | **`DISP_EN`** | 2 labels: the stub at nRF **P1.11**, and the Q1-gate node (via R28). |
| `+3V3_OLED` | **`+3V3_DISP`** | 1 label: Q1 (DMG2305UX) **drain** → J5 VCC. |

- Both are plain net labels (no power symbol carries these names) → pure rename, no
  rewiring. **Q1 DMG2305UX** (source `+3V3`, gate via **R28 1 kΩ**, **R27 100 kΩ**
  gate→+3V3 pull-up = default-OFF), **C16 0.1 µF** all stay as-is.
- Gate polarity unchanged: **active-LOW** (`DISP_EN` LOW = display on; HIGH during the
  averaged mag read so the module draws no current near compass B).

---

## 2. J5 — 4-pin I²C → 8-pin SPI

### 2a. Swap the connector symbol
- Right-click J5 → **Change Symbol** → `Connector_Generic_MountingPin:Conn_01x08_MountingPin`
  (keep the same family). Keep **refdes J5**, keep the **mirror**.
- **Value** → `Waveshare 1.9″ ST7789V2`.
- **Footprint** → an **8-pin JST-SH (1.0 mm) horizontal**, e.g.
  `Connector_JST:JST_SH_SM08B-SRSS-TB_1x08-1MP_P1.00mm_Horizontal` *(confirm at layout)*.
  ⚠ new connector family — see Provisional §5.

### 2b. Pin → net map (8-pin SPI)
| Pin | Signal | Net | Driven from |
|---|---|---|---|
| 1 | SCK | **`DISP_SCK`** | nRF **P0.17** (pad 41) |
| 2 | MOSI | **`DISP_MOSI`** | nRF **P0.15** (pad 39) |
| 3 | DC | **`DISP_DC`** | nRF **P0.16** (pad 38) |
| 4 | BLK | **`DISP_BLK`** | nRF **P0.22** (pad 46) |
| 5 | VCC | **`+3V3_DISP`** | Q1 switched rail (gated) |
| 6 | GND | GND | |
| 7 | GND2 | GND | |
| 8 | RST | **`DISP_RST`** | nRF **P0.24** (routed — firmware HW reset) |
| MP | mount | GND | |

- **CS** is **not** a connector pin — tied at the panel (module side).
- **Pin 8 (RST): ROUTED** to `DISP_RST` (nRF **P0.24**) — tmiller 2026-07-10 (was no-connect). Firmware drives a fast datasheet-timed hardware reset each re-power (ST7789V2 §7.4.5: RESX low ≥10 µs + ~5 ms settle) — robust vs a bad-state power-up that software SWRESET can't clear; also held LOW while the display rail is gated OFF so it can't back-power the panel. **Not tied at panel.**

### 2c. MCU side — free the 5 GPIOs (they are NC today)
On the **MDBT50Q-P1MV2** module, pins **P0.15 / P0.16 / P0.17 / P0.22 / P0.24** currently
carry **No-Connect flags**. For each: **delete the NC flag**, then attach a net label:

| nRF pin (pad) | New label | Right-edge pin tip (if editing by coordinate) |
|---|---|---|
| P0.17 (41) | `DISP_SCK` | (135.89, 83.82) |
| P0.15 (39) | `DISP_MOSI` | (135.89, 78.74) |
| P0.16 (38) | `DISP_DC` | (135.89, 81.28) |
| P0.22 (46) | `DISP_BLK` | (135.89, 101.60) |
| P0.24 | `DISP_RST` | *(locate P0.24's NC pin in KiCad; agent-verified free + full-drive)* |

- ⚠ **BLK must be P0.22, not P1.04/P1.06.** P1.04 & P1.06 are MDBT50Q near-radio
  **"low-frequency-I/O-only"** pins (Raytac/Nordic datasheet §2.6) — no PWM/SPI there.

### 2d. Bus B — drop the OLED
- Delete J5's two `I2C_B_SCL` / `I2C_B_SDA` hierarchical-label taps (adjacent to the
  **old** J5 pins 3/4, at ~(54.61, 173.99) and (54.61, 176.53)).
- Bus B (P0.11 SCL / P0.12 SDA) then serves **MMC_B @0x30 only**. **Do not** touch the
  I2C_B labels at the module (P0.11/P0.12) or on the Sensor-Cluster sheet — the bus
  itself stays.

---

## 3. J1 — 4-pin M8 pigtail → 6-pin USB-C

### 3a. Swap the connector symbol
- Right-click J1 → **Change Symbol** → `Connector_Generic_MountingPin:Conn_01x06_MountingPin`.
  Keep **refdes J1**, keep the **mirror**. **Value** → `USB-C pigtail`.
- **Footprint** → **6-pin JST-SH (1.0 mm)**, e.g.
  `Connector_JST:JST_SH_SM06B-SRSS-TB_1x06-1MP_P1.00mm_Horizontal` *(confirm at layout)*.
  ⚠ new connector family — see §5.
- ⚠ **PIN ORDER CHANGES — re-net ALL 6** (do NOT keep the old M8 pin order). The verified M11 cable order is **pin1=red=VCC … pin6=black=GND** (`reference/6153+datasheet.png` + tmiller 2026-07-10) — it does NOT match the old VBUS/D−/D+/GND order, so every pin is reassigned per §3b. Detach the old VBUS/D−/D+/GND wires and re-route to the new pin numbers; add the CC pulldowns per §3c.
  *(The 6-pin symbol is taller; redraw the MP→GND stub as needed — KiCad warns on overlap.)*

### 3b. Pin → net map (6-pin USB-C) — **ORDER MATCHES THE CABLE** (pin1=red … pin6=black; tmiller-verified 2026-07-10)
| Pin | Net | Wire | Note |
|---|---|---|---|
| 1 | VBUS | red | VBUS rail · USBLC6 · module VBUS-sense |
| 2 | **CC1** | green | **R1 5.1 kΩ → GND** |
| 3 | **CC2** | yellow | **R4 5.1 kΩ → GND** |
| 4 | D− | white | → USBLC6 U5 |
| 5 | D+ | blue | → USBLC6 U5 |
| 6 | GND | black | |
| MP | GND | — | shield/mount |

> ⚠ **SUPERSEDES** the earlier assumed order (1 VBUS/2 D−/3 D+/4 GND/5 CC1/6 CC2). The cable's wire→pin order (verified vs `6153+datasheet.png`) is the constraint so it plugs straight in. **Verify housing keying / which end is physical pin 1 on the sample before fab** (gerbers-only staging). The J1 appendix coords below label the OLD nets by position — use THIS table for net→pin.

### 3c. Add the CC pulldowns (USB-C **Rd**)
- **R1** = 5.1 kΩ (0402): `CC1` (J1.**2**) → GND.
- **R4** = 5.1 kΩ (0402): `CC2` (J1.**3**) → GND.
- These are the two **Rd** that present the board as a **UFP/device (sink)** to the
  source. 5.1 kΩ ±5 % is the USB-C spec value. (LCSC 5.1 kΩ 0402 e.g. C23186.)
- **Applied as R1 / R4** — existing 5.1 kΩ parts already in the design were reused for the CC pulldowns (not new R29/R30). Cin/Cout etc. unchanged.

### 3d. Keep / verify
- **U5 USBLC6-2SC6** on D± — **present, unchanged.**
- **SMAJ5.0A VBUS TVS** — ⚠ **NOT in the current capture.** It was listed *"optional"*
  in `schematic-spec.md` and was never placed (verified: no `SMAJ`/`TVS`/`D_TVS` symbol
  on any sheet). The change-set says *keep* it → if you want it, add **`Device:D_TVS`
  SMAJ5.0A, VBUS→GND** next to J1. Flagged, **not blocking**.

---

## 4. Verify

1. **Inspect ▸ Electrical Rules Checker** → expect **0 errors**. Triage the usual
   benign warnings:
   - the pin-8 No-Connect silences the RST single-pin warning;
   - VBUS (`power_in`) / +BATT (`passive`) are already covered by existing `PWR_FLAG`s.
2. **Confirm nets** (Tools ▸ or hover): `DISP_SCK`/`DISP_MOSI`/`DISP_DC`/`DISP_BLK` each
   = {J5 pin, its nRF pin}; `+3V3_DISP` = {Q1 drain, J5.5}; `CC1` = {J1.2, R1},
   `CC2` = {J1.3, R4}; **bus B no longer contains J5**.
3. Re-export `bom/bom.csv` (2 new R + J1/J5 value/footprint changes).

---

## 5. Provisional forks (veto any — surgical picks, not blockers)

1. **Pin 8 RST — RESOLVED: ROUTED to `DISP_RST` (nRF P0.24)** (tmiller 2026-07-10; was no-connect). Firmware drives a fast datasheet-timed hardware reset each re-power (ST7789V2 §7.4.5) — see §2b/§2c. Firmware side implemented + builds green (RAM 17.9% / Flash 28.9%).
2. **Connector family — RESOLVED: all JST-SH 1.0 mm** (`SM0xB-SRSS-TB`): J1 (SM06B) ·
   J3 (SM05B) · J4 (SM06B) · J5 (SM08B) · BT1 (SM04B). Single family, no mixed GH/PH.
   **J2 is a 1.27 mm SWD pin header, not a JST.** Purely a footprint choice (no
   schematic-symbol impact — the connectors all use the generic `Conn_01x0N_MountingPin`).
3. **SMAJ5.0A VBUS TVS** — absent today; add per §3d or leave out.
4. **Display net names** `DISP_SCK/MOSI/DC/BLK` — naming only; rename to taste.

---

## Appendix — exact coordinates (for reference / hand-editing)

- **MDBT50Q-P1MV2** placed at (115.57, 93.98), 0°. Right-edge pin tips at **x = 135.89**;
  the 4 target pins currently hold No-Connect flags at y = 78.74 (P0.15), 81.28 (P0.16),
  83.82 (P0.17), 101.60 (P0.22).
- **J5** at (49.53, 171.45), mirror-Y. 8-pin pin tips (x = 54.61): pin1 163.83, pin2
  166.37, pin3 168.91, pin4 171.45, pin5 173.99, pin6 176.53, pin7 179.07, pin8 181.61;
  MP at (49.53, 186.69). *(Old 4-pin: pin1 168.91 = +3V3_OLED, pin2 171.45 = GND,
  pin3 173.99 = I2C_B_SCL, pin4 176.53 = I2C_B_SDA.)*
- **J1** at (212.09, 119.38), mirror-Y. Existing pin tips (x = 217.17): pin1 116.84 =
  VBUS, pin2 119.38 = D−, pin3 121.92 = D+, pin4 124.46 = GND (+ MP→GND stub to
  212.09,129.54). 6-pin adds pin5 at y = 127.00 (CC1), pin6 at y = 129.54 (CC2).
