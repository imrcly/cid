# Bring-up sheet: bring-up rev 

Generated 2026-12-14 by bring-up/scripts/bringup_sheet.py from `schematic.json` (schematic sha256 c98ac72569ee) and `part-facts.csv`. Fill `result` in `bring-up.csv`, then run bringup_compare.py. 19 rows.

## A unpowered

| ID | Measurement | Probe | Instrument | Condition | Expected | Min | Max | Unit | Result |
|---|---|---|---|---|---|---|---|---|---|
| A-RES-VBUS | resistance VBUS to GND | TP5 (VBUS) | DMM (manual) | unpowered |  |  |  | ohm | |
| A-RES-+3V3 | resistance +3V3 to GND | TP3 (+3V3) | DMM (manual) | unpowered |  |  |  | ohm | |
| A-RES-+3V3_LASER | resistance +3V3_LASER to GND | TP4 (+3V3_LASER) | DMM (manual) | unpowered |  |  |  | ohm | |
| A-RES-+SYS | resistance +SYS to GND | TP2 (+SYS) | DMM (manual) | unpowered |  |  |  | ohm | |
| A-POL-D3 | orientation of D3 LED | D3 | visual | unpowered | pass |  |  | pass/fail | |
| A-POL-D4 | orientation of D4 LED | D4 | visual | unpowered | pass |  |  | pass/fail | |
| A-POL-BT1 | orientation of BT1 JST-SH 4-pin side-entry | BT1 | visual | unpowered | pass |  |  | pass/fail | |

## B first power

| ID | Measurement | Probe | Instrument | Condition | Expected | Min | Max | Unit | Result |
|---|---|---|---|---|---|---|---|---|---|
| B-PSU-V | PSU output voltage setting (VBUS) | PSU | PSU (manual) | before connecting | 5 |  |  | V | |
| B-PSU-I | PSU current limit setting | PSU | PSU (manual) | before connecting | 0.0797 |  |  | A | |
| B-IIN | input current from VBUS, steady state | PSU meter | PSU (manual) | first power, connector-fed modules removed | 0.0797 |  | 0.0797 | A | |

## C rails

| ID | Measurement | Probe | Instrument | Condition | Expected | Min | Max | Unit | Result |
|---|---|---|---|---|---|---|---|---|---|
| C-V-+3V3 | +3V3 DC voltage (U11) | TP3 (+3V3) | DMM (manual) | powered, idle | 3.3 | 3.267 | 3.333 | V | |
| C-V-+3V3_LASER | +3V3_LASER DC voltage (U13) | TP4 (+3V3_LASER) | DMM (manual) | powered, enable driven on by U4 | 3.3 | 3.251 | 3.349 | V | |
| C-V0-+3V3_LASER | +3V3_LASER DC voltage with its enable off (U13) | TP4 (+3V3_LASER) | DMM (manual) | powered, U4 holding the enable off (reset state) | 0 |  |  | V | |
| C-V-+SYS | +SYS DC voltage (U10) | TP2 (+SYS) | DMM (manual) | powered, idle |  |  |  | V | |
| C-ICHG-U10 | fast-charge current (U10 BQ24075RGTR) | DMM in series with the cell (+BATT) | DMM (manual) | input present, cell above the pre-charge threshold, charging | 357 | 316.9 | 395.5 | mA | |

## D interfaces

| ID | Measurement | Probe | Instrument | Condition | Expected | Min | Max | Unit | Result |
|---|---|---|---|---|---|---|---|---|---|
| D-I2C-I2C_A_SCL | I2C SCL rise time 30-70 % (I2C_A_SCL) | U4:16 P0.27 (I2C_A_SCL) | scope DS1074Z Plus | bus active; every external bus load and cable connected | 746 |  | 300 | ns | |
| D-I2C-I2C_A_SDA | I2C SDA rise time 30-70 % (I2C_A_SDA) | U4:18 P0.01 (I2C_A_SDA) | scope DS1074Z Plus | bus active; every external bus load and cable connected | 746 |  | 300 | ns | |
| D-I2C-I2C_B_SDA | I2C SDA rise time 30-70 % (I2C_B_SDA) | U4:39 P0.15 (I2C_B_SDA) | scope DS1074Z Plus | bus active; every external bus load and cable connected | 746 |  | 300 | ns | |
| D-I2C-I2C_B_SCL | I2C SCL rise time 30-70 % (I2C_B_SCL) | U4:37 P0.13 (I2C_B_SCL) | scope DS1074Z Plus | bus active; every external bus load and cable connected | 746 |  | 300 | ns | |

## Sources

- **A-RES-VBUS**: UNVERIFIED: no datasheet gives an unpowered rail resistance; record it, compare boards, a near-zero reading is a short
- **A-RES-+3V3**: UNVERIFIED: no datasheet gives an unpowered rail resistance; record it, compare boards, a near-zero reading is a short
- **A-RES-+3V3_LASER**: UNVERIFIED: no datasheet gives an unpowered rail resistance; record it, compare boards, a near-zero reading is a short
- **A-RES-+SYS**: UNVERIFIED: no datasheet gives an unpowered rail resistance; record it, compare boards, a near-zero reading is a short
- **A-POL-D3**: analysis components[] type=led lib_id=Device:LED; orientation per the assembly drawing
- **A-POL-D4**: analysis components[] type=led lib_id=Device:LED; orientation per the assembly drawing
- **A-POL-BT1**: analysis components[] type=battery lib_id=Connector_Generic_MountingPin:Conn_01x04_MountingPin; orientation per the assembly drawing
- **B-PSU-V**: bench PSU on the USB VBUS input (USB nominal; USB spec not on disk); reference/bq24075.pdf (SLUS810) p.10 §8.3, IN voltage range from 4.35 V
- **B-PSU-I**: analysis power_budget.rails (+3V3 45 mA, +3V3_LASER 0 mA, +SYS 20 mA, VBUS 50 mA) as V x I, downstream rails / efficiency_assumed 1 (analysis power_regulators), / 5 V; per-IC loads are the analyzer's heuristic estimates, connector-fed modules not included
- **B-IIN**: max = PSU-I estimate; PSU in constant-current mode means a fault or a heavier load than the analysis budget. analysis power_budget.rails (+3V3 45 mA, +3V3_LASER 0 mA, +SYS 20 mA, VBUS 50 mA) as V x I, downstream rails / efficiency_assumed 1 (analysis power_regulators), / 5 V; per-IC loads are the analyzer's heuristic estimates, connector-fed modules not included
- **C-V-+3V3**: U11 ADP151AUJZ-3.3-R7: reference/ADP151.pdf (Rev. J) p.3, output voltage accuracy +/-1 % at IOUT 10 mA
- **C-V-+3V3_LASER**: U13 AP2112K-3.3TRG1: reference/AP2112.pdf (June 2017) p.8, AP2112-3.3 VOUT x98.5 % to x101.5 % at VIN 4.3 V, 1-30 mA, 25 C
- **C-V0-+3V3_LASER**: analysis power_tree enable_type gpio_controlled; max UNVERIFIED: no off-state output limit in the regulator datasheet read
- **C-V-+SYS**: UNVERIFIED: no vfb/vout fact for BQ24075RGTR; expected is the analyzer's estimate (vref_source None)
- **C-ICHG-U10**: I = KISET / R5 2490 ohm; reference/bq24075.pdf p.13, KISET fast charge current factor; ICHG = KISET / RISET; R5 tol: reference/Yageo-RC-series.pdf p.2 ordering information, tolerance code F = +/-1.0 %
- **D-I2C-I2C_A_SCL**: tr = 0.8473 Rp Cb (30-70 %, pcf8574_ti.pdf p.18 Eq. 2) with Rp R21 2.2k to +3V3 (analysis bus_analysis.i2c) and Cb at its allowed maximum 4e-10 F (tr and Cb: references/slva689.pdf (TI SLVA689A) p.3 Table 2-1, Fast mode tr 300 ns, Cb 400 pF; fSCL: LPC845M301JHI33Y.pdf p.63 Table 22, Fast-mode 400 kHz); max: tr and Cb: references/slva689.pdf (TI SLVA689A) p.3 Table 2-1, Fast mode tr 300 ns, Cb 400 pF; fSCL: LPC845M301JHI33Y.pdf p.63 Table 22, Fast-mode 400 kHz; mode from firmware/cid/src/board.h I2C_CLOCK_HZ 400000. A module's internal pull-up is not in the analysis: add a cited `pullup_ohm` fact with the net name as item
- **D-I2C-I2C_A_SDA**: tr = 0.8473 Rp Cb (30-70 %, pcf8574_ti.pdf p.18 Eq. 2) with Rp R22 2.2k to +3V3 (analysis bus_analysis.i2c) and Cb at its allowed maximum 4e-10 F (tr and Cb: references/slva689.pdf (TI SLVA689A) p.3 Table 2-1, Fast mode tr 300 ns, Cb 400 pF; fSCL: LPC845M301JHI33Y.pdf p.63 Table 22, Fast-mode 400 kHz); max: tr and Cb: references/slva689.pdf (TI SLVA689A) p.3 Table 2-1, Fast mode tr 300 ns, Cb 400 pF; fSCL: LPC845M301JHI33Y.pdf p.63 Table 22, Fast-mode 400 kHz; mode from firmware/cid/src/board.h I2C_CLOCK_HZ 400000. A module's internal pull-up is not in the analysis: add a cited `pullup_ohm` fact with the net name as item
- **D-I2C-I2C_B_SDA**: tr = 0.8473 Rp Cb (30-70 %, pcf8574_ti.pdf p.18 Eq. 2) with Rp R23 2.2k to +3V3 (analysis bus_analysis.i2c) and Cb at its allowed maximum 4e-10 F (tr and Cb: references/slva689.pdf (TI SLVA689A) p.3 Table 2-1, Fast mode tr 300 ns, Cb 400 pF; fSCL: LPC845M301JHI33Y.pdf p.63 Table 22, Fast-mode 400 kHz); max: tr and Cb: references/slva689.pdf (TI SLVA689A) p.3 Table 2-1, Fast mode tr 300 ns, Cb 400 pF; fSCL: LPC845M301JHI33Y.pdf p.63 Table 22, Fast-mode 400 kHz; mode from firmware/cid/src/board.h I2C_CLOCK_HZ 400000. A module's internal pull-up is not in the analysis: add a cited `pullup_ohm` fact with the net name as item
- **D-I2C-I2C_B_SCL**: tr = 0.8473 Rp Cb (30-70 %, pcf8574_ti.pdf p.18 Eq. 2) with Rp R20 2.2k to +3V3 (analysis bus_analysis.i2c) and Cb at its allowed maximum 4e-10 F (tr and Cb: references/slva689.pdf (TI SLVA689A) p.3 Table 2-1, Fast mode tr 300 ns, Cb 400 pF; fSCL: LPC845M301JHI33Y.pdf p.63 Table 22, Fast-mode 400 kHz); max: tr and Cb: references/slva689.pdf (TI SLVA689A) p.3 Table 2-1, Fast mode tr 300 ns, Cb 400 pF; fSCL: LPC845M301JHI33Y.pdf p.63 Table 22, Fast-mode 400 kHz; mode from firmware/cid/src/board.h I2C_CLOCK_HZ 400000. A module's internal pull-up is not in the analysis: add a cited `pullup_ohm` fact with the net name as item
