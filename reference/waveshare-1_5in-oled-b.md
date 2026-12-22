# Waveshare "1.5inch OLED Module (B)" — Hardware Reference Notes

> ## ⚠️ TWO MISMATCHES FOUND — READ BEFORE USING THIS PART ON THE CID BOARD
>
> Researching this module (Waveshare wiki, product comparison table, and the module's own
> schematic + Product Specification PDF — all first-party Waveshare sources) turned up two
> discrepancies against the assumptions in this task / the CID design intent:
>
> **1. CONTROLLER MISMATCH — this module is SH1107, not SSD1327.**
> The Waveshare part literally named **"1.5inch OLED Module (B)"** (MX1.25 connector, Waveshare
> SKU `1.5inch-OLED-Module-B.htm`) is built around the **SH1107** controller and is a
> **monochrome (1-bit, White) 128×128** panel — it cannot do 16-level grayscale. Waveshare's own
> module Product Specification for this exact part says outright, under §4.1 Commands:
> *"Refer to the Technical Manual for the SH1107."* Its own §4.4.1 worked init example uses
> opcodes (`0xDC` for display start line, etc.) that don't match the SSD1327 command table at all.
>
> The part that actually matches "128×128, 16 gray-scale, SSD1327" (the premise given for this
> task) is Waveshare's **plain "1.5inch OLED Module"** — **no "(B)" suffix**, PH2.0 connector,
> SKU `1.5inch-OLED-Module.htm`. See [Controller identity](#controller-identity--evidence) below
> for the full evidence trail (product comparison table + schematic + spec sheet, all agreeing).
>
> `reference/SSD1327.pdf` in this repo **is** the genuine Solomon Systech SSD1327 datasheet
> (fetched per this task's instructions) — but it does **not** describe the command set, register
> map, or grayscale capability of the physical "(B)" module if that's what's actually in hand.
>
> **2. I2C ADDRESS MISMATCH — factory default is 0x3D, not 0x3C.**
> As shipped, the "(B)" module's D/C#/SA0 pin is left floating (NC), which the wiki explicitly
> says defaults **high → address 0x3D**. Getting **0x3C** (what the CID pin map assumes) requires
> **bridging an onboard solder-jumper pad** on the Waveshare module PCB — silkscreened `GND` next
> to `NC` under "DC' Address" on the module schematic — **to GND**. This is a hand-rework step on
> the Waveshare module itself; it is **not** reachable from CID's 4-pin JST-GH connector
> (VCC/GND/SDA/SCL only), which does not expose the DC/SA0 pin at all. If that jumper hasn't been
> bridged on the physical units in hand, **the module will NAK at 0x3C and only answer at 0x3D.**
> See [I2C address](#i2c-address-default-and-how-to-change-it) below.
>
> **Recommended next step:** confirm with tmiller which physical part is actually intended/in
> hand — the grayscale SSD1327 part and the mono SH1107 "(B)" part are different Waveshare SKUs
> with different connectors (PH2.0 vs MX1.25 — visually distinguishable by pitch). If "(B)" is
> correct, (a) verify the address solder-jumper has been bridged to GND on every unit before
> assembly, and (b) firmware must target SH1107 command opcodes, not SSD1327's.

## Sources

- Wiki (primary source for this file): https://www.waveshare.com/wiki/1.5inch_OLED_Module_(B) — fetched 2026-07-08
- Product page: https://www.waveshare.com/1.5inch-oled-module-b.htm (includes the cross-model comparison table used below)
- Module schematic (Waveshare-hosted PDF, linked from the wiki's Resource → Document section): https://files.waveshare.com/upload/e/e9/1.5inch_OLED_Module_%28B%29.pdf
- Module Product Specification, Ver. B (Waveshare-hosted PDF, linked from the wiki's Resource → Datasheet section as "1.58 OLED Datasheet"): https://files.waveshare.com/upload/3/3f/1.5inch_OLED_Module_%28B%29_Specification.pdf
- SH1107 controller datasheet, as linked from the same wiki Resource → Datasheet section: https://files.waveshare.com/upload/1/16/SH1107V2.3.pdf
- For comparison, the sibling product that actually is SSD1327: https://www.waveshare.com/wiki/1.5inch_OLED_Module (no "(B)" suffix)

## Controller identity — evidence

Three independent first-party Waveshare sources agree, and all disagree with this task's premise:

**Wiki page "Specification" section** (for `1.5inch_OLED_Module_(B)`):
```
Driver: SH1107
Support Interface: 4-wire SPI / I2C
Resolution: 128*128
Display Size: 1.5inch
Outline Dimensions: 44.5*38.5mm
Display Colors: Black and White
Operating Voltage: 3.3V/5V
```

**Product page cross-model comparison table** (waveshare.com/1.5inch-oled-module-b.htm), reformatted:

| Part Number | Color | Resolution | Interfaces | Driver | Dimension (mm) | Pinheader |
|---|---|---|---|---|---|---|
| [1.5inch OLED Module](https://www.waveshare.com/1.5inch-OLED-Module.htm) (no suffix) | White (**16 gray scale**) | 128×128 | 4-wire SPI, I2C | **SSD1327** | 44.5×37.0 | PH2.0 connector |
| [1.5inch OLED Module (B)](https://www.waveshare.com/1.5inch-OLED-Module-B.htm) | White (mono, no grayscale) | 128×128 | 4-wire SPI, I2C | **SH1107** | 38.5×44.5 | **MX1.25 connector** |

**Module's own Product Specification PDF** (`1.5inch_OLED_Module_(B)_Specification.pdf`, "Part Name: 1.5inch OLED Display Module, Ver: B"):
- §1.1 Display Specifications: "Display Mode: Passive Matrix", "**Display Color: Monochrome (White)**", "Drive Duty: 1/128"
- §4.1 Commands: **"Refer to the Technical Manual for the SH1107."**
- §4.4.1 worked initialization example uses opcode `0xDC` for "Set Display Start Line" and `0xA1` for "Set Segment Re-Map" — SSD1327 uses `0xA1` for Start Line and a completely different Set Re-map command (`0xA0`), confirming a different command table, not just a relabeling.

**Physical tell:** the (B) module ships with an **MX1.25** connector; the true SSD1327 sibling ships with a **PH2.0** connector. Different pitch, visually distinguishable — useful for confirming by eye which part is actually in hand.

## Supply range and onboard power architecture

Wiki: **Operating Voltage: 3.3V/5V** at the module's single board-input `VCC` pin — matches CID's `VCC +3V3` rail.

That single input is regulated on-module into two internal rails (per the module schematic, sheet 1 — component references below are as silkscreened/labeled on the Waveshare schematic):

| Internal rail | Generated by | Components | Typical value | Feeds |
|---|---|---|---|---|
| Logic rail (chip's `VDD`) | **XC6206** LDO (U1) | — | 3.3 V | Controller logic, I/O |
| Panel drive rail (chip's `VCC`) | **SX1308** boost converter (U2) | L1 = 4.7 µH inductor, feedback R201/R202, Cout = 22 µF/25 V | ~12 V (module spec: 11.5–12.5 V, DC characteristics table) | OLED panel segment/common drivers |

Note the naming collision: the module's *header* pin is called `VCC` (3.3/5V input), but the *chip's* `VCC` pin (in both the SSD1327 and SH1107 datasheets) refers to the high-voltage panel-drive rail (~12 V) — that ~12 V is generated entirely on-module by the SX1308 boost converter and never appears on the connector. Absolute max ratings from the module spec: logic `VDD` −0.3 to 3.6 V; panel `VCC` 7 to 16.5 V.

Also present on the schematic: a **"LEVEL SWITCH"** block — two dual N-channel MOSFETs marked **NDC7002N** (U3A/U3B), each leg with 10 kΩ pull-ups on both the header side and the internal-3V3 side. This is the classic bidirectional 2N7002-style I2C/SPI level shifter (same topology as common BSS138 auto-direction level-shifter breakout boards) — it's what lets the module accept either 3.3 V or 5 V logic at the header while the controller itself runs its I/O at 3.3 V. This detail matters for the power-off backfeed question below.

## Interface select for I2C (BS pins)

From the wiki "Hardware Configuration" section (factory default is 4-wire SPI):

| Communication Protocol | BS1 | BS2 | BS3 | DIN | CLK |
|---|---|---|---|---|---|
| 4-Wire SPI (**factory default**) | 0 | 0 | 1/NC | MOSI | SCK |
| I2C | 1 (tied to VCC) | 1 (tied to VCC) | 0/1 (don't-care) | SDA | SCL |

Quoting the wiki directly: *"Using I2C: BS1, BS2 connected to 1 connected to VCC, DIN connected to the control pin SDA, CLK connected to the control pin SCL, CS can not be connected, DC can also choose to suspend, the default is high, this pin is configured for the I2C slave device address..."*

BS1/BS2 are solder-selectable on the module PCB (resistor pads, not GPIO-controllable) — switching between SPI and I2C requires board rework, not just firmware changes. Since the task states this module is used on I2C bus B, confirm BS1/BS2 have actually been reworked to the I2C position on the physical units.

## I2C address: default, and how to change it

This is the **critical mismatch** flagged at the top of this file.

Per the SH1107/SSD1327-family convention (confirmed identically in both the wiki text and the module's own Product Specification pin-definition table — the phrasing is boilerplate shared across this whole controller family): **the D/C pin doubles as SA0 (slave-address select bit) when the chip is in I2C mode.**

| SA0 (= D/C pin) state | I2C 7-bit address | How it's set on this module |
|---|---|---|
| Floating / NC (**factory default** — wiki: *"DC can also choose to suspend, the default is high"*) | **0x3D** | No rework needed — this is how the module ships |
| Tied LOW | **0x3C** | **Bridge an onboard solder-jumper pad to GND** — the module schematic shows a 3-pad jumper labeled `DC' Address` with one pad marked `NC → 0x3D` and the adjacent pad marked `GND → 0x3C`. Only one of the two is bridged at a time. |

Consequences for the CID design:
- CID's connector is 4-pin JST-GH: **VCC / GND / SDA / SCL only** — the DC/SA0 pin is **not** brought out to the connector at all. This means the address cannot be selected (or corrected) from the harness side; it is fixed at assembly time by whether the on-module jumper was bridged.
- If the physical modules on hand have **not** had that jumper bridged, they will respond at **0x3D**, and any I2C transaction CID's firmware sends to 0x3C will NAK.
- Recommend visually inspecting the jumper pads on the physical module(s) (near the header, per the schematic sheet 2 "LEVEL SWITCH"/address-jumper area) or simply running an I2C bus scan (`i2cdetect`-equivalent) before assuming 0x3C — if only 0x3D responds, either bridge the jumper or change the firmware's target address to 0x3D.

The SSD1327 datasheet (the PDF fetched for this task) documents the identical scheme for its own D/C#/SA0 pin — 7-bit address `b0111100` (0x3C) when SA0 is low, `b0111101` (0x3D) when SA0 is high (SSD1327 datasheet §8.1.5.1, p.22) — so this address-selection mechanism is consistent across both the assumed and actual controller; only the default state (as-shipped jumper position) is the issue.

## Pinout as shipped (7-pin header)

| Pin | Function | Role in I2C mode |
|---|---|---|
| VCC | Board supply input, 3.3V/5V | Used |
| GND | Ground | Used |
| DIN | SPI MOSI / I2C data | = SDA |
| CLK | SPI SCK / I2C clock | = SCL |
| CS | SPI chip-select | Not used by the I2C protocol itself; schematic shows a 10 kΩ pull-up on-module (CS' net) so it self-deselects if left unconnected |
| DC | SPI D/C / **I2C SA0 (address select)** | Determines 0x3C vs 0x3D — see above. **Not exposed on CID's 4-pin connector.** |
| RST | Active-low reset (RES#) | Schematic shows a 10 kΩ pull-up on-module (RST' net), so the module self-deasserts reset if left unconnected. **Not exposed on CID's 4-pin connector** — CID is relying on this onboard pull-up to keep the module out of reset. |

## Power sequencing, power-gating, and SDA/SCL backfeed considerations

Relevant because the CID board power-gates this module's VCC via a high-side P-FET and must re-initialize the display on every re-power.

**Recommended power-up / power-down sequence** (from the module's own Product Specification, §4.2 — note this describes the module's *internal* VDD-then-VCC sequencing, which happens automatically/internally since CID only switches a single upstream 3.3V input; both internal rails are generated from that one node by the onboard XC6206/SX1308, so a clean single-point cutoff at the P-FET is consistent with what the datasheet wants):

- **Power up:** VDD up (with RES# held low) → power stabilizes → RES# released high → send Display-Off (0xAE) → full init command sequence → clear GDDRAM → power up VCC (~12 V boost) → wait ~100 ms → send Display-On (0xAF).
- **Power down:** send Display-Off (0xAE) → power down VCC → wait ~100 ms → power down VDD.
- Explicit datasheet warning (repeated near-verbatim in both the module spec and the SSD1327 chip datasheet, since both chips share this design pattern): *"Since an ESD protection circuit is connected between VDD and VCC inside the driver IC, VCC becomes lower than VDD whenever VDD is ON and VCC is OFF,"* and *"Power Pins (VDD, VCC) can never be pulled to ground under any circumstance."* This confirms the chip has inter-rail ESD/protection diodes that will conduct if one rail is powered and the other grounded — not a concern for CID's design since the P-FET cuts the single shared upstream input cleanly (nothing downstream gets actively grounded).

**Re-initialization is mandatory on every re-power — confirmed explicitly, not just inferred:** module spec §4.3 "Reset Circuit" states that whenever RES# goes low (which happens as VDD collapses/recovers through a power cycle), the chip resets to: display OFF, 128×128 mode, default address mapping, column counter = 0, contrast register = 0x80, and "Internal DC-DC is selected" — i.e., **no settings persist across a power cycle.** Firmware must re-run the entire init sequence (remap, contrast, MUX ratio, clock divider, pre-charge, VCOMH, then Display-On) every time the P-FET re-applies power; a bare "turn VCC back on" will leave the panel blank/uninitialized.

**Worked init sequence, module spec §4.4.1** (this is the actual Waveshare-published sequence for *this* 128×128 module — note these are **SH1107 opcodes**, consistent with the confirmed controller identity, and do **not** match the SSD1327 command table 1:1):
1. Power up VDD with RES# low → wait for power to stabilize → set RES# high (short delay) → initialized state (all params at reset default)
2. `0xAE` — Display Off
3. `0xD5, 0x80` — Display Clock Divide Ratio / Oscillator Frequency
4. `0xA8, 0x7F` — Multiplex Ratio (127 → 128MUX)
5. `0xD3, 0x60` — Display Offset
6. `0xDC, 0x00` — Display Start Line
7. `0xA1` — Segment Re-Map
8. `0xC0` — COM Output Scan Direction
9. `0x81, 0x6F` — Contrast Control
10. `0xD9, 0x1D` — Pre-Charge Period
11. `0xDB, 0x35` — VCOMH Deselect Level
12. `0xA4` — Entire Display On/Off → normal (not forced all-on)
13. Clear screen (write zeros to GDDRAM)
14. Power up VCC (~12 V boost), let it stabilize (~100 ms recommended)
15. `0xAF` — Display On (~100 ms recommended delay before trusting the panel is lit)

(For a bit-exact register field reference, cross-check these opcodes against the SH1107 datasheet linked above — this repo does not currently have a local copy of the SH1107 datasheet, only the SSD1327 one per the original task scope.)

**SDA/SCL backfeed when the module is powered off (P-FET open) — analysis, flagged as inference from the schematic, recommend bench verification:**

The module's onboard **bidirectional MOSFET level shifter** (U3A/U3B, NDC7002N dual N-channel FETs, with 10 kΩ pull-ups on *both* the header-side and internal-3V3-side legs of the DIN'/CLK' — i.e. SDA/SCL — nets) sits directly between CID's JST-GH SDA/SCL wires and the module's internal 3.3 V rail. This is the same topology as common BSS138-style auto-bidirectional I2C level shifters, and those are well known to **partially "phantom-power" the low side through the low-side FET's body diode (and/or the OLED controller's own I/O ESD clamp diodes) when the low-side supply is off but the bus is still pulled up from the high side.**

Practical implications for the CID firmware/hardware:
- With the P-FET open, expect the module's local 3.3 V net to sit at some nonzero leakage voltage (governed by pull-up strength on bus B and how many other devices/pull-ups share that bus) rather than a clean 0 V — this is normal for this level-shifter topology, not necessarily a fault.
- This leakage is very unlikely to be strong enough to bring up a clean POR and fully energize the ~12 V boost converter (which has its own soft-start/enable requirements), so the panel itself should stay dark — but it means the controller's logic domain may not be fully at 0 V either, which is one more reason the "always re-run full init after re-power" rule above is not optional.
- If bus B has other always-on devices, it would be worth a bench check (scope on SDA/SCL and on the module's local 3V3 test point through a P-FET off→on transition) to confirm the phantom-powered OLED doesn't glitch-ACK or otherwise disturb transactions meant for those other devices while nominally "off."
- This backfeed mechanism is a direct consequence of the on-module level-shifter design, not something documented explicitly by Waveshare in prose — it's read from the schematic component selection (NDC7002N + pull-up topology) plus the well-known behavior of that specific classic circuit, so treat it as an engineering inference to verify on the bench, not a datasheet guarantee.

## Physical / dimensions

- Wiki: outline dimensions 44.5 × 38.5 mm (whole module PCB, including connector overhang)
- Module spec §1.2: panel (active glass) size 33.9 × 37.3 × 1.44 mm; active area 26.855 × 26.855 mm; 128×128 pixels; pixel pitch 0.21 × 0.21 mm

## Misc notes from the wiki FAQ

- "How many volts can an OLED module be used in a system?" → 3.3 V system by default.
- "Why does the OLED module not turn on when connected to power?" → OLED has no backlight; it's self-illuminating and requires the init/Display-On command sequence — connecting VCC/GND alone will not light it. (Consistent with the mandatory re-init behavior documented above.)
- "What should I pay attention to when using this OLED module?" → (1) don't reverse the power supply; (2) don't display a static image for a long time — it causes burn-in/afterimage damage.
- Service life under normal conditions: ~50,000 hours.
