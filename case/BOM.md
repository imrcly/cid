# CID — Device Purchase BOM

Everything you **buy** to build one CID. This is a pure purchase list — it does **not** include
3D-printed parts (print them, see [BUILD.md](BUILD.md)) or the bare main-board components (those
live in `main-board/`; here the board is a single "assembled board" line).

Reconciled to case **rev V** + the harness respin (2026-07-10). Quantities are per one unit.

> **Brass / non-ferrous rule:** every metal part near the magnetometers is brass or non-ferrous.
> If a listing says steel, stainless, or nickel-plated steel, skip it.

---

| Vendor | Item | Qty | Spec | Buy |
|---|---|---|---|---|
| Amazon | Conductive filler | 1 | **graphite powder** to mix into the contact-shot silicone | [B0DLJJW317](https://www.amazon.com/gp/product/B0DLJJW317) |
| DigiKey | Alkoxy neutral-cure RTV, non-sag paste | 1 | Momentive RTV162 (white): bonds the laser pane, seals the LCD glass to the lid and seals the rear contact screws' threads (anaerobic thread sealants craze ABS). **Alkoxy only** — oxime cures (most "neutral-cure" clear silicones) craze acrylic, acetoxy corrodes the display flex. Non-corrosive to copper/brass, MIL-A-46146 | [RTV162-85ML](https://www.digikey.com/en/products/result?keywords=RTV162-85ML) |
| Chengdu JRT | Laser module | 1 | JRT **M88B** rangefinder, 5-wire UART | AliExpress |
| DigiKey | Mill-Max `0868-0-15-20-82-14-11-0` loose spring pin, long stroke, solder cup | 4 per clip | plunger Ø1.27, 2.29 max stroke, 120 g at mid stroke, 25 g initial, 1,000,000 cycles; copper alloy sleeve and plunger 0.5 µm Au over Ni, 302 stainless spring; collar Ø3.18 × 0.76, 15.24 overall — charging clip. Drawing `reference/0868-0-15-20-82-14-11-0.pdf` (catalog p. 28.1) | ED10461-ND ($3.04) |
| DigiKey | Keystone `4004` solder terminal lug | 4 | brass, tin plate (non-magnetic), 0.41 thick, 6.4 wide × 13.1 long, hole .136 in (fits M2.5), Ø2.36 tab hole — one under each rear contact screw head, the 28 AWG lead wire soldered through its tab. Drawing `reference/4004.pdf` (Keystone catalog p. 79) | 36-4004-ND ($0.21) |
| DigiKey | Adafruit 4090 USB-C breakout | 1 per clip | USB-C receptacle with two 5.1 kΩ CC pull-downs on board — charging clip. STEP `case/hardware/Adafruit-4090.step` | 1528-2873-ND ($2.95) |
| DigiKey | JST-SH `SHR-06V-S` | 2 | contact lead (J1), keypad (J4) | [455-1396-ND](https://www.digikey.com/en/products/detail/jst-sales-america-inc/SHR-06V-S/759885) |
| DigiKey | JST-SH `SHR-05V-S` | 1 | laser (J3) | 455-1395-ND |
| DigiKey | JST-SH `SHR-08V-S` | 1 | display, board end (J5) | 455-1398-ND |
| DigiKey | JST-SH `SHR-04V-S` | 1 | battery (BT1) | [455-1394-ND](https://www.digikey.com/en/products/detail/jst-sales-america-inc/SHR-04V-S/759883) |
| DigiKey | JST-SH `SSH-003T-P0.2` crimp contacts | ~38 *(order 2× — easy to mis-crimp)* | J1, J3, J4, BT1 housings | JST / DigiKey |
| RS | JST `SH3-SS5-28150` pre-crimped SH lead, 150 mm, 28 AWG, red (SH contact one end, bare the other) | 8 (pack of 10) | display harness, J5 end | [RS 311-6647](https://uk.rs-online.com/web/p/products/3116647) |
| DigiKey | JST-PH `PHR-8` housing + `SPH-002T-P0.5S` crimp contacts | 1 + 8 | display harness, module end | 455-1189-ND, 455-1127-100-ND |
| Amazon | 28 AWG PTFE stranded hookup wire | — | PTFE thin-wall (OD ~0.6 mm — fits SSH-003T ≤0.8 mm; silicone jacket too fat) | [B072BCYZQF](https://www.amazon.com/dp/B072BCYZQF) |
| — | Mold clamp bolts | 6 | M3×**20** socket head + M3 hex nut (into the core's traps) + washer — mould stack is 21.5 mm *(tooling — steel OK)* | ⚠ not pinned — any M3×20 socket head |
| Amazon | M2.5×8 Phillips pan-head machine screw, **solid brass** | 16 | 4 board + 2 laser-clip + 6 bracket + 4 rear contacts. **Magnet-test every batch** — brass-plated steel is sold as brass; reject any screw that pulls | [B0FVM2MQ1S](https://www.amazon.com/dp/B0FVM2MQ1S) — *NACX M2.5×8 Brass Phillips Pan Head*, 150/pack |
| McMaster | M3×20 socket-head cap, brass | 10 | — | [90349A107](https://www.mcmaster.com/90349A107/) — or Accu `SFP-M3-20-BR` |
| McMaster | M3 heat-set insert, brass *(top half only)* | 10 | — | [94459A140](https://www.mcmaster.com/94459A140/) |
| Amazon | Battery foam pad | 1 | 2 mm closed-cell foam (EVA/PE, non-magnetic), cut ~34×50 | [B09JK7BN7R](https://www.amazon.com/dp/B09JK7BN7R) |
| — | Keypad-mould injection fitting | 1 | luer-lock socket ↔ **1/4-28 UNF male** — screws into the mould's tapped port; needs a **1/4-28 plug tap** + luer-lock syringes *(tooling)* | ⚠ **MPN not pinned** — the port is 1/4-28 UNF (was 1/8 NPT), so McMaster 7466N23 no longer fits |
| PCBWay | Assembled main board | 1 | 34×64 mm 4-layer, JST-SH headers populated | fab from `main-board/` |
| PCBWay | Contact PCB | 1 | bare, **ENIG**, 1.6 mm, ~28×47 mm | fab from `keypad/board/contact-pcb/` |
| PowerStream | Battery | 1 | non-magnetic LiPo 1800 mAh, PCM *(ships JST-PH → re-terminate to JST-SH)* | [GM-NM103450-PCB](https://www.powerstream.com/non-magnetic-lipo.htm) (~$29) |
| — | Acetone + Kapton (polyimide) tape | 1 each | acetone vapor seal of the base and top (BUILD §2); the Kapton masks the fitted features | any hardware store |
| Amazon | Epoxy / XTC-3D | 1 | wicks round the clip's spring pins and pots its shaft and bay (BUILD "Charging clip"), and seals the lands if a vapor-sealed case fails its leak test (BUILD §3) | [B09MSPD3MK](https://www.amazon.com/dp/B09MSPD3MK) |
| _re-source_ | Body silicone | 1 kit | platinum-cure, **Shore 40A** (Smooth-On Smooth-Sil 940; 100A:10B **by weight**, ~24 h demold) — keypad body + the cast parting gasket (~2 cm³) | _no verified listing yet — the old Amazon link was Mold Star 30_ |
| Amazon | Silicone pigment *(optional)* | 1 | Silc Pig 9-color sampler | [B005ZH0SFU](https://www.amazon.com/dp/B005ZH0SFU) |
| Amazon | Mold release | 1 | Ease Release 200 | [B002YEBO1O](https://www.amazon.com/dp/B002YEBO1O) |
| Amazon | Clear cast acrylic | 1 | cast, 1/16 in (~1.6 mm), cut ≥ ~72×60 mm from a 12×12 in sheet (2-pack) | [B08C2JZKNG](https://www.amazon.com/dp/B08C2JZKNG) |
| Waveshare | Display | 1 | Waveshare **2inch LCD Module**, 240×320 IPS, ST7789V SPI *(non-touch)*, 58×35 PCB, 8-pin PH2.0 side-entry header; ships with a PH2.0 8-pin cable (20 cm). Its 4 hex standoffs are removed at assembly | [SKU 17344](https://www.waveshare.com/2inch-lcd-module.htm) — schematic `reference/2inch_LCD_Module_schematic.pdf` |
