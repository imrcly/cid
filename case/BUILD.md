# CID — Build & Assembly Guide

Buy everything from [BOM.md](BOM.md). Builds one waterproof CID: case + keypad + assembled board +
laser + display.

**Non-ferrous rule:** brass / non-ferrous for every metal part near the mag cluster — no steel or
stainless anywhere.

## Print & fabricate

```
python case/parametric/build_all.py            # 5 printed case parts + the gasket mould
python case/parametric/gen_window_cutfiles.py  # pane SVG
python case/parametric/verify_fits.py          # 0-collision check
python case/parametric/build_assembly.py       # combined colored assembly -> out/cid_assembly.step
```

Print ABS, dried first (70–80 °C, 6–8 h). The walls are the water barrier: **4–5 perimeters**, nozzle
**250–260 °C**, chamber **55–65 °C**, part fan **0–20 %**, **0.08 mm** layers, ≥5 top/bottom layers, and the
seam placed away from the parting land and the window lands. Base and top: **100 % infill** (the 2.5 mm
panels otherwise keep a sparse core, and leaks start where perimeters meet infill) and ironing on **Top
surfaces**, not "Topmost surface", which on the base irons only the parting rib. The parting faces print
face-up, and ironing turns their ridges into a smooth gasket face.

| Part | Orientation | Note |
|---|---|---|
| base | parting-face UP | supports, including under the laser-pane recess roof at the front (a 31.5 mm span). That roof sits over the cavity floor, not the bed, so support must be allowed to start on the part |
| top | parting-face UP | no supports |
| laser clip, bracket | flat | — |
| charging clip (`cid_charger`) | back face DOWN | no supports, ABS |
| keypad mold cavity + core | flat | ABS/ASA, 0.10 mm |
| gasket mould | pocket UP | ABS/ASA, 0.10 mm, ironing on top surfaces — the pocket floor is a gasket sealing face |

Fab: main board + keypad contact PCB at PCBWay (contact PCB **ENIG**).

> **Run [../PREPRINT.md](../PREPRINT.md) before printing any of the above** — two automated gates
> plus the checks only eyes catch.

## 1. Cast the keypad and the parting gasket
1. Coat the keypad mold and the gasket mould with Ease Release 200 (XTC-3D the cavity faces first if layer lines show).
2. **Shot 1 (conductive):** graphite into Smooth-Sil 940, fill the contact faces. ⚠ carbon black won't cure in platinum silicone — use graphite, and test-cure a coupon + check ohms before committing.
3. **Shot 2 (body):** Smooth-Sil 940 (+ pigment) over shot 1. Degas, close, clamp 6× M3×20 into the captured nuts, inject through the luer port, cure.
4. **Gasket, from the same degassed shot-2 mix (~2 cm³):** set the gasket mould level, pour into the
   pocket and work it round each screw-hole pin with a stick, slightly overfill, then screed flush with
   a plastic spreader riding on the tray top (the tray top sets the 1.0 mm thickness). Cure with the keypad.
5. Demold. Peel the gasket out from one corner; pick any film off the inside edge. Solder 6× 28 AWG PTFE (80 mm) to the contact-PCB back pads (UP/DN/SH/ES/MN/G), per `main-board/wiring/CID-J4-KEYPAD.pdf`.

## 2. Acetone vapor seal, then heat-set inserts
**Vapor-seal the base and top first** — cold vapor, outdoors or in a well-ventilated space, well away from flames, heaters, switches and the printer (acetone vapor is explosive from 2.5 %).
1. Kapton-mask what was sized unsmoothed: the 10 insert pockets, the screen registration pocket, the laser-pane slot and land and the four rear contact pilots. Leave the outer shell, both parting faces and the parting rib bare — that is what you are sealing.
2. Line a lidded glass or metal box (~10–15 L) with paper towel wetted with ~20–30 mL of acetone. Stand the parts on a foil tray, parting faces up, touching nothing wet.
3. Lid on for ~30 min at room temperature (20–40 min). The parts keep softening after they come out — pull them a little early and don't touch them.
4. Off-gas at least 24 h (48 h is better) in moving air before inserts, RTV or gaskets. Weigh them; wait until the weight stops dropping.
5. Check each parting face flat on a plate (no gap over 0.1 mm), the parting rib still ≥0.25 mm proud (0.35 as
   printed — measure it before and after), the LCD glass still drops into its pocket and an M2.5×8 screw still threads into each rear contact pilot.

**Heat-set inserts** (after the off-gas). Set 10× M3 inserts (McMaster 94459A140) into the top's parting-face pockets at **~245–250 °C** (ABS, coupon-confirmed), with a **flat insert tip** (not a pointed iron) so each goes in square. Press **perpendicular**, sink to ~90 %, then finish flush with a **flat tool** against the parting face. Stop **dead flush** — proud or cocked inserts hold the gasket off its seal and it leaks. **Let each solidify before handling** (they creep back out while soft). If plastic domes above the land, the hole printed too tight — dial `INSERT_FDM_COMP` up in `parametric/cid_params.py`.

## 3. Epoxy the lands — only if the vapor-sealed case fails the §8 leak test
The inserts are already in (§2) — the iron's heat would soften a cured coat. Thread a greased M3 screw into each insert and tape over every hole in a land so no epoxy wicks in. Brush **two thin coats** of epoxy / XTC-3D on every sealing land: both parting faces (including the ring around each screw hole), the laser pane land and the screen registration pocket. Cure, then wet-sand flat (400 grit) on glass. Check each parting face on a flat plate: no gap over 0.1 mm anywhere — the 1 mm gasket only has ~0.25 mm of squeeze to take up any bow.

## 4. Bond the laser window
- **Laser:** alkoxy RTV (RTV162) → set the 31×15.6 clear pane into the front land (it drops in through the slot just behind the front wall, then slides forward onto its land). Cure per the RTV before any dunk.

The screen has no separate pane to pre-bond — the LCD module itself is sealed directly to the lid with silicone at install time (§7).

## 5. Rear contacts
Four solid-brass M2.5×8 Phillips pan-head screws sit in the base's rear wall in a 2×2 square, 8 mm across and 7 mm up (X 17, 25; Z 12, 5), between the rear board standoffs. Each one passes through a Keystone `4004` tin-plated brass solder lug clamped under its head. Seen from inside, facing the rear wall: VBUS is top-left (X17 Z12), D− top-right (X25 Z12), D+ bottom-left (X17 Z5) and GND bottom-right (X25 Z5).
1. Cut four **28 AWG PTFE** wires to **95 mm**. Off the case, pass each stripped end through a lug's Ø2.36 tab hole, wrap it once and solder it. Bend each lug's tab 90° just past the ring (3.7 mm from the hole centre) toward the ring's head side, so the tab will lie over the screw head. Twist VBUS and GND together along the run (lengths and pins: `main-board/harness-bom.md`). Crimp the other ends into the `SHR-06V-S` at J1 pins 1 (VBUS), 4 (D−), 5 (D+), 6 (GND); J1 pins 2 and 3 stay empty.
2. Do this in the empty base, before the battery and board go in. Wipe RTV162 round each screw's threads. Put each lug on its screw, the top row's tabs pointing up and the bottom row's down, and drive the screw from inside with a stubby PH1 (a straight 30 mm path is clear to every head) through the printed pilot (drilled Ø2.1, §7) in the 2.6 mm boss and the 5 mm rear wall, until the lug is clamped between the head and the boss. Each screw's end sits flush in the rear face and is the pad. If one stands proud, file it flush. Wipe off the RTV that squeezes out on the rear face.
3. Route the lead from the lug tabs forward to behind the board's rear end, through the 3 mm layer between the battery and the board, out into J1's channel at the board's right edge, then up and back into the plug.
4. Let the RTV cure (24 h) before the dunk test (§8).
5. The pads carry no voltage when the clip is off. The bare brass tarnishes: wipe the screw ends before charging.

## 6. Build the harness
JST-SH, crimp `SSH-003T-P0.2`, 28 AWG PTFE (≤0.8 mm OD). Not thinner: the SH contact's 1.0 A rating is for 28 AWG, and J1's VBUS wire carries up to ~1 A while charging.

| Link | Board end | Wires | Far end |
|---|---|---|---|
| USB port | `SHR-06V-S` (J1, wire side) | VBUS·—·—·D−·D+·GND | rear contact screw lead |
| Laser | `SHR-05V-S` (J3) | PWREN·RX·TX·+3V3·GND | soldered to the M88B's rear pads (`main-board/wiring/CID-J3-LASER.pdf`) |
| Keypad | `SHR-06V-S` (J4) | 5 keys + GND | contact-PCB leads |
| Display | `SHR-08V-S` (J5) | SCK·MOSI·DC·BLK·+3V3·GND·GND·RST | **JST PHR-8** (PH2.0) at the module — 8 pre-crimped `SH3-SS5-28150` leads (SH end into J5's housing), cut to 130 mm, run down the right-hand side, `SPH-002T-P0.5S` crimped on; pin map in `main-board/harness-bom.md` |
| Battery | `SHR-04V-S` (BT1) | **NTC**·GND·B+·GND | re-terminate pack PH→SH |

⚠ Battery NTC (pin 1) is required — the BQ24075 won't charge without it.

## 7. Install
Drill all 16 printed M2.5 pilots to **Ø2.1** first — 6 lid posts, 4 board standoffs, 2 clip pads, 4 rear contacts (they print
~Ø2.0). Drive the brass screws slowly by hand and stop at snug (~0.2 N·m): a brass head or a printed
thread strips past that.

1. Battery into the pocket, lead end forward (toward BT1), foam pad on top. The pocket's front wall is open only over the middle 14 mm, so the lead must leave the pack within 6.5 mm of the end's centre. Board onto the 4 standoffs, 4× M2.5×8 (self-tap).
2. Plug J1 / J3 / J4 / J5 / BT1.
3. **Laser M88B:** tip its right (RX) edge under the datum-wall lip, press the left side down past the
   spring hook, and slide it forward until its face touches the bonded pane — it's keyed; a backwards
   module won't seat. Laser clip, 2× M2.5×8 into the floor bosses, over the tail.
4. **Display:** unscrew the module's 4 hex standoffs and their screws (the bracket bears on the bare PCB).
   Plug the harness into its PH2.0 header (front end) and route it back through the bracket's header
   opening to J5. Clean the registration pocket. Run a thin bead of **alkoxy** neutral-cure silicone (RTV162 —
   not oxime, which crazes acrylic; not acetoxy, which corrodes the display flex) round the pocket floor, kept ~0.5 mm back from the opening
   edge, set the module glass-down into it, then run a second bead around the panel edges. The bracket
   (step 5) pulls the glass to its 0.2 mm bond line.
5. **Keypad + bracket:** overlay + contact PCB, then fit `cid_bracket` with its 4 pins in the display PCB's
   M2 holes and over the keypad flange — one part clamps both — 6× M2.5×8 up into the 4 keypad posts + 2 front screen
   posts, holding the display flat while the silicone cures. Centre the keypad overlay so its bead
   drops into the gland before snugging.

## 8. Close + leak test
1. Parting gasket on the base (10 screw holes align).
2. Top on — the 10 screws locate the halves (no registration pins). Drive 10× M3×20 from the bottom (2.5 mm hex), cross-pattern, 2 passes to ~0.4 N·m. Don't over-crush — a buckled 1 mm gasket leaks. Re-torque all 10 to the same ~0.4 N·m after 24 h: the ABS relaxes under the gasket load.
3. Leak test — its normal life is high humidity and splash, with the odd dunk. Lay a paper-towel strip beside
   each seal and weigh the closed case (0.01 g scale if you have one).
   - **Splash:** 5 min of shower or hose spray from every side.
   - **Cold dunk:** warm the case (~30–35 °C for 30 min), then drop it straight into ~10 °C water, ~30 cm deep,
     for 30 min. The cooling air inside adds roughly 65–70 mbar of suction on top of the water head — what a
     warm hand-held case meets in a cave pool, and harder on the seals than a plain dunk.
   - Dry the outside and re-weigh (any gain is water in), then open: paper bone dry = pass.

**Leak-testing before the electronics go in:** the seal needs only the base, top, bracket, keypad
overlay, parting gasket, bonded laser pane and the four sealed rear contact screws (§5; clip off). No display yet → bond
the **screen stand-in blank** (`out/cid_panes_cut.svg`) into the registration pocket the same way as
the LCD glass (§7 step 4). Lay a paper-towel strip beside each seal so a wet spot names the leak. The
empty case floats (~100 g of lift) — weight it under.

## Charging clip
`cid_charger` is a printed ABS sleeve (back face DOWN, no supports) that slides over the rear end of the closed case until its end face seats on the rear face. It holds four Mill-Max `0868-0-15-20-82-14-11-0` loose spring pins on the same 2×2 square, pressing the screw ends at mid stroke (4.7 N in total), and an Adafruit 4090 USB-C breakout in a bay behind it, its socket flush in the clip's back face. Two snap arms in the clip's bottom wall drop bumps into the rear pair of bottom screw counterbores (the clamshell screws at Y118.8) and hold it on (about 10.8 N to pull off, calculated). A groove across the end face's lower-left corner and a slot along the left wall pass the lanyard cord.
1. Solder a short wire into each pin's cup, leading through the cup hole, **before** inserting the pin; the other ends go to the breakout's VBUS, D−, D+ and GND pads. Seen from the clip's end face, with the cord groove at the lower left: VBUS is top-left, D− top-right, D+ bottom-left (next to the groove) and GND bottom-right.
2. Feed the breakout into the bay from the back.
3. Drop each pin into its bore from the clip's end face until its collar seats on the bore floor, and wick epoxy round each sleeve in its bore.
4. Pot the shaft and bay from the back with epoxy, keeping the socket mouth clear.
5. Slide the clip onto the case. Upside down, every pin lands at least 3.5 mm from a screw end's centre (1.6 mm clear of its edge), so a reversed clip shorts nothing.

The 302 stainless springs are present only while the clip is on, when the firmware refuses shots.

## Troubleshooting
| Symptom | Fix |
|---|---|
| Leak at parting line | reseat gasket, even cross-pattern re-torque; still leaking → epoxy the lands (§3) and retest |
| Leak at the laser window or screen seal | RTV bond voided — cut out, clean, re-bond a continuous bead |
| Leak at the rear contacts | a screw's thread sealant has a gap — back the screw out, re-wipe its threads with RTV162, re-drive it, cure and retest |
| Laser won't range | pane back-reflection — seat the module face flush against the bonded pane; keep the pane clear |
| Laser won't seat under the clip | module is backwards — flip it |
| Won't charge | battery NTC (pin 1) not connected |
| Mag cal drifts with the rear screws fitted | a ferrous rear part — replace with brass / non-ferrous |
| Clip won't charge | screw ends wet or tarnished — wipe dry; clip seated upside down (pins miss the screw ends) — flip it |
