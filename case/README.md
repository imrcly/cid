# Case — Waterproof Enclosure

Sealed handheld clamshell for the CID cave-survey instrument. Houses the
[main board](../main-board/), 2.0″ ST7789V LCD, JRT-M88B laser, battery, and the
[keypad](../keypad/). A subsystem separate from the board.

**Full BOM with part numbers + suppliers and step-by-step assembly: [BUILD.md](BUILD.md).**
**Hardware acceptance tests: [BENCH.md](BENCH.md). Flat purchase list: [BOM.md](BOM.md).**

## Design

Sealed rounded clamshell, split flat at **Z ≈ 19** (above the board). Built internals-first — the real
component models are laid out, then the case wraps them.

- **Base half** — main board (34×64), JRT-M88B laser (optics to the front window), battery (on the
  floor, with a compliant non-magnetic foam pad between the cell and the board), and the rear
  charge-contact screws.
- **Top half** — 2.0″ LCD (glass sealed direct to the lid), keypad, and the bonded laser window.

**Parting seal.** A flat 1 mm gasket, cast in Smooth-Sil 940 (40A) in the printed gasket mould from the
keypad's body-silicone pour, on the flat parting land, with a
continuous rib inboard of the screws for higher local squeeze. 10× M3×20 brass screws (driven
bottom-up, each in an Ø8.8 boss in the 3.0 mm side wall) compress it ~25 % around the perimeter and
every screw hole and locate the halves (no registration pins). Realistic rating IPX5–IPX7
(ABS + ≥4 perimeters + an acetone-vapor seal; epoxy on the sealing lands only if a case fails its leak test).

**Screen.** The Waveshare 2inch LCD Module (240×320, ST7789V, 58×35 PCB) sits glass-down in a registration pocket
in the lid ceiling (panel outline + 0.1 mm), with a 0.2 mm silicone bond line between the glass and the
pocket floor. **The silicone bond is the waterproof seal** — no acrylic pane, no foam cushion, no rubber
ring. Alkoxy neutral-cure silicone (RTV162; oxime crazes acrylic, acetoxy corrodes the display flex) fills that bond line
round the opening and is run as a bead around the panel edges. The opening is the active area, 40.80×30.60 mm at the glass, flaring 45° to the outer face. The
module's 4 vendor hex standoffs and their screws come off; the printed `cid_bracket` bears on the PCB
back with a pad and a locating pin at each M2 hole and holds the module in place while the silicone
cures. Its PH2.0 header sits at the front end, so the harness drops through the bracket and runs back
to J5. To replace the display, cut the silicone bead.

**Laser window.** Clear cast-acrylic pane **31×15.6×1.5** (AR) bonded to the front-wall land (bond =
seal) — it drops in through the slot just behind the front wall, then slides forward onto its land.
The laser module is located by features printed into the base: a rigid X-datum wall (with a lip over
the head's top edge) on the RX side, a Z-datum cradle on the floor, and a spring blade on the TX side
whose nub and snap hook push the head onto both datums. The laser's face bears on the bonded pane, and
it is pinned at the rear tail by `cid_laser_clip`.

**Rear contacts.** Four solid-brass M2.5×8 pan-head screws in a 2×2 square at the case centreline (8 mm across, 7 mm up) are driven from
inside through the base's rear wall, each screw's end flush with the flat rear face and acting as the pad. The square sits between the
rear board standoffs, so a straight driver reaches every head in the empty base. Each head clamps a Keystone 4004 tin-plated brass solder
lug against the boss inside, its tab bent over the head and pointing away from the square's centre, with a lead wire soldered through its
tab hole. RTV162 on the threads seals each screw. The four wires run to J1. The pads carry no voltage when the clip is off; the bare brass tarnishes, so wipe the screw ends before charging.

**Charging clip.** `cid_charger` is a printed ABS sleeve that slides over the rear end of the closed case until its end
face seats on the rear face. Four Mill-Max 0868-0-15-20-82-14-11-0 spring pins on the same square press the screw ends, and an Adafruit 4090
USB-C breakout in a bay behind it takes the cable. Two snap arms drop bumps into the rear pair of bottom screw counterbores and
hold it on. A groove and a slot pass the lanyard cord. Upside down, its pins land off the screw ends. Build: [BUILD.md](BUILD.md) "Charging clip".

**Keypad.** One sealed silicone overlay — proud bumps poke through a single window (no per-button holes
through the waterproof face); the window's outer rim carries a 1.5 mm wide × 1.6 mm deep chamfered
funnel that mates the overlay's own outboard seam face into one mud-shedding mitre (not a seal). The
watertight seal is one perimeter bead into one gland on the panel inner face, 1.8 mm outboard of the
window edge. The printed `cid_bracket`'s keypad clamp ring presses the overlay flange up into the
gland and seats the contact PCB at the button stroke gap.
Geometry from `keypad/keypad_params.py`; see [keypad](../keypad/).

**Lanyard.** Ø6 diagonal tunnel through the rear-left corner rail — below the parting and every screw
pocket (zero seal interaction), re-threadable without opening the case.

**Non-ferrous rule.** Every metal part near the magnetometers is brass or non-ferrous. Nothing ferrous rides in the device. The four rear contact screws are solid brass, unplated and fully non-magnetic. The charging clip's 302 stainless springs are present only while charging, when the firmware refuses shots.
Ferrous mass defeats the MMC5983MA hard-iron calibration.

## Cut file (CO2 laser)

Generate with `parametric/gen_window_cutfiles.py` → `out/cid_panes_cut.svg`, 1:1 mm, red hairlines =
cut (K40 Whisperer's vector-cut colour; imports straight into LightBurn too): **clear cast acrylic** —
the laser pane, 31×15.6×1.5 (AR), plus a 25.81×50.16 **screen stand-in blank** cut to the LCD glass
outline, for a leak test before a display is fitted.

## Parting gasket mould

`parametric/cid_gasket_mould.py` → `out/cid_gasket_mould.step`: an open tray with a 1.0 mm pocket shaped
exactly as the parting land (the 3 mm side-wall land + a ring round each of the 10 screw bosses), the
screw holes standing in it as pins. Cast it from the keypad's shot-2 mix (BUILD §1); ~25 % squeeze
installed. The screen is sealed direct with silicone and the laser pane is bonded (no gaskets); the rear
contact screws are sealed by RTV162 on their threads.

## Files

- **[BUILD.md](BUILD.md)** — build guide: full BOM (DigiKey-verified part numbers + suppliers),
  print/cut tables, assembly order, leak test.
- **[BENCH.md](BENCH.md)** — hardware acceptance cards (setup + pass criteria).
- **[BOM.md](BOM.md)** — flat purchase list.

### Case model (`parametric/`, build123d — one build script per part)
- **`cid_params.py`** — shared parameter block + helpers; the single source of truth for dimensions.
- **`cid_{base,top,bracket,laser_clip,charger}.py`** — one build123d script per
  printed part (**5 parts**: `cid_bracket` is the one-piece screen + keypad bracket). Run one to
  regenerate that part, or **`build_all.py`** for all of them. Needs a build123d ≥ 0.11 venv on a **short path** (OCP DLLs fail on
  long Windows paths): `C:/Users/tmiller/b123dv/Scripts/python.exe case/parametric/build_all.py`.
  Writes `out/cid_<part>.step`.
- **`verify_fits.py`** — fit verification: every part-pair intersection, clamshell closure, and
  single-valid-solid checks, against the real component models in `hardware/`. Run after any
  regeneration; expects PASS.
- **`cid_gasket_mould.py`** — the parting-gasket casting tray (tooling), built from `gasket_2d()`;
  `build_all.py` regenerates it with the parts, so it follows any perimeter / screw change.
- **`gen_window_cutfiles.py`** — emits the pane cut-file SVG above, straight from `cid_params.py`
  (re-run it after any pane change).
- `out/` — generated `cid_*.step` (5 printed parts + the gasket mould) + the pane SVG +
  `cid_assembly.step` (coloured full-assembly check, opens in any CAD viewer).

### Component / reference CAD (`hardware/` — drop in to fit-check)
- `main-board3.step` — main board, 34 × 64 × 6.5 mm. Canonical board model.
- `2inch-lcd-module.stp` — canonical front display: Waveshare 2inch LCD Module, 240×320 ST7789V (PCB
  58×35, glass 47.83×34.60, active 40.80×30.60, PH2.0 8-pin side-entry header on the **back**; its 4 hex
  standoffs are removed at assembly).
- `JRT-M88b.stp` — laser module · `GM-NM103450-PCB-filler.stp` — battery · McMaster M3 screw +
  heat-set CAD (assembly renders; the M2.5 screws are drawn at nominal size). *(The 1.5″ OLED, 1.69″ LCD,
  1.9″ LCD, 2.8″ touch LCD and M8-Amphenol STEPs are superseded or rejected, kept for reference only.)*

## Locked design constraints
- **Max envelope 60 × 40 × 150 mm (W × H × L)** — maximums; tighter / hand-appropriate is better.
  As-built smooth shell ≈ **56.5 × 32.5 × 139.3 mm** (W × H × L); the contact screw ends sit flush in the rear face.
- Clamshell split flat at **Z ≈ 19** (above the board, which lives in the base). Flat 1 mm cast gasket on
  the parting land, with a rib inboard of every screw. Side walls are 3.0 mm thick with an Ø8.8 boss
  round each of the 10 clamshell screws; the 10 screws locate the halves (no registration pins).
  Heat-set inserts (10× M3, Ø4.3 CAD) in the top only.
- Fasteners: **16× M2.5×8 brass** pan head, self-tapped into ribbed printed posts (Ø2.2 printed pilots, drilled Ø2.1) + **10× M3×20 brass**
  socket-cap clamshell screws, bottom-up (top exterior featureless). **All brass** — no ferrous parts.
- Rear **flat charge contacts**, splash-proof: four brass screw ends flush with the rear face, threads sealed;
  a snap-on printed charging clip carries USB-C. No ferrous part rides in the device.
- Lanyard: **Ø6 diagonal corner tunnel, rear-left** — nothing proud, re-threadable without opening.
- Battery is non-magnetic. Realistic seal rating IPX5–IPX7.
- **Layout principle: tmiller lays out the parts; the case wraps them.** Treat stated dimensions as
  maxes; no unrequested layout changes.
