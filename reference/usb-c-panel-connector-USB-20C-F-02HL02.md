# Waterproof panel USB-C connector — Xiamen Jinbeili **USB-20C-F-02HL02**

The CID rear-port USB-C receptacle (M11 waterproof panel mount). Datasheet supplied by tmiller
2026-07-14 (vendor 2D drawing, "USB C Jack", scale 4:1). This note is the transcribed record — the
raw vendor PDF/image was pasted in chat and should also be dropped into this folder if a copy is kept.

## Mechanical (all mm; drawing tol: ≤1.5 ±0.1, >1.5 ±0.2, angles ±2°)

| Feature | Value |
|---|---|
| Overall length (flange back → barrel tip) | **16.50** |
| Threaded barrel length | **14.50** |
| Thread | **M11 × 1.0** (major Ø **11.0**) |
| Flange (sealing head) Ø | **13.80** |
| Flange thickness | **2.00** (16.50 overall − 14.50 barrel; `case/hardware/usbport.stp` agrees) |
| Nut | **M11 × 1.0, 14.00 across, 3.00 thick** (the edge view on the right is the nut) |
| Provided nut | **M11 × 1.0 × 14 × 3.0** (metal — CID prints its own NON-FERROUS nut instead) |

### Barrel and anti-rotation flats: measured on the real part
**Caliper, tmiller 2026-11-24, checked on several parts (they match):**

| Feature | Measured |
|---|---|
| Barrel over the thread crests | **10.50** |
| Across the two flats | **9.15** |
| Flat orientation | **parallel to the USB-C opening's long side and to the pigtail's row of wires** |

These govern the case hole. The vendor sources disagree with the part and with each other on the
flats:
- Drawing (`USB-20C-F-02HL02_1.png`, "Panel Cutout" view): Ø11.10 with two parallel flats
  **10.10** apart, flats drawn parallel to the slot. Its side view prints the barrel as Ø10.5.
- `case/hardware/usbport.stp`: barrel Ø10.500, two flats **10.20** apart (each 5.10 from the axis,
  0.15 deep, 2.49 wide), parallel to the slot (`analysis/usb-port-2026-11-24/probe_m11_barrel.py`).
- **Ø13.20** = flange / O-ring seating circle reference (the Ø13.8 flange lands on the panel face around it).

The flats are the anti-rotation key: the case hole carries matching flats, turned the same way as
the barrel's (with the slot horizontal, flats top and bottom), so the barrel cannot spin as the
nut is torqued.

## Pigtail
- Vendor offers **2 / 4 / 5-wire** options. Drawing shows the 2-wire: 红 **V** = red VBUS(+), 黑 **G** = black GND.
- **OUR variant = 6-wire.**

## Electrical
- Rating **30 V / 3 A**; contact resistance ≤ 0.03 Ω; insulation resistance ≥ 100 MΩ @ DC250V;
  withstand voltage 500 VAC; insertion/extraction force 5–20 N; life **10 000 cycles**.

## CID mapping (`case/parametric/cid_params.py`, M11_*)
- `M11_MAJ=11.0` (the printed nut's M11 x 1.0 thread, per the vendor nut), `M11_BARREL_D=10.50`,
  `M11_BARREL_L=14.5`, `M11_FLANGE_REC_D=14.3` (clears the Ø13.8 flange); the 2.0 flange fills the
  2.0 recess.
- Panel through-hole: `M11_HOLE_D=10.70` (10.50 + 0.20) with flats `M11_KEY_AF=9.15` + 0.20 apart,
  top and bottom, cut in `cid_base.py`.
