# HI50 second-source laser — feasibility + swap cost

**Status:** RESEARCH / PROPOSAL — decision-ready for Tim. No hardware/firmware changed.
**Author:** RUN 3 research lane, 2026-07-13.
**Card:** kanban "🔦 HI50 second-source laser feasibility" (teardown mitigation — EOL insurance on the M88B).

---

## Verdict up front

HI50 is a **plausible second source** and a **mechanical drop-in for the correct
flavor**, but it is **not** a pin-and-voltage drop-in. Three gates decide the swap
cost:

1. **Electrical — the rail overvolts the fitting flavor.** The HI50 variant that
   *mechanically fits* CID's laser bay (Hi-AT 45 mm) is specced **2.0–3.0 V**; the
   current rail is **AP2112K-3.3 (+3V3_LASER)**. 3.3 V is over its stated 3.0 V max.
   And **AP2112K has no 3.0 V bin** — the card's assumed "AP2112K-3.0" does not
   exist. So an HI50 build needs a deliberate rail decision, not a part-number typo
   fix.
2. **Mechanical — only the 45 mm flavor fits.** Two HI50 datasheets exist with
   *different dimensions*. The 45×25×12 Hi-AT original fits the bay; the 49 mm
   WAVGAT reseller flavor is too long. And the fitting flavor is the one that wants
   ≤3.0 V (gate 1). A physical sample must confirm the on-module buzzer + rear
   header + clip geometry.
3. **Firmware — different protocol, one driver seam.** M88B is binary; HI50 is
   19200-8N1 ASCII. Self-contained: add an `hi50` backend behind a common laser
   interface. Moderate, low-risk.

**Bottom line:** feasible as a **build-variant second source** (same board, same
case, populate-option LDO + firmware backend) — **if** a physical HI50 sample
passes a fit/level bench check. It is *not* a zero-touch swap. Full detail below.

---

## 1. The two HI50 datasheets disagree — and it's load-bearing

There are two "HI50" documents, and they specify **different** dimensions **and**
different voltage ranges. This is the single most important fact in this doc.

| Spec | Hi-AT original (`hi-50old.pdf`; module marked **703A**) | WAVGAT reseller (`reference/hi-50.pdf`) | M88B (current, `reference/jrt-m88b.pdf` + m88x manual) |
|---|---|---|---|
| Size (mm) | **45 × 25 × 12** (without screen) | 25 × 49 × 13 | **45 × 25 × 12 ±1** |
| Supply | **2.0–3.0 V** (120–300 mA) | DC 2.5–3.3 V, 300 mA+ (routine 3.0, abs 5.5) | 3.0–3.3 V (300 mA+); abs 3.5; "don't use >3.3 V" |
| Range | 0.02–50 m | 0.03–40 m | 0.03–60 m |
| Accuracy | ±1 mm | ±1 mm | ±1 mm |
| Wavelength | Class II 635 nm | Class II 620–690 nm <1 mW | Class II 620–690 nm |
| Signal levels | TXD/RXD (ASCII) | **TXD/RXD open-drain, no internal pullups**; PWREN max 4.0 | binary UART |
| Protocol | 19200 8N1 ASCII | 19200 8N1 ASCII | binary |

The **703A**-cored Hi-AT unit is the '703a' the card refers to. **The flavor that
fits the bay (45 mm) is the 2.0–3.0 V one; the flavor that tolerates 3.3 V
(WAVGAT) is 49 mm and does not fit.** You cannot have both "fits" and "tolerates
the existing rail" from one part. → the rail question is unavoidable for an HI50 build.

*(No standalone '703a' datasheet exists in `reference/`; the 703A marking appears
only in the `hi-50old` module photo. If Tim has a separate 703A datasheet, its
exact Vmax should override the Hi-AT 3.0 V figure used here.)*

---

## 2. Electrical fit — rail + signal levels

### 2a. The rail (VCC)
Current: **U13 = AP2112K-3.3TRG1** (SOT-23-5), output `+3V3_LASER`, enable
`LASER_EN` (P1.15, R7 100 k pulldown). Serves M88B at its 3.0–3.3 V nominal.

Feeding a 2.0–3.0 V HI50 from a 3.3 V rail is an overvolt (≈+0.3 V over its stated
max). Options, with BOM/board impact:

| # | Rail option | Board change | M88B still works? | Notes |
|---|---|---|---|---|
| A | **AP2112K-2.6 bin** on HI50 builds (same SOT-23-5 footprint) | **BOM populate-option only** (no layout change) | ⚠ 2.6 V is below M88B's 3.0 V nominal — M88B needs the -3.3 bin | Cleanest: U13 becomes a per-laser build variant. HI50 gets 2.6 V (inside 2.0–3.0 ✓). |
| B | AP2112K-2.5 bin | BOM populate-option | same caveat as A | 2.5 V, more margin under 3.0 max, less headroom over the ~2.2 V brownout. |
| C | Series Schottky (~0.3 V) from +3V3 → HI50 VCC | +1 part, small layout | Yes (diode only on HI50 path) | Drop varies with current/temp; crude. Avoid if a bin swap is available. |
| D | Swap LDO family to a true **3.0 V** bin (e.g. **XC6220B301**, `reference/XC6220.pdf`) | **footprint change** (XC6220 = SOT-25) → mini-respin of U13 | Marginal-high for HI50 (3.0 = its max), fine for M88B (3.0 in-range) | A single 3.0 V rail could serve *both* lasers at their overlap, but costs a footprint change and runs each at an extreme. |
| E | "AP2112K-3.0" | — | — | **Does not exist.** AP2112K bins = 1.2/1.8/2.5/2.6/3.3 only (`reference/AP2112.txt`). Remove from consideration. |

**Recommended for evaluation: Option A** (AP2112K-2.6 populate-option) — zero
layout change, keeps the board single-SKU, makes U13 a per-laser build choice.
Its cost is that the board can't run *both* lasers from one populated bin (2.6 V is
too low for M88B's 3.0 V nominal), so "second source" here means "board supports
either laser via a populate choice," not "hot-swap either module on one built board."

### 2b. The signal levels (the second overvolt, easy to miss)
`LASER_TX` = nRF P1.13 → HI50 RXD via 1 k R26, driven **push-pull at rail-of-nRF
(3.3 V)**. HI50 RXD abs-max = VCC + 0.3. On a 2.6 V HI50 rail that's **2.9 V max**,
but the nRF pushes 3.3 V → **signal overvolt** (the 1 k limits current into the
HI50 ESD clamp, but it's out of spec). The WAVGAT sheet explicitly notes RXD is
**open-drain with no internal pullups**.

Clean fix for an HI50 build: drive `LASER_TX` as **open-drain with a pullup to
`+3V_LASER`** (so the line never exceeds the HI50 rail). `LASER_RX` (P1.12 ← TXD)
already has a 10 k pullup (R25) to the laser rail, which suits HI50's open-drain
TXD. So: **RX side already HI50-friendly; TX side needs open-drain + rail pullup**
(a firmware pin-config change + possibly a pullup resistor footprint on TX). If the
rail is kept at 3.0–3.3 (Option D), the TX overvolt largely goes away — another
point for D if a single dual-laser board is the goal.

---

## 3. Mechanical fit

Laser bay (from `case/parametric/cid_params.py`): envelope **X8.4–34.4 (26.0 W) ×
Y2–48.8 (46.8 L) × Z1–14 (13 H)**; clip `SEAT_Z` = 11.5 on the short rear tail;
aperture 25×12 at CX21.5/CZ7.5; AR pane 31×15.6×1.5; module face 0.2 behind pane;
`LAS_DY` +1.15.

| HI50 flavor | W×L×H | Fits 26.0 × 46.8 × 13 bay? |
|---|---|---|
| Hi-AT 45 × 25 × 12 | 25 W · 45 L · 12 H | ✅ same envelope class as M88B (45×25×12±1) — **candidate drop-in** |
| WAVGAT 25 × 49 × 13 | 25 W · **49 L** · 13 H | ❌ 49 L > 46.8 bay; 13 H = bay max (no slack) |

**Verify on a physical sample (cannot be settled from datasheets):**
- The HI50 photos show a **piezo buzzer on the module top** + a **rear pin
  header**. Confirm the buzzer dome and header clear the bay ceiling (Z13) and the
  clip bridge; confirm the aperture/optical-axis height matches CZ7.5.
- The clip (`SEAT_Z` 11.5, short rear tail) was cut for M88B's body; an HI50's
  header/buzzer may need a clip/tail variant. Same 45×25×12 class suggests it's
  close, but this is a **fit-check-on-sample** item, not a paper pass.
- Magnetics: the on-module buzzer is (like CID's BZ1) presumably a non-magnetic
  piezo — confirm with a magnet-tug + µT stream at the cluster on the sample, per
  the BENCH-PLAN B-1 method. The laser sits far from the mag cluster, so low risk.

---

## 4. Protocol / driver delta + a common seam

| | M88B (current `drivers/m88b`) | HI50 |
|---|---|---|
| UART | binary, 0x55 auto-baud, 0xAA framing | 19200 8N1 **ASCII** |
| Turn on / dot | binary cmd | `O` (open/on) |
| Turn off | binary cmd | `C` (close/off) |
| Range | binary reply, SQ inverted (lower=better) | `F`/`M`/`D` → `F: 3.308m,1385` (metres + signal) |
| Status | — | `S: 26.0'C,3.2V` (temp + supply voltage!) |
| Version | — | `V:11047400032,47843` |
| Errors | binary error codes → plain English | ASCII `:Er01!` … `:Er17!` |

HI50 has a working in-repo example (recovered from git
`cdcaeb7:firmware/HL50_Example/HL50_Example.ino`) — the ASCII command/response
handling is already demonstrated. HI50's `S` response even reports supply voltage,
a free brownout/health signal M88B lacks.

**Proposed driver seam (sketch — not implemented):** the firmware already isolates
the laser as `m88b::`. Introduce a thin common interface and select the backend at
compile time:

```
// laser.h  (new, ~1 header)
namespace laser {
  bool on();                        // aiming dot / power-on
  bool off();                       // rail-safe off
  struct Range { float dist_m; int quality; int err; bool ok; };
  Range measure();                  // one ranged shot, normalised units
  const char* errText(int err);     // plain-English (existing pattern)
}
// build flag LASER_BACKEND = M88B | HI50 picks m88b_impl.cpp or hi50_impl.cpp
```

`shot.cpp`, the TEST console, and pointer-hold call `laser::` instead of `m88b::`.
Quality is normalised so the SQ flag logic (`FLAG_LASER`, laser_sq in the shot
record + CSV) stays backend-agnostic; each backend maps its native signal metric.
This keeps the SAP6 wire format, the record-v2 log, and the flag pipeline
**unchanged** — the swap is contained to one driver file + a build flag.

---

## 5. Sourcing reality check (the actual point of "second source")

- **M88B:** JRT Measurement. Single-source; per-state current draw unpublished
  (JRT email drafted, `firmware/jrt-m88b-email-draft.md`). The EOL worry that
  spawned this card.
- **HI50:** Hi-AT Technology (original, 703A) / WAVGAT (reseller). Older module,
  widely resold on AliExpress-class channels. **Honest caveat:** HI50 being a
  *different* single-source (or a grey-market reseller part) is not automatically
  *better* EOL insurance than M88B — it's a **diversification**, not a guaranteed
  long-life part. Its value is optionality: if JRT M88B goes EOL mid-production,
  the board+case+firmware already support a populate-and-flash switch to HI50
  instead of a respin. That optionality is the deliverable, and it is cheap to
  keep *ready* (this doc + the driver seam) without committing to it now.

---

## 6. Swap cost — board / case / firmware

| Domain | Cost to make CID **HI50-ready** (optionality) | Cost to **actually ship** HI50 |
|---|---|---|
| **Board** | none now (document the U13 bin populate-option + TX open-drain note) | 1 BOM line (U13 → -2.6 bin) + optional TX-pullup footprint; **no respin** if Option A; a mini-respin only if Option D (3.0 V LDO family) |
| **Case** | none | none if Hi-AT 45 mm passes the sample fit-check; a clip/tail variant only if the buzzer/header interferes |
| **Firmware** | small: add the `laser::` seam now, M88B behind it | add `hi50_impl.cpp` (ASCII backend) + set the build flag; contained to one file |
| **Bench** | — | one HI50 sample: level/rail check + bay fit + magnet/µT + a ranged-shot accuracy spot-check |

**Recommendation:** do the **cheap optionality now** (adopt the `laser::` seam in
the next firmware touch; add the U13 populate-option + TX note to the board notes)
so that *if* M88B EOLs, the swap is a populate-and-flash, not a redesign. **Do not**
buy/commit HI50 until a sample clears the fit/level bench — the two-datasheet
dimension/voltage conflict makes a paper-only commit unsafe.

---

## 7. Open questions for Tim (forks)

1. **Rail strategy fork:** Option A (AP2112K-2.6 populate-option, board stays
   single-SKU, but a built board runs one laser or the other — not both) vs
   Option D (3.0 V LDO family, footprint change, one board runs either laser at
   their voltage overlap). A is cheaper; D is a truer hot-swap. *(FORK.)*
2. **Commit level:** build the `laser::` seam now as insurance (recommended), or
   leave HI50 as paper-only until M88B actually shows EOL signs? *(FORK.)*
3. **Sample:** order one HI50 (which flavor — confirm 45 mm Hi-AT/703A, not the
   49 mm WAVGAT) for the fit/level bench? *(FYI — needed before any real commit.)*
4. If you have a separate **703A datasheet**, its exact Vmax should replace the
   Hi-AT 3.0 V figure that drives the whole rail analysis. *(FYI.)*

---

## Sources (all in-repo unless noted)

- `reference/hi-50.pdf` (WAVGAT reseller HI50, 25×49×13, 2.5–3.3 V, open-drain TXD/RXD).
- `hi-50old.pdf` (Hi-AT Technology HI50, 45×25×12, 2.0–3.0 V, module marked 703A) — present in sibling worktrees; scratchpad `hi50old_p1..p4.png`.
- `reference/jrt-m88b.pdf` + `reference/jrt-m88x-series-user-manual.pdf` (M88B current laser, 3.0–3.3 V, binary).
- `reference/AP2112.txt` (AP2112K bins: 1.2/1.8/2.5/2.6/3.3 — **no 3.0**; 600 mA).
- `reference/XC6220.pdf` (XC6220 LDO family — has a 3.0 V bin, SOT-25).
- HI50 protocol example: git `cdcaeb7:firmware/HL50_Example/HL50_Example.ino` (19200 8N1 ASCII).
- Board facts: `main-board/` schematic/PCB (U13 AP2112K-3.3, LASER_EN P1.15, LASER_TX P1.13/R26, LASER_RX P1.12/R25); `case/parametric/cid_params.py` (laser bay envelope).
- Firmware: `firmware/cid/src/drivers/m88b*` (current laser driver namespace).
