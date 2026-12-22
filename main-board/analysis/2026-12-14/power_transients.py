"""Two +5 V / +3V3 edges on main board v3, stepped in time (Euler, no SPICE needed for 3 to 5 states).

1. Display switch-on: Q1 connects the 2inch module's 1 uF to +3V3, with and without a gate-source capacitor.
2. Hot plug: the charging clip lands on the rear contacts with 5.25 V on it.
Q1 model: Id = K (Vgs - Vt)^2 saturated, fitted to DMP2045U p.3 Fig. 1 (3 A at 1.2 V, 8 A at 1.5 V), and triode below that.
"""
import math

K, VT = 13.3, 0.726


def q1(vgs, vds):
    ov = vgs - VT
    if ov <= 0 or vds <= 0:
        return 0.0
    return K * ov * ov if vds >= ov else K * (2 * ov - vds) * vds


def display(c_gs, c_bank, v0=3.3, r_gate=1100.0, c_mod=1e-6, ldo_limit=0.22, t_ldo=5e-6, load=0.04, dt=2e-9, t_end=1.2e-3):
    """Lowest +3V3 and peak Q1 current. The regulator: limit 220 mA minimum (ADP151 p.3), 5 us response assumed."""
    vb, vd, vgs, i_ldo, t = v0, 0.0, 0.0, load, 0.0
    cg = c_gs + 634e-12
    low, peak = vb, 0.0
    while t < t_end and not (vd > 0.98 * vb and t > 20e-6 and vb > v0 - 0.01):
        i = q1(vgs, vb - vd)
        dvd = i / c_mod
        vgs += dt * ((vb - vgs) / r_gate - 66e-12 * max(dvd, 0)) / cg
        want = min(ldo_limit, max(0.0, load + (v0 - vb) * 20))
        i_ldo += dt * (want - i_ldo) / t_ldo
        vb += dt * (i_ldo - load - i) / c_bank
        vd += dt * dvd
        low, peak, t = min(low, vb), max(peak, i), t + dt
    return low, peak


def hotplug(l, r, c10, c9, v=5.25, r8=2.2, clamp=False, dt=1e-9, t_end=60e-6):
    """Peak at the VBUS net and at U4's VBUS pin. clamp adds U5 (USBLC6-2SC6 p.4: 6.1 V, 0.5 ohm). The charger's load is left out (it lowers both)."""
    i = vb = vu = t = 0.0
    pk_b = pk_u = 0.0
    while t < t_end:
        i += dt * (v - i * r - vb) / l
        i8 = (vb - vu) / r8
        i5 = max(0.0, (vb - 6.1) / 0.5) if clamp else 0.0
        vb += dt * (i - i8 - i5) / c10
        vu += dt * i8 / c9
        pk_b, pk_u, t = max(pk_b, vb), max(pk_u, vu), t + dt
    return pk_b, pk_u


if __name__ == "__main__":
    # known answers: no regulator and an instant switch is charge sharing; an undamped LC step doubles
    low, _ = display(0, 18.5e-6, ldo_limit=0.0, load=0.0, t_end=30e-6)
    assert abs(low - 3.3 * 18.5 / 19.5) < 0.01, low
    assert abs(hotplug(1e-6, 1e-3, 1e-6, 1e-6, r8=1e6)[0] / 5.25 - 2) < 0.03
    print("display switch-on (U1/U2 need 2.80 V)")
    for c_gs in (0, 10e-9, 47e-9, 100e-9):
        n, pn = display(c_gs, 18.5e-6)
        w, pw = display(c_gs, 9.25e-6, v0=3.2175)
        print(f"  gate-source {c_gs*1e9:5.0f} nF: nominal {n:.2f} V, worst case {w:.2f} V, peak {pn:.1f} A")
    print("  with R28 changed from 1 k to 10 k")
    for c_gs in (0, 10e-9, 47e-9, 100e-9):
        w, pw = display(c_gs, 9.25e-6, v0=3.2175, r_gate=10100.0, dt=5e-9, t_end=4e-3)
        print(f"  gate-source {c_gs*1e9:5.0f} nF: worst case {w:.2f} V, peak {pw:.2f} A")
    # Q1 is off at VGS(th) (250 uA): 0.3 V minimum (DMP2045U p.2), taken as 0.22 V for a warm part; C35 +10 %, resistors +1 %
    r = 1 / (1 / 10.1e3 + 1 / 101e3)
    print(f"  switch-off with 100 nF: gate below threshold after {r * 110.6e-9 * math.log(3.3 * 100 / 110 / 0.22) * 1e3:.1f} ms (display.cpp OFF_MS)")
    print("hot plug (U4 VBUS abs max 5.8 V; U10 EN2, half of VBUS through R31/R32, abs max 7 V; U10 IN 28 V)")
    for name, l, r in (("0.3 m lead", 0.2e-6, 0.1), ("1 m cable", 0.6e-6, 0.25), ("2 m cable", 1.2e-6, 0.4)):
        for v in (5.25, 5.5):
            for c10, c9 in ((1.1e-6, 2.58e-6), (0.5e-6, 2.3e-6)):  # C9 at 5 V: TDK C1608X5R1E475K080AC, nominal and -10 %
                bare, _ = hotplug(l, r, c10, c9, v)
                b, u = hotplug(l, r, c10, c9, v, clamp=True)
                print(f"  {name}, {v:.2f} V, C10 {c10*1e6:.1f} uF, C9 {c9*1e6:.2f} uF: VBUS {b:.2f} V ({bare:.2f} V without U5), EN2 {b/2:.2f} V, U4 pin {u:.2f} V")
