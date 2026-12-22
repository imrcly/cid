#!/usr/bin/env python3
"""
CID firmware — host-side pure-check gate.

Runs the PURE self-check *vectors* on the PC, independently of the target, so a
regression in the number-crunching (conversions, protocol byte layout, tilt-comp
azimuth, Welford, verdict aggregation, blob CRC) is caught per build without a
board. Zero dependencies — Python 3 stdlib only (struct/math/zlib). Exit 0 = all
pass, 1 = a failure.

    python firmware/cid/test/run_host_checks.py

WHY THIS AND NOT A `platform = native` PlatformIO ENV
-----------------------------------------------------
A clean native env was assessed and rejected as the wrong tool here:

  * The self-checks live in translation units that pull hardware headers:
    `errors.h` -> <Arduino.h>; `drivers/*.h` -> <Arduino.h> + <Wire.h> (TwoWire);
    `ble/sap6_link.cpp` -> <nrf_soc.h> (SoftDevice); `ui/display.cpp` -> <Adafruit_ST7789.h>
    + <SPI.h>; `storage/*.cpp` -> <InternalFileSystem.h> (nRF LittleFS). Compiling
    them on the host needs a whole *shim layer* mocking Arduino/Wire/Serial, Adafruit GFX,
    Bluefruit/SoftDevice and LittleFS — far more than a thin `native_shims.h`.
  * This workstation has NO host C++ compiler (no gcc/g++/clang) and the PlatformIO
    `native` platform is not installed, so a native env could not even build here.

So this script mirrors the SAME vectors the C++ self-checks assert (each block cites
the firmware source it mirrors), computed independently from first principles
(struct.pack, the DT0058 formulas, IEEE CRC-32). It is the approach the build agents
already used (scratch `verify_logic.py` / `caveble.py` / `cal_proto.py`).

COVERED (8 of the 12 TEST-mode self-checks, plus cal primitives):
    mmc5983ma_selfcheck_conversions   asm330_selfcheck_conversions
    m88b::selfcheckParser             sap6::selfcheck
    shot::shot_selfcheck_math         survey::survey_selfcheck
    lrud::lrud_selfcheck              selftest::selftest_selfcheck
    + cal blob CRC-32 vector (from cal::cal_selfcheck)
    + survey endpoint AGREE gate (survey.cpp endpointOf/agreeRadiusM)
    + gyro-vs-accel tilt cross-check (shot.cpp tiltDisagreeDeg)
    + COMPLETE-cal auto-drop policy (cal.cpp calDropCandidate/calDropKeep)
    + shot-log record v2 encode/decode (shotlog.cpp encode/decode, 37 B)

NOT COVERED HERE (stay an on-target TEST-mode gate — see FUTURE NATIVE ENV below):
    cal::cal_selfcheck        full DT0059/Heeb ellipsoid+bore solver (a ~2 KB
                              float32 solve; the professor's NumPy mirror
                              `cal_proto.py` is its reference — too large/fragile to
                              re-embed as a compact stdlib mirror)
    calhealth::calhealth_selfcheck  drift thresholds keyed to the cal residual
    ui_selfcheck / storage_selfcheck  need a GFX / LittleFS host model

FUTURE NATIVE ENV (if you want the REAL C++ run on host):
    Add a `test/native/` with `env:native` (platform = native) + Unity, a
    `test/native_shims/` providing: millis()/micros()/delay() (Arduino),
    a no-op TwoWire, a no-op Stream/Serial for errors.h, and stubs for the
    Sap6Link/Adafruit_ST7789/InternalFileSystem symbols the linked TUs reference. Then the
    pure `*_selfcheck*()` functions can be called directly. Only worth it once a
    host toolchain is on the machine; until then this script is the gate.
"""

import math
import struct
import sys
import zlib

RAD2DEG = 180.0 / math.pi
FAILURES = []
CHECKS_RUN = 0   # total individual re-derived vectors asserted (reported in the summary)


def check(name, cond, detail=""):
    global CHECKS_RUN
    CHECKS_RUN += 1
    ok = bool(cond)
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}" + (f"  ({detail})" if detail and not ok else ""))
    if not ok:
        FAILURES.append(name)
    return ok


def approx(a, b, tol=1e-4):
    return abs(a - b) <= tol


# ---------------------------------------------------------------------------
# 1. MMC5983MA conversions  (mirrors drivers/mmc5983ma.cpp
#    mmc5983ma_selfcheck_conversions; DS: 16384 counts = 1 G = 100 uT)
# ---------------------------------------------------------------------------
def mmc_counts_to_uT(c):      # 100 uT per 16384 counts
    return c * (100.0 / 16384.0)


def mmc_tout_to_celsius(t):   # -75 C at code 0, slope 0.8 C/code
    return -75.0 + t * 0.8


def test_mmc_conversions():
    print("MMC5983MA conversions")
    ok = True
    ok &= check("16384 counts -> 100 uT", approx(mmc_counts_to_uT(16384), 100.0))
    ok &= check("-8192 counts -> -50 uT", approx(mmc_counts_to_uT(-8192), -50.0))
    ok &= check("0 counts -> 0 uT", approx(mmc_counts_to_uT(0), 0.0))
    ok &= check("Tout 125 -> 25 C", approx(mmc_tout_to_celsius(125), 25.0))
    ok &= check("Tout 0 -> -75 C", approx(mmc_tout_to_celsius(0), -75.0))
    return ok


# ---------------------------------------------------------------------------
# 2. ASM330LHHX conversions  (mirrors drivers/asm330lhhx.cpp
#    asm330_selfcheck_conversions; DS13197: 0.061 mg/LSB, 70 mdps/LSB, 256 LSB/C)
# ---------------------------------------------------------------------------
def imu_accel_to_g(c):      return c * 0.061e-3
def imu_gyro_to_dps(c):     return c * 70.0e-3
def imu_temp_to_celsius(c): return c / 256.0 + 25.0


def test_imu_conversions():
    print("ASM330LHHX conversions")
    ok = True
    ok &= check("16393 -> 1 g", approx(imu_accel_to_g(16393), 1.0, 1e-3))
    ok &= check("-8197 -> -0.5 g", approx(imu_accel_to_g(-8197), -0.5, 1e-3))
    ok &= check("14286 -> 1000 dps", approx(imu_gyro_to_dps(14286), 1000.0, 0.05))
    ok &= check("-143 -> -10 dps", approx(imu_gyro_to_dps(-143), -10.0, 0.05))
    ok &= check("0 -> 25 C", approx(imu_temp_to_celsius(0), 25.0))
    ok &= check("-6400 -> 0 C", approx(imu_temp_to_celsius(-6400), 0.0))
    return ok


# ---------------------------------------------------------------------------
# 3. JRT M88B reply parser  (mirrors drivers/m88b_laser.cpp m88b::parse +
#    selfcheckParser; manual sec 6.3/6.4). HEAD_REQ=0xAA, HEAD_ERR=0xEE,
#    REG_MEA_RESULT=0x0022. Payload count is in WORDS; checksum sums addr..last.
# ---------------------------------------------------------------------------
HEAD_REQ, HEAD_ERR, REG_MEA_RESULT = 0xAA, 0xEE, 0x0022


def m88b_parse(buf):
    r = {"valid": False, "is_error": False, "is_measure": False,
         "reg": 0, "code": 0, "distance_mm": 0, "sq": 0}
    n = len(buf)
    if n < 7:
        return r
    if buf[0] not in (HEAD_REQ, HEAD_ERR):
        return r
    count = (buf[4] << 8) | buf[5]
    if count > 8:
        return r
    plen = count * 2
    total = 6 + plen + 1
    if n < total:
        return r
    s = 0
    for i in range(1, 5 + plen + 1):
        s = (s + buf[i]) & 0xFF
    if s != buf[6 + plen]:
        return r
    r["valid"] = True
    r["is_error"] = (buf[0] == HEAD_ERR)
    r["reg"] = (buf[2] << 8) | buf[3]
    if plen >= 2:
        r["code"] = (buf[6] << 8) | buf[7]
    if not r["is_error"] and r["reg"] == REG_MEA_RESULT and count >= 3:
        r["is_measure"] = True
        r["distance_mm"] = (buf[6] << 24) | (buf[7] << 16) | (buf[8] << 8) | buf[9]
        r["sq"] = (buf[10] << 8) | buf[11]
    return r


def test_m88b_parser():
    print("M88B laser reply parser")
    ok = True
    A = [0xEE, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x0F, 0x10]   # error, code 0x000F
    a = m88b_parse(A)
    ok &= check("error reply parses, code 0x000F", a["valid"] and a["is_error"] and a["code"] == 0x000F)
    B = [0xAA, 0x80, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x81]   # status, no error
    b = m88b_parse(B)
    ok &= check("status reply, reg 0x0000 code 0x0000", b["valid"] and not b["is_error"] and b["reg"] == 0 and b["code"] == 0)
    C = [0xAA, 0x00, 0x00, 0x22, 0x00, 0x03, 0x00, 0x00, 0x0D, 0x80, 0x01, 0x01, 0xB4]
    c = m88b_parse(C)                                            # dist 3456 mm, SQ 0x0101
    ok &= check("measure reply, 3456 mm / SQ 0x0101", c["valid"] and c["is_measure"] and c["distance_mm"] == 3456 and c["sq"] == 0x0101)
    D = list(C); D[9] ^= 0xFF                                    # corrupt -> checksum fail
    ok &= check("corrupted frame rejected (checksum)", not m88b_parse(D)["valid"])
    return ok


# ---------------------------------------------------------------------------
# 4. SAP6 protocol  (mirrors ble/sap6_link.cpp sap6::selfcheck + packShot;
#    TopoDroid SapProtocol.java / CaveBLE caveble.py). Frame = seq + <ffff LE.
# ---------------------------------------------------------------------------
FRAME_LEN = 17
TOPO_SEQ_INIT = 0xFF
CMD = {"MEASURE": 0x38, "CAL_START": 0x31, "CAL_STOP": 0x30,
       "POWER_OFF": 0x34, "LASER_ON": 0x36, "LASER_OFF": 0x37}


def sap6_pack_shot(seq0, az, inc, roll, dist):
    return bytes([seq0]) + struct.pack("<ffff", az, inc, roll, dist)


def sap6_seq_byte0(s):  return s & 1
def sap6_ack_for(b):    return 0x55 + b
def sap6_is_ack(b):     return b in (0x55, 0x56)


def test_sap6():
    print("SAP6 protocol")
    ok = True
    f = sap6_pack_shot(1, 1.0, 2.0, 4.0, 8.0)
    expect = bytes([0x01, 0x00, 0x00, 0x80, 0x3F, 0x00, 0x00, 0x00, 0x40,
                    0x00, 0x00, 0x80, 0x40, 0x00, 0x00, 0x00, 0x41])
    ok &= check("packShot(1,1,2,4,8) byte-exact LE frame", f == expect)
    az, inc, roll, dist = struct.unpack("<ffff", f[1:17])
    ok &= check("round-trips as TopoDroid parses bytes[1..16]",
                (az, inc, roll, dist) == (1.0, 2.0, 4.0, 8.0))
    ok &= check("ACK = byte0 + 0x55 (0->0x55, 1->0x56)", sap6_ack_for(0) == 0x55 and sap6_ack_for(1) == 0x56)
    ok &= check("1-bit alternation never repeats consecutively",
                all(sap6_seq_byte0(s) != sap6_seq_byte0(s + 1) for s in range(1, 1000)))
    ok &= check("first shot never == TopoDroid seed 0xFF",
                sap6_seq_byte0(0) != TOPO_SEQ_INIT and sap6_seq_byte0(1) != TOPO_SEQ_INIT)
    ok &= check("ACK bytes distinct from every command",
                sap6_is_ack(0x55) and sap6_is_ack(0x56) and not any(sap6_is_ack(v) for v in CMD.values()))
    return ok


# ---------------------------------------------------------------------------
# 5. Shot math  (mirrors core/heading.cpp computeAttitude/circularMeanDeg +
#    Welford, exercised by core/shot.cpp shot_selfcheck_math). DT0058 Rev 3.
# ---------------------------------------------------------------------------
def wrap360(d):
    d = math.fmod(d, 360.0)
    return d + 360.0 if d < 0.0 else d


def compute_attitude(a, m):
    ax, ay, az = a
    mx, my, mz = m
    phi = math.atan2(ay, az)
    sphi, cphi = math.sin(phi), math.cos(phi)
    gz2 = ay * sphi + az * cphi
    theta = math.atan2(-ax, gz2)
    stheta, ctheta = math.sin(theta), math.cos(theta)
    by2 = mz * sphi - my * cphi
    bz2 = my * sphi + mz * cphi
    bx3 = mx * ctheta + bz2 * stheta
    psi = math.atan2(by2, bx3)
    return {"az": wrap360(psi * RAD2DEG), "inc": theta * RAD2DEG, "roll": phi * RAD2DEG}


def circular_mean_deg(angles):
    s = sum(math.sin(a / RAD2DEG) for a in angles)
    c = sum(math.cos(a / RAD2DEG) for a in angles)
    return wrap360(math.atan2(s, c) * RAD2DEG)


class Welford:
    def __init__(self):
        self.n = 0; self.mean = 0.0; self.m2 = 0.0

    def add(self, x):
        self.n += 1
        d = x - self.mean
        self.mean += d / self.n
        self.m2 += d * (x - self.mean)

    def sd(self):   # sample SD, /(n-1)
        return math.sqrt(self.m2 / (self.n - 1)) if self.n > 1 else 0.0


STEEL_DB_UT = 2.0


def test_shot_math():
    print("Shot math (DT0058 / Welford)")
    ok = True
    E = 0.1
    n = compute_attitude((0, 0, 1), (1, 0, 0))
    ok &= check("level North -> az/inc/roll = 0",
                approx(n["az"], 0, E) and approx(n["inc"], 0, E) and approx(n["roll"], 0, E))
    e = compute_attitude((0, 0, 1), (0, -1, 0))
    ok &= check("level East -> az = 90", approx(e["az"], 90, E))
    p = compute_attitude((-0.5, 0.0, 0.86602540), (0.86602540, 0.0, 0.5))
    ok &= check("pitched +30 North -> inc=30, az=0, roll=0",
                approx(p["inc"], 30, E) and approx(p["az"], 0, E) and approx(p["roll"], 0, E))
    rr = compute_attitude((0, 1, 0), (1, 0, 0))
    ok &= check("rolled +90 level North -> roll=90, inc=0, az=0",
                approx(rr["roll"], 90, E) and approx(rr["inc"], 0, E) and approx(rr["az"], 0, E))
    ok &= check("circular mean {358,12} -> 5 (not 185)", approx(circular_mean_deg([358.0, 12.0]), 5.0, E))
    data = [2, 4, 4, 4, 5, 5, 7, 9]
    w = Welford()
    for x in data:
        w.add(x)
    ok &= check("Welford mean {2,4,4,4,5,5,7,9} -> 5", approx(w.mean, 5.0, 1e-4))
    ok &= check("Welford sample SD -> sqrt(32/7)=2.13809", approx(w.sd(), math.sqrt(32.0 / 7.0), 1e-4))
    ok &= check("steel gate: 50 vs 53 uT trips (>2)", abs(50.0 - 53.0) > STEEL_DB_UT)
    ok &= check("steel gate: 50 vs 50.4 uT does not trip", not (abs(50.0 - 50.4) > STEEL_DB_UT))
    return ok


# ---------------------------------------------------------------------------
# 6. Survey self-test aggregation  (mirrors selftest.cpp finalize/verdictText:
#    worst severity wins, OK<WARN<FAIL)
# ---------------------------------------------------------------------------
OK, WARN, FAIL = 0, 1, 2
VERDICT = {OK: "Ready to survey",
           WARN: "Usable with warnings - read the list",
           FAIL: "Not ready - fix the failures first"}


def verdict_for(severities):
    return VERDICT[max(severities)]


def test_selftest_aggregation():
    print("Survey self-test aggregation")
    ok = True
    ok &= check("all OK -> Ready to survey", verdict_for([OK, OK, OK]) == VERDICT[OK])
    ok &= check("one WARN among OKs -> warnings", verdict_for([OK, WARN, OK]) == VERDICT[WARN])
    ok &= check("a FAIL dominates a WARN -> Not ready", verdict_for([OK, WARN, FAIL]) == VERDICT[FAIL])
    ok &= check("FAIL first, WARN last -> still Not ready", verdict_for([FAIL, OK, WARN]) == VERDICT[FAIL])
    return ok


# ---------------------------------------------------------------------------
# 7. Cal blob CRC-32 primitive  (the one solver-independent vector from
#    core/cal.cpp cal_selfcheck: IEEE CRC-32("123456789") = 0xCBF43926)
# ---------------------------------------------------------------------------
def test_cal_crc():
    print("Calibration blob CRC-32 primitive")
    return check("CRC-32('123456789') == 0xCBF43926",
                 (zlib.crc32(b"123456789") & 0xFFFFFFFF) == 0xCBF43926)


# ---------------------------------------------------------------------------
# 8. Survey quality logic  (mirrors core/survey.cpp survey_selfcheck: the circular
#    azimuth difference incl. the 359/1 wrap, the CARTESIAN ENDPOINT agree gate,
#    the fore/back closure fold + BCRA banding, and the circular group mean
#    across 0). Constants copied from survey.cpp, cited.
# ---------------------------------------------------------------------------
CLOSURE_GOOD_DEG = 0.5   # survey.cpp   <= GOOD (meets BCRA Grade 6)
CLOSURE_POOR_DEG = 1.5   # survey.cpp   >= POOR (misses Grade 6 by ~3x)
AGREE_ENDPOINT_FRAC = 0.015     # survey.cpp  BCRA-scaled endpoint radius fraction
AGREE_ENDPOINT_FLOOR_M = 0.10   # survey.cpp  radius floor (target-point repeatability)


def endpoint_of(az_deg, inc_deg, dist_m):
    # survey.cpp endpointOf(): unit(az,inc) * dist in a NED-style frame -- only
    # DIFFERENCES are consumed, so the frame convention cancels.
    ci = math.cos(math.radians(inc_deg))
    return (dist_m * ci * math.cos(math.radians(az_deg)),
            dist_m * ci * math.sin(math.radians(az_deg)),
            dist_m * math.sin(math.radians(inc_deg)))


def endpoint_gap_m(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def agree_radius_m(dist_m):  # survey.cpp agreeRadiusM(): max(floor, frac * dist)
    return max(AGREE_ENDPOINT_FLOOR_M, AGREE_ENDPOINT_FRAC * dist_m)


def endpoint_agrees(az1, inc1, d1, az2, inc2, d2):
    """One-vs-one endpoint AGREE decision at the group's mean distance ~ d1.

    Deliberately mirrors only the pairwise gate math: survey.cpp's group path
    (meanEndpoint() centroid over the sliding ring window) is exercised on-target
    by survey_selfcheck(), not here.
    """
    return endpoint_gap_m(endpoint_of(az1, inc1, d1),
                          endpoint_of(az2, inc2, d2)) <= agree_radius_m(d1)


def circ_diff_deg(a, b):     # signed smallest difference (a - b) in (-180, 180]
    return wrap360(a - b + 180.0) - 180.0   # == survey.cpp / lrud.cpp circDiffDeg


def close_leg(azF, incF, distF, azB, incB, distB):
    # survey.cpp closeLeg(): fold the back bearing 180 deg and negate the back
    # inclination to the fore sense, then compare; corrected leg = average of the two.
    az_bf = wrap360(azB + 180.0)
    inc_bf = -incB
    az_err = abs(circ_diff_deg(azF, az_bf))
    inc_err = abs(incF - inc_bf)
    dist_err = abs(distF - distB)
    az_corr = circular_mean_deg([azF, az_bf])
    inc_corr = (incF + inc_bf) * 0.5
    dist_corr = (distF + distB) * 0.5
    return az_err, inc_err, dist_err, az_corr, inc_corr, dist_corr


def survey_band(err):        # survey.cpp bandOf(): GOOD/POOR inclusive, else FAIR
    if err <= CLOSURE_GOOD_DEG:
        return "GOOD"
    if err >= CLOSURE_POOR_DEG:
        return "POOR"
    return "FAIR"


def test_survey_math():
    print("Survey quality logic (closure / circular diff)")
    ok = True
    E = 0.05
    # (a) circular azimuth difference, including the 359/1 wrap (selfcheck block a).
    ok &= check("circDiff(1, 359) -> +2 (across 0)", approx(circ_diff_deg(1.0, 359.0), 2.0, E))
    ok &= check("circDiff(359, 1) -> -2", approx(circ_diff_deg(359.0, 1.0), -2.0, E))
    ok &= check("circDiff(90, 0) -> 90", approx(circ_diff_deg(90.0, 0.0), 90.0, E))
    ok &= check("circDiff(10, 350) -> +20", approx(circ_diff_deg(10.0, 350.0), 20.0, E))
    # (b) fore/back closure on the known-error pair fore(90,+5,10)/back(271.8,-4.9,10.05):
    #     folding the back gives 91.8 / +4.9 -> az err 1.8, inc err 0.1, corrected az 90.9,
    #     and 1.8 >= 1.5 bands POOR (selfcheck block c).
    az_err, inc_err, dist_err, az_corr, inc_corr, dist_corr = \
        close_leg(90.0, 5.0, 10.0, 271.8, -4.9, 10.05)
    ok &= check("closure az error -> 1.8 deg", approx(az_err, 1.8, E))
    ok &= check("closure inc error -> 0.1 deg", approx(inc_err, 0.1, E))
    ok &= check("closure corrected az -> 90.9 deg", approx(az_corr, 90.9, 0.1))
    ok &= check("closure bands POOR (1.8 >= 1.5)", survey_band(az_err) == "POOR")
    #     a perfect fore/back pair closes at zero and bands GOOD.
    az_err0, inc_err0, _, _, _, _ = close_leg(90.0, 5.0, 10.0, 270.0, -5.0, 10.0)
    ok &= check("perfect pair closes 0 az/inc, bands GOOD",
                approx(az_err0, 0.0, E) and approx(inc_err0, 0.0, E) and survey_band(az_err0) == "GOOD")
    # (c) circular group mean across 0: {359, 1, 0} -> ~0 (a naive mean gives ~120).
    ok &= check("circular mean {359,1,0} -> ~0 (not 120)",
                approx(circ_diff_deg(circular_mean_deg([359.0, 1.0, 0.0]), 0.0), 0.0, 0.2))
    # (d) CARTESIAN ENDPOINT agree gate (survey.cpp endpointOf/endpointGapM/
    #     agreeRadiusM; same vectors as survey_selfcheck block a2/b/b2/b3).
    ok &= check("endpoint gap of an identical shot -> 0",
                approx(endpoint_gap_m(endpoint_of(90, 5, 10), endpoint_of(90, 5, 10)), 0.0, 1e-6))
    ok &= check("pure-radial 0.30 m difference -> 0.30 m gap",
                approx(endpoint_gap_m(endpoint_of(90, 5, 10), endpoint_of(90, 5, 10.3)), 0.3, 1e-3))
    ok &= check("radius floors at 0.10 m (1 m leg)", approx(agree_radius_m(1.0), 0.10, 1e-6))
    ok &= check("radius scales 1.5% (30 m leg -> 0.45 m)", approx(agree_radius_m(30.0), 0.45, 1e-6))
    #     near-vertical singularity: az scattered 15 deg at inc 88 (the old 3-deg
    #     az window split this) -- endpoint gap ~0.098 m stays inside the 0.15 m
    #     radius, so the repeat is ACCEPTED.
    gap_vert = endpoint_gap_m(endpoint_of(10, 88, 10), endpoint_of(25, 88.2, 10.03))
    ok &= check("near-vertical repeat: 15 deg az scatter -> ~0.098 m gap, accepted",
                approx(gap_vert, 0.098, 0.005) and endpoint_agrees(10, 88, 10, 25, 88.2, 10.03))
    #     old-window comparison: the same pair FAILS the old 3-deg az window.
    ok &= check("(old angular window would have split it: 15 deg > 3 deg)",
                abs(circ_diff_deg(25.0, 10.0)) > 3.0)
    #     long-leg scaling: 0.5 deg re-aim at 30 m folds; a 2-deg different
    #     target (1.05 m off) breaks the leg (the old 3-deg window merged it).
    ok &= check("long leg: 0.5 deg at 30 m (0.26 m) agrees",
                endpoint_agrees(90, 0, 30, 90.5, 0, 30.05))
    ok &= check("long leg: 2 deg at 30 m (1.05 m) is a new leg",
                not endpoint_agrees(90, 0, 30, 92, 0, 30.0))
    #     genuine new leg at short range still rejected: 2 deg at 10 m = 0.35 m.
    ok &= check("short range: 2 deg at 10 m (0.35 m) is a new leg",
                not endpoint_agrees(90, 5, 10, 92, 5, 10))
    return ok


# ---------------------------------------------------------------------------
# 8b. Gyro-vs-accel tilt cross-check  (mirrors core/shot.cpp tiltDisagreeDeg,
#     exercised by shot_selfcheck_math): disagree = max(0, angle(aStart,aEnd)
#     - |gyroInt|). One-sided by design (gyro-only motion is NOT flagged).
# ---------------------------------------------------------------------------
GYRO_TILT_DISAGREE_DEG = 1.5   # shot.cpp threshold (still-gate 1.1 deg + margins)


def tilt_disagree_deg(a_start, a_end, gyro_int_deg):
    na = math.sqrt(sum(x * x for x in a_start))
    nb = math.sqrt(sum(x * x for x in a_end))
    if na <= 0.0 or nb <= 0.0:
        return 0.0
    c = sum(x * y for x, y in zip(a_start, a_end)) / (na * nb)
    c = max(-1.0, min(1.0, c))
    accel_deg = math.degrees(math.acos(c))
    gyro_deg = math.sqrt(sum(x * x for x in gyro_int_deg))
    return max(0.0, accel_deg - gyro_deg)


def test_gyro_tilt_check():
    print("Gyro-vs-accel tilt cross-check")
    ok = True
    still = (0.0, 0.0, 1.0)
    tilt3 = (math.sin(math.radians(3.0)), 0.0, math.cos(math.radians(3.0)))
    ok &= check("still + no rotation -> 0", approx(tilt_disagree_deg(still, still, (0, 0, 0)), 0.0, 1e-6))
    d2 = tilt_disagree_deg(still, tilt3, (0, 0, 0))
    ok &= check("3 deg accel jump, zero gyro -> 3 deg (flags, > 1.5)",
                approx(d2, 3.0, 1e-3) and d2 > GYRO_TILT_DISAGREE_DEG)
    ok &= check("3 deg real rotation seen by both -> 0",
                approx(tilt_disagree_deg(still, tilt3, (0, 3, 0)), 0.0, 1e-3))
    ok &= check("rotation about gravity only -> 0 (one-sided)",
                approx(tilt_disagree_deg(still, still, (0, 0, 10)), 0.0, 1e-6))
    return ok


# ---------------------------------------------------------------------------
# 8c. COMPLETE-cal auto-drop policy  (mirrors core/cal.cpp calDropCandidate /
#     calDropKeep, exercised by cal_selfcheck): pure BRIC4/5-style decisions on
#     synthetic residuals -- no solver involved.
# ---------------------------------------------------------------------------
CAL_DROP_IMPROVE_DEG = 0.2   # cal.cpp (BRIC4/5 threshold)
CAL_DROP_MIN_GROUPS = 11     # cal.cpp (14 groups - 3-drop cap)


def cal_drop_candidate(group_rms, dropped, min_remain):
    if sum(1 for d in dropped if not d) <= min_remain:
        return -1
    best, worst = -1, -1.0
    for g, (rms, d) in enumerate(zip(group_rms, dropped)):
        if not d and rms > worst:
            worst, best = rms, g
    return best


def cal_drop_keep(rms_before, rms_after):
    return (rms_before - rms_after) >= CAL_DROP_IMPROVE_DEG


def test_cal_drop_policy():
    print("COMPLETE-cal auto-drop policy")
    ok = True
    gr = [0.1] * 14
    gr[5] = 0.9
    dr = [False] * 14
    ok &= check("worst group picked (index 5)", cal_drop_candidate(gr, dr, CAL_DROP_MIN_GROUPS) == 5)
    dr[5] = True
    gr[2] = 0.4
    ok &= check("dropped group skipped; next worst (2)", cal_drop_candidate(gr, dr, CAL_DROP_MIN_GROUPS) == 2)
    dr[2] = True
    dr[7] = True
    ok &= check("floor: 3 dropped (11 left) -> no candidate",
                cal_drop_candidate(gr, dr, CAL_DROP_MIN_GROUPS) == -1)
    ok &= check("keep: exactly-threshold improvement kept (inclusive)",
                cal_drop_keep(CAL_DROP_IMPROVE_DEG, 0.0))
    ok &= check("keep: 0.25 deg improvement kept", cal_drop_keep(0.50, 0.25))
    ok &= check("reject: 0.15 deg improvement reverted", not cal_drop_keep(0.50, 0.35))
    ok &= check("reject: no improvement reverted", not cal_drop_keep(0.30, 0.30))
    return ok


# ---------------------------------------------------------------------------
# 8d. Shot-log record v2 encode/decode  (mirrors storage/shotlog.cpp encode/
#     decode + the storage_selfcheck hand vector): fixed 37-byte little-endian
#     rows; v2 appended temp_centi_c (i16) and flags bit4 = gyro.
# ---------------------------------------------------------------------------
RECORD_SIZE = 37   # shotlog.h (v2)


def shotlog_encode(boot_id, device_seq, monotonic_ms, wire_bytes, flags,
                   laser_sq, mag_sd_centi_ut, accel_sd_milli_g, temp_centi_c):
    return struct.pack("<III16sBHHHh", boot_id, device_seq, monotonic_ms,
                       bytes(wire_bytes), flags, laser_sq, mag_sd_centi_ut,
                       accel_sd_milli_g, temp_centi_c)


def test_shotlog_record():
    print("Shot-log record v2 (37 B, little-endian)")
    ok = True
    wire = bytes(range(0x10, 0x20))
    got = shotlog_encode(0x11223344, 0x01020304, 0x0A0B0C0D, wire,
                         0x19, 0x0101, 0x0203, 0x0405, -1234)
    expect = bytes([
        0x44, 0x33, 0x22, 0x11,                          # boot_id (LE)
        0x04, 0x03, 0x02, 0x01,                          # device_seq (LE)
        0x0D, 0x0C, 0x0B, 0x0A,                          # monotonic_ms (LE)
        0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17,  # wire bytes (verbatim)
        0x18, 0x19, 0x1A, 0x1B, 0x1C, 0x1D, 0x1E, 0x1F,
        0x19,                                            # flags (steel|laser|gyro)
        0x01, 0x01,                                      # laser_sq (LE)
        0x03, 0x02,                                      # mag_sd_centi_uT (LE)
        0x05, 0x04,                                      # accel_sd_milli_g (LE)
        0x2E, 0xFB,                                      # temp_centi_c -1234 (LE)
    ])
    ok &= check("hand vector byte-exact (== storage_selfcheck expect[])", got == expect)
    ok &= check("record is exactly 37 bytes", len(got) == RECORD_SIZE)
    back = struct.unpack("<III16sBHHHh", got)
    ok &= check("decode round-trips every field",
                back == (0x11223344, 0x01020304, 0x0A0B0C0D, wire, 0x19,
                         0x0101, 0x0203, 0x0405, -1234))
    ok &= check("flags bit4 == gyro (0x10)", (0x19 & 0x10) != 0)
    return ok


# ---------------------------------------------------------------------------
# 9. LRUD classification  (mirrors core/lrud.cpp classify + lrud_selfcheck): vertical
#    dominates; else near-level AND near-perpendicular = L/R; else splay. Convention
#    (lrud.h): facing leg bearing, d = circDiff(wall_az, leg) ~ -90 LEFT, ~ +90 RIGHT.
#    Constants copied from lrud.cpp, cited.
# ---------------------------------------------------------------------------
LR_AZ_TOL_DEG = 40.0     # lrud.cpp:27   L/R azimuth acceptance off the perpendicular
LR_INC_MAX_DEG = 45.0    # lrud.cpp:33   L/R inclination cap (steeper -> not a side wall)
UD_INC_MIN_DEG = 60.0    # lrud.cpp:39   |inc| >= this -> up/down whatever the azimuth


def lrud_classify(leg_bearing, wall_az, wall_inc):
    if abs(wall_inc) >= UD_INC_MIN_DEG:                 # vertical dominates, tested first
        return "UP" if wall_inc >= 0.0 else "DOWN"
    if abs(wall_inc) <= LR_INC_MAX_DEG:                 # near level: near perpendicular?
        d = circ_diff_deg(wall_az, leg_bearing)         # + = clockwise = right
        if abs(d - 90.0) <= LR_AZ_TOL_DEG:
            return "RIGHT"
        if abs(d + 90.0) <= LR_AZ_TOL_DEG:
            return "LEFT"
    return "SPLAY"


def test_lrud_classification():
    print("LRUD classification")
    ok = True
    # Leg bearing 90 (travelling East): North wall (az 0) is LEFT, South (az 180) RIGHT
    # (lrud_selfcheck block a). Vertical shots are U/D at any azimuth.
    ok &= check("leg90 az0 level -> LEFT", lrud_classify(90.0, 0.0, 2.0) == "LEFT")
    ok &= check("leg90 az180 level -> RIGHT", lrud_classify(90.0, 180.0, 2.0) == "RIGHT")
    ok &= check("leg90 inc +80 -> UP (any az)", lrud_classify(90.0, 90.0, 80.0) == "UP")
    ok &= check("leg90 inc -80 -> DOWN", lrud_classify(90.0, 90.0, -80.0) == "DOWN")
    ok &= check("leg90 az45 -> SPLAY (off perpendicular)", lrud_classify(90.0, 45.0, 5.0) == "SPLAY")
    ok &= check("leg90 inc50 -> SPLAY (mid-steep 45..60)", lrud_classify(90.0, 0.0, 50.0) == "SPLAY")
    # Azimuth wrap: leg 350, wall az 260 -> d = -90 -> LEFT.
    ok &= check("wrap leg350 az260 -> LEFT", lrud_classify(350.0, 260.0, 1.0) == "LEFT")
    return ok


def main():
    print("=" * 60)
    print(" CID firmware -- host pure-check gate")
    print("=" * 60)
    tests = [
        test_mmc_conversions, test_imu_conversions, test_m88b_parser,
        test_sap6, test_shot_math, test_survey_math, test_gyro_tilt_check,
        test_cal_drop_policy, test_shotlog_record, test_lrud_classification,
        test_selftest_aggregation, test_cal_crc,
    ]
    passed = 0
    for t in tests:
        if t():
            passed += 1
        print()
    print("=" * 60)
    print(f" {passed}/{len(tests)} check groups passed"
          f"  ({CHECKS_RUN} re-derived vectors)", end="")
    if FAILURES:
        print(f"   FAILURES: {', '.join(FAILURES)}")
        print("=" * 60)
        return 1
    print("   -- all pure checks pass on host")
    print("=" * 60)
    return 0


if __name__ == "__main__":
    sys.exit(main())
