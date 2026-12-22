# CID USB-CDC export format specification

**Status:** stable v2 (2026-07). This document is the third-party integration contract for
pulling survey data off a CID instrument over USB CDC, *without reading the firmware
source*. A tool that follows the tables below joins to, backs up, or re-processes CID data
independently of TopoDroid.

**Code is the source of truth.** Every table here is derived from, and byte-for-byte
consistent with, the live firmware:

| Artifact | Emitted by | Defined in |
|---|---|---|
| Shot-record CSV (`d`) | `shotlog::dumpCsv()` | `src/storage/shotlog.cpp` |
| On-flash shot record v2 (37 B) | `shotlog::encode()` / `decode()` | `src/storage/shotlog.{h,cpp}` |
| Calibration blob v2 (176 B) via `c` | `dumpCalBlob()` over `storage::loadBlob("cal", …)` | `src/core/cal.{h,cpp}`, `src/main.cpp` |
| Residual dump (`r`) | `testDumpCalResiduals()` | `src/main.cpp`, `cal::Session::lastResiduals()` |

If this document and the code ever disagree, the code wins and this file is the bug.

---

## 1. Transport

All exports are ASCII lines over the **USB CDC serial port at 115200 baud, 8N1** (the same
port PlatformIO's monitor uses). They are produced by single-character commands in the
firmware's **TEST mode**:

1. Connect USB, open a serial terminal at 115200.
2. Enter TEST mode: hold **MENU ~1.5 s** on a survey screen (or it is already in TEST).
3. Send a command byte:

| Cmd | Export | Section |
|---|---|---|
| `d` | Shot-record CSV (every retained session) | [§3](#3-shot-record-csv-primary-export) |
| `c` | Calibration blob v2 as hex | [§5](#5-calibration-blob-v2-176-b) |
| `r` | Last full-calibration per-shot residuals | [§6](#6-residual-dump-r) |
| `t` | Live raw sensor stream (diagnostic, not an archive format) | — |

`?` prints the full command list. Exports are one-shot (they print and return); the raw
stream (`t`) toggles. None of these commands mutate stored data.

---

## 2. Versioning rules

1. **Explicit version, per artifact.** The shot record is versioned by its **fixed size
   (37 B) + field table** (no per-file header — a parser reads `file_size / 37` records).
   The calibration blob carries a **`version` byte at offset 0** (currently `2`) plus a
   trailing **CRC-32**. The CSV's **header line is its contract** — consumers key on column
   *names*, not positions.
2. **Little-endian** for every multi-byte binary field (matches nRF52 and any x86/ARM host).
3. **Additive evolution only.** A new version *appends* fields; it never reorders or resizes
   an existing field. So v2 grew the shot record by a trailing `temp_centi_c` and one new
   `flags` bit, and grew the cal blob by a trailing `cal_temp_c` (before the CRC). New CSV
   columns append on the right. A consumer that reads only the fields it knows keeps working.
4. **Mismatch → reject, never misparse.** The cal blob is guarded by both its `version` byte
   and its CRC-32: a wrong version or a bad CRC must be treated as "no calibration," not
   parsed. A shot-record file whose size is not a multiple of the current 37 B stride is from
   a different version — reject it.
5. **No v1 readers ship.** CID is pre-production: zero fielded devices hold a v1 artifact
   (the first boards are still at fab), and a dev unit is wiped at first flash. v1 formats are
   intentionally *not* readable; the version/stride checks make a stale artifact read as
   absent rather than silently wrong. This clause retires once v1 ever ships (it will not).

---

## 3. Shot-record CSV (primary export)

`d` walks **every retained session, oldest `boot_id` first, rows in capture order**, and
prints one header line followed by one line per shot. This is the primary, human- and
tool-friendly export; the underlying binary record is [§4](#4-on-flash-shot-record-v2-37-b).

**Header (verbatim — the column contract):**

```
boot_id,device_seq,monotonic_ms,az_deg,inc_deg,roll_deg,dist_m,steel,field,unsteady,laser,gyro,laser_sq,mag_sd_uT,accel_sd_g,temp_c
```

| Column | Type / format | Meaning |
|---|---|---|
| `boot_id` | uint32 | Power-cycle id, strictly increasing across boots (join-spec P5). `(boot_id, device_seq)` is globally unique. |
| `device_seq` | uint32 | Per-boot monotonic shot key, minted by `Sap6Link::queueShot()`. Joins 1:1 to the BLE transmit order. |
| `monotonic_ms` | uint32 | `millis()` at capture — a within-session time anchor (not wall-clock). |
| `az_deg` | float, 3 dp | Azimuth, 0–360, corrected/calibrated leg value as transmitted. |
| `inc_deg` | float, 3 dp | Inclination, −90..+90 (sign = up/down). |
| `roll_deg` | float, 3 dp | Roll about the bore at capture. |
| `dist_m` | float, 3 dp | Distance in metres, **reported** value (laser offset + active distance reference applied). |
| `steel` | 0/1 | Steel/ferrous-disturbance flag (gradiometer). |
| `field` | 0/1 | |B|-out-of-window flag. |
| `unsteady` | 0/1 | Motion-during-capture flag. |
| `laser` | 0/1 | Laser signal-quality flag. |
| `gyro` | 0/1 | Accel-vs-gyro tilt cross-check flag (v2). |
| `laser_sq` | uint16 | Module signal quality — **lower = stronger** return. |
| `mag_sd_uT` | float, 2 dp | Worst-axis magnetic SD during the averaged capture, µT. |
| `accel_sd_g` | float, 3 dp | Worst-axis accel SD during the capture, g. |
| `temp_c` | float, 2 dp | ICM die temperature at capture, °C (v2 — thermal-transient context). |

`az/inc/roll/dist` are the exact IEEE-754 float32 values transmitted over BLE, re-expanded
to 3 decimals; for a lossless join use the binary record (§4), which carries the raw bytes.

**Worked example** (the record in §4 rendered by `d`):

```
boot_id,device_seq,monotonic_ms,az_deg,inc_deg,roll_deg,dist_m,steel,field,unsteady,laser,gyro,laser_sq,mag_sd_uT,accel_sd_g,temp_c
7,42,1234567,123.400,-5.600,90.000,12.345,0,1,0,0,1,15,0.37,0.008,11.83
```

---

## 4. On-flash shot record v2 (37 B)

The durable per-shot record (join-spec P4). A session file `/shots/<boot_id>` is a flat array
of these; a parser reads `file_size / 37` records. **Fixed 37 bytes, packed, all multi-byte
fields little-endian.** LittleFS commits a whole record or nothing, so a file size is always a
multiple of 37.

| Off | Size | Field | Type | Notes |
|---:|---:|---|---|---|
| 0 | 4 | `boot_id` | uint32 LE | power-cycle id (P5) |
| 4 | 4 | `device_seq` | uint32 LE | per-boot monotonic key |
| 8 | 4 | `monotonic_ms` | uint32 LE | `millis()` at capture |
| 12 | 16 | `wire_bytes[16]` | 4× float32 LE | `az, inc, roll, dist` — **exactly the bytes transmitted over BLE** (`sap6::packShot` out[1..16]); `dist` is metres |
| 28 | 1 | `flags` | uint8 | bit0 steel, bit1 field, bit2 unsteady, bit3 laser, **bit4 gyro** |
| 29 | 2 | `laser_sq` | uint16 LE | signal quality (lower = stronger) |
| 31 | 2 | `mag_sd_centi_uT` | uint16 LE | worst-axis magnetic SD, **hundredths of µT** (µT = value/100) |
| 33 | 2 | `accel_sd_milli_g` | uint16 LE | worst-axis accel SD, **thousandths of g** (g = value/1000) |
| 35 | 2 | `temp_centi_c` | int16 LE | ICM die temp, **hundredths of °C**, signed two's-complement (°C = value/100) |
| — | **37** | | | `RECORD_SIZE` |

`flags` bit constants: `STEEL 0x01`, `FIELD 0x02`, `UNSTEADY 0x04`, `LASER 0x08`, `GYRO 0x10`.

**Worked example** (`boot_id=7`, `device_seq=42`, `monotonic_ms=1234567`,
`az=123.4 inc=-5.6 roll=90.0 dist=12.345`, `flags=field|gyro=0x12`, `laser_sq=15`,
`mag_sd=0.37 µT`, `accel_sd=0.008 g`, `temp=11.83 °C`) — 37 bytes:

```
07 00 00 00  2A 00 00 00  87 D6 12 00              boot_id=7, device_seq=42, monotonic_ms=1234567
CD CC F6 42  33 33 B3 C0  00 00 B4 42  1F 85 45 41  wire: az=123.4, inc=-5.6, roll=90.0, dist=12.345
12                                                   flags = 0x12 (field | gyro)
0F 00                                                laser_sq = 15
25 00                                                mag_sd_centi_uT = 37  -> 0.37 µT
08 00                                                accel_sd_milli_g = 8  -> 0.008 g
9F 04                                                temp_centi_c = 1183   -> 11.83 °C
```

Flat: `07 00 00 00 2A 00 00 00 87 D6 12 00 CD CC F6 42 33 33 B3 C0 00 00 B4 42 1F 85 45 41 12 0F 00 25 00 08 00 9F 04`

To parse in Python: `struct.unpack("<III16sBHHHh", record)`, then `struct.unpack("<ffff", wire16)`.

---

## 5. Calibration blob v2 (176 B)

The persisted calibration. `c` prints it as hex so a tool can read the device's calibration
(back it up, or apply the same correction off-device) without the source. The blob is the raw
`cal::CalData` struct — **little-endian, native packing, all fields naturally aligned,
`sizeof == 176`.**

**`c` output framing:**

```
cal-blob 176
<hex bytes, uppercase, space-separated, 16 per line, 11 lines>
end
```

or, if the device has never been calibrated:

```
No calibration stored.
```

**Layout:**

| Off | Size | Field | Type | Notes |
|---:|---:|---|---|---|
| 0 | 1 | `version` | uint8 | `= 2` |
| 1 | 1 | `flags` | uint8 | bit0 COMPLETE cal valid, bit1 laser offset valid |
| 2 | 2 | `reserved` | uint16 | `= 0` |
| 4 | 48 | `magA` | `SensorCal` | compass A correction (µT) |
| 52 | 48 | `magB` | `SensorCal` | compass B correction (µT) |
| 100 | 48 | `accel` | `SensorCal` | accel correction (g) |
| 148 | 4 | `laser_offset_m` | float32 LE | added to module distance |
| 152 | 4 | `bref_uT` | float32 LE | \|B\| at calibration time |
| 156 | 4 | `dip_deg` | float32 LE | magnetic dip at calibration time |
| 160 | 4 | `residual_rms_deg` | float32 LE | achieved fit RMS |
| 164 | 4 | `residual_max_deg` | float32 LE | worst kept-shot residual |
| 168 | 4 | `cal_temp_c` | float32 LE | ICM die temp when the OFFSETS were fitted (NaN = unknown) — v2 |
| 172 | 4 | `crc` | uint32 LE | **CRC-32 over bytes [0..172)** |
| — | **176** | | | `sizeof(CalData)` |

**`SensorCal` (48 B)** — one affine correction, `v_cal = A · v_raw + o`:

| Off | Size | Field | Type | Notes |
|---:|---:|---|---|---|
| +0 | 12 | `o[3]` | 3× float32 LE | offset, physical units (µT for mag, g for accel) |
| +12 | 36 | `A[9]` | 9× float32 LE | **row-major** 3×3, dimensionless |

`A` folds soft-iron/axis-gain/cross-axis *and* the sensor-to-bore mounting rotation; `o` is
the hard-iron / zero-g offset mapped through `A`. Output frame is the canonical bore frame
(X = laser bore, Y = right, Z = down).

**CRC-32 spec:** IEEE 802.3, **reflected**, polynomial `0xEDB88320`, init `0xFFFFFFFF`,
final XOR `0xFFFFFFFF` — i.e. Python `zlib.crc32(blob[0:172]) & 0xFFFFFFFF`, stored
little-endian at offset 172. Firmware self-check anchor: `CRC-32("123456789") == 0xCBF43926`.

**Worked example** (`version=2`, `flags=0x03`, example corrections; `laser_offset=0.021 m`,
`bref=48.7 µT`, `dip=63.5°`, `rms=0.18°`, `max=0.44°`, `cal_temp=21.5 °C`). CRC-32 over
[0..172) = **`0xCE00A856`**, stored as `56 A8 00 CE`. Full 176 bytes:

```
02 03 00 00 00 00 20 C0 00 00 80 3F 9A 99 99 3E   version=2 flags=03 reserved=0 | magA.o, magA.A[0..]
5C 8F 82 3F 0A D7 23 3C 00 00 00 00 0A D7 23 3C
A4 70 7D 3F 00 00 00 00 00 00 00 00 00 00 00 00
00 00 80 3F 66 66 46 40 33 33 33 BF CD CC 4C 3E   magB.o = (3.1, -0.7, 0.2), magB.A[0..]
AE 47 81 3F 00 00 00 00 00 00 00 00 00 00 00 00
00 00 80 3F 00 00 00 00 00 00 00 00 00 00 00 00
A4 70 7D 3F 6F 12 83 3B 6F 12 03 BB 6F 12 83 3A   accel.o = (0.004,-0.002,0.001), accel.A (identity)
00 00 80 3F 00 00 00 00 00 00 00 00 00 00 00 00
00 00 80 3F 00 00 00 00 00 00 00 00 00 00 00 00
00 00 80 3F 31 08 AC 3C CD CC 42 42 00 00 7E 42   accel.A tail | laser_offset=0.021, bref=48.7, dip=63.5
EC 51 38 3E AE 47 E1 3E 00 00 AC 41 56 A8 00 CE   rms=0.18, max=0.44, cal_temp=21.5 | crc=0xCE00A856
```

A consumer must recompute the CRC over the first 172 bytes and compare to bytes [172..176)
before trusting the blob.

---

## 6. Residual dump (`r`)

`r` prints the **last COMPLETE-calibration solve's full per-shot residual array** — the input
to the residual-structure evaluation (deciding an accel 2nd-order term vs a mag RBF needs all
56 residuals, not the 3 worst). It reflects the *current power cycle* only.

If no COMPLETE solve has run since boot:

```
No full-calibration solve this power cycle - nothing to dump.
```

Otherwise, a header then one row per original shot (COMPLETE = 14 groups × 4 = **56 shots**),
in original 1..56 order:

```
shot,group,residual_deg
1,1,0.042
2,1,0.031
...
17,5,dropped
...
56,14,0.055
```

| Column | Type | Meaning |
|---|---|---|
| `shot` | int 1..56 | original shot index (before any auto-drop) |
| `group` | int 1..14 | `((shot-1) / 4) + 1` — the 4-shot unidirectional group |
| `residual_deg` | float, 3 dp, **or** `dropped` | angular residual; `dropped` = the auto-outlier-rejection loop excluded this shot's group |

`dropped` marks a shot whose group the BRIC4/5-style rejection loop removed (at most 3 groups;
≥ 11 groups always kept). Rows are emitted for *all* 56 original shots so a consumer sees the
full structure, dropped groups included.

---

## 7. Notes for integrators

- **Lossless shot join:** use the 37 B binary record (§4) `wire_bytes` for the exact
  transmitted float32s; the CSV's 3-decimal columns are for reading, not bit-exact joins.
- **Uniqueness:** `(boot_id, device_seq)` is the durable global key; `monotonic_ms` is only a
  within-session ordering anchor (no real-time clock on the device).
- **Distance semantics:** logged/exported `dist` is the *reported* distance (laser offset +
  active flat-back/spike reference already applied); the calibration path uses the raw module
  distance and is out of scope here.
- **Calibration currency:** `cal_temp_c` lets a tool judge thermal drift; `bref_uT`/`dip_deg`
  are the field baseline the health monitor uses. A blob failing version/CRC = "uncalibrated."
