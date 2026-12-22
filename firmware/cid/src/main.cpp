/*
 * CID cave-survey instrument -- integrated application.
 *
 * One firmware image, two runtime modes (mode.h):
 *   FIELD -- the survey UI: aim -> shoot -> show -> queue to TopoDroid over BLE,
 *            plus a latched pointer-hold dot (auto-off) for sketching.
 *   TEST  -- bring-up: runs every dormant self-check, then a live bench console.
 *
 * setup() brings up storage FIRST (boot_id before anything logs), then USB CDC, the
 * power gauge, keypad/buzzer, both I2C buses, the two magnetometers + IMU + laser +
 * display, the on-device calibration (loads the stored blob, installs the heading
 * hooks) + SAP6 BLE link -- each reporting a plain-English line through err::report
 * -- and wires the shot-pipeline hooks and the SAP6 remote-command handlers. Boot
 * ends by running the survey-verify checklist and landing on its readiness screen;
 * the power-on messages stay in the err ring (reach them with MENU).
 *
 * This file WIRES existing modules together: the FIELD survey flow logs each shot to
 * flash before transmit (P4), feeds cal-health, and drives calibration + verify from
 * the MENU; TEST runs every self-check + a bench console. The real work lives in the
 * drivers, the shot pipeline (core/shot.h), calibration (core/cal.h), storage, the
 * display (ui/display.h) and the BLE link. Build against those headers, not comments.
 */
#include <Arduino.h>
#include <Wire.h>
#include <avr/dtostrf.h>   // dtostrf() -- not pulled in by Arduino.h on this core
#include <math.h>          // lroundf

#include "board.h"
#include "errors.h"
#include "mode.h"
#include "power.h"
#include "drivers/mmc5983ma.h"
#include "drivers/asm330lhhx.h"
#include "drivers/m88b_laser.h"
#include "drivers/keypad.h"
#include "drivers/buzzer.h"
#include "ui/display.h"
#include "core/shot.h"
#include "core/survey.h"       // survey-workflow quality layer (leg agreement + fore/back)
#include "core/lrud.h"         // LRUD passage cross-section layer (wall-shot grouping)
#include "core/cal.h"          // on-device calibration (pulls heading.h + shot.h)
#include "core/calhealth.h"    // calibration-drift monitor
#include "storage/storage.h"   // blob store + boot_id (P5)
#include "storage/shotlog.h"   // durable per-shot flash log (P4)
#include "selftest.h"          // survey-verify checklist
#include "ble/sap6_link.h"

// The variant wires the core's Wire/Wire1/Serial1/SPI/LED/A0 objects by pin
// number; board.h names the same nets (and test/check_pins.py ties board.h to
// the schematic). They must agree.
static_assert(PIN_WIRE_SDA == PIN_I2C_A_SDA && PIN_WIRE_SCL == PIN_I2C_A_SCL, "variant Wire pins != board.h");
static_assert(PIN_WIRE1_SDA == PIN_I2C_B_SDA && PIN_WIRE1_SCL == PIN_I2C_B_SCL, "variant Wire1 pins != board.h");
static_assert(PIN_SERIAL1_TX == PIN_LASER_TX && PIN_SERIAL1_RX == PIN_LASER_RX, "variant Serial1 pins != board.h");
static_assert(PIN_SPI_SCK == PIN_DISP_SCK && PIN_SPI_MOSI == PIN_DISP_MOSI, "variant SPI pins != board.h");
static_assert(PIN_LED1 == PIN_STATUS_LED && PIN_A0 == PIN_VBAT_SENSE, "variant LED/A0 pins != board.h");

// ---------------------------------------------------------------------------
// Hardware objects. The two magnetometers share address 0x30 on separate buses;
// each takes its bus at construction (board.h: Wire = bus A, Wire1 = bus B). The
// IMU sits on bus A. Laser / power / keypad / buzzer / display are namespaces.
// ---------------------------------------------------------------------------
static MMC5983MA compassA(Wire,  "compass A");   // bus A
static MMC5983MA compassB(Wire1, "compass B");   // bus B
static ASM330LHHX imu(Wire);                      // bus A
static Sap6Link  sapLink;                          // BLE link (owns advertising + FIFO)

// ---------------------------------------------------------------------------
// UI / loop state.
// ---------------------------------------------------------------------------
// FS_MAIN/FS_MESSAGES are the survey screens (MENU cycles MAIN -> MESSAGES -> MENU).
// FS_MENU is the actions launcher; FS_CAL drives a cal::Session; FS_VERIFY shows the
// last survey-verify report; FS_LRUD records a passage cross-section (core/lrud.h);
// FS_DISTREF edits the distance reference (flat back / spike); FS_POWEROFF is the
// power-off confirm. The modal screens own their keys (fieldLoop).
enum FieldScreen : uint8_t { FS_MAIN, FS_MESSAGES, FS_MENU, FS_CAL, FS_VERIFY, FS_LRUD, FS_DISTREF, FS_POWEROFF };

static FieldScreen  g_screen  = FS_MESSAGES;   // boot lands on the readiness screen
static ui::ShotView g_view;                    // persistent main view; valid=false -> "---"

// Current survey leg the surveyor is on -- an LRUD station classifies its wall
// shots against this bearing (taken from survey::onShot's leg view). g_haveLeg
// tracks whether a live leg exists; it clears wherever survey::reset() drops it.
static float g_legBearing_deg = 0.0f;
static bool  g_haveLeg        = false;

// LRUD station render state. The buffers outlive each render; g_lrudNote/g_lrudWarn
// may enter the err ring, so they always point at static storage.
static char        g_lrudHdr[24];
static char        g_lrudRows[5][40];   // L / R / U / D / splay slot lines
static char        g_lrudTag[24];       // manual re-tag note
static const char* g_lrudNote = nullptr;// last classification / re-tag sentence
static const char* g_lrudWarn = nullptr;// last wall shot's quality caution, or nullptr

// Distance-reference editor (FS_DISTREF) render buffers.
static char g_refLines[2][40];

// Calibration + survey-verify UI state.
static cal::Session     g_cal;                 // one calibration session at a time
static selftest::Report g_report;              // last survey-verify report (static -> its
                                               // item sentences stay valid while shown)
static uint8_t g_menuSel      = 0;             // highlighted MENU row
static bool    g_calCancelArm = false;         // ESC-once armed to cancel a cal session
static bool    g_calDotOn     = false;         // cal aiming dot currently lit (our tracking)
static bool    g_calDotParked = false;         // dot auto-off'd at a COLLECT prompt; SHOT re-lights
static uint32_t g_calDotDeadline = 0;          // millis() when a lit cal dot parks (POINTER_HOLD_MS)
static float   g_calLaserRef_m = 5.0f;         // FAST_LASER reference distance (UP/DOWN)
static uint32_t g_calMagTick  = 0;             // FAST_MAG raw-stream cadence timer
static bool    g_remoteCalStart = false;       // deferred SAP6 onCalStart (loop context)
static bool    g_remoteCalStop  = false;       // deferred SAP6 onCalStop
// Modal FAULT surfacing (cal / verify screens): a FAULT raised while one of those
// screens is up (e.g. battery critical from power::poll) must be SEEN there, not
// discovered after leaving the screen. Entries newer than g_modalFaultSince get a
// line on the modal screen; g_modalFaultShown de-bounces the loop's re-render.
static uint32_t    g_modalFaultSince = 0;      // only FAULTs after this millis() surface
static const char* g_modalFaultShown = nullptr;// newest FAULT sentence already rendered

// MENU rows (survey actions). SHOT selects; UP/DOWN move; ESC/MENU leave.
static const char* const kMenuItems[] = {
  "Full calibration",
  "Quick compass tune-up",
  "Quick tilt tune-up",
  "Quick laser tune-up",
  "Distance reference",
  "Verify device",
  "LRUD station",
  "Power off",
  "Back to survey",
};
static constexpr uint8_t kMenuCount = sizeof(kMenuItems) / sizeof(kMenuItems[0]);

// Laser front-end state. AIM is the transient pre-measure phase (short SHOT to
// measure); HOLD latches the dot for sketching, guarded by an auto-off deadline.
enum LaserState : uint8_t { L_OFF, L_AIM, L_HOLD };
static LaserState g_laser = L_OFF;
static uint32_t   g_holdDeadline = 0;          // millis() when a held dot switches off
static bool       g_remoteShotPending = false; // SAP6 onMeasure request (forward-compat)

static uint32_t g_menuDownMs = 0;              // MENU press timestamp (long-press timer)
static bool     g_menuLong   = false;          // long-press already fired this hold
static uint32_t g_shotDownMs = 0;              // SHOT press timestamp (long-press timer)
static bool     g_shotLong   = false;          // pointer-hold already latched this press
static bool     g_shotArmed  = false;          // this SHOT press captures on a short release
static uint32_t g_lastRender = 0;              // FIELD status-strip refresh timer
static uint32_t g_lastStream = 0;              // TEST bench-console stream timer
static mode::Mode g_active   = mode::Mode::FIELD;  // mode we have entered (transition edge)
static bool       g_testDotOn = false;         // TEST-mode aiming dot latched on (MENU / 'p')
static uint32_t   g_testDotDeadline = 0;        // millis() when a latched TEST dot auto-offs

static char g_bleStr[24];                      // backing store for g_view.ble (kept by pointer)
static char g_holdStr[24];                     // pointer-hold countdown for the status strip
static char g_stLines[13][64];                 // self-check sentences (12 checks + summary)

// Timings.
static constexpr uint32_t LONG_PRESS_MS    = 1500;  // MENU hold = mode switch; SHOT hold = pointer hold
static constexpr uint32_t FIELD_REFRESH_MS = 1000;  // battery / BLE strip refresh
static constexpr uint32_t TEST_STREAM_MS   = 500;   // ~2 Hz bench console
// Pointer-hold auto-off: the sketching dot must never flatten the 1800 mAh cell.
// The M88B's pointer-on draw is unpublished (bounded worst-case ~300 mA), so this
// deadline guards the latched dot until a real bench number exists.
static constexpr uint32_t POINTER_HOLD_MS  = 60000;  // tune from bench current measurement -- M88B per-state draw is unpublished

// Display auto-dim -> auto-sleep (FIELD battery saver). Inactivity == no keypad
// input: the TFT backlight dims after a short idle and switches off ("sleep")
// after a longer one; any key wakes it and that press is consumed as wake-only.
// Only the backlight rides this -- the panel rail stays up (the mag-read gate
// owns the rail, board.h), so waking is instant with no re-init. PROVISIONAL;
// TODO field-tune on the first survey.
static constexpr uint32_t DISPLAY_DIM_MS   = 30000;   // idle -> dim
static constexpr uint32_t DISPLAY_SLEEP_MS = 120000;  // idle -> backlight off
static constexpr uint8_t  BL_FULL = 255, BL_DIM = 40, BL_OFF = 0;

enum DimState : uint8_t { DIM_AWAKE, DIM_DIMMED, DIM_ASLEEP };
static DimState       g_dimState       = DIM_AWAKE;
static uint32_t       g_lastActivityMs = 0;
static bool           g_wakeSwallow    = false;   // swallowing a wake press until it releases
static keypad::Button g_wakeBtn        = keypad::Button::ESC;

// TEST-mode bench-console extras (T1): a toggleable raw sensor stream, a laser
// protocol console (raw UART passthrough), and a cal-blob hex dump. PROVISIONAL
// cadences; TODO bench-tune.
static constexpr uint32_t RAW_STREAM_MS         = 200;     // raw stream cadence (~5 Hz)
static constexpr uint32_t LASER_CONSOLE_IDLE_MS = 300000;  // console idle auto-exit (battery guard)
static constexpr uint32_t LASER_CONSOLE_GAP_MS  = 50;      // >= this RX gap breaks the hex line (frame boundary)
static bool     g_rawStream          = false;   // 't': raw CSV sensor stream armed
static uint32_t g_rawStreamTick      = 0;
static bool     g_laserConsole       = false;   // 'u': laser UART passthrough active
static uint32_t g_laserConsoleIdle   = 0;       // last console byte activity (idle timeout)
static uint32_t g_laserConsoleLastRx = 0;       // last module RX byte (hex line breaks)
static uint8_t  g_lcCol              = 0;        // hex column counter on the console RX line

// Reset the inactivity timer, and wake the panel to full if it had dimmed/slept.
static void noteDisplayActivity() {
  g_lastActivityMs = millis();
  if (g_dimState != DIM_AWAKE) { ui::setBacklight(BL_FULL); g_dimState = DIM_AWAKE; }
}

// ===========================================================================
// Small helpers
// ===========================================================================

// Compact BLE state for the status strip (the full sentence is sapLink.statusText()).
// Returns static storage -- ShotView.ble stores the pointer, not a copy.
static const char* bleShort() {
  if (!sapLink.connected())        strcpy(g_bleStr, "advertising");
  else if (!sapLink.subscribed())  strcpy(g_bleStr, "connecting");
  else {
    uint16_t q = sapLink.queueDepth();
    if (q == 0) strcpy(g_bleStr, "TopoDroid");
    else        snprintf(g_bleStr, sizeof g_bleStr, "TD %u waiting", (unsigned)q);
  }
  return g_bleStr;
}

// Physical scale factors (counts -> physical), re-derived here as in shot.cpp /
// cal.cpp (cited to the driver .cpp files): the calhealth feed + the flash log
// need the shot's raw counts turned into physical-unit vectors and metrics.
static constexpr float UT_PER_COUNT = 100.0f / 16384.0f;  // MMC5983MA 18-bit
static constexpr float G_PER_COUNT  = ASM330_G_PER_LSB;   // ASM330LHHX +/-2 g

static heading::Vec3 magUT(const float counts[3]) {
  return heading::Vec3{counts[0] * UT_PER_COUNT, counts[1] * UT_PER_COUNT,
                       counts[2] * UT_PER_COUNT};
}
static heading::Vec3 accelG(const float counts[3]) {
  return heading::Vec3{counts[0] * G_PER_COUNT, counts[1] * G_PER_COUNT,
                       counts[2] * G_PER_COUNT};
}
static uint16_t clampU16(float x) {
  if (x < 0.0f) x = 0.0f;
  if (x > 65535.0f) x = 65535.0f;
  return (uint16_t)lroundf(x);
}
static int16_t clampTempCenti(float c) {   // degC -> signed hundredths (flash record)
  float x = c * 100.0f;
  if (x < -32768.0f) x = -32768.0f;
  if (x > 32767.0f)  x = 32767.0f;
  return (int16_t)lroundf(x);
}

// Pick one sentence to surface from whichever shot-quality flags tripped, in the
// same priority order survey.cpp uses (steel > field > gyro > unsteady > laser).
// The leg path gets this via survey::LegView.warning; the LRUD wall path uses it
// directly.
static const char* firstWarning(const shot::ShotResult& r) {
  if (r.steel.set)    return r.steel.message;
  if (r.field.set)    return r.field.message;
  if (r.gyro.set)     return r.gyro.message;
  if (r.unsteady.set) return r.unsteady.message;
  if (r.laser.set)    return r.laser.message;
  return nullptr;
}

// Commit an accepted shot to the durable flash log, enqueue it for BLE, and feed
// cal-health. Shared by the leg path (captureAndPublish) and the LRUD wall path
// (captureWallShot) so BOTH honour join-spec P4 identically -- one code path, no
// risk of the two drifting apart.
static void publishToLogQueueHealth(const shot::ShotResult& r) {
  // P4 (join-spec, log-before-transmit): queueShot() only enqueues and mints this
  // shot's device_seq; the durable flash row is committed HERE, BEFORE the next
  // sapLink.poll() sends the BLE frame -- so nothing is ever transmitted that is
  // not already on flash. The row carries the EXACT float32 bytes that go on the
  // wire (sap6::packShot out[1..16]) so a CID row joins 1:1 to TopoDroid's shot.
  uint32_t seq = sapLink.queueShot(r.az_deg, r.inc_deg, r.roll_deg, r.dist_m);
  uint8_t frame[sap6::FRAME_LEN];
  sap6::packShot(sap6::seqByte0(seq), r.az_deg, r.inc_deg, r.roll_deg, r.dist_m, frame);
  uint8_t flags = (uint8_t)((r.steel.set    ? shotlog::FLAG_STEEL    : 0) |
                            (r.field.set    ? shotlog::FLAG_FIELD    : 0) |
                            (r.unsteady.set ? shotlog::FLAG_UNSTEADY : 0) |
                            (r.laser.set    ? shotlog::FLAG_LASER    : 0) |
                            (r.gyro.set     ? shotlog::FLAG_GYRO     : 0));
  shotlog::Record rec = shotlog::fill(seq, frame + 1, flags, r.laser_sq,
                                      clampU16(r.mag_sd_uT * 100.0f),    // centi-uT
                                      clampU16(r.accel_sd_g * 1000.0f),  // milli-g
                                      clampTempCenti(r.temp_c));         // centi-degC
  // A full log never blocks the survey: transmit already happened at queueShot(),
  // so an append failure is only a WARN (the shot still sends and shows).
  if (!shotlog::append(rec))
    err::report("shot log",
                "Shot sent to TopoDroid but could not be saved on the device.",
                err::Severity::WARN);

  // Cal-health: feed this accepted shot's calibrated bore-frame vectors and surface
  // the verdict if it is no longer OK (it stays OK until it has >= 8 shots).
  calhealth::feed(cal::correctMagA(magUT(r.magA_raw_counts)),
                  cal::correctMagB(magUT(r.magB_raw_counts)),
                  cal::correctAccel(accelG(r.accel_raw_counts)));
  calhealth::Status ch = calhealth::status();
  if (ch.level != calhealth::Level::OK)
    err::report("cal-health", ch.sentence,
                ch.level == calhealth::Level::FAULT ? err::Severity::FAULT
                                                    : err::Severity::WARN);
}

// ---------------------------------------------------------------------------
// Thermal-transient awareness (entrance-survey scenario: the device arrives at
// car temperature and the survey starts before it acclimates to cave
// temperature -- the calibration OFFSETS, the temp-sensitive term, drift
// mid-survey). The IMU's on-chip sensor is the source: it rides the existing
// read burst at 16-bit / 256 LSB/degC (ASM330 DS p14) -- ~200x finer than the MMC's
// 8-bit 0.8 degC Tout, with zero extra bus traffic; absolute accuracy is
// irrelevant because every use below is a DIFFERENCE of the same sensor.
// Three consumers: (1) a pre-COMPLETE-cal settling gate (startCal), (2) the
// per-shot temp in the flash record (shot.cpp fills ShotResult.temp_c), and
// (3) a FAST-mag prompt when the temp has walked away from the cal blob's
// fit temperature. cal-health |B|/|G|/dip stays the drift backstop.
// ---------------------------------------------------------------------------
static constexpr uint32_t THERM_SAMPLE_MS = 10000;  // ring cadence, ~1 min span
static constexpr uint8_t  THERM_RING      = 7;      // 7 x 10 s = 60 s of history
// PROVISIONAL: a car-to-cave step starts at several degC/min and settles
// exponentially; above 0.5 degC/min the die still moves ~5 degC across a
// 10-15 min COMPLETE session -- enough to smear the offsets the solve is
// fitting. TODO field-tune against a logged entrance cooldown (bench card).
static constexpr float THERM_DTDT_WARN_C_PER_MIN = 0.5f;
// PROVISIONAL: prompt a FAST-mag once the die is this far from the temperature
// the offsets were fitted at. The MMC's SET/RESET cancellation removes the AMR
// bridge-offset drift, but the board-level hard iron and the IMU accel zero-g
// tempco (+/-0.10 mg/degC, ASM330 DS p10) do walk; ~5 degC is where that class of drift
// reaches tenth-degree heading territory. TODO field-tune.
static constexpr float THERM_FASTMAG_DELTA_C = 5.0f;
static constexpr float THERM_REARM_C         = 1.0f;  // prompt re-arm hysteresis

static float    g_thermRing[THERM_RING];    // IMU die temp samples, degC
static uint32_t g_thermRingMs[THERM_RING];
static uint8_t  g_thermCount    = 0;        // filled entries (saturates at ring size)
static uint8_t  g_thermNext     = 0;        // next slot to write
static uint32_t g_thermLastMs   = 0;
static bool     g_thermPrompted = false;    // FAST-mag prompt latch
// err:: keeps POINTERS, so each message kind owns its static buffer (the same
// per-slot pattern selftest.cpp's emit() uses); a repeat of one kind only ever
// rewrites its own earlier text, and both kinds are once-per-crossing latched.
static char g_thermSlopeMsg[96];
static char g_thermDeltaMsg[96];

// dT/dt over the ring's span, degC per MINUTE; 0 until >= 3 samples (~20 s of
// history) exist -- right after boot there is nothing to judge, so no warning.
static float thermalSlopeCPerMin() {
  if (g_thermCount < 3) return 0.0f;
  uint8_t newest = (uint8_t)((g_thermNext + THERM_RING - 1) % THERM_RING);
  uint8_t oldest = (g_thermCount < THERM_RING) ? 0 : g_thermNext;
  float dtMin = (float)(uint32_t)(g_thermRingMs[newest] - g_thermRingMs[oldest]) / 60000.0f;
  if (dtMin <= 0.0f) return 0.0f;
  return (g_thermRing[newest] - g_thermRing[oldest]) / dtMin;
}

// Sample cadence + the FAST-mag-prompt watcher. Called from fieldLoop() (loop
// context; never overlaps a capture -- both run in the same single thread).
static void pollThermal() {
  if ((uint32_t)(millis() - g_thermLastMs) < THERM_SAMPLE_MS) return;
  float c;
  if (!imu.readTemperature(c)) return;    // driver reported; retry next tick
  g_thermLastMs = millis();
  g_thermRing[g_thermNext]   = c;
  g_thermRingMs[g_thermNext] = g_thermLastMs;
  g_thermNext = (uint8_t)((g_thermNext + 1) % THERM_RING);
  if (g_thermCount < THERM_RING) g_thermCount++;

  // Offsets are the temp-sensitive term, and a FAST-mag refit is exactly the
  // repair -- prompt once per crossing (hysteresis re-arms; a new cal accept
  // moves cal_temp_c, which re-arms it implicitly).
  float calT = cal::current().cal_temp_c;
  if (cal::calibrated() && !isnan(calT)) {
    float d = fabsf(c - calT);
    if (!g_thermPrompted && d > THERM_FASTMAG_DELTA_C) {
      snprintf(g_thermDeltaMsg, sizeof g_thermDeltaMsg,
               "Temperature moved %.0f degC since calibration - run the quick compass tune-up.",
               (double)d);
      err::report("thermal", g_thermDeltaMsg, err::Severity::WARN);
      g_thermPrompted = true;
    } else if (g_thermPrompted && d < THERM_FASTMAG_DELTA_C - THERM_REARM_C) {
      g_thermPrompted = false;
    }
  }
}

// ---------------------------------------------------------------------------
// Shot-pipeline QuietHooks. The pipeline never touches the display / BLE / buzzer
// itself; it calls these around the averaged magnetic capture so nothing radiates
// or switches while compass B is read at the uT level.
// ---------------------------------------------------------------------------
static void quietBegin() {
  ui::off();                // panel + its noisy boost inductor off
  sapLink.radioQuiet(true);    // pause TX bursts (link stays up)
  buzzer::mute(true);       // no PWM edges on P0.13
}
static void quietEnd() {    // reverse order
  buzzer::mute(false);
  sapLink.radioQuiet(false);
  ui::on();                 // re-power + FULL ST7789 re-init (mandatory after gating)
}
static const shot::Hooks g_shotHooks = { power::usbPresent, quietBegin, quietEnd };

// ---------------------------------------------------------------------------
// FIELD rendering.
// ---------------------------------------------------------------------------
static void renderField() {
  g_lastRender = millis();
  if (g_screen == FS_MESSAGES) { ui::showMessages(); return; }
  // FS_MAIN: refresh the live strip fields, then draw the shot / ready screen.
  g_view.battery_volts = power::batteryVolts();
  g_view.battery_pct   = power::batteryPercent();
  g_view.ble           = bleShort();
  g_view.reference     = cal::distRefLabel();   // keep the active datum on the strip
  if (g_laser == L_HOLD) {
    // A held dot's countdown borrows the warning slot (a warning owns the strip);
    // the shot's own warning returns once the hold ends.
    int32_t rem = (int32_t)(g_holdDeadline - millis());
    if (rem < 0) rem = 0;
    snprintf(g_holdStr, sizeof g_holdStr, "Laser dot: %u s",
             (unsigned)(((uint32_t)rem + 999u) / 1000u));
    const char* saved = g_view.warning;
    g_view.warning = g_holdStr;
    ui::showShot(g_view);
    g_view.warning = saved;
    return;
  }
  ui::showShot(g_view);
}

// Run the quiet capture and publish the result. The laser must already be ON and
// aimed -- shot::capture() owns the measure() and the off(). Shared by the SHOT
// key (short press while lit) and the SAP6 remote MEASURE command.
static void captureAndPublish() {
  g_laser = L_OFF;   // a capture always cancels aim/pointer-hold: the magnetic quiet
                     // window wins, and capture() owns the laser's measure()+off().
  shot::ShotResult r = shot::capture(compassA, compassB, imu, g_shotHooks);
  // capture()'s quietEnd() already re-powered the display, so it is safe to draw.

  if (!r.ok) {
    // Refusal / abort: the reason is already a plain sentence in the err ring.
    // The USB-gate refusal returns BEFORE capture() touches the laser, so the
    // aim/hold dot we lit would stay on -- power it down (off() is idempotent,
    // so this is harmless on the paths where capture() already did it).
    m88b::off();
    g_screen = FS_MESSAGES;
    ui::showMessages();
    buzzer::fault();
    return;
  }

  // Apply the reported-distance correction (laser offset + active spike) to the
  // module distance BEFORE it reaches the leg layer, the BLE queue and the flash
  // log, so every consumer sees the same corrected leg. (The calibration path
  // feeds the RAW module distance and is deliberately not corrected here.)
  r.dist_m += cal::distanceCorrectionM();

  // Success: run the survey-quality layer (multi-shot agreement + fore/back
  // closure) and fill the persistent view from the LEG it produced -- the running
  // mean / fore-back-corrected value is what the surveyor reads. The individual
  // shot has still gone to the log + BLE queue below, unchanged; this only groups
  // and verdicts on top.
  const survey::LegView& lv = survey::onShot(r);
  g_legBearing_deg = lv.disp_az_deg;   // the leg bearing an LRUD station references
  g_haveLeg        = true;
  g_view.valid           = true;
  g_view.distance_m      = lv.disp_dist_m;
  g_view.azimuth_deg     = lv.disp_az_deg;
  g_view.inclination_deg = lv.disp_inc_deg;
  // Status strip: a WARN-level leg verdict wins; else a shot-quality caution carried
  // forward from the leg; else a benign verdict ("N shots agree" / "good leg"); else
  // nothing. (A long sentence clips on the strip and reads in full on MESSAGES.)
  g_view.warning         = (lv.verdict && lv.level == survey::Level::WARN) ? lv.verdict
                         : lv.warning ? lv.warning
                         : lv.verdict;
  g_view.battery_volts   = power::batteryVolts();
  g_view.battery_pct     = power::batteryPercent();
  g_view.ble             = bleShort();
  // Readout colour: green good leg, amber a soft caution, red a WARN-level leg.
  g_view.health          = (lv.level == survey::Level::WARN) ? ui::Health::WARN
                         : lv.warning ? ui::Health::CAUTION : ui::Health::OK;
  g_view.reference       = cal::distRefLabel();
  g_screen = FS_MAIN;
  ui::showShot(g_view);
  buzzer::shotOk();
  // The leg verdict also enters the err ring (INFO / WARN per band) so MESSAGES
  // keeps the history; a quiet new leg (verdict == nullptr) says nothing.
  if (lv.verdict)
    err::report("survey", lv.verdict,
                lv.level == survey::Level::WARN ? err::Severity::WARN : err::Severity::INFO);

  publishToLogQueueHealth(r);   // P4 log-before-transmit + BLE queue + cal-health
}

// SHOT press #1: light the laser for aiming.
static void startAim() {
  if (!m88b::on()) {          // on() already reported the fault + powered back down
    g_screen = FS_MESSAGES;
    ui::showMessages();
    buzzer::fault();
    return;
  }
  m88b::pointerOn();
  g_laser = L_AIM;
  Serial.println(F("Aiming -- SHOT to measure, hold SHOT for pointer hold, ESC to cancel."));
  if (ui::isOn()) ui::showStatus(nullptr, nullptr, "Aim: SHOT=go  ESC=cancel");
}

// Latch (or re-latch) the aiming dot for sketching: the laser stays on with no
// measurement, the normal screens come back, and the auto-off deadline (re)starts.
static void pointerHold() {
  g_laser = L_HOLD;
  g_holdDeadline = millis() + POINTER_HOLD_MS;
  g_screen = FS_MAIN;                 // countdown lives on the shot screen's strip
  buzzer::beep(1800, 40);
  Serial.println(F("Pointer hold: dot stays on 60 s. Hold SHOT to restart the timer; SHOT = measure, ESC = off."));
  renderField();
}

static void laserCancel() {   // ESC from aim or pointer hold
  m88b::off();
  g_laser = L_OFF;
  renderField();
}

static void toggleUnits() {
  ui::setUnits(ui::units() == ui::Units::FEET ? ui::Units::METERS : ui::Units::FEET);
  uint8_t u = (uint8_t)ui::units();
  storage::saveBlob("units", &u, sizeof u);          // survives a reboot (mode does not)
  if (g_screen == FS_MAIN && g_laser != L_AIM) renderField();  // redraw in the new unit
}

static void toggleMode() {
  bool toTest = (mode::get() == mode::Mode::FIELD);
  if (g_laser != L_OFF) { m88b::off(); g_laser = L_OFF; }  // never leave the laser lit across a switch
  mode::set(toTest ? mode::Mode::TEST : mode::Mode::FIELD);
  buzzer::beep(2200, 60);
  // The confirming screen is drawn by enterTest()/enterField() on the next loop().
  Serial.println(toTest ? F("== Switching to TEST mode ==")
                        : F("== Switching to FIELD mode =="));
}

// ===========================================================================
// Calibration + survey-verify UI. The state lives in cal::Session / selftest::
// Report; these keep the screens dumb (finished strings via the display API) and
// are reached from the FIELD MENU. fieldLoop() routes the keys.
// ===========================================================================

// The cal aiming dot: lit only while an aimed-kind (COMPLETE / FAST_LASER) COLLECT
// prompt is on screen, so the operator can aim at the target. capture() drops the
// rail after each measure, so renderCal() re-lights it for the next step. Every
// light-up (re)arms the same auto-off deadline the field pointer hold uses, so an
// abandoned COLLECT prompt cannot leave the dot draining the cell (fieldLoop).
static void calDot(bool want) {
  if (want && !g_calDotOn) {
    if (!m88b::on()) return;
    m88b::pointerOn();
    g_calDotOn = true;
    g_calDotDeadline = millis() + POINTER_HOLD_MS;
  } else if (!want && g_calDotOn) {
    m88b::off();
    g_calDotOn = false;
  }
}

// Shown at a COLLECT prompt whose dot timed out (renderCal), and logged when it
// happens (fieldLoop) -- one string, both surfaces.
static const char* const kCalDotParkedMsg =
    "Laser dot off to save battery - press SHOT to re-light.";

// Newest FAULT sentence reported at/after `since_ms`, or nullptr. Lets the modal
// cal / verify screens surface a mid-session fault without leaving the flow.
static const char* newestFaultSince(uint32_t since_ms) {
  for (int i = (int)err::count() - 1; i >= 0; i--) {   // newest first
    const err::Entry& e = err::at((uint8_t)i);
    if (e.severity == err::Severity::FAULT && (int32_t)(e.at_ms - since_ms) >= 0)
      return e.message;
  }
  return nullptr;
}

static void renderVerify() {
  if (!ui::isOn()) return;
  const char* lines[selftest::Report::kMaxItems + 1];
  uint8_t n = 0;
  // A FAULT raised while this screen is up goes FIRST: appended at the end it
  // could fall below the panel's 128 px clip on a full report. Surface, don't
  // hijack -- the report itself stays as-is beneath it.
  const char* fault = newestFaultSince(g_modalFaultSince);
  g_modalFaultShown = fault;
  if (fault) lines[n++] = fault;
  for (uint8_t i = 0; i < g_report.count; i++) lines[n++] = g_report.items[i].sentence;
  ui::showChecklist(g_report.verdict ? g_report.verdict : "Device check",
                    lines, n, -1);
}

// Run the survey-verify checklist and land on its readiness screen. aimedLaserShot
// folds one real SLOW laser measure into the laser line (used from the aim phase).
static void runVerify(bool aimedLaserShot) {
  selftest::Context ctx{compassA, compassB, imu, sapLink};
  selftest::run(ctx, g_report, aimedLaserShot);
  // Stamp AFTER run(): its own FAIL lines are FAULT-severity ring entries, but
  // they ARE the report -- only faults newer than the screen may banner on it.
  // (+1 excludes run()'s final summary line landing in this same millisecond.)
  g_modalFaultSince = millis() + 1;
  g_modalFaultShown = nullptr;
  g_screen = FS_VERIFY;
  renderVerify();
  buzzer::beep(2000, 40);
}

static void renderMenu() {
  if (!ui::isOn()) return;
  static char rows[kMenuCount][26];
  const char* lines[kMenuCount];
  for (uint8_t i = 0; i < kMenuCount; i++) {
    snprintf(rows[i], sizeof rows[i], "%c %s", (i == g_menuSel) ? '>' : ' ', kMenuItems[i]);
    lines[i] = rows[i];
  }
  ui::showChecklist("MENU  (UP/DOWN, SHOT)", lines, kMenuCount, -1);
}

// Distance-reference editor: SHOT toggles flat-back <-> spike; UP/DOWN nudge the
// spike length (only in spike mode). Every change persists immediately (cal owns
// the "distref" blob), so ESC/MENU just returns to the actions menu.
static void renderDistRef() {
  if (!ui::isOn()) return;
  snprintf(g_refLines[0], sizeof g_refLines[0], "Now: %s", cal::distRefLabel());
  const bool spike = cal::distRef() == cal::DistRef::SPIKE;
  const char* lines[3] = {
    g_refLines[0],
    spike ? "Spike length adds to every leg." : "Flat back rests on the station.",
    spike ? "SHOT flat  UP/DOWN length  ESC done" : "SHOT use spike        ESC done",
  };
  ui::showChecklist("Distance reference", lines, 3, -1);
}

static void startDistRef() {
  g_screen = FS_DISTREF;
  renderDistRef();
}

static void renderCal() {
  const cal::State st = g_cal.state();
  const cal::Kind  k  = g_cal.kind();
  const bool aimed = (k == cal::Kind::COMPLETE || k == cal::Kind::FAST_LASER);
  // Manage the aiming dot: lit only during an aimed COLLECT prompt, and not while
  // parked by the inter-prompt auto-off (fieldLoop) -- SHOT re-lights a parked dot.
  calDot(aimed && st == cal::State::COLLECT && !g_calCancelArm && !g_calDotParked);
  if (!ui::isOn()) return;

  // A FAULT raised mid-session (e.g. battery critical) rides along as an extra
  // status line at the bottom of each state's screen -- surface, don't hijack.
  const char* fault = newestFaultSince(g_modalFaultSince);
  g_modalFaultShown = fault;

  if (g_calCancelArm) {
    const char* body = "Press ESC again to discard this calibration, or SHOT to keep going.";
    ui::showChecklist("Cancel calibration?", &body, 1, -1);
    return;
  }

  const char* prompt = g_cal.prompt();
  if (st == cal::State::DONE) {
    const char* hint = (k == cal::Kind::COMPLETE && g_cal.verdict().n_worst > 0)
                         ? "SHOT accept   DOWN redo flagged   ESC cancel"
                         : "SHOT accept   ESC cancel";
    const char* lines[3] = { prompt, hint, fault };
    ui::showChecklist("Calibration result", lines, (uint8_t)(fault ? 3 : 2), -1);
  } else if (st == cal::State::FAILED) {
    const char* hint = "ESC to go back";
    const char* lines[3] = { prompt, hint, fault };
    ui::showChecklist("Calibration", lines, (uint8_t)(fault ? 3 : 2), -1);
  } else if (k == cal::Kind::FAST_LASER) {          // COLLECT: prompt + editable ref
    static char refln[40];
    char vb[8]; dtostrf(g_calLaserRef_m, 0, 2, vb);
    snprintf(refln, sizeof refln, "Reference: %s m  (UP/DOWN)", vb);
    const char* lines[4] = { prompt, refln };
    uint8_t n = 2;
    if (g_calDotParked) lines[n++] = kCalDotParkedMsg;
    if (fault)          lines[n++] = fault;
    ui::showChecklist(nullptr, lines, n, g_cal.progress().percent);
  } else {                                          // COLLECT: prompt + progress bar
    const char* lines[3] = { prompt };
    uint8_t n = 1;
    if (g_calDotParked) lines[n++] = kCalDotParkedMsg;   // aimed kinds only ever park
    if (fault)          lines[n++] = fault;
    ui::showChecklist(nullptr, lines, n, g_cal.progress().percent);
  }
}

static void calFinish() {          // common exit back to the survey screen
  calDot(false);
  g_calDotParked = false;
  g_calCancelArm = false;
  g_screen = FS_MAIN;
  renderField();
}
static void calAccept() {
  if (g_cal.state() != cal::State::DONE) return;
  g_cal.accept();                  // applies + persists the blob + resets cal-health
  err::report("calibration", "Calibration saved.", err::Severity::INFO);
  buzzer::shotOk();
  calFinish();
}
static void calCancel() {
  g_cal.cancel();
  err::report("calibration", "Calibration cancelled - nothing changed.", err::Severity::INFO);
  calFinish();
}

static void startCal(cal::Kind k) {
  // Thermal settling gate (pre-COMPLETE only): a device still equilibrating --
  // car-to-cave -- drifts its offsets DURING the ~10-15 min 56-shot session,
  // baking the transient into the solve. Warn, don't block: the operator on a
  // schedule may accept the risk knowingly. (Slope is 0 -> silent until the
  // thermal ring has ~20 s of history; see thermalSlopeCPerMin.)
  if (k == cal::Kind::COMPLETE) {
    float slope = thermalSlopeCPerMin();
    if (fabsf(slope) > THERM_DTDT_WARN_C_PER_MIN) {
      char sb[8];
      dtostrf(fabsf(slope), 0, 1, sb);
      snprintf(g_thermSlopeMsg, sizeof g_thermSlopeMsg,
               "Still warming up or cooling (%s degC/min) - let the device settle before a full calibration.",
               sb);
      err::report("thermal", g_thermSlopeMsg, err::Severity::WARN);
      buzzer::warn();
    }
  }
  g_cal.start(k);
  // Stamp the session's ambient (die) temperature: COMPLETE / FAST_MAG solves
  // write it into the cal blob as the offsets' fit temperature (cal.h).
  { float c;
    if (imu.readTemperature(c)) g_cal.setAmbientTempC(c); }
  survey::reset();                 // entering calibration drops the live survey leg
  lrud::reset();                   // and any live LRUD station
  g_haveLeg = false;
  g_calCancelArm = false;
  g_calDotOn = false;              // renderCal() re-lights the dot if this kind aims
  g_calDotParked = false;          // fresh session: no leftover auto-off state
  g_calLaserRef_m = 5.0f;
  if (k == cal::Kind::FAST_LASER) g_cal.setLaserReference(g_calLaserRef_m);
  if (g_cal.state() == cal::State::FAILED) {
    // e.g. a FAST tune-up before any COMPLETE cal -- surface the reason, stay in menu.
    err::report("calibration", g_cal.prompt(), err::Severity::WARN);
    buzzer::warn();
    g_screen = FS_MENU;
    renderMenu();
    return;
  }
  g_calMagTick = millis();
  g_modalFaultSince = millis() + 1;  // faults from here on banner on the cal screen
  g_modalFaultShown = nullptr;
  g_screen = FS_CAL;
  renderCal();
}

// One aimed calibration shot (COMPLETE / FAST_LASER): the dot is lit + aimed
// (renderCal), capture() owns the measure()+off(), the session takes the result.
static void calAimedFeed() {
  shot::ShotResult r = shot::capture(compassA, compassB, imu, g_shotHooks);
  g_calDotOn = false;              // capture() dropped the laser rail
  bool fed = g_cal.feed(r);        // feed() phrases any rejection into prompt()
  buzzer::beep(fed ? 1800 : 400, 30);
  if (g_cal.state() == cal::State::SOLVING) { g_cal.solve(); buzzer::shotOk(); }
  renderCal();                     // re-lights the dot for the next step, if any
}

// One averaged, still, raw accel triple for FAST_ACCEL (level, then inverted).
static void calAccelFeed() {
  float ax = 0, ay = 0, az = 0; uint8_t n = 0;
  for (uint8_t i = 0; i < 16; i++) {
    ImuSample s;
    if (imu.read(s)) { ax += s.accel_raw[0]; ay += s.accel_raw[1]; az += s.accel_raw[2]; n++; }
    delay(2);
  }
  if (n == 0) {
    err::report("tilt", "Tilt sensor did not read for the tune-up.", err::Severity::WARN);
    renderCal();
    return;
  }
  float acc[3] = { ax / n, ay / n, az / n };
  bool fed = g_cal.feedRawAccel(acc);
  buzzer::beep(fed ? 1800 : 400, 30);
  if (g_cal.state() == cal::State::SOLVING) { g_cal.solve(); buzzer::shotOk(); }
  renderCal();
}

// ===========================================================================
// LRUD passage cross-section UI + System-OFF. LRUD groups the wall shots taken at
// a station into L/R/U/D slots (core/lrud.h); System-OFF powers the nRF52 down with
// the SHOT button armed as the wake source. Both are reached from the MENU.
// ===========================================================================

// One wall distance in the current display unit (mirrors ui::showShot: metres, or
// metres * 3.28084 for feet; 1 decimal).
static void fmtLrudDist(float m, char* out, size_t n) {
  (void)n;
  float d = (ui::units() == ui::Units::FEET) ? m * 3.28084f : m;
  dtostrf(d, 0, 1, out);
}

// Build one slot row: "L 0.0/1.2 ft" (multiple values = undercut/ledge) or "L -".
static void lrudSlotLine(lrud::Dir dir, const char* label, char* out, size_t n) {
  const char* unit = (ui::units() == ui::Units::FEET) ? "ft" : "m";
  uint8_t c = lrud::count(dir);
  int off = snprintf(out, n, "%s ", label);
  if (c == 0) { snprintf(out + off, n - (size_t)off, "-"); return; }
  for (uint8_t i = 0; i < c && off < (int)n - 10; i++) {
    char db[10];
    fmtLrudDist(lrud::distanceAt(dir, i), db, sizeof db);
    off += snprintf(out + off, n - (size_t)off, "%s%s", (i ? "/" : ""), db);
  }
  if (off < (int)n - 4) snprintf(out + off, n - (size_t)off, " %s", unit);
}

// Draw the LRUD station: the four slots (plus a splay row when non-empty), then any
// quality caution from the last wall shot, then the last note or the key hint.
static void renderLrud() {
  if (!ui::isOn()) return;
  char bb[8]; dtostrf(g_legBearing_deg, 0, 0, bb);
  snprintf(g_lrudHdr, sizeof g_lrudHdr, "LRUD  leg %s deg", bb);

  lrudSlotLine(lrud::Dir::LEFT,  "L", g_lrudRows[0], sizeof g_lrudRows[0]);
  lrudSlotLine(lrud::Dir::RIGHT, "R", g_lrudRows[1], sizeof g_lrudRows[1]);
  lrudSlotLine(lrud::Dir::UP,    "U", g_lrudRows[2], sizeof g_lrudRows[2]);
  lrudSlotLine(lrud::Dir::DOWN,  "D", g_lrudRows[3], sizeof g_lrudRows[3]);

  const char* lines[7];
  uint8_t n = 0;
  lines[n++] = g_lrudRows[0];
  lines[n++] = g_lrudRows[1];
  lines[n++] = g_lrudRows[2];
  lines[n++] = g_lrudRows[3];
  if (lrud::count(lrud::Dir::SPLAY) > 0) {
    lrudSlotLine(lrud::Dir::SPLAY, "S", g_lrudRows[4], sizeof g_lrudRows[4]);
    lines[n++] = g_lrudRows[4];
  }
  if (g_lrudWarn) lines[n++] = g_lrudWarn;    // a flagged wall shot shows its caution
  lines[n++] = g_lrudNote ? g_lrudNote : "SHOT=wall  UP/DOWN=tag  ESC=done";
  ui::showChecklist(g_lrudHdr, lines, n, -1);
}

// Capture one wall shot: identical pipeline to a leg shot (publishToLogQueueHealth
// -> flash log + BLE queue + cal-health), but the result feeds the LRUD grouping
// layer, NOT the survey leg layer -- a wall shot must not disturb the leg it is
// perpendicular to. Stays on the LRUD screen throughout.
static void captureWallShot() {
  g_laser = L_OFF;
  shot::ShotResult r = shot::capture(compassA, compassB, imu, g_shotHooks);
  if (!r.ok) {
    m88b::off();                  // orphan-rail guard (as in captureAndPublish)
    buzzer::fault();
    g_lrudNote = "Wall shot refused - reason on the messages screen.";
    g_lrudWarn = nullptr;
    renderLrud();
    return;
  }
  r.dist_m += cal::distanceCorrectionM();   // same reported-distance correction as a leg shot
  publishToLogQueueHealth(r);     // the wall shot goes to flash + BLE (corrected distance)
  const lrud::WallView& wv = lrud::onWallShot(r);
  g_lrudNote = wv.note;
  g_lrudWarn = firstWarning(r);   // shot-quality caution carried onto the LRUD screen
  err::report("LRUD", wv.note, wv.exception ? err::Severity::WARN : err::Severity::INFO);
  buzzer::shotOk();
  renderLrud();
}

// Enter the LRUD station from the MENU. It needs a live survey leg to classify
// against; with none, say so plainly and send the surveyor back to shoot the leg.
static void startLrud() {
  if (!g_haveLeg) {
    err::report("LRUD", "Shoot the survey leg first, then open the LRUD station.",
                err::Severity::WARN);
    buzzer::warn();
    g_screen = FS_MESSAGES;       // the sentence is now the newest on-screen message
    renderField();
    return;
  }
  lrud::begin(g_legBearing_deg);
  g_lrudNote = nullptr;
  g_lrudWarn = nullptr;
  g_screen = FS_LRUD;
  renderLrud();
}

static void exitLrud() {
  if (g_laser != L_OFF) { m88b::off(); g_laser = L_OFF; }   // never leave the dot lit
  lrud::reset();
  g_lrudNote = nullptr;
  g_lrudWarn = nullptr;
  g_screen = FS_MAIN;
  renderField();
}

// ---- System-OFF -------------------------------------------------------------
static void renderPowerOff() {
  if (!ui::isOn()) return;
  const char* lines[2] = {
    "SHOT = power off.  Press SHOT again to wake (reboots to survey).",
    "ESC = cancel.",
  };
  ui::showChecklist("Power off?", lines, 2, -1);
}

// Ordered shutdown, then nRF52 System-OFF with SHOT armed as the wake source. Does
// NOT return: waking is a full reboot into FIELD (the mode is RAM-only). Shared by
// the MENU "Power off" entry and the SAP6 remote onPowerOff command.
static void enterSystemOff() {
  m88b::off();                       // laser rail down (idempotent)
  buzzer::mute(true);                // silence the piezo
  sapLink.radioQuiet(true);          // pause BLE TX (the SoftDevice is powered off below)
  if (ui::isOn()) ui::showStatus(nullptr, nullptr, "Powering down...");
  delay(600);                        // let the message register
  ui::off();                         // panel + its boost converter off

  // SHOT is the wake pin AND the key that confirmed the power-off, so wait for it
  // to be released first -- otherwise SENSE_LOW would latch immediately and we'd
  // wake (reboot) at once. Bounded so a stuck button cannot hang here forever.
  uint32_t t0 = millis();
  do { keypad::poll(); }
  while (keypad::isDown(keypad::Button::SHOT) && (uint32_t)(millis() - t0) < 3000);

  // Adafruit core helper (cores/nRF5/wiring.c:147, declared wiring.h:39): it is
  // SoftDevice-aware -- calls sd_power_system_off() while the SoftDevice is enabled
  // (Bluefruit is), else sets NRF_POWER->SYSTEMOFF; and it arms the wake source with
  // nrf_gpio_cfg_sense_input(pin, NRF_GPIO_PIN_PULLUP, NRF_GPIO_PIN_SENSE_LOW) for
  // our active-low SHOT button (wake_logic = 0). PIN_BTN_SHOT is the identity-mapped
  // Arduino pin (the variant is a 1:1 map, board.h), which the helper maps for us.
  systemOff(PIN_BTN_SHOT, 0);
  // unreachable -- the chip is off until SHOT resets it.
}

// ---- modal key handlers -----------------------------------------------------
static void fieldMenuKey(keypad::Button b, keypad::Event ev) {
  if (ev != keypad::Event::PRESSED && ev != keypad::Event::REPEAT) return;
  switch (b) {
    case keypad::Button::UP:
      g_menuSel = (g_menuSel == 0) ? (uint8_t)(kMenuCount - 1) : (uint8_t)(g_menuSel - 1);
      renderMenu();
      break;
    case keypad::Button::DOWN:
      g_menuSel = (uint8_t)((g_menuSel + 1) % kMenuCount);
      renderMenu();
      break;
    case keypad::Button::SHOT:
      switch (g_menuSel) {
        case 0: startCal(cal::Kind::COMPLETE);   break;
        case 1: startCal(cal::Kind::FAST_MAG);   break;
        case 2: startCal(cal::Kind::FAST_ACCEL); break;
        case 3: startCal(cal::Kind::FAST_LASER); break;
        case 4: startDistRef();                  break;
        case 5: runVerify(false);                break;
        case 6: startLrud();                     break;
        case 7: g_screen = FS_POWEROFF; renderPowerOff(); break;
        default: g_screen = FS_MAIN; renderField(); break;   // "Back to survey"
      }
      break;
    case keypad::Button::ESC:
    case keypad::Button::MENU:
      g_screen = FS_MAIN; renderField(); break;
    default: break;
  }
}

static void fieldDistRefKey(keypad::Button b, keypad::Event ev) {
  if (ev != keypad::Event::PRESSED && ev != keypad::Event::REPEAT) return;
  switch (b) {
    case keypad::Button::SHOT:                    // toggle flat back <-> spike
      cal::setDistRef(cal::distRef() == cal::DistRef::SPIKE
                        ? cal::DistRef::FLAT_BACK : cal::DistRef::SPIKE);
      buzzer::beep(1800, 30);
      renderDistRef();
      break;
    case keypad::Button::UP:
    case keypad::Button::DOWN:                    // adjust the spike length (spike mode only)
      if (cal::distRef() == cal::DistRef::SPIKE) {
        cal::setSpikeLengthM(cal::spikeLengthM() + (b == keypad::Button::UP ? 0.01f : -0.01f));
        renderDistRef();
      }
      break;
    case keypad::Button::ESC:
    case keypad::Button::MENU:
      g_screen = FS_MENU; renderMenu();           // changes already persisted by cal
      break;
    default: break;
  }
}

static void fieldCalKey(keypad::Button b, keypad::Event ev) {
  if (ev != keypad::Event::PRESSED && ev != keypad::Event::REPEAT) return;
  g_calDotDeadline = millis() + POINTER_HOLD_MS; // any key = operator present: re-arm auto-off

  if (g_calCancelArm) {                          // cancel-confirm overlay
    if      (b == keypad::Button::ESC)  calCancel();
    else if (b == keypad::Button::SHOT) { g_calCancelArm = false; renderCal(); }
    return;
  }

  switch (g_cal.state()) {
    case cal::State::DONE:
      if      (b == keypad::Button::SHOT) calAccept();
      else if (b == keypad::Button::DOWN && g_cal.kind() == cal::Kind::COMPLETE &&
               g_cal.verdict().n_worst > 0) { g_cal.redoWorst(); renderCal(); }
      else if (b == keypad::Button::ESC)  calCancel();
      return;
    case cal::State::FAILED:
      if (b == keypad::Button::ESC || b == keypad::Button::SHOT) calCancel();
      return;
    case cal::State::COLLECT: break;
    default: return;                             // SOLVING / IDLE: nothing to key
  }

  // COLLECT -- behaviour depends on the calibration kind.
  switch (g_cal.kind()) {
    case cal::Kind::COMPLETE:
    case cal::Kind::FAST_LASER:
      if (b == keypad::Button::SHOT) {
        if (g_calDotParked) {                    // parked dot: this SHOT re-lights it and
          g_calDotParked = false;                // returns to aiming -- it does NOT measure
          renderCal();                           // calDot() re-lights + re-arms the deadline
        } else {
          calAimedFeed();                        // dot lit + aimed; capture + feed
        }
      } else if (b == keypad::Button::ESC) {
        g_calCancelArm = true; renderCal();
      } else if (g_cal.kind() == cal::Kind::FAST_LASER &&
                 (b == keypad::Button::UP || b == keypad::Button::DOWN)) {
        g_calLaserRef_m += (b == keypad::Button::UP) ? 0.05f : -0.05f;
        if (g_calLaserRef_m < 0.10f)  g_calLaserRef_m = 0.10f;
        if (g_calLaserRef_m > 149.0f) g_calLaserRef_m = 149.0f;
        g_cal.setLaserReference(g_calLaserRef_m);
        renderCal();
      }
      break;
    case cal::Kind::FAST_ACCEL:
      if      (b == keypad::Button::SHOT) calAccelFeed();
      else if (b == keypad::Button::ESC)  { g_calCancelArm = true; renderCal(); }
      break;
    case cal::Kind::FAST_MAG:
      if (b == keypad::Button::SHOT) {           // done waving -> solve now if enough
        if (g_cal.solve()) buzzer::shotOk();
        renderCal();
      } else if (b == keypad::Button::ESC) { g_calCancelArm = true; renderCal(); }
      break;
    default: break;
  }
}

static void fieldVerifyKey(keypad::Button b, keypad::Event ev) {
  if (ev != keypad::Event::PRESSED) return;
  // Informational screen: ESC / SHOT / MENU return to the survey screen.
  if (b == keypad::Button::ESC || b == keypad::Button::SHOT || b == keypad::Button::MENU) {
    g_screen = FS_MAIN;
    renderField();
  }
}

static void fieldLrudKey(keypad::Button b, keypad::Event ev) {
  if (ev == keypad::Event::PRESSED) {
    switch (b) {
      case keypad::Button::SHOT:
        // Two-tap aim/measure, same as the survey screen (minus pointer-hold, which
        // has no place in LRUD): press 1 (dot off) lights the aiming dot; press 2
        // (dot lit) arms the capture, which fires on the short SHOT release so the
        // finger is off the key during the measure.
        if (g_laser == L_OFF) { startAim(); g_shotArmed = false; }
        else                  { g_shotArmed = true; }
        break;
      case keypad::Button::UP:
      case keypad::Button::DOWN:
        if (lrud::shotCount() > 0) {          // re-tag the just-taken wall shot
          lrud::Dir nd = lrud::retagLast(b == keypad::Button::UP);   // UP = forward cycle
          snprintf(g_lrudTag, sizeof g_lrudTag, "Re-tagged: %s", lrud::dirName(nd));
          g_lrudNote = g_lrudTag;
          g_lrudWarn = nullptr;
          renderLrud();
        }
        break;
      case keypad::Button::ESC:
        if (g_laser != L_OFF) { m88b::off(); g_laser = L_OFF; renderLrud(); }  // cancel aim
        else                    exitLrud();                                     // done
        break;
      default: break;   // MENU: unused in LRUD
    }
  } else if (ev == keypad::Event::RELEASED) {
    if (b == keypad::Button::SHOT && g_shotArmed && g_laser != L_OFF) {
      g_shotArmed = false;
      captureWallShot();
    }
  }
}

static void fieldPowerOffKey(keypad::Button b, keypad::Event ev) {
  if (ev != keypad::Event::PRESSED) return;
  if (b == keypad::Button::SHOT) {
    enterSystemOff();                 // does not return
  } else if (b == keypad::Button::ESC || b == keypad::Button::MENU) {
    g_screen = FS_MENU;               // cancel -> back to the actions menu
    renderMenu();
  }
}

// ===========================================================================
// SAP6 remote-command handlers (forward-compat -- stock TopoDroid sends none;
// SapConst.java:46-51 command bytes are commented out). Plain function pointers.
// ===========================================================================
static void onMeasureCmd() {
  // Same intent as a SHOT keypress. Defer the (up to ~8 s) capture out of the BLE
  // command dispatch into the main loop, matching how the link does all work in
  // loop context. There is no manual aim phase, so the loop powers the laser first.
  g_remoteShotPending = true;
}
static void onLaserOnCmd() {
  // A remote dot request is pointer-hold semantics: dot on, no measurement, and
  // the same auto-off deadline guards the battery if the master never sends OFF.
  if (g_laser != L_OFF || m88b::on()) {
    m88b::pointerOn();
    pointerHold();
  }
}
static void onLaserOffCmd() {
  m88b::off();
  g_laser = L_OFF;
}
static void onCalStartCmd() {
  // Remote (SAP6 master) request to run CID's on-device COMPLETE calibration. Defer
  // into loop context like onMeasure; the loop opens the cal session + UI.
  g_remoteCalStart = true;
}
static void onCalStopCmd() {
  g_remoteCalStop = true;   // end an in-progress calibration (handled in the loop)
}
static void onPowerOffCmd() {
  // Remote (SAP6 master) power-off: run the same ordered shutdown as the MENU
  // "Power off" entry. Dispatched from loop context (sapLink.poll), so it is safe
  // to block here; enterSystemOff() does not return.
  err::report("power", "Power-off requested over BLE.", err::Severity::INFO);
  enterSystemOff();
}

static void wireSapCallbacks() {
  Sap6Callbacks cb;               // all nullptr by default
  cb.onMeasure  = onMeasureCmd;
  cb.onLaserOn  = onLaserOnCmd;
  cb.onLaserOff = onLaserOffCmd;
  cb.onCalStart = onCalStartCmd;
  cb.onCalStop  = onCalStopCmd;
  cb.onPowerOff = onPowerOffCmd;
  sapLink.setCallbacks(cb);
}

// ===========================================================================
// setup()
// ===========================================================================
void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();

  // Bring the display up FIRST (SPI only -- no dependency on storage/sensors) and
  // start the cave-cricket boot sprite, so it plays across the whole warm-up
  // window as a "device alive" sign. Total boot time is unchanged: the panel init
  // cost is paid regardless, only moved earlier; the sprite then rides the time
  // the sensor/laser/BLE bring-up already takes (bootSpriteTick() calls below) and
  // is painted over by the readiness screen when init finishes -- it never delays
  // a ready device. The display "ready" POST line stays in its normal place below.
  ui::begin();
  ui::bootSpriteStart();

  while (!Serial && millis() - t0 < 2000) { ui::bootSpriteTick(); }   // brief wait for a USB host

  Serial.println();
  Serial.println(F("=============================================="));
  Serial.println(F(" CID cave-survey instrument"));
  Serial.println(F(" nRF52840 / Raytac MDBT50Q-P1MV2"));
  Serial.println(F(" Integrated firmware  (FIELD / TEST modes)"));
  Serial.println(F(" LFCLK: internal RC     Regulator: LDO"));
  Serial.println(F("=============================================="));
  Serial.println();

  // Storage FIRST: mount the flash filesystem and establish this power cycle's
  // boot_id before anything can log a shot (join-spec P5). begin() reports its own
  // FAULT if the filesystem cannot be brought up at all.
  if (storage::begin()) {
    static char sbuf[56];
    snprintf(sbuf, sizeof sbuf, "Log storage ready - survey session %lu.",
             (unsigned long)storage::bootId());
    err::report("storage", sbuf, err::Severity::INFO);
  }
  ui::bootSpriteTick();

  // Power gauge, then the user-input peripherals.
  power::begin();
  keypad::begin();
  buzzer::begin();

  // Both I2C buses at 400 kHz -- every sensor hangs off these.
  Wire.begin();   Wire.setClock(I2C_CLOCK_HZ);
  Wire1.begin();  Wire1.setClock(I2C_CLOCK_HZ);

  Serial.println(F("Power-on self-test:"));

  // Sensors. Driver begin()s report their own FAULT on failure; add the success
  // sentence so the summary reads clean either way.
  if (compassA.begin()) err::report("compass A", "Compass A (MMC5983MA, bus A) online.", err::Severity::INFO);
  if (compassB.begin()) err::report("compass B", "Compass B (MMC5983MA, bus B) online.", err::Severity::INFO);
  if (imu.begin())      err::report("motion",    "Motion sensor (ASM330LHHX, bus A) online.", err::Severity::INFO);
  ui::bootSpriteTick();

  // Laser POST: powers the module up, confirms it answers, powers it back down
  // (idle == rail OFF, by design). Reports its own INFO / FAULT.
  m88b::begin();
  ui::bootSpriteTick();

  // Display was brought up first (for the boot sprite); surface its ready line
  // here in the normal POST order (SPI has no address to probe -- addressStatus()
  // is the plain-English presence report).
  err::report("display", ui::addressStatus(), err::Severity::INFO);

  // Calibration: load the stored correction (if any) and install the heading hooks.
  // MUST follow storage::begin() (it reads the "cal" blob) and precede any shot.
  if (cal::begin())
    err::report("calibration", "Calibration loaded from flash.", err::Severity::INFO);
  else
    err::report("calibration",
                "No stored calibration - azimuths are raw until you calibrate.",
                err::Severity::INFO);
  ui::bootSpriteTick();

  // Persisted display units (the mode itself always boots FIELD -- field-safe).
  { uint8_t u;
    if (storage::loadBlob("units", &u, sizeof u) == (int)sizeof u)
      ui::setUnits(u ? ui::Units::METERS : ui::Units::FEET); }

  // BLE link: build the GATT table and start advertising as SAP6_CID.
  wireSapCallbacks();
  sapLink.begin();
  ui::bootSpriteTick();

  Serial.println();
  Serial.println(F("Boot complete. MENU cycles survey/messages/menu; hold MENU ~1.5 s = TEST mode."));

  // Boot ends on the survey-verify readiness screen: run the full checklist (no
  // aimed laser shot) and show its verdict prominently. The power-on messages stay
  // in the err ring (reach them with MENU). selftest wiring is LAST, per the order.
  g_active = mode::get();     // FIELD
  runVerify(false);           // paints over the boot sprite -- the animation ends here
  g_lastRender = millis();
  g_lastActivityMs = millis();   // start the display inactivity timer from boot
}

// ===========================================================================
// FIELD loop
// ===========================================================================
// A survey screen is one where the aim/capture/units/mode keys apply.
static inline bool surveyScreen() { return g_screen == FS_MAIN || g_screen == FS_MESSAGES; }

// Display battery-saver state machine (called every FIELD loop). Only an idle
// SURVEY screen with the laser OFF dims/sleeps -- a modal screen or a lit laser
// (field aim / pointer-hold / cal dot) counts as "engaged" and stays bright, so
// a prompt or a held dot never dims mid-use. Backlight only; the rail is the
// mag-read gate's business.
static void pollDisplayDim() {
  if (!surveyScreen() || g_laser != L_OFF) { noteDisplayActivity(); return; }
  uint32_t idle = (uint32_t)(millis() - g_lastActivityMs);
  DimState want = (idle >= DISPLAY_SLEEP_MS) ? DIM_ASLEEP
                : (idle >= DISPLAY_DIM_MS)   ? DIM_DIMMED
                :                              DIM_AWAKE;
  if (want != g_dimState) {
    ui::setBacklight(want == DIM_ASLEEP ? BL_OFF : want == DIM_DIMMED ? BL_DIM : BL_FULL);
    g_dimState = want;
  }
}

static void fieldLoop() {
  keypad::poll();
  sapLink.poll();       // drains ACKs/commands, drives the transmit engine
  buzzer::poll();
  power::poll();      // low-battery sentences (latched)
  pollThermal();      // die-temp ring + FAST-mag temp prompt (latched)
  pollDisplayDim();   // backlight dim/sleep on keypad inactivity (battery saver)

  // A FAULT raised while a modal screen is up (cal / verify) must be seen THERE,
  // not discovered after exit: re-render once so its sentence lands on screen.
  // (renderCal/renderVerify record what they showed, so this fires once per fault.)
  if (g_screen == FS_CAL || g_screen == FS_VERIFY) {
    const char* f = newestFaultSince(g_modalFaultSince);
    if (f && f != g_modalFaultShown) {
      if (g_screen == FS_CAL) renderCal();
      else                    renderVerify();
    }
  }

  // Deferred SAP6 calibration commands (forward-compat; stock TopoDroid sends none).
  if (g_remoteCalStart) {
    g_remoteCalStart = false;
    if (g_cal.state() == cal::State::IDLE && surveyScreen())
      startCal(cal::Kind::COMPLETE);
  }
  if (g_remoteCalStop) {
    g_remoteCalStop = false;
    if (g_screen == FS_CAL) calCancel();
  }

  // Deferred remote MEASURE (only in a survey screen; stays pending inside a modal).
  if (g_remoteShotPending && surveyScreen()) {
    g_remoteShotPending = false;
    if (g_laser == L_OFF && m88b::on()) m88b::pointerOn();  // no manual aim phase
    captureAndPublish();   // consumes an aim/held dot; fails politely if on() failed
    return;
  }

  // FAST_MAG raw streaming: while the user waves, sample both compasses at ~7 Hz
  // and feed the session (feedRawMag stops accepting once it has enough).
  if (g_screen == FS_CAL && g_cal.kind() == cal::Kind::FAST_MAG &&
      g_cal.state() == cal::State::COLLECT && !g_calCancelArm &&
      (uint32_t)(millis() - g_calMagTick) >= 140) {
    g_calMagTick = millis();
    MagSample a, b;                       // A to completion then B: no pulse overlap
    if (compassA.readCancelled(a) && compassB.readCancelled(b)) {
      float ca[3] = {(float)a.field_raw[0], (float)a.field_raw[1], (float)a.field_raw[2]};
      float cb[3] = {(float)b.field_raw[0], (float)b.field_raw[1], (float)b.field_raw[2]};
      g_cal.feedRawMag(ca, cb);
    }
    if (g_cal.state() == cal::State::SOLVING) { g_cal.solve(); buzzer::shotOk(); }
    renderCal();
  }

  keypad::Button b;
  keypad::Event  ev;
  while (keypad::next(b, ev)) {
    // Display power: any press is activity. If the panel had dimmed/slept, the
    // waking press is consumed as wake-only -- swallow its whole press..release
    // (the long-press timers below are inhibited too) so it triggers no action.
    if (ev == keypad::Event::PRESSED) {
      bool wasAwake = (g_dimState == DIM_AWAKE);
      noteDisplayActivity();
      if (!wasAwake) { g_wakeSwallow = true; g_wakeBtn = b; continue; }
    }
    if (g_wakeSwallow) {
      if (b == g_wakeBtn && ev == keypad::Event::RELEASED) g_wakeSwallow = false;
      continue;
    }
    // Modal screens own their keys entirely.
    if (g_screen == FS_MENU)     { fieldMenuKey(b, ev);     continue; }
    if (g_screen == FS_CAL)      { fieldCalKey(b, ev);      continue; }
    if (g_screen == FS_VERIFY)   { fieldVerifyKey(b, ev);   continue; }
    if (g_screen == FS_LRUD)     { fieldLrudKey(b, ev);     continue; }
    if (g_screen == FS_DISTREF)  { fieldDistRefKey(b, ev);  continue; }
    if (g_screen == FS_POWEROFF) { fieldPowerOffKey(b, ev); continue; }

    // FS_MAIN / FS_MESSAGES: the survey key map.
    if (ev == keypad::Event::PRESSED) {
      switch (b) {
        case keypad::Button::SHOT:
          // Laser off: this press lights the dot (aim). Laser lit (aim or hold):
          // arm a capture -- it fires on a SHORT release so a ~1.5 s hold can
          // latch pointer-hold instead (and the finger is off the key during
          // the measurement, which is steadier anyway).
          g_shotDownMs = millis();
          g_shotLong   = false;
          if (g_laser == L_OFF) { startAim(); g_shotArmed = false; }
          else                  { g_shotArmed = true; }
          break;
        case keypad::Button::ESC:
          if (g_laser != L_OFF) laserCancel();   // aim or held dot -> off
          break;
        case keypad::Button::MENU:
          g_menuDownMs = millis();          // start the long-press timer
          g_menuLong   = false;
          break;
        case keypad::Button::UP:
        case keypad::Button::DOWN:
          toggleUnits();                    // ft <-> m on the shot screen
          break;
        default: break;
      }
    } else if (ev == keypad::Event::RELEASED) {
      if (b == keypad::Button::SHOT) {
        if (!g_shotLong && g_shotArmed && g_laser != L_OFF) captureAndPublish();
      } else if (b == keypad::Button::MENU && !g_menuLong) {
        if (g_laser != L_OFF) {                 // aiming: MENU taps an AIMED device check
          runVerify(true);                      // the lit/aimed laser takes the check shot
          g_laser = L_OFF;                       // run()'s laser check powered the rail down
        } else if (g_screen == FS_MAIN) {        // survey screen cycle: MAIN -> MESSAGES
          g_screen = FS_MESSAGES; renderField();
        } else {                                 // MESSAGES -> MENU (actions launcher)
          g_screen = FS_MENU; g_menuSel = 0; renderMenu();
        }
      }
    }
    // REPEAT events (UP/DOWN held) are ignored on the survey screens.
  }

  // MENU long-press (~1.5 s) -> switch FIELD<->TEST. Survey screens only.
  if (surveyScreen() && !g_wakeSwallow && keypad::isDown(keypad::Button::MENU) && !g_menuLong &&
      (uint32_t)(millis() - g_menuDownMs) >= LONG_PRESS_MS) {
    g_menuLong = true;
    toggleMode();
  }

  // SHOT long-press with the dot lit (~1.5 s) -> latch / re-arm pointer hold.
  if (surveyScreen() && g_laser != L_OFF && !g_wakeSwallow && keypad::isDown(keypad::Button::SHOT) &&
      !g_shotLong && (uint32_t)(millis() - g_shotDownMs) >= LONG_PRESS_MS) {
    g_shotLong = true;
    pointerHold();
  }

  // Pointer-hold auto-off deadline (battery guard -- see POINTER_HOLD_MS).
  if (g_laser == L_HOLD && (int32_t)(millis() - g_holdDeadline) >= 0) {
    m88b::off();
    g_laser = L_OFF;
    err::report("laser", "Laser dot timed out and switched off - press SHOT to aim again.",
                err::Severity::INFO);
    renderField();
  }

  // Cal aiming-dot auto-off (same battery guard): an aimed COLLECT prompt left
  // un-keyed for POINTER_HOLD_MS parks the dot; the next SHOT re-lights it
  // (fieldCalKey) instead of measuring. Parked BEFORE renderCal() so it stays off.
  if (g_screen == FS_CAL && g_calDotOn &&
      (int32_t)(millis() - g_calDotDeadline) >= 0) {
    g_calDotParked = true;
    calDot(false);
    err::report("laser", kCalDotParkedMsg, err::Severity::INFO);
    renderCal();
  }

  // Periodic refresh: battery + BLE strip, and the hold countdown ticking down.
  // FS_MAIN only (the modal screens redraw on their own events); skipped mid-aim.
  if (g_screen == FS_MAIN && g_laser != L_AIM &&
      (uint32_t)(millis() - g_lastRender) >= FIELD_REFRESH_MS) {
    renderField();
  }
}

// ===========================================================================
// TEST mode
// ===========================================================================
// On entry: RUN every dormant self-check, print each as a sentence over CDC and
// into the err ring, and show the pass/fail summary on screen (professor demand:
// the checks must actually run somewhere).
static void enterTest() {
  g_laser = L_OFF;   // toggleMode() already powered the laser down
  g_testDotOn = false;
  survey::reset();   // drop any live survey leg on the way into TEST
  lrud::reset();     // and any live LRUD station
  g_haveLeg = false;
  ui::setBacklight(BL_FULL);                 // bench mode is always full brightness
  g_dimState = DIM_AWAKE; g_wakeSwallow = false;
  g_rawStream = false; g_laserConsole = false;

  Serial.println();
  Serial.println(F("========== TEST MODE : self-checks =========="));

  struct Check { const char* name; bool (*fn)(); };
  static const Check kChecks[] = {
    { "Magnetometer conversions",     mmc5983ma_selfcheck_conversions },
    { "IMU conversions",              asm330_selfcheck_conversions },
    { "Laser frame parser",           m88b::selfcheckParser },
    { "SAP6 protocol",                sap6::selfcheck },
    { "Shot math (DT0058/Welford)",   shot::shot_selfcheck_math },
    { "Survey quality logic",         survey::survey_selfcheck },
    { "LRUD classification",          lrud::lrud_selfcheck },
    { "UI / keypad / power logic",    ui_selfcheck },
    { "Shot-log records",             storage_selfcheck },
    { "Calibration math",             cal::cal_selfcheck },
    { "Cal-health logic",             calhealth::calhealth_selfcheck },
    { "Survey self-test logic",       selftest::selftest_selfcheck },
  };
  const uint8_t n = (uint8_t)(sizeof(kChecks) / sizeof(kChecks[0]));
  uint8_t pass = 0;
  for (uint8_t i = 0; i < n; i++) {
    bool ok = kChecks[i].fn();
    if (ok) pass++;
    // Each result is a distinct persistent sentence (the err ring keeps the pointer)
    // and err::report mirrors it to CDC as a plain line.
    snprintf(g_stLines[i], sizeof g_stLines[i], "%s self-check %s",
             kChecks[i].name, ok ? "passed." : "FAILED.");
    err::report("self-test", g_stLines[i], ok ? err::Severity::INFO : err::Severity::FAULT);
  }
  snprintf(g_stLines[n], sizeof g_stLines[n], "Self-test: %u of %u checks passed.",
           (unsigned)pass, (unsigned)n);
  err::report("self-test", g_stLines[n], pass == n ? err::Severity::INFO : err::Severity::FAULT);

  Serial.println(F("Bench console live (~2 Hz)."));
  Serial.println(F("Keys:  SHOT=laser range  UP=storage smoke test  DOWN=dump shot-log CSV  MENU=laser dot  ESC=FIELD"));
  Serial.println(F("USB:   l=laser  s=storage  d=shot-log CSV  p=laser dot  r=cal residuals"));
  Serial.println(F("       t=raw sensor stream  u=laser console  c=cal blob  ?=help"));
  Serial.println(F("============================================="));

  if (ui::isOn()) ui::showMessages();   // on-screen pass/fail summary
  g_lastStream = 0;                     // stream on the next tick
}

// One labeled telemetry line over CDC: compass A/B (uT), accel (g), battery (V).
static void testStreamTick() {
  MagSample a, b;
  ImuSample s;
  bool ra = compassA.read(a);   // plain read() = streaming/TEST (carries bridge offset)
  bool rb = compassB.read(b);
  bool ri = imu.read(s);
  float vb = power::batteryVolts();

  Serial.print(F("A[uT] "));
  if (ra) { Serial.print(a.field_uT[0], 1); Serial.print(' '); Serial.print(a.field_uT[1], 1); Serial.print(' '); Serial.print(a.field_uT[2], 1); }
  else      Serial.print(F("read-fail"));
  Serial.print(F("  | B[uT] "));
  if (rb) { Serial.print(b.field_uT[0], 1); Serial.print(' '); Serial.print(b.field_uT[1], 1); Serial.print(' '); Serial.print(b.field_uT[2], 1); }
  else      Serial.print(F("read-fail"));
  Serial.print(F("  | acc[g] "));
  if (ri) { Serial.print(s.accel_g[0], 2); Serial.print(' '); Serial.print(s.accel_g[1], 2); Serial.print(' '); Serial.print(s.accel_g[2], 2); }
  else      Serial.print(F("read-fail"));
  Serial.print(F("  | Vbat "));
  Serial.print(vb, 2);
  Serial.println(F(" V"));
}

// TEST-mode aiming-dot toggle (MENU key / 'p'). Latch the laser pointer on, then
// off, so the bench operator can watch the live compass columns with the dot lit
// versus dark and read off the laser rail's magnetic contribution at the sensor
// cluster (the empirical laser-field check queued in PROFESSOR.md).
static void testToggleLaser() {
  if (!g_testDotOn) {
    if (!m88b::on()) { Serial.println(F("Laser dot: power-up failed.")); return; }
    m88b::pointerOn();
    g_testDotOn = true;
    g_testDotDeadline = millis() + POINTER_HOLD_MS;   // battery guard, as FIELD pointer-hold
    Serial.println(F("Laser dot ON - watch the compass columns for its field contribution."));
  } else {
    m88b::off();
    g_testDotOn = false;
    Serial.println(F("Laser dot OFF - compare the compass columns now."));
  }
}

// SHOT in TEST: a single laser range with its signal quality, over CDC.
static void testLaserShot() {
  Serial.print(F("Laser: "));
  if (!m88b::on()) { Serial.println(F("power-up failed")); return; }
  m88b::Measurement m = m88b::measure();
  if (g_testDotOn) { m88b::pointerOn(); g_testDotDeadline = millis() + POINTER_HOLD_MS; }  // keep lit + re-arm auto-off
  else             m88b::off();         // otherwise idle == rail OFF
  if (m.ok) {
    Serial.print(m.distance_m, 3);
    Serial.print(F(" m   SQ="));
    Serial.print(m.signal_quality);
    Serial.println(F("   (SQ: lower = stronger return)"));
  } else {
    Serial.println(m.error);
  }
}

// Dump the last COMPLETE solve's FULL per-shot residual array as CSV over CDC --
// the bench diagnostic behind the residual-structure evaluation (deciding an
// accel 2nd-order term vs a mag RBF needs all 56 residuals, not the 3 worst).
// Same conventions as shotlog::dumpCsv: a header line, one row per record.
static void testDumpCalResiduals() {
  uint8_t n = 0;
  const float* res = g_cal.lastResiduals(n);
  if (n == 0) {
    Serial.println(F("No full-calibration solve this power cycle - nothing to dump."));
    return;
  }
  Serial.println(F("shot,group,residual_deg"));
  for (uint8_t i = 0; i < n; i++) {
    Serial.print((unsigned)(i + 1));      Serial.print(',');
    Serial.print((unsigned)(i / 4 + 1));  Serial.print(',');   // 4 shots per group (cal.h)
    if (res[i] < 0.0f) Serial.println(F("dropped"));   // auto-drop excluded this shot
    else               Serial.println(res[i], 3);
  }
}

// T1: raw sensor stream (toggle 't'). One dense CSV row -- both compasses (uT),
// accel (g), gyro (dps), and all three die temps (IMU + both MMCs; the extra two
// serve the temp-characterisation card) -- every RAW_STREAM_MS. A failed read
// prints nan for that group's columns. Suppresses the 2 Hz console while armed.
static void rawStreamTick() {
  MagSample a, b; ImuSample s; float tA = 0, tB = 0;
  bool ra = compassA.read(a);
  bool rb = compassB.read(b);
  bool ri = imu.read(s);
  bool ta = compassA.readTemperature(tA);
  bool tb = compassB.readTemperature(tB);

  Serial.print(millis());
  if (ra) for (int i = 0; i < 3; i++) { Serial.print(','); Serial.print(a.field_uT[i], 2); }
  else    Serial.print(F(",nan,nan,nan"));
  if (rb) for (int i = 0; i < 3; i++) { Serial.print(','); Serial.print(b.field_uT[i], 2); }
  else    Serial.print(F(",nan,nan,nan"));
  if (ri) {
    for (int i = 0; i < 3; i++) { Serial.print(','); Serial.print(s.accel_g[i], 4); }
    for (int i = 0; i < 3; i++) { Serial.print(','); Serial.print(s.gyro_dps[i], 2); }
    Serial.print(','); Serial.print(s.temp_c, 2);
  } else Serial.print(F(",nan,nan,nan,nan,nan,nan,nan"));
  Serial.print(','); if (ta) Serial.print(tA, 2); else Serial.print(F("nan"));
  Serial.print(','); if (tb) Serial.print(tB, 2); else Serial.print(F("nan"));
  Serial.println();
}

static void rawStreamToggle() {
  g_rawStream = !g_rawStream;
  if (g_rawStream) {
    Serial.println(F("# raw sensor stream ON (2 Hz labeled console paused; 't' to stop)"));
    Serial.println(F("ms,mAx_uT,mAy_uT,mAz_uT,mBx_uT,mBy_uT,mBz_uT,"
                     "ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,tImu_C,tA_C,tB_C"));
    g_rawStreamTick = 0;                 // emit a row on the next tick
  } else {
    Serial.println(F("# raw sensor stream OFF (2 Hz labeled console resumed)"));
    g_lastStream = 0;
  }
}

// T1: laser protocol console (raw UART passthrough for bench protocol debug).
// Host bytes go to the module verbatim (a script can push raw M88B frames);
// module bytes are shown as hex (a binary protocol is unreadable raw), broken
// into lines on a >= LASER_CONSOLE_GAP_MS RX gap so each reply frame reads on its
// own row. Clean escape = the keypad ESC key: no in-band byte is reserved, so
// the TX path stays fully transparent. An idle timeout also closes it (battery).
static void laserConsoleExit() {
  m88b::off();                 // idle == laser rail OFF (magnetic + battery)
  g_laserConsole = false;
  if (g_lcCol) Serial.println();
  Serial.println(F("Laser console closed -- laser rail off. Back to the TEST console."));
  g_lastStream = 0;            // resume telemetry promptly
}

static void laserConsoleEnter() {
  if (g_testDotOn) { m88b::off(); g_testDotOn = false; }   // known-off starting state
  if (!m88b::on()) { Serial.println(F("Laser console: module power-up failed.")); return; }
  g_laserConsole = true;
  g_lcCol = 0;
  g_laserConsoleIdle = g_laserConsoleLastRx = millis();
  Serial.println();
  Serial.println(F("== LASER UART CONSOLE (M88B on Serial1, 115200 8N1) =="));
  Serial.println(F("Host bytes -> module verbatim; module bytes shown as hex."));
  Serial.println(F("Press the ESC key to exit (5 min idle auto-closes). Other TEST work is paused."));
}

static void laserConsoleTick() {
  while (Serial.available() > 0) {                         // host -> module, verbatim
    m88b::rawWrite((uint8_t)Serial.read());
    g_laserConsoleIdle = millis();
  }
  while (m88b::rawAvailable() > 0) {                       // module -> host, as hex
    if (g_lcCol && (uint32_t)(millis() - g_laserConsoleLastRx) >= LASER_CONSOLE_GAP_MS) {
      Serial.println(); g_lcCol = 0;                       // frame boundary -> new line
    }
    int v = m88b::rawRead();
    if (v < 0) break;
    if (g_lcCol) Serial.print(' ');
    if (v < 0x10) Serial.print('0');
    Serial.print((unsigned)v, HEX);
    if (++g_lcCol >= 16) { Serial.println(); g_lcCol = 0; }
    g_laserConsoleLastRx = g_laserConsoleIdle = millis();
  }
  keypad::Button b; keypad::Event ev;                      // clean escape: keypad ESC
  while (keypad::next(b, ev))
    if (ev == keypad::Event::PRESSED && b == keypad::Button::ESC) { laserConsoleExit(); return; }
  if ((uint32_t)(millis() - g_laserConsoleIdle) >= LASER_CONSOLE_IDLE_MS) {
    Serial.println();
    Serial.println(F("Laser console idle timeout -- closing."));
    laserConsoleExit();
  }
}

// T1/T4: dump the stored calibration blob (cal blob v2, 176 B) as hex over CDC,
// so a third-party tool can read the device's calibration without the source --
// the byte layout is EXPORT.md's cal-blob table. "No calibration stored." if none.
static void dumpCalBlob() {
  uint8_t buf[192];
  int n = storage::loadBlob("cal", buf, sizeof buf);
  if (n <= 0) { Serial.println(F("No calibration stored.")); return; }
  Serial.print(F("cal-blob ")); Serial.println((unsigned)n);
  for (int i = 0; i < n; i++) {
    if (buf[i] < 0x10) Serial.print('0');
    Serial.print((unsigned)buf[i], HEX);
    if ((i & 15) == 15 || i == n - 1) Serial.println();
    else                              Serial.print(' ');
  }
  Serial.println(F("end"));
}

static void printTestHelp() {
  Serial.println(F("TEST console commands:"));
  Serial.println(F("  l  fire one laser range        (also the SHOT key)"));
  Serial.println(F("  s  storage smoke test          (also the UP key)"));
  Serial.println(F("  d  dump the shot-log as CSV     (also the DOWN key)"));
  Serial.println(F("  p  toggle the laser aiming dot  (also the MENU key)"));
  Serial.println(F("  r  dump the last full-cal per-shot residuals as CSV"));
  Serial.println(F("  t  toggle the raw sensor stream (dense CSV: mag/accel/gyro/temp)"));
  Serial.println(F("  u  open the laser protocol console (raw UART passthrough)"));
  Serial.println(F("  c  dump the stored calibration blob as hex"));
  Serial.println(F("  ?  this help.   The ESC key returns to FIELD."));
}

static void testLoop() {
  keypad::poll();
  sapLink.poll();       // SAP6 stays live in TEST
  buzzer::poll();

  // Laser protocol console: while up, the whole bench console is a raw UART
  // bridge to the module (keypad ESC exits). Nothing else runs meanwhile.
  if (g_laserConsole) { laserConsoleTick(); return; }

  keypad::Button b;
  keypad::Event  ev;
  while (keypad::next(b, ev)) {
    if (ev != keypad::Event::PRESSED) continue;
    if      (b == keypad::Button::SHOT) testLaserShot();
    else if (b == keypad::Button::UP)   storage_smoketest();          // real-flash smoke test
    else if (b == keypad::Button::DOWN) shotlog::dumpCsv(Serial);     // bench CSV export
    else if (b == keypad::Button::MENU) testToggleLaser();            // latch the aiming dot on/off
    else if (b == keypad::Button::ESC) {                             // -> FIELD (loop runs enterField)
      if (g_testDotOn) { m88b::off(); g_testDotOn = false; }          // rail fully OFF on TEST exit
      mode::set(mode::Mode::FIELD);
    }
  }

  // Single-char console commands over USB CDC (a terminal is usually open in TEST).
  while (Serial.available()) {
    int c = Serial.read();
    if      (c == 'l' || c == 'L') testLaserShot();
    else if (c == 's' || c == 'S') storage_smoketest();
    else if (c == 'd' || c == 'D') shotlog::dumpCsv(Serial);
    else if (c == 'p' || c == 'P') testToggleLaser();
    else if (c == 'r' || c == 'R') testDumpCalResiduals();
    else if (c == 't' || c == 'T') rawStreamToggle();                 // raw sensor stream
    else if (c == 'u' || c == 'U') { laserConsoleEnter(); return; }   // laser UART console
    else if (c == 'c' || c == 'C') dumpCalBlob();                     // cal blob v2 (hex)
    else if (c == '?' || c == 'h' || c == 'H') printTestHelp();
  }

  // TEST latched dot auto-off: a dot left latched drains the cell, so time it out on the
  // same POINTER_HOLD_MS battery guard the FIELD pointer-hold and cal dot use. MENU / 'p'
  // (or a range shot) re-light + re-arm it.
  if (g_testDotOn && (int32_t)(millis() - g_testDotDeadline) >= 0) {
    m88b::off();
    g_testDotOn = false;
    Serial.println(F("Laser dot timed out and switched off - MENU or 'p' to relight."));
  }

  // Telemetry: the dense raw CSV stream when armed ('t'), else the 2 Hz console.
  if (g_rawStream) {
    if ((uint32_t)(millis() - g_rawStreamTick) >= RAW_STREAM_MS) {
      g_rawStreamTick = millis();
      rawStreamTick();
    }
  } else if ((uint32_t)(millis() - g_lastStream) >= TEST_STREAM_MS) {
    g_lastStream = millis();
    testStreamTick();
  }
}

// Re-enter FIELD: land on the messages screen so its newest line ("FIELD mode --
// ready") is the on-screen switch confirmation (same landing as boot). MENU-short
// flips to the main/shot screen.
static void enterField() {
  m88b::off();                     // defensive: never enter FIELD with the laser rail lit
  g_laser  = L_OFF;
  g_screen = FS_MESSAGES;
  survey::reset();                 // a mode switch drops the live leg (RAM-only aid)
  lrud::reset();                   // and any live LRUD station
  g_haveLeg = false;
  g_wakeSwallow = false;
  noteDisplayActivity();           // enter FIELD bright, inactivity timer reset
  err::report("mode", "FIELD mode -- ready to survey.", err::Severity::INFO);
  renderField();
}

// ===========================================================================
// loop() -- dispatch on the runtime mode, running the enter action on each edge.
// ===========================================================================
void loop() {
  if (mode::get() != g_active) {
    g_active = mode::get();
    if (g_active == mode::Mode::TEST) enterTest();
    else                              enterField();
  }
  if (g_active == mode::Mode::FIELD) fieldLoop();
  else                               testLoop();
}
