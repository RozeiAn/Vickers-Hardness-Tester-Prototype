/*
 * Vickers Hardness Tester — Group 7
 * 
 * Workflow:
 * IDLE → SEEK_CONTACT → LOAD_APPLY → DWELL → RETRACT
 * → CAMERA_POSITION → IMAGE_CAPTURE → MEASURE → CALCULATE_HV → COMPLETE
 * 
 * Requires: HX711 library (install via Arduino Library Manager)
 */

#include <HX711.h>

// ── Pin Definitions ───────────────────────────────────────────────────────────
#define STEP_PIN    9
#define DIR_PIN     10
#define EN_PIN      8
#define HX711_DT    4
#define HX711_SCK   5

// ── Load Cell ─────────────────────────────────────────────────────────────────
HX711 scale;
float calibration_factor = 1.0;   // TODO: tune this during calibration

// ── Thresholds & Test Parameters ──────────────────────────────────────────────
const float INDENTER_CONTACT_THRESHOLD = 30.59;   // g  (~0.3 N)
const float CAMERA_CONTACT_THRESHOLD   = 6.63;    // g  (~0.065 N)
const float TARGET_LOAD                = 203.94;  // g  (~2 N) — adjust per material:
                                                  //   Soft plastic:      100 g
                                                  //   Hard plastic:   200-300 g
                                                  //   Soft metal (Al): 300-500 g
const unsigned long DWELL_TIME_MS      = 10000;  // 10 second dwell
const int   RETRACT_STEPS              = 2000;   // steps to retract after dwell
const int   STEP_DELAY_US              = 800;    // µs per half-step pulse

// ── State Machine ─────────────────────────────────────────────────────────────
enum State {
  IDLE,
  SEEK_CONTACT,
  LOAD_APPLY,
  DWELL,
  RETRACT,
  CAMERA_POSITION,
  IMAGE_CAPTURE,
  MEASURE,
  CALCULATE_HV,
  COMPLETE
};

State currentState = IDLE;

// ── Shared Variables ──────────────────────────────────────────────────────────
unsigned long dwellStartTime = 0;
float d_x = 0.0;   // indent diagonal 1 (mm) — entered after imaging
float d_y = 0.0;   // indent diagonal 2 (mm) — entered after imaging
float HV  = 0.0;   // computed hardness value

// ── Motor Helpers ─────────────────────────────────────────────────────────────
void stepDown(int steps) {
  digitalWrite(DIR_PIN, HIGH);  // HIGH = downward direction
  for (int i = 0; i < steps; i++) {
    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(STEP_DELAY_US);
    digitalWrite(STEP_PIN, LOW);
    delayMicroseconds(STEP_DELAY_US);
  }
}

void stepUp(int steps) {
  digitalWrite(DIR_PIN, LOW);   // LOW = upward direction
  for (int i = 0; i < steps; i++) {
    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(STEP_DELAY_US);
    digitalWrite(STEP_PIN, LOW);
    delayMicroseconds(STEP_DELAY_US);
  }
}

// ── Load Cell Helper ──────────────────────────────────────────────────────────
float readForce() {
  return scale.get_units(3);    // average of 3 readings, returns grams
}

// ── Setup ─────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(9600);

  // Motor driver
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN,  OUTPUT);
  pinMode(EN_PIN,   OUTPUT);
  digitalWrite(EN_PIN, LOW);    // active LOW — arms the TMC2209 driver

  // Load cell (HX711)
  scale.begin(HX711_DT, HX711_SCK);
  scale.set_scale(calibration_factor);
  scale.tare();                 // zero the scale on boot

  Serial.println("========================================");
  Serial.println("  Vickers Hardness Tester — Group 7");
  Serial.println("========================================");
  Serial.println("Send 'S' to begin a test.");
}

// ── Main Loop ─────────────────────────────────────────────────────────────────
void loop() {
  switch (currentState) {

    // ── IDLE ─────────────────────────────────────────────────────────────────
    case IDLE:
      if (Serial.available()) {
        char cmd = Serial.read();
        if (cmd == 'S' || cmd == 's') {
          Serial.println("\n[IDLE] Start received → SEEK_CONTACT");
          currentState = SEEK_CONTACT;
        }
      }
      break;

    // ── SEEK_CONTACT ─────────────────────────────────────────────────────────
    // Lower indenter one step at a time until the indenter contact
    // threshold is reached (~30.59 g / 0.3 N)
    case SEEK_CONTACT: {
      float force = readForce();
      if (force < INDENTER_CONTACT_THRESHOLD) {
        stepDown(1);
      } else {
        Serial.print("[SEEK_CONTACT] Contact at ");
        Serial.print(force, 3);
        Serial.println(" g → LOAD_APPLY");
        currentState = LOAD_APPLY;
      }
      break;
    }

    // ── LOAD_APPLY ────────────────────────────────────────────────────────────
    // Continue lowering slowly under closed-loop load cell control
    // until target indentation load is reached
    case LOAD_APPLY: {
      float force = readForce();
      if (force < TARGET_LOAD) {
        stepDown(1);
      } else {
        Serial.print("[LOAD_APPLY] Target load reached: ");
        Serial.print(force, 3);
        Serial.println(" g → DWELL");
        dwellStartTime = millis();
        currentState = DWELL;
      }
      break;
    }

    // ── DWELL ─────────────────────────────────────────────────────────────────
    // Hold at target load for 10 seconds
    case DWELL: {
      unsigned long elapsed = millis() - dwellStartTime;
      if (elapsed < DWELL_TIME_MS) {
        Serial.print("[DWELL] Holding... ");
        Serial.print(elapsed / 1000);
        Serial.println(" s");
        delay(1000);
      } else {
        Serial.println("[DWELL] 10 s complete → RETRACT");
        currentState = RETRACT;
      }
      break;
    }

    // ── RETRACT ───────────────────────────────────────────────────────────────
    // Raise indenter a fixed number of steps to clear the sample
    case RETRACT:
      Serial.println("[RETRACT] Retracting...");
      stepUp(RETRACT_STEPS);
      Serial.println("[RETRACT] Done.");
      Serial.println("  → Remove indenter, attach USB microscope camera.");
      Serial.println("  → Send 'C' when camera is mounted and ready.");
      currentState = CAMERA_POSITION;
      break;

    // ── CAMERA_POSITION ───────────────────────────────────────────────────────
    // Wait for user to confirm camera swap, then lower camera under its
    // own lighter contact threshold (~6.63 g / 0.065 N)
    case CAMERA_POSITION:
      if (Serial.available()) {
        char cmd = Serial.read();
        if (cmd == 'C' || cmd == 'c') {
          Serial.println("[CAMERA_POSITION] Lowering camera to sample...");
          while (readForce() < CAMERA_CONTACT_THRESHOLD) {
            stepDown(1);
          }
          Serial.println("[CAMERA_POSITION] Camera in position → IMAGE_CAPTURE");
          currentState = IMAGE_CAPTURE;
        }
      }
      break;

    // ── IMAGE_CAPTURE ─────────────────────────────────────────────────────────
    // Prompt user to capture image via USB microscope software,
    // then confirm when done
    case IMAGE_CAPTURE:
      Serial.println("[IMAGE_CAPTURE] Capture the indent image in your microscope software.");
      Serial.println("  → Send 'I' when image is captured.");
      currentState = MEASURE;   // advance; MEASURE will wait for serial
      break;

    // ── MEASURE ───────────────────────────────────────────────────────────────
    // User enters the two measured diagonals from the captured image
    case MEASURE:
      if (Serial.available()) {
        char cmd = Serial.read();
        if (cmd == 'I' || cmd == 'i') {
          Serial.println("[MEASURE] Enter diagonal d_x (mm) and press Enter:");
          while (!Serial.available());
          d_x = Serial.parseFloat();

          Serial.println("[MEASURE] Enter diagonal d_y (mm) and press Enter:");
          while (!Serial.available());
          d_y = Serial.parseFloat();

          Serial.print("  d_x = "); Serial.print(d_x, 4); Serial.println(" mm");
          Serial.print("  d_y = "); Serial.print(d_y, 4); Serial.println(" mm");
          currentState = CALCULATE_HV;
        }
      }
      break;

    // ── CALCULATE_HV ──────────────────────────────────────────────────────────
    // Custom conical hardness formula: HV = 4P / (π · d_avg²)
    // where d_avg = (d_x + d_y) / 2
    case CALCULATE_HV: {
      float d_avg  = (d_x + d_y) / 2.0;
      float load_N = TARGET_LOAD * 9.81 / 1000.0;  // convert g to N
      HV = (4.0 * load_N) / (PI * d_avg * d_avg);

      Serial.println("\n========== RESULTS ==========");
      Serial.print("  Applied Load : "); Serial.print(TARGET_LOAD, 1); Serial.println(" g");
      Serial.print("  Applied Load : "); Serial.print(load_N, 4);      Serial.println(" N");
      Serial.print("  d_x          : "); Serial.print(d_x, 4);         Serial.println(" mm");
      Serial.print("  d_y          : "); Serial.print(d_y, 4);         Serial.println(" mm");
      Serial.print("  d_avg        : "); Serial.print(d_avg, 4);       Serial.println(" mm");
      Serial.print("  HV (4P/πd²)  : "); Serial.print(HV, 4);         Serial.println();
      Serial.println("=============================");

      currentState = COMPLETE;
      break;
    }

    // ── COMPLETE ──────────────────────────────────────────────────────────────
    case COMPLETE:
      scale.tare();             // re-zero load cell for next run
      Serial.println("\n[COMPLETE] Test finished. Send 'S' to run a new test.\n");
      currentState = IDLE;
      break;
  }
}