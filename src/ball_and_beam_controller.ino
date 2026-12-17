/*
 * Ball-and-Beam Closed-Loop Controller (7x7 Takagi-Sugeno FLC & PID Benchmark)
 * Target Hardware: Arduino Uno, HC-SR04 Ultrasonic Sensor, Rotary Servo Motor
 *
 * Implements a deterministic 100 Hz (10 ms) real-time control loop featuring:
 *   - 2nd-order Tracking Differentiator (TD_R = 6.0) + EMA velocity smoother
 *   - Velocity (+/-12 cm/s) and acceleration (15 cm/s^2) clamping
 *   - Standalone 7x7 Zero-Order Takagi-Sugeno Fuzzy Logic Controller (49 rules)
 *   - Classical PID/PD benchmark (Kp = 0.278, Ki = 0.0, Kd = 0.45)
 *   - Push-rod linkage arcsine geometry compensation (L = 9.0 cm, R = 3.0 cm)
 *   - Autonomous 3-state trial harness (RESETTING -> IDLE -> RUNNING) with
 *     real-time rise time, settling time, overshoot, and steady-state error
 */

#include <Servo.h>

// ============================================================================
// Hardware Pins & Geometry
// ============================================================================
const int   TRIG_PIN      = 7;
const int   ECHO_PIN      = 6;
const int   SERVO_PIN     = 9;

const int   SERVO_NEUTRAL = 106;     // Calibrated level-beam servo angle (deg)
const int   SERVO_TRAVEL  = 30;      // Max angular travel (+/-30 deg)
const float SERVO_DIR     = 1.0f;    // Actuator polarity (+1 or -1)
const float WHEEL_R       = 3.0f;    // Servo horn radius R (cm)
const float LEVER_L       = 9.0f;    // Beam lever arm length L (cm)

// ============================================================================
// Timing & Experimental Evaluation Constants
// ============================================================================
const float LOOP_INTERVAL_S = 0.01f;     // 10 ms control loop (100 Hz)
const float US_PER_SEC      = 1000000.0f;
const float MAX_TRIAL_S     = 60.0f;     // Timeout for invalid trial rejection

const float TARGETS[]       = {20.0f};   // Fixed 20 cm midpoint setpoint
const float RISE_LOW_PCT    = 0.10f;     // 10% step threshold
const float RISE_HIGH_PCT   = 0.90f;     // 90% step threshold
const float SETTLE_VEL_CM_S = 1.5f;      // Velocity threshold for settling (cm/s)
const float SETTLE_DUR_S    = 3.0f;      // Continuous hold duration (s)

const bool  DEBUG_ON        = false;     // false = CSV/metrics evaluation mode

// ============================================================================
// Signal Conditioning & Actuator Limits
// ============================================================================
const float ECHO_TO_CM   = 0.01723f; // Ultrasonic echo-to-distance factor (cm/us)
const float TD_R         = 6.0f;     // Tracking differentiator speed factor
const float VEL_BETA     = 0.11f;    // Exponential moving average velocity smoothing
const float VEL_MAX      = 12.0f;    // Velocity saturation clamp (+/-12 cm/s)
const float ACC_MAX      = 15.0f;    // Acceleration clamp (15 cm/s^2)
const float VEL_DEADBAND = 0.10f;    // Deadband suppressing residual sensor jitter

const float TAR_ALPHA    = 1.0f;     // Servo command smoothing factor
const float SLEW_MAX     = 15.0f;    // Max servo step per cycle (deg)

// ============================================================================
// Controller Selection & Tuned Parameters
// ============================================================================
float pidController(float e, float v);
float fuzzyController(float e, float v);
typedef float (*ControllerFn)(float, float);

// Swap between fuzzyController and pidController to benchmark both architectures
const ControllerFn ACTIVE_CONTROLLER = fuzzyController;

// Classical PID/PD Benchmark Gains (Ki = 0 prevents stiction-induced windup)
const float KP = 0.278f;
const float KI = 0.0f;
const float KD = 0.45f;

// ============================================================================
// 7x7 Zero-Order Takagi-Sugeno Fuzzy Logic Controller (Tables II, III, IV)
// Sets: 0=NB, 1=NM, 2=NS, 3=ZE, 4=PS, 5=PM, 6=PB
// Outermost sets (NB, PB) use saturating trapezoidal shoulders; inner sets use triangles.
// ============================================================================
const int   NUM_SETS    = 7;
const float FUZZY_SCALE = 0.9f;  // Global output gain scaling coefficient

// Position Error Membership Functions over [-10, 10] cm (Table II)
// Row format: {left_base, peak, right_base}
const float ERROR_MF[NUM_SETS][3] = {
  { -10.0f, -10.0f,  -7.5f },  // eNB (left shoulder, saturates <= -10.0)
  {  -7.5f,  -5.0f,  -2.5f },  // eNM
  {  -5.0f,  -2.5f,   0.0f },  // eNS
  {  -1.5f,   0.0f,   1.5f },  // eZE
  {   0.0f,   2.5f,   5.0f },  // ePS
  {   2.5f,   5.0f,   7.5f },  // ePM
  {   7.5f,  10.0f,  10.0f }   // ePB (right shoulder, saturates >= +10.0)
};

// Ball Velocity Membership Functions over [-5, 5] cm/s (Table III)
const float VEL_MF[NUM_SETS][3] = {
  {  -5.0f,  -5.0f,  -4.0f },  // vNB (left shoulder, saturates <= -5.0)
  {  -4.0f,  -2.5f,  -1.2f },  // vNM
  {  -2.5f,  -1.2f,   0.0f },  // vNS
  {  -0.5f,   0.0f,   0.5f },  // vZE (narrow zero band attenuates noise)
  {   0.0f,   1.2f,   2.5f },  // vPS
  {   1.2f,   2.5f,   4.0f },  // vPM
  {   4.0f,   5.0f,   5.0f }   // vPB (right shoulder, saturates >= +5.0)
};

// 7x7 Rule Base: Crisp Singleton Beam Angle Outputs in Degrees (Table IV)
// Rows: Error (eNB .. ePB), Columns: Velocity (vNB .. vPB)
const float FUZZY_RULES[NUM_SETS][NUM_SETS] = {
  // vNB    vNM    vNS    vZE    vPS    vPM    vPB
  { -12.0f, -10.0f, -8.0f, -6.0f, -4.0f, -2.0f,  0.0f },  // eNB
  { -10.0f,  -8.0f, -6.0f, -4.0f, -2.0f,  0.0f,  2.0f },  // eNM
  {  -8.0f,  -6.0f, -4.0f, -2.0f,  0.0f,  1.0f,  3.0f },  // eNS
  {  -5.0f,  -3.0f, -2.0f,  0.0f,  1.0f,  2.0f,  4.0f },  // eZE
  {  -3.0f,  -1.0f,  0.0f,  1.0f,  2.0f,  4.0f,  6.0f },  // ePS
  {  -2.0f,   0.0f,  2.0f,  4.0f,  6.0f,  8.0f, 10.0f },  // ePM
  {   0.0f,   2.0f,  4.0f,  6.0f,  8.0f, 10.0f, 12.0f }   // ePB
};

// ============================================================================
// Runtime State
// ============================================================================
enum TrialState { RESETTING, IDLE, RUNNING };
TrialState currentState = RESETTING;

Servo servo;
int   currentTarget = 0;
float srvAngle      = SERVO_NEUTRAL;
float tarAngle      = SERVO_NEUTRAL;

unsigned long nowUs       = 0UL;
unsigned long lastLoopUs  = 0UL;
unsigned long tRunStartUs = 0UL;
float         dt          = LOOP_INTERVAL_S;

float rawPos    = 0.0f;
float tdPos     = 0.0f;
float tdVel     = 0.0f;
float filtVel   = 0.0f;
float prevVel   = 0.0f;
float posError  = 0.0f;
float integral  = 0.0f;
bool  tdInit    = false;

bool  loggingActive = false;
bool  logToggle     = true;
int   idleTicks     = 0;

// Evaluation metrics state
int           evTarget   = 0;
unsigned long evT0Us     = 0UL;
float         evInitPos  = 0.0f;
float         evStep     = 0.0f;
bool          evRise10   = false;
unsigned long evT10Us    = 0UL;
bool          evRisen    = false;
float         evRiseUs   = -1.0f;
float         evPeakDev  = 0.0f;
bool          evInBand   = false;
unsigned long evBandTUs  = 0UL;
bool          evSettled  = false;
float         evSettleUs = -1.0f;
float         evSsErr    = 0.0f;
bool          evPrinted  = false;

// ============================================================================
// Fuzzy Membership & Inference Functions
// ============================================================================
inline float triMF(float x, float a, float b, float c) {
  if (x <= a || x >= c) return 0.0f;
  return (x < b) ? (x - a) / (b - a) : (c - x) / (c - b);
}

inline float leftShoulderMF(float x, float peak, float rightBase) {
  if (x <= peak) return 1.0f;
  if (x >= rightBase) return 0.0f;
  return (rightBase - x) / (rightBase - peak);
}

inline float rightShoulderMF(float x, float leftBase, float peak) {
  if (x <= leftBase) return 0.0f;
  if (x >= peak) return 1.0f;
  return (x - leftBase) / (peak - leftBase);
}

float evalMembership(const float mf[NUM_SETS][3], float x, int idx) {
  if (idx == 0)            return leftShoulderMF(x, mf[idx][1], mf[idx][2]);
  if (idx == NUM_SETS - 1) return rightShoulderMF(x, mf[idx][0], mf[idx][1]);
  return triMF(x, mf[idx][0], mf[idx][1], mf[idx][2]);
}

float fuzzyController(float e, float v) {
  float num = 0.0f;
  float den = 0.0f;

  for (int i = 0; i < NUM_SETS; i++) {
    float muE = evalMembership(ERROR_MF, e, i);
    if (muE < 1e-6f) continue;

    for (int j = 0; j < NUM_SETS; j++) {
      float muV = evalMembership(VEL_MF, v, j);
      if (muV < 1e-6f) continue;

      float w = muE * muV;  // Product t-norm rule firing strength
      num += w * (FUZZY_SCALE * FUZZY_RULES[i][j]);
      den += w;
    }
  }

  if (den < 1e-6f) return 0.0f;  // Guard against division by zero
  return -(num / den);           // Match actuator sign convention
}

// ============================================================================
// Classical PID / PD Benchmark Controller
// ============================================================================
float pidController(float e, float v) {
  integral += e * dt;
  float control = KP * e + KI * integral - KD * v;
  return -control;
}

// ============================================================================
// Sensing, Tracking Differentiator & Servo Geometry Compensation
// ============================================================================
void readUltrasonicDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long echoUs = pulseIn(ECHO_PIN, HIGH, 5000UL);
  if (echoUs == 0) return;

  rawPos = echoUs * ECHO_TO_CM;
}

void updateStateEstimate(float measuredPos) {
  if (measuredPos <= 0.0f) return;

  if (!tdInit) {
    tdPos   = measuredPos;
    tdVel   = 0.0f;
    filtVel = 0.0f;
    prevVel = 0.0f;
    tdInit  = true;
  }

  // 2nd-order tracking differentiator
  float tdErr = tdPos - measuredPos;
  tdVel += dt * (-TD_R * TD_R * tdErr - 2.0f * TD_R * tdVel);
  tdPos += dt * tdVel;

  // EMA smoothing + acceleration & velocity clamping + deadband
  float vSmooth = VEL_BETA * tdVel + (1.0f - VEL_BETA) * prevVel;
  float dv      = constrain(vSmooth - prevVel, -ACC_MAX * dt, ACC_MAX * dt);
  filtVel       = constrain(prevVel + dv, -VEL_MAX, VEL_MAX);
  prevVel       = filtVel;

  if (abs(filtVel) < VEL_DEADBAND) filtVel = 0.0f;
  posError = TARGETS[currentTarget] - tdPos;
}

void commandServo(float beamAngleDeg) {
  // Arcsine push-rod linkage compensation: sin(theta_servo) = (L/R) * sin(theta_beam)
  float sinVal   = constrain((LEVER_L / WHEEL_R) * sin(beamAngleDeg * DEG_TO_RAD), -1.0f, 1.0f);
  float servoCmd = asin(sinVal) * RAD_TO_DEG;

  tarAngle = TAR_ALPHA * (SERVO_NEUTRAL + SERVO_DIR * servoCmd) + (1.0f - TAR_ALPHA) * tarAngle;
  tarAngle = constrain(tarAngle, SERVO_NEUTRAL - SERVO_TRAVEL, SERVO_NEUTRAL + SERVO_TRAVEL);

  float slew = constrain(tarAngle - srvAngle, -SLEW_MAX, SLEW_MAX);
  srvAngle  += slew;
  servo.write((int)srvAngle);
}

// ============================================================================
// Autonomous Evaluation Harness
// ============================================================================
void resetTrialMetrics() {
  tRunStartUs   = nowUs;
  evTarget      = currentTarget;
  evT0Us        = nowUs;
  evInitPos     = tdPos;
  evStep        = TARGETS[currentTarget] - tdPos;

  evRise10      = false;
  evT10Us       = 0UL;
  evRisen       = false;
  evRiseUs      = -1.0f;
  evPeakDev     = 0.0f;
  evInBand      = false;
  evBandTUs     = 0UL;
  evSettled     = false;
  evSettleUs    = -1.0f;
  evSsErr       = 0.0f;
  evPrinted     = false;
  integral      = 0.0f;
  loggingActive = true;
}

void evaluateTrial() {
  float absStep = abs(evStep);
  if (absStep < 0.5f) return;

  // 10% -> 90% Rise Time
  if (!evRisen) {
    float traveled = (evStep > 0.0f) ? (tdPos - evInitPos) : (evInitPos - tdPos);
    float frac     = traveled / absStep;
    if (!evRise10 && frac >= RISE_LOW_PCT) {
      evRise10 = true;
      evT10Us  = nowUs;
    }
    if (evRise10 && frac >= RISE_HIGH_PCT) {
      evRisen  = true;
      evRiseUs = (float)(nowUs - evT10Us);
    }
  }

  // Peak Overshoot past target
  float dev = (evStep > 0.0f) ? (tdPos - TARGETS[evTarget]) : (TARGETS[evTarget] - tdPos);
  if (dev > evPeakDev) evPeakDev = dev;

  // Settling criterion: |velocity| <= 1.5 cm/s continuously for 3.0 s
  if (!evSettled) {
    if (abs(filtVel) <= SETTLE_VEL_CM_S) {
      if (!evInBand) {
        evInBand  = true;
        evBandTUs = nowUs;
      } else if ((float)(nowUs - evBandTUs) / US_PER_SEC >= SETTLE_DUR_S) {
        evSettled  = true;
        evSettleUs = (float)(evBandTUs - evT0Us);
        evSsErr    = posError;

        if (!evPrinted) {
          float overshootPct = (evPeakDev / absStep) * 100.0f;
          Serial.print("METRICS,");
          Serial.print(TARGETS[evTarget], 1);
          Serial.print(",");
          if (evRisen) Serial.print(evRiseUs / US_PER_SEC, 3);
          else         Serial.print("NA");
          Serial.print(",");
          Serial.print(evSettleUs / US_PER_SEC, 3);
          Serial.print(",");
          Serial.print(overshootPct, 2);
          Serial.print(",");
          Serial.println(evSsErr, 3);

          evPrinted     = true;
          tRunStartUs   = nowUs;
          currentState  = RESETTING;
          loggingActive = false;
        }
      }
    } else {
      evInBand = false;
    }
  }
}

void printDebugTelemetry(float e, float v, float u) {
  Serial.print("raw_err:"); Serial.print(TARGETS[currentTarget] - rawPos, 2);
  Serial.print(",err:");    Serial.print(e, 2);
  Serial.print(",vel:");    Serial.print(v, 2);
  Serial.print(",cmd:");    Serial.println(u, 2);
}

void controlTick() {
  logToggle = !logToggle;
  readUltrasonicDistance();
  updateStateEstimate(rawPos);

  switch (currentState) {
    case RUNNING: {
      if (loggingActive && !DEBUG_ON && logToggle) {
        Serial.print((nowUs - evT0Us) / US_PER_SEC, 3);
        Serial.print(",");
        Serial.println(posError, 2);
      }

      float beamCmd = ACTIVE_CONTROLLER(posError, filtVel);
      commandServo(beamCmd);

      if (DEBUG_ON) printDebugTelemetry(posError, filtVel, beamCmd);
      else          evaluateTrial();

      if (!DEBUG_ON && ((nowUs - tRunStartUs) / US_PER_SEC > MAX_TRIAL_S)) {
        Serial.println("INVALID,Timeout");
        tRunStartUs   = nowUs;
        currentState  = RESETTING;
        loggingActive = false;
      }
      break;
    }

    case RESETTING: {
      float elapsed = (nowUs - tRunStartUs) / US_PER_SEC;
      if      (elapsed < 0.5f) commandServo(-5.0f);
      else if (elapsed < 1.0f) commandServo(-2.0f);
      else if (elapsed < 6.0f) commandServo(-0.5f);
      else if (elapsed < 8.0f) commandServo(-4.0f);
      else if (elapsed < 9.5f) commandServo(-2.0f);
      else                     currentState = IDLE;
      break;
    }

    case IDLE: {
      idleTicks++;
      if (idleTicks >= 5) {
        servo.write(SERVO_NEUTRAL + 2);
        idleTicks    = 0;
        currentState = RUNNING;
        resetTrialMetrics();
      }
      break;
    }
  }
}

// ============================================================================
// Arduino Entry Points
// ============================================================================
void setup() {
  Serial.begin(250000);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  servo.attach(SERVO_PIN);
  servo.write(SERVO_NEUTRAL);

  lastLoopUs  = micros();
  tRunStartUs = lastLoopUs;
}

void loop() {
  nowUs = micros();
  unsigned long elapsedUs = nowUs - lastLoopUs;
  if (elapsedUs >= (unsigned long)(LOOP_INTERVAL_S * US_PER_SEC)) {
    dt         = (float)elapsedUs / US_PER_SEC;
    lastLoopUs = nowUs;
    controlTick();
  }
}
