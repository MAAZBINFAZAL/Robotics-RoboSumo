/*
  RoboSumo - ONE FRONT ultrasonic sensor, four floor IR line sensors.
  Based on your working RoboSumo_DualUltrasonic_SideEscape.ino.

  PHYSICAL FRONT = side with HC-SR04 ultrasonic sensor.
  PHYSICAL REAR  = opposite end (NO ultrasonic sensor installed).

  Wiring (Arduino Uno / L298N):
    LEFT MOTOR : ENA=9,  IN1=6, IN2=5   (swapped logical channels)
    RIGHT MOTOR: ENB=10, IN3=8, IN4=7
    FRONT HC-SR04: TRIG=A0, ECHO=A1
    FLOOR IR: A2 front-left, A4 front-right,
              A5 rear-left, A3 rear-right
    FLOOR white=LOW (0); black=HIGH (1).

  Behavior:
    - Search: spin about two full rotations, then drive forward briefly;
      repeat until the front ultrasonic finds an opponent.
    - When a target appears during the spin, turn a little farther in the SAME
      direction to align before attacking (adjustable time and speed).
    - FRONT ultrasonic detects opponent -> FORWARD as long as each completed
      ultrasonic measurement remains in range. Resume search after a miss.
      Hold the latest reading only while the next ping is in progress.
    - Either FRONT floor sensor reads white -> BACKWARD for a minimum time.
    - Either REAR floor sensor reads white -> FORWARD for a minimum time.
    - After all four floor sensors see black, continue the escape until the
      minimum duration AND an all-black clearance interval are complete.
    - FRONT-LEFT + REAR-LEFT white -> pivot RIGHT (away from left edge).
    - FRONT-RIGHT + REAR-RIGHT white -> pivot LEFT (away from right edge).
    - Conflicting white across both ends -> STOP unless exactly one full
      side pair is white; floor IR safety always outranks the front sonar.

  The HC-SR04 uses digital pulses on A0/A1. Nonblocking echo measurements
  keep floor sensors responsive. No rear ultrasonic logic or pins are used.
  The existing motor polarity corrections and gains are preserved.
*/

#include <Arduino.h>

// ---------------------- PIN ASSIGNMENTS -----------------------------
const byte ENA = 9,  IN1 = 6, IN2 = 5; // Logical LEFT motor
const byte ENB = 10, IN3 = 8, IN4 = 7; // Logical RIGHT motor

const byte FRONT_TRIG = A0, FRONT_ECHO = A1;
const byte FRONT_LEFT  = A2;
const byte FRONT_RIGHT = A4;
const byte REAR_LEFT   = A5;
const byte REAR_RIGHT  = A3;
const byte LED_PIN = 13;
const byte WHITE_LEVEL = LOW;

// ---------------------- TUNING --------------------------------------
const int TURN_PWM         = 180; // Continuous on-the-spot search rotation
const int FRONT_ATTACK_PWM = 250;
const int ESCAPE_PWM       = 250;
const int SIDE_TURN_PWM    = 170; // Pivot away if both IRs on one side see white

// Search movement. 360 degrees is TIMED, not measured: calibrate on the ring!
const unsigned long SEARCH_ONE_TURN_MS = 1100; // Estimate for ONE full 360 deg spin
const byte SEARCH_ROTATIONS = 2;              // Spin this many turns, then advance
const unsigned long SEARCH_FORWARD_MS = 450;  // Forward step after those turns
const int SEARCH_FORWARD_PWM = 170;           // Slower than attack; helps avoid edges

// Extra rotation in the same direction as the search spin when a target
// is FIRST seen while spinning. Use a small value; too much overshoots.
const int ALIGN_TURN_PWM = 150;
const unsigned long ALIGN_TURN_MS = 100;

// Motor gain tuning: 100 = original speed; lower the faster motor's value.
// If it veers RIGHT while going forward, try LEFT_GAIN_PERCENT=96.
const int LEFT_GAIN_PERCENT  = 96;
const int RIGHT_GAIN_PERCENT = 100;

// Keep the direction corrections from the last motor-gain test.
const bool INVERT_LEFT_MOTOR  = true;
const bool INVERT_RIGHT_MOTOR = true;

const float MIN_DISTANCE_CM = 2.0f;  // Minimum accepted echo distance
const float FRONT_DETECT_CM = 60.0f; // Attack when front echo is within this range
const unsigned long SONAR_PERIOD_MS = 65;     // Minimum gap between front sensor pings
const unsigned long SONAR_TIMEOUT_US = 25000UL;

// Floor-line escape: both timers must complete before searching again.
// These are elapsed times, not blocking delay() calls.
const unsigned long FRONT_ESCAPE_MIN_MS = 2000; // Minimum backward retreat
const unsigned long REAR_ESCAPE_MIN_MS  = 2000; // Minimum forward retreat
const unsigned long ESCAPE_CLEAR_MS     = 350; // Extra after ALL floor IRs read black
const unsigned long SIDE_ESCAPE_MIN_MS  = 450; // Minimum left/right pivot
const unsigned long SIDE_CLEAR_MS       = 200; // Extra pivot after all IRs read black
// Keep these conservative: longer escapes/turns can reach another edge.
const unsigned long REVERSAL_PAUSE_MS = 40;
const unsigned long START_DELAY_MS = 1500;
const bool DEBUG_SERIAL = true;               // 9600 baud, states only

// ---------------------- ROBOT STATES --------------------------------
enum RobotState {
  SEARCH, ALIGN_TARGET, ATTACK_FRONT,
  ESCAPE_LINE, ESCAPE_SIDE_LEFT, ESCAPE_SIDE_RIGHT, BOTH_WHITE
};
enum SearchStep { SEARCH_SPIN, SEARCH_ADVANCE };

// Explicit prototypes avoid Arduino's automatic-prototype issue with enums.
void setSearchStep(SearchStep next);

RobotState state = SEARCH;
SearchStep searchStep = SEARCH_SPIN;
unsigned long searchStepAt = 0;
unsigned long alignStartedAt = 0;
unsigned long bootAt = 0;
bool started = false;

// ---------------------- MOTOR CONTROL -------------------------------
// Signed commands: positive = physical FORWARD (toward front ultrasonic).
int appliedLeft = 0, appliedRight = 0;
int previousLeftSign = 0, previousRightSign = 0;
bool reversalPause = false;
unsigned long reversalAt = 0;

int signOf(int v) { return (v > 0) - (v < 0); }

void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  appliedLeft = appliedRight = 0;
}

void drive(int left, int right) {
  // Use long math for Arduino Uno's 16-bit int.
  left  = constrain((long)left  * LEFT_GAIN_PERCENT  / 100L, -255L, 255L);
  right = constrain((long)right * RIGHT_GAIN_PERCENT / 100L, -255L, 255L);

  if (left == 0 && right == 0) {
    stopMotors();
    return;
  }

  const int leftSign = signOf(left), rightSign = signOf(right);
  const bool reversing =
      (leftSign && previousLeftSign && leftSign != previousLeftSign) ||
      (rightSign && previousRightSign && rightSign != previousRightSign);

  if (reversing && !reversalPause) {
    stopMotors();
    reversalPause = true;
    reversalAt = millis();
  }
  if (reversalPause) {
    if (millis() - reversalAt < REVERSAL_PAUSE_MS) return;
    reversalPause = false;
    previousLeftSign = previousRightSign = 0;
  }
  if (left == appliedLeft && right == appliedRight) return;

  stopMotors();
  const int electricalLeft  = INVERT_LEFT_MOTOR  ? -left  : left;
  const int electricalRight = INVERT_RIGHT_MOTOR ? -right : right;
  digitalWrite(IN1, electricalLeft > 0 ? HIGH : LOW);
  digitalWrite(IN2, electricalLeft < 0 ? HIGH : LOW);
  digitalWrite(IN3, electricalRight > 0 ? HIGH : LOW);
  digitalWrite(IN4, electricalRight < 0 ? HIGH : LOW);
  analogWrite(ENA, abs(left));
  analogWrite(ENB, abs(right));
  appliedLeft = left;
  appliedRight = right;
  if (leftSign) previousLeftSign = leftSign;
  if (rightSign) previousRightSign = rightSign;
}

// ---------------------- FRONT ULTRASONIC ----------------------------
// Poll ECHO without pulseIn() or delay(); allows responsive floor checks.
bool frontTargetDetected = false; // Result of the most recent completed ping
float lastDistanceCm = -1.0f;  // -1 means no valid echo / timeout

bool pingActive = false;
bool echoRising = false;
unsigned long pingStartedUs = 0;
unsigned long echoRiseUs = 0;
unsigned long lastPingAtMs = 0;

void cancelSonar() {
  pingActive = false;
  echoRising = false;
}

void resetTarget() {
  frontTargetDetected = false;
  lastDistanceCm = -1.0f;
}

void updateSonar() {
  const unsigned long nowUs = micros();

  if (pingActive) {
    const bool levelHigh = digitalRead(FRONT_ECHO) == HIGH;

    if (!echoRising && levelHigh) {
      echoRising = true;
      echoRiseUs = nowUs;
    } else if (echoRising && !levelHigh) {
      const unsigned long echoWidthUs = nowUs - echoRiseUs;
      const float cm = echoWidthUs * 0.0343f / 2.0f;
      lastDistanceCm = cm;
      // Update on every finished ping: one miss ends the current attack.
      frontTargetDetected = cm >= MIN_DISTANCE_CM && cm <= FRONT_DETECT_CM;
      pingActive = false;
    }

    if (pingActive && micros() - pingStartedUs >= SONAR_TIMEOUT_US) {
      lastDistanceCm = -1.0f;
      frontTargetDetected = false;
      pingActive = false;
    }
  }

  if (pingActive || millis() - lastPingAtMs < SONAR_PERIOD_MS) return;

  // If ECHO is stuck HIGH, do not retain a previous attack indefinitely.
  if (digitalRead(FRONT_ECHO) == HIGH) {
    frontTargetDetected = false;
    lastDistanceCm = -1.0f;
    return;
  }

  echoRising = false;
  pingActive = true;
  lastPingAtMs = millis();
  pingStartedUs = micros();
  digitalWrite(FRONT_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(FRONT_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(FRONT_TRIG, LOW);
}

// ---------------------- FLOOR-LINE SAFETY ---------------------------
// The robot cannot strafe. Side escapes pivot AWAY from the white edge.
// A completed side pair takes priority over the old BOTH_WHITE rule.
enum EscapeMode {
  ESC_NONE, ESC_BACKWARD, ESC_FORWARD,
  ESC_TURN_LEFT, ESC_TURN_RIGHT, ESC_STOP
};
void commandEscape(EscapeMode mode);
EscapeMode escapeMode = ESC_NONE;
bool escaping = false;
bool clearTimerStarted = false;
unsigned long escapeStartedAt = 0;
unsigned long clearStartedAt = 0;

void commandEscape(EscapeMode mode) {
  switch (mode) {
    case ESC_BACKWARD:  drive(-ESCAPE_PWM, -ESCAPE_PWM); break;
    case ESC_FORWARD:   drive( ESCAPE_PWM,  ESCAPE_PWM); break;
    case ESC_TURN_LEFT: drive(-SIDE_TURN_PWM, SIDE_TURN_PWM); break;
    case ESC_TURN_RIGHT:drive( SIDE_TURN_PWM,-SIDE_TURN_PWM); break;
    default:            stopMotors(); break;
  }
}

void setSearchStep(SearchStep next) {
  searchStep = next;
  searchStepAt = millis();
  if (DEBUG_SERIAL) {
    if (next == SEARCH_SPIN) Serial.println(F("SEARCH STEP: spin"));
    else Serial.println(F("SEARCH STEP: drive forward"));
  }
}

void restartSearch() {
  state = SEARCH;
  setSearchStep(SEARCH_SPIN); // Start the two-turn count over on every restart.
  resetTarget();
  cancelSonar();
  // Allow a fresh ping as soon as we resume searching.
  lastPingAtMs = millis() - SONAR_PERIOD_MS;
}

bool handleBoundary() {
  const unsigned long now = millis();
  const bool fl = digitalRead(FRONT_LEFT)  == WHITE_LEVEL;
  const bool fr = digitalRead(FRONT_RIGHT) == WHITE_LEVEL;
  const bool rl = digitalRead(REAR_LEFT)   == WHITE_LEVEL;
  const bool rr = digitalRead(REAR_RIGHT)  == WHITE_LEVEL;
  const bool frontWhite = fl || fr;
  const bool rearWhite  = rl || rr;

  if (frontWhite || rearWhite) {
    EscapeMode requestedMode;

    // Exactly one complete side is white: turn AWAY from that side.
    if (fl && rl && !fr && !rr) {
      requestedMode = ESC_TURN_RIGHT;
    } else if (fr && rr && !fl && !rl) {
      requestedMode = ESC_TURN_LEFT;
    }
    // Once a side-turn has started, don't abruptly switch to a forward or
    // backward retreat just because one of the two side sensors clears.
    else if (escaping && escapeMode == ESC_TURN_RIGHT &&
             (fl || rl) && !fr && !rr) {
      requestedMode = ESC_TURN_RIGHT;
    } else if (escaping && escapeMode == ESC_TURN_LEFT &&
               (fr || rr) && !fl && !rl) {
      requestedMode = ESC_TURN_LEFT;
    }
    // White on both ends but NOT exclusively one side: unsafe/ambiguous.
    else if (frontWhite && rearWhite) {
      requestedMode = ESC_STOP;
    } else if (frontWhite) {
      requestedMode = ESC_BACKWARD;
    } else {
      requestedMode = ESC_FORWARD;
    }

    // Never restart the minimum escape timer on every loop. Only start it
    // on a new escape or when the required movement changes.
    if (!escaping || requestedMode != escapeMode) escapeStartedAt = now;
    escaping = true;
    escapeMode = requestedMode;
    clearTimerStarted = false; // Any white resets the all-black timer.

    if (requestedMode == ESC_STOP) state = BOTH_WHITE;
    else if (requestedMode == ESC_TURN_LEFT) state = ESCAPE_SIDE_LEFT;
    else if (requestedMode == ESC_TURN_RIGHT) state = ESCAPE_SIDE_RIGHT;
    else state = ESCAPE_LINE;

    cancelSonar();
    resetTarget();
    commandEscape(requestedMode);
    return true;
  }

  // All four floor sensors now read BLACK. Complete both the minimum
  // travel/turn time and the additional uninterrupted black-clearance time.
  if (escaping) {
    if (escapeMode == ESC_STOP) {
      // No safe direction from ambiguous inputs: resume search once clear.
      escaping = false;
      escapeMode = ESC_NONE;
      clearTimerStarted = false;
      restartSearch();
      return true;
    }

    if (!clearTimerStarted) {
      clearTimerStarted = true;
      clearStartedAt = now;
    }

    unsigned long minimumMs = SIDE_ESCAPE_MIN_MS;
    unsigned long clearanceMs = SIDE_CLEAR_MS;
    if (escapeMode == ESC_BACKWARD) {
      minimumMs = FRONT_ESCAPE_MIN_MS;
      clearanceMs = ESCAPE_CLEAR_MS;
    } else if (escapeMode == ESC_FORWARD) {
      minimumMs = REAR_ESCAPE_MIN_MS;
      clearanceMs = ESCAPE_CLEAR_MS;
    }

    const bool minimumElapsed = now - escapeStartedAt >= minimumMs;
    const bool clearanceElapsed = now - clearStartedAt >= clearanceMs;
    if (!minimumElapsed || !clearanceElapsed) {
      commandEscape(escapeMode);
      return true;
    }

    escaping = false;
    escapeMode = ESC_NONE;
    clearTimerStarted = false;
    restartSearch();
    return true;
  }
  return false;
}

// ---------------------- LED / DEBUG ---------------------------------
void showStatus() {
  if (state == SEARCH) digitalWrite(LED_PIN, LOW);
  else if (state == ATTACK_FRONT)
    digitalWrite(LED_PIN, HIGH);
  else if (state == ALIGN_TARGET)
    digitalWrite(LED_PIN, (millis() / 100) % 2);
  else digitalWrite(LED_PIN, (millis() / (state == BOTH_WHITE ? 100 : 250)) % 2);

  if (!DEBUG_SERIAL) return;
  static int previousState = -1;
  if (previousState == (int)state) return;
  previousState = (int)state;
  switch (state) {
    case SEARCH:       Serial.println(F("SEARCH: spin / forward / repeat")); break;
    case ALIGN_TARGET: Serial.println(F("FRONT SONAR: extra alignment turn")); break;
    case ATTACK_FRONT: Serial.println(F("FRONT SONAR: FORWARD")); break;
    case ESCAPE_LINE:       Serial.println(F("LINE: front/rear retreat")); break;
    case ESCAPE_SIDE_LEFT:  Serial.println(F("LINE: right-side pair -> turn LEFT")); break;
    case ESCAPE_SIDE_RIGHT: Serial.println(F("LINE: left-side pair -> turn RIGHT")); break;
    case BOTH_WHITE:        Serial.println(F("LINE: conflicting white -> STOP")); break;
  }
}

// ---------------------- ARDUINO SETUP / LOOP ------------------------
void setup() {
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  stopMotors();
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);

  pinMode(FRONT_LEFT, INPUT);  pinMode(FRONT_RIGHT, INPUT);
  pinMode(REAR_LEFT, INPUT);   pinMode(REAR_RIGHT, INPUT);
  pinMode(FRONT_TRIG, OUTPUT); digitalWrite(FRONT_TRIG, LOW);
  pinMode(FRONT_ECHO, INPUT);
  pinMode(LED_PIN, OUTPUT);   digitalWrite(LED_PIN, LOW);

  if (DEBUG_SERIAL) {
    Serial.begin(9600);
    Serial.println(F("RoboSumo: FRONT HC-SR04 A0/A1 only; 4 floor IR"));
  }
  bootAt = millis();
  lastPingAtMs = bootAt - SONAR_PERIOD_MS;
}

void loop() {
  const unsigned long now = millis();
  if (now - bootAt < START_DELAY_MS) {
    stopMotors();
    showStatus();
    return;
  }
  if (!started) {
    started = true;
    restartSearch();
  }

  // Highest priority: floor sensors ALWAYS interrupt search, alignment,
  // forward movement and attack. No blocking delays in any of these actions.
  if (handleBoundary()) {
    showStatus();
    return;
  }

  // The front sonar runs while spinning, advancing, aligning or attacking.
  updateSonar();

  switch (state) {
    case SEARCH:
      if (frontTargetDetected) {
        if (searchStep == SEARCH_SPIN && ALIGN_TURN_MS > 0) {
          // Target was first spotted during rotation: overscan slightly
          // BEFORE charging, so the chassis finishes pointing at it.
          state = ALIGN_TARGET;
          alignStartedAt = millis();
          drive(-ALIGN_TURN_PWM, ALIGN_TURN_PWM);
        } else {
          // Target detected during the forward search step: already facing it.
          state = ATTACK_FRONT;
          drive(FRONT_ATTACK_PWM, FRONT_ATTACK_PWM);
        }
        break;
      }

      if (searchStep == SEARCH_SPIN) {
        // Estimate two revolutions by elapsed turning time; no encoder/gyro.
        const unsigned long spinTimeMs =
            SEARCH_ONE_TURN_MS * (unsigned long)SEARCH_ROTATIONS;
        if (millis() - searchStepAt >= spinTimeMs) {
          setSearchStep(SEARCH_ADVANCE);
          drive(SEARCH_FORWARD_PWM, SEARCH_FORWARD_PWM);
        } else {
          drive(-TURN_PWM, TURN_PWM);
        }
      } else {
        if (millis() - searchStepAt >= SEARCH_FORWARD_MS) {
          setSearchStep(SEARCH_SPIN);
          drive(-TURN_PWM, TURN_PWM);
        } else {
          drive(SEARCH_FORWARD_PWM, SEARCH_FORWARD_PWM);
        }
      }
      break;

    case ALIGN_TARGET:
      // Finish the short extra turn. Check the latest completed echo before
      // committing to a forward attack; a lost target means resume searching.
      if (millis() - alignStartedAt < ALIGN_TURN_MS) {
        drive(-ALIGN_TURN_PWM, ALIGN_TURN_PWM);
      } else if (frontTargetDetected) {
        state = ATTACK_FRONT;
        drive(FRONT_ATTACK_PWM, FRONT_ATTACK_PWM);
      } else {
        restartSearch();
        drive(-TURN_PWM, TURN_PWM);
      }
      break;

    case ATTACK_FRONT:
      if (frontTargetDetected) {
        drive(FRONT_ATTACK_PWM, FRONT_ATTACK_PWM);
      } else {
        // A completed missed ping ends the attack. Begin a NEW two-turn cycle.
        restartSearch();
        drive(-TURN_PWM, TURN_PWM);
      }
      break;

    case ESCAPE_LINE:
    case ESCAPE_SIDE_LEFT:
    case ESCAPE_SIDE_RIGHT:
    case BOTH_WHITE:
      stopMotors(); // Safe fallback; boundary handling normally owns these.
      break;
  }
  showStatus();
}
