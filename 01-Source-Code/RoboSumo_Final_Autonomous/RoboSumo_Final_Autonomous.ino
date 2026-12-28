
/*
  =====================================================================
  EGR 604 - IMPLEMENTATION AND MEASUREMENT
  ROBOSUMO TEAM B - FINAL AUTONOMOUS PROGRAM
  =====================================================================

  TEAM MEMBERS:
    Maaz Bin Fazal
    Tania Martinez Rodriguez

  HARDWARE:
    Arduino Uno (ATmega328P) with Sensor Shield V5.0
    L298N dual H-bridge motor driver
    Two HC-SR04 ultrasonic sensors (front and rear)
    Four digital IR boundary sensors
    Status LED connected to D13

  PIN CONNECTIONS:
    L298N: ENA D9, IN1 D8, IN2 D7, ENB D10, IN3 D6, IN4 D5
    Front ultrasonic: TRIG D4, ECHO D11
    Rear ultrasonic:  TRIG D3, ECHO D2
    Front IR: LEFT A2, RIGHT A4
    Rear IR:  LEFT A3, RIGHT A5
    Status LED: D13

  SENSOR LOGIC:
    IR BLACK = HIGH
    IR WHITE = LOW
    Valid ultrasonic target range = 2 cm to 70 cm

  MOTOR OUTPUT PATTERNS IN THIS PROGRAM:
    FORWARD:  IN1 HIGH, IN2 LOW, IN3 HIGH, IN4 LOW
    BACKWARD: IN1 LOW,  IN2 HIGH, IN3 LOW,  IN4 HIGH
    SPIN_LEFT: left motor backward, right motor forward

  AUTONOMOUS ALGORITHM:
    1. Keep the motors stopped during the startup delay.
    2. Scan with the front ultrasonic sensor first.
    3. If no front target is detected, scan with the rear sensor.
    4. Front detection selects forward attack; rear detection
       selects backward attack.
    5. If neither sensor detects a target, rotate for the timed
       90-degree search interval and repeat the scan.
    6. Check the four IR sensors continuously, giving white-line
       detection priority over searching and attacking.
    7. Stop briefly, escape away from the detected boundary, and
       return to the search cycle.
    8. If both front and rear IR groups detect white, stop until
       one end clears and a safe escape direction is available.

  SUBMISSION SCOPE:
    This is the autonomous-only program. It does not include the
    Bluetooth / MIT App Inventor manual-control program.

  The explanatory comments have been added for readability.
  Executable statements, pin assignments, constants, state logic,
  motor directions, and sensor behavior are retained from the
  supplied autonomous source.
  =====================================================================
*/

// =========== MOTOR PINS ===========
// ENA and ENB control motor speed through PWM; IN1-IN4 select motor direction.

const byte ENA = 9;
const byte IN1 = 8;
const byte IN2 = 7;

const byte ENB = 10;
const byte IN3 = 6;
const byte IN4 = 5;

// ========== ULTRASONIC ============
// Each HC-SR04 has a TRIG output and an ECHO input.

const byte FRONT_ECHO = 11;
const byte FRONT_TRIG = 4;

const byte REAR_ECHO = 2;
const byte REAR_TRIG = 3;

// ========== IR SENSORS ============
// The two front and two rear digital IR sensors monitor the ring boundary.

const byte FRONT_IR_L = A2;
const byte FRONT_IR_R = A4;

const byte REAR_IR_L = A3;
const byte REAR_IR_R = A5;

// ========== LED ===================
// The LED indicates whether the robot is attacking from the front or rear.

const byte LED_PIN = 13;

// ========== SETTINGS =============
// These constants are the tuning values for motor speed, sensor range, and timing.

const byte MOTOR_SPEED = 255;  // PWM speed used for straight movement and attacks (0-255).

const float MIN_CM = 2.0;      // Ignore ultrasonic readings closer than 2 cm.
const float MAX_CM = 70.0;     // Ignore ultrasonic readings farther than 70 cm.

const unsigned long START_DELAY = 1500;  // Startup pause in milliseconds.

// CALIBRATE THIS VALUE ON YOUR ROBOT
const unsigned long TURN_90_MS = 300;    // Timed search rotation; calibrated on the robot.

const unsigned long MOTOR_PAUSE = 40;    // Pause before applying a newly requested direction.
const unsigned long BORDER_STOP_MS = 100; // Stop interval before escaping a boundary.
const unsigned long ESCAPE_EXTRA_MS = 200; // Extra retreat time after the IR sensor clears white.

const unsigned long LOSS_FAR_MS = 350;    // Target-loss grace period when last distance was over 10 cm.
const unsigned long LOSS_NEAR_MS = 1000;  // Longer grace period when last distance was 10 cm or less.

const unsigned long PING_GAP_MS = 35;     // Gap between scan pings to reduce sensor cross-talk.
const unsigned long ATTACK_PING_MS = 65;  // Interval between distance checks during an attack.

const unsigned long ECHO_TIMEOUT = 9000; // Maximum pulseIn wait, in microseconds.

// ========== STATES ===============

// Each RobotState represents one behavior in the autonomous control sequence.
enum RobotState {
  SCAN,
  TURN_90,
  ATTACK_FRONT,
  ATTACK_REAR,
  BORDER_STOP,
  ESCAPE,
  RECOVERY_STOP,
  BOTH_WHITE
};

// Motion values are translated into L298N pin signals by setDirection().
enum Motion {
  STOPPED,
  FORWARD,
  BACKWARD,
  SPIN_LEFT
};

RobotState state = SCAN;          // The first autonomous behavior is to scan for an opponent.
Motion currentMotion = STOPPED;   // Remembers the last requested motion.

// ========== VARIABLES ============

unsigned long startupTime = 0;    // Time when setup() starts; used for the startup delay.
unsigned long stateTime = 0;      // Time when the current state began.
unsigned long motorReadyTime = 0; // Time when a new motor direction was requested.

unsigned long lastPingTime = 0;   // Time of the most recent ultrasonic ping.
unsigned long lastTargetTime = 0; // Time of the most recent valid opponent detection.
unsigned long clearanceTime = 0;  // Measures how long the active IR sensor has remained clear.

float lastTargetDistance = 100;   // Most recent valid opponent distance, in centimeters.

bool scanFrontDone = false;       // Tracks whether the front sensor has been checked in this scan cycle.
bool foundFront = false;          // Records a front-side target detection during scanning.
bool foundRear = false;           // Records a rear-side target detection during scanning.

int escapeDirection = -1;         // -1: front boundary, escape backward; +1: rear boundary, escape forward.

// ========== MOTOR FUNCTIONS ======

// Disable both L298N enable channels by setting their PWM outputs to zero.
void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

// Set the four L298N input pins to select forward, backward, or left-spin motion.
void setDirection(Motion direction) {

  // Physical motor polarity flipped from the previous sketch.
  // Confirm physical forward/backward with both wheels raised.
  // FORWARD: both motor channels receive the forward polarity pattern.
  if (direction == FORWARD) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  }
  // BACKWARD: both motor channels receive the reverse polarity pattern.
  else if (direction == BACKWARD) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  }
  // SPIN_LEFT: left and right motors rotate in opposite directions.
  else if (direction == SPIN_LEFT) {
    // Left motor physically backward; right motor physically forward.
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  }
}

// Non-blocking direction switching
// Apply a motion request safely: stop on a direction change, wait, then apply PWM.
void moveRobot(Motion requested) {

  unsigned long now = millis();

  // A stop request immediately disables the motor outputs.
  if (requested == STOPPED) {
    stopMotors();
    currentMotion = STOPPED;
    return;
  }

  // A direction change first stops the motors and starts the safety pause.
  if (requested != currentMotion) {

    stopMotors();
    currentMotion = requested;
    motorReadyTime = now;
    return;
  }

  // Do not energize the motors until the direction-change pause has elapsed.
  if (now - motorReadyTime < MOTOR_PAUSE) {
    stopMotors();
    return;
  }

  setDirection(requested);

  analogWrite(ENA, MOTOR_SPEED);
  analogWrite(ENB, MOTOR_SPEED);
}

// ========== BOUNDARY =============

// Return true when either front IR sensor reports white (LOW).
bool frontWhite() {

  return digitalRead(FRONT_IR_L) == LOW ||
         digitalRead(FRONT_IR_R) == LOW;
}

// Return true when either rear IR sensor reports white (LOW).
bool rearWhite() {

  return digitalRead(REAR_IR_L) == LOW ||
         digitalRead(REAR_IR_R) == LOW;
}

// ========== ULTRASONIC ===========

// Trigger one ultrasonic sensor and return its distance in cm; return -1 for invalid readings.
float readDistance(byte trig, byte echo) {

  digitalWrite(trig, LOW);
  delayMicroseconds(2);

  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);

  // pulseIn() measures the echo HIGH time; the timeout is specified in microseconds.
  unsigned long duration =
    pulseIn(echo, HIGH, ECHO_TIMEOUT);

  // Boundary is checked after echo wait
  if (frontWhite() || rearWhite()) {
    return -1;
  }

  if (duration == 0) {
    return -1;
  }

  // Convert sound travel time to distance: speed of sound / 2 for the round trip.
  float cm = duration * 0.0343 / 2.0;

  if (cm < MIN_CM || cm > MAX_CM) {
    return -1;
  }

  return cm;
}

// ========== LED ===================

// Keep the LED on for front attack, blink it for rear attack, and turn it off otherwise.
void updateLED() {

  if (state == ATTACK_FRONT) {

    digitalWrite(LED_PIN, HIGH);
  }

  else if (state == ATTACK_REAR) {

    // Fast blinking
    bool blink = (millis() / 100) % 2 == 0;

    digitalWrite(
      LED_PIN,
      blink ? HIGH : LOW
    );
  }

  else {

    digitalWrite(LED_PIN, LOW);
  }
}

// ========== STATE CHANGE =========

// Central state-transition function: stop motion, update the state, and reset related timers.
void changeState(RobotState next) {

  moveRobot(STOPPED);

  state = next;
  stateTime = millis();

  if (next == SCAN) {

    scanFrontDone = false;
    foundFront = false;
    foundRear = false;

    lastPingTime = 0;
    lastTargetTime = 0;
    lastTargetDistance = 100;
  }

  if (next == ESCAPE) {
    clearanceTime = 0;
  }

  if (next == ATTACK_FRONT ||
      next == ATTACK_REAR) {

    lastTargetTime = millis();
    lastPingTime = 0;
  }
}

// ========== BORDER CHECK ==========

// Read both IR groups and give boundary avoidance priority over opponent behavior.
void checkBoundary() {

  bool fw = frontWhite();
  bool rw = rearWhite();

  // If both ends detect white, stop and wait rather than choosing an unsafe direction.
  if (fw && rw) {

    if (state != BOTH_WHITE) {
      changeState(BOTH_WHITE);
    }

    return;
  }

  if (state == BOTH_WHITE ||
      state == BORDER_STOP) {
    return;
  }

  // During escape, check whether the opposite end has also reached the white boundary.
  if (state == ESCAPE) {

    // Opposite edge detected during escape
    if (escapeDirection == -1 && rw) {

      escapeDirection = 1;
      changeState(BORDER_STOP);
    }

    else if (escapeDirection == 1 && fw) {

      escapeDirection = -1;
      changeState(BORDER_STOP);
    }

    return;
  }

  // Front white detected: select backward escape.
  if (fw) {

    escapeDirection = -1;
    changeState(BORDER_STOP);
  }

  // Rear white detected: select forward escape.
  else if (rw) {

    escapeDirection = 1;
    changeState(BORDER_STOP);
  }
}

// ========== SETUP =================

// Run once at startup: configure all pins, stop the motors, and record startup time.
void setup() {

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(FRONT_TRIG, OUTPUT);
  pinMode(FRONT_ECHO, INPUT);

  pinMode(REAR_TRIG, OUTPUT);
  pinMode(REAR_ECHO, INPUT);

  pinMode(FRONT_IR_L, INPUT);
  pinMode(FRONT_IR_R, INPUT);

  pinMode(REAR_IR_L, INPUT);
  pinMode(REAR_IR_R, INPUT);

  pinMode(LED_PIN, OUTPUT);

  digitalWrite(FRONT_TRIG, LOW);
  digitalWrite(REAR_TRIG, LOW);

  stopMotors();
  digitalWrite(LED_PIN, LOW);

  startupTime = millis();
  stateTime = startupTime;
}

// ========== MAIN LOOP =============

// Runs repeatedly: enforce startup delay, check the boundary, update LED, and execute the active state.
void loop() {

  unsigned long now = millis();

  // Startup delay gives the operator time to place the robot before it begins moving.
  // Wait 1.5 seconds after reset
  if (now - startupTime < START_DELAY) {

    moveRobot(STOPPED);
    digitalWrite(LED_PIN, LOW);
    return;
  }

  // Boundary sensors are checked before search or attack decisions.
  // PRIORITY 1: White boundary
  checkBoundary();
  updateLED();

  now = millis();

  switch (state) {

    // SCAN: stop, read the front sensor first, then read the rear sensor.
    // ========== SCAN ==============

    case SCAN: {

      moveRobot(STOPPED);

      // First scan the front HC-SR04; a valid reading selects ATTACK_FRONT.
      // Read front first
      if (!scanFrontDone) {

        float d = readDistance(
          FRONT_TRIG, FRONT_ECHO
        );

        checkBoundary();
        if (state != SCAN) break;

        scanFrontDone = true;
        lastPingTime = millis();

        if (d > 0) {

          foundFront = true;
          lastTargetDistance = d;

          changeState(ATTACK_FRONT);
        }

        break;
      }

      // Wait between pings so the two ultrasonic sensors do not interfere with each other.
      // Wait to prevent ultrasonic cross-talk
      if (now - lastPingTime < PING_GAP_MS) {
        break;
      }

      // Then scan the rear HC-SR04; a valid reading selects ATTACK_REAR.
      // Read rear
      float d = readDistance(
        REAR_TRIG, REAR_ECHO
      );

      checkBoundary();
      if (state != SCAN) break;

      if (d > 0) {

        foundRear = true;
        lastTargetDistance = d;

        changeState(ATTACK_REAR);
      }

      else {

        // No valid target was found, so rotate and begin another scan cycle.
        // No target front or rear
        changeState(TURN_90);
      }

      break;
    }

    // TURN_90: rotate for TURN_90_MS, then stop and return to SCAN.
    // ========== TURN 90 ===========

    case TURN_90:

      if (now - stateTime >= TURN_90_MS) {

        // Stop, then scan both directions again
        changeState(SCAN);
      }

      else {

        moveRobot(SPIN_LEFT);
      }

      break;

    // ATTACK_FRONT: drive forward while the front sensor continues to detect the opponent.
    // ========== FRONT ATTACK ======

    case ATTACK_FRONT: {

      // Command forward movement using the motor polarity defined in setDirection().
      moveRobot(FORWARD);

      if (now - lastPingTime >= ATTACK_PING_MS) {

        float d = readDistance(
          FRONT_TRIG, FRONT_ECHO
        );

        checkBoundary();
        if (state != ATTACK_FRONT) break;

        lastPingTime = millis();

        if (d > 0) {

          lastTargetDistance = d;
          lastTargetTime = millis();
        }
      }

      unsigned long lossTime =
        lastTargetDistance <= 10.0
          ? LOSS_NEAR_MS
          : LOSS_FAR_MS;

      if (millis() - lastTargetTime > lossTime) {

        changeState(RECOVERY_STOP);
      }

      break;
    }

    // ATTACK_REAR: drive backward while the rear sensor continues to detect the opponent.
    // ========== REAR ATTACK =======

    case ATTACK_REAR: {

      // Command backward movement using the motor polarity defined in setDirection().
      moveRobot(BACKWARD);

      if (now - lastPingTime >= ATTACK_PING_MS) {

        float d = readDistance(
          REAR_TRIG, REAR_ECHO
        );

        checkBoundary();
        if (state != ATTACK_REAR) break;

        lastPingTime = millis();

        if (d > 0) {

          lastTargetDistance = d;
          lastTargetTime = millis();
        }
      }

      unsigned long lossTime =
        lastTargetDistance <= 10.0
          ? LOSS_NEAR_MS
          : LOSS_FAR_MS;

      if (millis() - lastTargetTime > lossTime) {

        changeState(RECOVERY_STOP);
      }

      break;
    }

    // BORDER_STOP: keep both motors stopped for the configured pause before escaping.
    // ========== BORDER STOP =======

    case BORDER_STOP:

      moveRobot(STOPPED);

      if (now - stateTime >= BORDER_STOP_MS) {

        changeState(ESCAPE);
      }

      break;

    // ESCAPE: move away from the boundary that triggered the IR sensors.
    // ========== ESCAPE ============

    case ESCAPE: {

      bool activeWhite =
        escapeDirection == -1
          ? frontWhite()
          : rearWhite();

      // Front white -> backward
      // Rear white -> forward
      if (escapeDirection == -1) {

        moveRobot(BACKWARD);
      }

      else {

        moveRobot(FORWARD);
      }

      // Keep resetting the clear timer while the active IR pair still sees white.
      if (activeWhite) {

        clearanceTime = 0;
      }

      else {

        // Start the extra-escape timer only after the active IR pair changes back to black.
        if (clearanceTime == 0) {
          clearanceTime = now;
        }

        if (
          now - clearanceTime >= ESCAPE_EXTRA_MS
        ) {

          changeState(RECOVERY_STOP);
        }
      }

      break;
    }

    // RECOVERY_STOP: pause briefly, then return to SCAN.
    // ========== RECOVERY STOP =====

    case RECOVERY_STOP:

      moveRobot(STOPPED);

      if (now - stateTime >= 100) {

        changeState(SCAN);
      }

      break;

    // BOTH_WHITE: stop until the sensors identify a direction that is no longer on white.
    // ========== BOTH WHITE ========

    case BOTH_WHITE:

      moveRobot(STOPPED);

      // Front has cleared while rear still sees white: choose the safe backward escape.
      if (frontWhite() && !rearWhite()) {

        escapeDirection = -1;
        changeState(BORDER_STOP);
      }

      // Rear has cleared while front still sees white: choose the safe forward escape.
      else if (rearWhite() && !frontWhite()) {

        escapeDirection = 1;
        changeState(BORDER_STOP);
      }

      // Both ends have cleared the white boundary: resume through RECOVERY_STOP.
      else if (!frontWhite() && !rearWhite()) {

        changeState(RECOVERY_STOP);
      }

      break;
  }
}
