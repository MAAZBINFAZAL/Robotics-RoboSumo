// --------------- PIN DEFINITIONS (FLIPPED 180°) ---------------

// New Left motor (Was Old Right)
#define ENA 10
#define IN1 8
#define IN2 7

// New Right motor (Was Old Left)
#define ENB 9
#define IN3 6
#define IN4 5

// --------------- MOTOR SPEEDS ---------------

// Base target speed (0 - 255)
// If the robot drifts LEFT, lower speedRight.
// If the robot drifts RIGHT, lower speedLeft.
int speedLeft  = 240; // Keep at 180 unless drifting right
int speedRight = 240; // Keep at 180 unless drifting left

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // Initial delay
  delay(3000);

  // 1. Move forward (Corrected to use forward function)
  forward();
  delay(5000);
  stopMotors();
  delay(1000);

  // 2. Move backward (Corrected to use backward function)
  backward();
  delay(5000);
  stopMotors();
  delay(1000);

  // 3. Turn right
  turnRight();
  delay(2000);
  stopMotors();
  delay(1000);

  // 4. Turn left
  turnLeft();
  delay(2000);
  stopMotors();
}

void loop() {
  // Sequence runs once
}

// --------------- MOVEMENT FUNCTIONS ---------------

// Move forward
void forward() {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  analogWrite(ENA, speedLeft);
  analogWrite(ENB, speedRight);
}

// Move backward
void backward() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  analogWrite(ENA, speedLeft);
  analogWrite(ENB, speedRight);
}

// Turn right (pivot)
void turnRight() {
  // Left motor forward
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  // Right motor backward
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  analogWrite(ENA, speedLeft);
  analogWrite(ENB, speedRight);
}

// Turn left (pivot)
void turnLeft() {
  // Left motor backward
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  // Right motor forward
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  analogWrite(ENA, speedLeft);
  analogWrite(ENB, speedRight);
}

// Stop both motors
void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}