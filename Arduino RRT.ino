// ================== PIN CONFIGURATION ==================
const int PWM2A = 11;      // M1 motor PWM signal pin
const int PWM2B = 3;       // M2 motor PWM signal pin
const int PWM0A = 6;       // M3 motor PWM signal pin
const int PWM0B = 5;       // M4 motor PWM signal pin

const int DIR_CLK   = 4;   // Shift register clock
const int DIR_EN    = 7;   // L293D enable
const int DATA_PIN  = 8;   // Shift register data
const int DIR_LATCH = 12;  // Shift register latch

// Direction bit patterns for 74HC595 → L293D
// NOTE: These may need adjustment depending on your shield wiring
const byte Move_Forward  = 39;   // example pattern
const byte Move_Backward = 216;
const byte Left_Move     = 116;
const byte Right_Move    = 139;
const byte Right_Rotate  = 149;
const byte Left_Rotate   = 106;
const byte Stop_Motors   = 0;

// ================== ULTRASONIC HC-SR04 CONFIG ==================
const int TRIG_PIN = 9;    // change if you wired differently
const int ECHO_PIN = 10;   // change if you wired differently

// Stop if object is closer than this distance (cm)
const float OBSTACLE_STOP_CM = 5.0;

// Read distance from HC-SR04 in centimeters
float readDistanceCM() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 30000UL); // timeout 30ms
  if (duration == 0) {
    // No echo → assume nothing near
    return 400.0;
  }
  // speed of sound ~0.0343 cm/us → distance = t * 0.0343 / 2
  float distance = duration * 0.0343f / 2.0f;
  return distance;
}

// ================== LOW LEVEL MOTOR CONTROL ==================

void sendDirection(byte pattern) {
  // *** IMPORTANT: This is exactly as in your working code ***
  digitalWrite(DIR_EN, LOW);   // enable outputs (active low on your shield)
  digitalWrite(DIR_LATCH, LOW);
  shiftOut(DATA_PIN, DIR_CLK, MSBFIRST, pattern);
  digitalWrite(DIR_LATCH, HIGH);
  // keep EN low to keep outputs active
}

void setPWMAll(int pwm) {
  pwm = constrain(pwm, 0, 255);
  analogWrite(PWM2A, pwm);
  analogWrite(PWM2B, pwm);
  analogWrite(PWM0A, pwm);
  analogWrite(PWM0B, pwm);
}

void stopAll() {
  setPWMAll(0);
  sendDirection(Stop_Motors);
}

// ================== HIGH LEVEL MOTION WITH OBSTACLE CHECK ==================

// NEW helper: run any motion, but keep checking HC-SR04
void runMotionWithObstacleCheck(byte directionMask, int pwm, unsigned long duration_ms) {
  setPWMAll(pwm);
  sendDirection(directionMask);

  unsigned long start = millis();
  while (millis() - start < duration_ms) {
    float d = readDistanceCM();
    if (d < OBSTACLE_STOP_CM) {
      // Obstacle close → stop and notify Python
      stopAll();
      Serial.println("OBS");    // Python listens for this
      return;
    }
    delay(20); // small delay to avoid blocking too hard
  }

  // Time finished and no obstacle → stop normally
  stopAll();
}

// Wrappers that keep your same interface used from Python
void moveForward(int pwm, unsigned long duration_ms) {
  runMotionWithObstacleCheck(Move_Forward, pwm, duration_ms);
}

void moveBackward(int pwm, unsigned long duration_ms) {
  // Still check sensor; mainly protects if obstacle is in front
  runMotionWithObstacleCheck(Move_Backward, pwm, duration_ms);
}

void rotateLeft(int pwm, unsigned long duration_ms) {
  runMotionWithObstacleCheck(Left_Rotate, pwm, duration_ms);
}

void rotateRight(int pwm, unsigned long duration_ms) {
  runMotionWithObstacleCheck(Right_Rotate, pwm, duration_ms);
}

// ================== SERIAL PARSING ==================

String inputLine;

void setup() {
  Serial.begin(115200);

  pinMode(PWM2A, OUTPUT);
  pinMode(PWM2B, OUTPUT);
  pinMode(PWM0A, OUTPUT);
  pinMode(PWM0B, OUTPUT);

  pinMode(DIR_CLK, OUTPUT);
  pinMode(DIR_EN, OUTPUT);
  pinMode(DATA_PIN, OUTPUT);
  pinMode(DIR_LATCH, OUTPUT);

  // NEW: ultrasonic pins
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  stopAll();
  Serial.println("Mecanum L293D controller + HC-SR04 ready.");
}

void loop() {
  // Read full line from Serial
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (inputLine.length() > 0) {
        processCommand(inputLine);
        inputLine = "";
      }
    } else {
      inputLine += c;
    }
  }
}

void processCommand(String line) {
  line.trim();
  if (line.length() < 2) return;

  Serial.print("CMD: ");
  Serial.println(line);

  // Extract command keyword (first 2 characters)
  char c0 = line.charAt(0);
  char c1 = line.charAt(1);

  // Default values
  long duration_ms = 0;
  int pwm = 150;

  // For commands that include duration and pwm:
  if ((c0 == 'M' && (c1 == 'F' || c1 == 'B')) ||   // MF / MB
      (c0 == 'R' && (c1 == 'L' || c1 == 'R'))) {  // RL / RR

    // Strip command prefix and parse rest
    String rest = line.substring(2);
    rest.trim();

    // Expect: <duration_ms> <pwm>
    char buffer[32];
    rest.toCharArray(buffer, sizeof(buffer));
    int parsed = sscanf(buffer, "%ld %d", &duration_ms, &pwm);

    if (parsed < 1) {
      Serial.println("ERR: invalid parameters.");
      return;
    }

    if (parsed == 1) {
      pwm = 100;  // default if no pwm
    }

    duration_ms = max(0L, duration_ms);
    pwm = constrain(pwm, 0, 255);

    if (c0 == 'M' && c1 == 'F') {
      Serial.println("Action: Move forward");
      moveForward(pwm, (unsigned long)duration_ms);
    } else if (c0 == 'M' && c1 == 'B') {
      Serial.println("Action: Move backward");
      moveBackward(pwm, (unsigned long)duration_ms);
    } else if (c0 == 'R' && c1 == 'L') {
      Serial.println("Action: Rotate left");
      rotateLeft(pwm, (unsigned long)duration_ms);
    } else if (c0 == 'R' && c1 == 'R') {
      Serial.println("Action: Rotate right");
      rotateRight(pwm, (unsigned long)duration_ms);
    }
  }
  else if (c0 == 'S' && c1 == 'T') {   // ST
    Serial.println("Action: Stop");
    stopAll();
  }
  else {
    Serial.println("ERR: Unknown command");
  }
}

