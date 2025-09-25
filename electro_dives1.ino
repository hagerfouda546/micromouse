#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// =================== CONFIGURATION ===================
#define MAZE_WIDTH    16
#define MAZE_HEIGHT   16
#define UNREACHABLE   255
#define CELL_SIZE     180.0f  // mm

// Motor pins (L298N)
#define ENA   25
#define IN1   26
#define IN2   27
#define ENB   14
#define IN3   12
#define IN4   13

// IR sensors (digital)
#define IR_FRONT  32
#define IR_LEFT   33
#define IR_RIGHT  34

// Encoders
#define ENCODER_LEFT   36
#define ENCODER_RIGHT  39

// =================== ENCODER CONFIG ===================
const float GEAR_RATIO = 26.0f;
const float WHEEL_DIAMETER = 45.0f; // mm
const float WHEEL_BASE = 125.0f;    // mm
const int PPR = 11;

const float COUNTS_PER_REV = PPR * 4 * GEAR_RATIO;
const float MM_PER_COUNT = (PI * WHEEL_DIAMETER) / COUNTS_PER_REV;

volatile long countLeft = 0;
volatile long countRight = 0;

// =================== MAZE DATA ===================
uint8_t distance[MAZE_HEIGHT][MAZE_WIDTH];
bool walls[MAZE_HEIGHT][MAZE_WIDTH][4];  // [y][x][N,E,S,W]

enum Heading { NORTH=0, EAST=1, SOUTH=2, WEST=3 };
Heading dir = NORTH;
int robotX = 0, robotY = MAZE_HEIGHT-1;   // Start at bottom-left
bool wallsChanged = true;

// =================== IMU ===================
Adafruit_MPU6050 mpu;
float yawOffset = 0;

// =================== PID CONTROL ===================
float Kp = 1.2, Ki = 0.02, Kd = 0.15;  // Tuned values
float prevError = 0, integral = 0;

// =================== INTERRUPTS ===================
void IRAM_ATTR countLeftISR()  { countLeft++; }
void IRAM_ATTR countRightISR() { countRight++; }

// =================== ENCODER FUNCTIONS ===================
void resetEncoders() {
  noInterrupts();
  countLeft = 0;
  countRight = 0;
  interrupts();
}

long getEncoderLeft() {
  long temp;
  noInterrupts();
  temp = countLeft;
  interrupts();
  return temp;
}

long getEncoderRight() {
  long temp;
  noInterrupts();
  temp = countRight;
  interrupts();
  return temp;
}

float getDistanceMM() {
  long avgTicks;
  noInterrupts();
  avgTicks = (countLeft + countRight) / 2;
  interrupts();
  return avgTicks * MM_PER_COUNT;
}

// =================== MAZE HELPERS ===================
bool validCell(int x, int y) { 
  return (x >= 0 && x < MAZE_WIDTH && y >= 0 && y < MAZE_HEIGHT); 
}

bool isFree(int x, int y, Heading direction) {
  if (!validCell(x, y)) return false;
  return !walls[y][x][direction];
}

void initializeWalls() {
  // Clear all walls
  for (int y = 0; y < MAZE_HEIGHT; y++) {
    for (int x = 0; x < MAZE_WIDTH; x++) {
      for (int d = 0; d < 4; d++) {
        walls[y][x][d] = false;
      }
    }
  }

  // Boundary walls
  for (int x = 0; x < MAZE_WIDTH; x++) {
    walls[0][x][SOUTH] = true;
    walls[MAZE_HEIGHT-1][x][NORTH] = true;
  }
  for (int y = 0; y < MAZE_HEIGHT; y++) {
    walls[y][0][WEST] = true;
    walls[y][MAZE_WIDTH-1][EAST] = true;
  }
}

void resetDistances() {
  for (int y = 0; y < MAZE_HEIGHT; y++) {
    for (int x = 0; x < MAZE_WIDTH; x++) {
      distance[y][x] = UNREACHABLE;
    }
  }

  // Goal (center 2x2)
  distance[7][7] = 0;
  distance[7][8] = 0;
  distance[8][7] = 0;
  distance[8][8] = 0;
}

// =================== FLOOD-FILL ===================
void runFloodFill() {
  bool changed = true;
  int iterations = 0;
  const int MAX_ITERATIONS = 1000;

  while (changed && iterations < MAX_ITERATIONS) {
    changed = false;
    iterations++;

    for (int y = 0; y < MAZE_HEIGHT; y++) {
      for (int x = 0; x < MAZE_WIDTH; x++) {
        if (distance[y][x] == UNREACHABLE) continue;

        int neighbors[4][2] = {{0,1}, {1,0}, {0,-1}, {-1,0}}; // N,E,S,W
        Heading directions[] = {NORTH, EAST, SOUTH, WEST};

        for (int i = 0; i < 4; i++) {
          int nx = x + neighbors[i][0];
          int ny = y + neighbors[i][1];
          if (!validCell(nx, ny)) continue;
          if (!isFree(x, y, directions[i])) continue;

          if (distance[ny][nx] > distance[y][x] + 1) {
            distance[ny][nx] = distance[y][x] + 1;
            changed = true;
          }
        }
      }
    }
  }
}

// =================== ADVANCED MOTOR CONTROL WITH ANALOGWRITE ===================
class MotorController {
private:
  int currentLeftSpeed = 0;
  int currentRightSpeed = 0;
  unsigned long lastUpdate = 0;
  
public:
  void setSpeeds(int leftSpeed, int rightSpeed) {
    leftSpeed = constrain(leftSpeed, 0, 255);
    rightSpeed = constrain(rightSpeed, 0, 255);
    
    // Smooth speed transitions
    if (millis() - lastUpdate > 20) {  // Update every 20ms for smoothness
      currentLeftSpeed = leftSpeed;
      currentRightSpeed = rightSpeed;
      lastUpdate = millis();
    }
    
    analogWrite(ENA, currentLeftSpeed);
    analogWrite(ENB, currentRightSpeed);
  }
  
  void stop() {
    setSpeeds(0, 0);
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
  }
  
  void forward(int speed) {
    speed = constrain(speed, 0, 255);
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    setSpeeds(speed, speed);
  }
  
  void backward(int speed) {
    speed = constrain(speed, 0, 255);
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    setSpeeds(speed, speed);
  }
  
  void turnRight(int speed) {
    speed = constrain(speed, 0, 255);
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    setSpeeds(speed, speed);
  }
  
  void turnLeft(int speed) {
    speed = constrain(speed, 0, 255);
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    setSpeeds(speed, speed);
  }
};

MotorController motors;

// =================== SMOOTH MOVEMENT FUNCTIONS ===================
void smoothAccelerate(int targetSpeed, int duration = 400) {
  int steps = duration / 20;  // 20ms per step
  int increment = targetSpeed / steps;
  int currentSpeed = 0;
  
  for (int i = 0; i < steps; i++) {
    currentSpeed += increment;
    if (currentSpeed > targetSpeed) currentSpeed = targetSpeed;
    motors.forward(currentSpeed);
    delay(20);
  }
}

void smoothDecelerate(int currentSpeed, int duration = 300) {
  int steps = duration / 20;
  int decrement = currentSpeed / steps;
  
  for (int i = 0; i < steps; i++) {
    currentSpeed -= decrement;
    if (currentSpeed < 0) currentSpeed = 0;
    motors.forward(currentSpeed);
    delay(20);
  }
  motors.stop();
}

// =================== ENHANCED PID MOVEMENT ===================
void moveForwardPID(float targetMM) {
  resetEncoders();
  float traveled = 0;
  unsigned long startTime = millis();
  integral = 0;
  prevError = 0;
  
  // Smooth acceleration
  smoothAccelerate(160, 300);
  
  while (traveled < targetMM) {
    if (millis() - startTime > 6000) {  // Increased timeout
      Serial.println("⚠  Movement timeout! Stopping...");
      break;
    }
    
    traveled = getDistanceMM();
    float error = targetMM - traveled;
    
    // Start integral only after significant movement to prevent windup
    if (traveled > 15) {
      integral += error * 0.02;  // Scale with time
      integral = constrain(integral, -500, 500);  // Anti-windup
    }
    
    float derivative = (error - prevError) / 0.02;  // Time-based derivative
    float correction = Kp * error + Ki * integral + Kd * derivative;
    
    // Apply correction with limits
    correction = constrain(correction, -80, 80);
    
    int baseSpeed = 160;
    int leftSpeed = constrain(baseSpeed + correction, 100, 220);
    int rightSpeed = constrain(baseSpeed - correction, 100, 220);
    
    motors.setSpeeds(leftSpeed, rightSpeed);
    prevError = error;
    
    delay(20);  // Control loop update rate
    
    // Early exit if front wall detected during movement
    if (stableWallFront()) {
      Serial.println("⚠  Wall detected during movement!");
      break;
    }
  }
  
  // Smooth deceleration
  smoothDecelerate(160, 250);
  delay(150);  // Stabilization delay
}

// =================== PRECISE TURNING WITH ANALOG CONTROL ===================
void turnToAngle(float targetAngle) {
  float currentAngle = readYaw();
  float angleError = targetAngle - currentAngle;
  
  // Normalize angle error to shortest path
  while (angleError > 180) angleError -= 360;
  while (angleError < -180) angleError += 360;
  
  unsigned long startTime = millis();
  float initialError = abs(angleError);
  
  Serial.print("Turning to: ");
  Serial.print(targetAngle);
  Serial.print(" Current: ");
  Serial.print(currentAngle);
  Serial.print(" Error: ");
  Serial.println(angleError);
  
  while (abs(angleError) > 2.0 && millis() - startTime < 3500) {
    // Dynamic speed based on remaining error
    float errorRatio = abs(angleError) / initialError;
    int turnSpeed = map(constrain(abs(angleError), 5, 90), 5, 90, 90, 180);
    turnSpeed = constrain(turnSpeed, 90, 180);
    
    // Slower speed for fine adjustment
    if (abs(angleError) < 15) {
      turnSpeed = 100;
    }
    
    if (angleError > 0) {
      motors.turnRight(turnSpeed);
    } else {
      motors.turnLeft(turnSpeed);
    }
    
    delay(18);
    currentAngle = readYaw();
    angleError = targetAngle - currentAngle;
    
    // Renormalize
    while (angleError > 180) angleError -= 360;
    while (angleError < -180) angleError += 360;
    
    Serial.print("Current: ");
    Serial.print(currentAngle);
    Serial.print(" Error: ");
    Serial.println(angleError);
  }
  
  motors.stop();
  delay(200);  // Extended stabilization after turns
  
  // Final angle check
  currentAngle = readYaw();
  angleError = targetAngle - currentAngle;
  Serial.print("Final angle error: ");
  Serial.println(angleError);
}

void turnToDirection(Heading newDir) {
  float targetAngles[] = {0.0, 90.0, 180.0, 270.0};
  float currentAngle = readYaw();
  float targetAngle = targetAngles[newDir];
  
  // Calculate shortest turn direction
  float angleDiff = targetAngle - currentAngle;
  while (angleDiff > 180) angleDiff -= 360;
  while (angleDiff < -180) angleDiff += 360;
  
  targetAngle = currentAngle + angleDiff;
  
  turnToAngle(targetAngle);
  dir = newDir;
}

// =================== IMU FUNCTIONS ===================
float readYaw() {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  static unsigned long lastTime = micros();
  unsigned long now = micros();
  float dt = (now - lastTime) / 1000000.0f;
  lastTime = now;

  static float angle = 0;
  float gyroZ = g.gyro.z * 180.0f / PI;
  float accelAngle = atan2(a.acceleration.y, a.acceleration.x) * 180.0f / PI;
  
  // Complementary filter
  angle = 0.98 * (angle + gyroZ * dt) + 0.02 * accelAngle;
  
  // Normalize angle to 0-360
  while (angle < 0) angle += 360;
  while (angle >= 360) angle -= 360;
  
  return angle - yawOffset;
}

void calibrateYaw() {
  Serial.println("Calibrating IMU... Keep robot still!");
  delay(1000);
  
  yawOffset = 0;
  for (int i = 0; i < 200; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    yawOffset += atan2(a.acceleration.y, a.acceleration.x) * 180.0f / PI;
    delay(10);
  }
  yawOffset /= 200;
  Serial.print("Yaw calibration complete. Offset: ");
  Serial.println(yawOffset);
}

// =================== ENHANCED WALL DETECTION ===================
bool stableWallFront() {
  int detections = 0;
  for (int i = 0; i < 7; i++) {
    if (digitalRead(IR_FRONT) == LOW) detections++;
    delay(3);
  }
  return detections >= 5;
}

bool stableWallLeft() {
  int detections = 0;
  for (int i = 0; i < 7; i++) {
    if (digitalRead(IR_LEFT) == LOW) detections++;
    delay(3);
  }
  return detections >= 5;
}

bool stableWallRight() {
  int detections = 0;
  for (int i = 0; i < 7; i++) {
    if (digitalRead(IR_RIGHT) == LOW) detections++;
    delay(3);
  }
  return detections >= 5;
}

bool detectNewWalls() {
  static bool lastFront = false, lastLeft = false, lastRight = false;
  
  bool currentFront = stableWallFront();
  bool currentLeft = stableWallLeft();
  bool currentRight = stableWallRight();
  
  bool changed = (currentFront != lastFront) || 
                 (currentLeft != lastLeft) || 
                 (currentRight != lastRight);
  
  lastFront = currentFront;
  lastLeft = currentLeft;
  lastRight = currentRight;
  
  return changed;
}

void updateWalls() {
  Serial.println("Updating walls...");
  
  // Front wall
  if (stableWallFront()) {
    walls[robotY][robotX][dir] = true;
    int nx = robotX, ny = robotY;
    if (dir == NORTH) ny++;
    else if (dir == SOUTH) ny--;
    else if (dir == EAST) nx++;
    else nx--;
    
    if (validCell(nx, ny)) {
      walls[ny][nx][(dir + 2) % 4] = true;
    }
  }
  
  // Left wall
  if (stableWallLeft()) {
    Heading leftDir = (Heading)((dir + 3) % 4);
    walls[robotY][robotX][leftDir] = true;
    int nx = robotX, ny = robotY;
    if (leftDir == NORTH) ny++;
    else if (leftDir == SOUTH) ny--;
    else if (leftDir == EAST) nx++;
    else nx--;
    
    if (validCell(nx, ny)) {
      walls[ny][nx][(leftDir + 2) % 4] = true;
    }
  }
  
  // Right wall
  if (stableWallRight()) {
    Heading rightDir = (Heading)((dir + 1) % 4);
    walls[robotY][robotX][rightDir] = true;
    int nx = robotX, ny = robotY;
    if (rightDir == NORTH) ny++;
    else if (rightDir == SOUTH) ny--;
    else if (rightDir == EAST) nx++;
    else nx--;
    
    if (validCell(nx, ny)) {
      walls[ny][nx][(rightDir + 2) % 4] = true;
    }
  }
}

// =================== SAFE MOVEMENT WITH ANALOG CONTROL ===================
void safeMove() {
  if (stableWallFront()) {
    Serial.println("⚠  Front wall detected! Cannot move forward.");
    wallsChanged = true;
    return;
  }
  
  Serial.println("Moving forward safely...");
  moveForwardPID(CELL_SIZE);
  
  // Update position based on direction
  if (dir == NORTH) robotY++;
  else if (dir == SOUTH) robotY--;
  else if (dir == EAST) robotX++;
  else robotX--;
  
  Serial.print("New position: (");
  Serial.print(robotX);
  Serial.print(", ");
  Serial.print(robotY);
  Serial.println(")");
}

void checkEncoders() {
  long left = getEncoderLeft();
  long right = getEncoderRight();
  
  if (left == 0 && right == 0) {
    Serial.println("❌ Encoder error detected! Performing recovery...");
    
    // Recovery sequence
    motors.backward(120);
    delay(200);
    motors.stop();
    delay(100);
    motors.forward(120);
    delay(200);
    motors.stop();
    delay(100);
  }
}

// =================== DEBUGGING & TELEMETRY ===================
void printRobotStatus() {
  Serial.print("📍 Position: (");
  Serial.print(robotX);
  Serial.print(", ");
  Serial.print(robotY);
  Serial.print(") | Direction: ");
  switch(dir) {
    case NORTH: Serial.print("NORTH"); break;
    case EAST: Serial.print("EAST"); break;
    case SOUTH: Serial.print("SOUTH"); break;
    case WEST: Serial.print("WEST"); break;
  }
  Serial.print(" | Distance to goal: ");
  Serial.println(distance[robotY][robotX]);
}

void printWallsAtCurrent() {
  Serial.print("🧱 Walls at current cell - N:");
  Serial.print(walls[robotY][robotX][NORTH]);
  Serial.print(" E:");
  Serial.print(walls[robotY][robotX][EAST]);
  Serial.print(" S:");
  Serial.print(walls[robotY][robotX][SOUTH]);
  Serial.print(" W:");
  Serial.println(walls[robotY][robotX][WEST]);
}

void printSensorReadings() {
  Serial.print("📡 Sensors - Front:");
  Serial.print(digitalRead(IR_FRONT));
  Serial.print(" Left:");
  Serial.print(digitalRead(IR_LEFT));
  Serial.print(" Right:");
  Serial.print(digitalRead(IR_RIGHT));
  Serial.print(" | Yaw:");
  Serial.println(readYaw());
}

// =================== PATH FINDING ===================
Heading getBestDirection() {
  int currentDist = distance[robotY][robotX];
  if (currentDist == UNREACHABLE) {
    Serial.println("❓ Current cell unreachable!");
    return dir;
  }
  
  Heading bestDir = dir;
  int bestDistance = currentDist;
  
  // Check forward, right, left in that order (priority)
  Heading directions[] = {dir, (Heading)((dir + 1) % 4), (Heading)((dir + 3) % 4)};
  
  for (int i = 0; i < 3; i++) {
    Heading testDir = directions[i];
    int nx = robotX, ny = robotY;
    
    if (testDir == NORTH) ny++;
    else if (testDir == SOUTH) ny--;
    else if (testDir == EAST) nx++;
    else nx--;
    
    if (validCell(nx, ny) && isFree(robotX, robotY, testDir)) {
      if (distance[ny][nx] < bestDistance) {
        bestDistance = distance[ny][nx];
        bestDir = testDir;
      }
    }
  }
  
  return bestDir;
}

// =================== MOTOR TESTING ===================
void testAllMotorFunctions() {
  Serial.println("🔧 Testing all motor functions...");
  
  Serial.println("Forward test...");
  for (int speed = 100; speed <= 200; speed += 50) {
    Serial.print("Speed: ");
    Serial.println(speed);
    motors.forward(speed);
    delay(800);
  }
  motors.stop();
  delay(500);
  
  Serial.println("Turning test...");
  motors.turnRight(150);
  delay(1000);
  motors.turnLeft(150);
  delay(1000);
  motors.stop();
  delay(500);
  
  Serial.println("Motor test complete!");
}

// =================== ESP32 PWM SETUP ===================
void setupPWMFrequency() {
  // ESP32-specific PWM setup for smoother control
  ledcSetup(0, 5000, 8);  // Channel 0, 5kHz, 8-bit resolution
  ledcSetup(1, 5000, 8);  // Channel 1, 5kHz, 8-bit resolution
  ledcAttachPin(ENA, 0);
  ledcAttachPin(ENB, 1);
  Serial.println("PWM frequency set to 5kHz");
}

// =================== SETUP ===================
void setup() {
  Serial.begin(115200);
  Serial.println("\n🚀 Micromouse Maze Solver Starting...");
  
  // Initialize motor pins
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  
  // Initialize sensor pins
  pinMode(IR_FRONT, INPUT);
  pinMode(IR_LEFT, INPUT);
  pinMode(IR_RIGHT, INPUT);
  
  // Initialize encoder pins with pullups
  pinMode(ENCODER_LEFT, INPUT_PULLUP);
  pinMode(ENCODER_RIGHT, INPUT_PULLUP);
  
  // Attach encoder interrupts
  attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT), countLeftISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_RIGHT), countRightISR, CHANGE);
  
  // Initialize IMU
  if (!mpu.begin()) {
    Serial.println("❌ MPU6050 not found! Check wiring.");
    while (1) delay(1000);
  }
  Serial.println("✅ MPU6050 initialized");
  
  // Configure IMU
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  
  // Calibrate IMU
  calibrateYaw();
  
  // Setup PWM for ESP32
  setupPWMFrequency();
  
  // Initialize maze
  initializeWalls();
  resetDistances();
  runFloodFill();
  
  // Quick motor test
  testAllMotorFunctions();
  
  Serial.println("✅ Micromouse Ready! Starting maze solving...");
  printRobotStatus();
}

// =================== MAIN LOOP ===================
void loop() {
  // Check for goal
  if (robotX >= 7 && robotX <= 8 && robotY >= 7 && robotY <= 8) {
    Serial.println("🎯 GOAL REACHED! Mission accomplished!");
    motors.stop();
    
    // Victory dance
    for (int i = 0; i < 3; i++) {
      motors.turnRight(180);
      delay(400);
      motors.turnLeft(180);
      delay(400);
    }
    motors.stop();
    
    while (true) {
      Serial.println("✅ Mission Complete! Reset to restart.");
      delay(5000);
    }
  }
  
  // Update wall detection
  if (detectNewWalls()) {
    Serial.println("🔄 New walls detected, updating map...");
    updateWalls();
    wallsChanged = true;
  }
  
  // Update path planning if walls changed
  if (wallsChanged) {
    Serial.println("📊 Recalculating path...");
    resetDistances();
    runFloodFill();
    wallsChanged = false;
    
    printRobotStatus();
    printWallsAtCurrent();
  }
  
  // Get best direction to move
  Heading bestDir = getBestDirection();
  
  // Execute movement
  if (bestDir == dir) {
    Serial.println("⬆️  Moving forward");
    safeMove();
  } else {
    Serial.println("🔄 Turning required");
    Serial.print("Current direction: ");
    switch(dir) {
      case NORTH: Serial.println("NORTH"); break;
      case EAST: Serial.println("EAST"); break;
      case SOUTH: Serial.println("SOUTH"); break;
      case WEST: Serial.println("WEST"); break;
    }
    Serial.print("New direction: ");
    switch(bestDir) {
      case NORTH: Serial.println("NORTH"); break;
      case EAST: Serial.println("EAST"); break;
      case SOUTH: Serial.println("SOUTH"); break;
      case WEST: Serial.println("WEST"); break;
    }
    
    turnToDirection(bestDir);
    delay(100);  // Brief pause after turning
    safeMove();
  }
  
  // System checks
  checkEncoders();
  printSensorReadings();
  
  delay(100);  // Main loop delay
}