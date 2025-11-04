#include <Servo.h>

// ===== MOTOR PIN CONFIGURATION =====
#define MOTOR_A1 5    // Left motor forward
#define MOTOR_A2 6    // Left motor backward
#define MOTOR_B1 7    // Right motor forward
#define MOTOR_B2 8    // Right motor backward

// ===== IR SENSOR PIN CONFIGURATION =====
#define IR_LEFT A0    // Leftmost sensor
#define IR_LEFT_C A1  // Left center sensor
#define IR_CENTER A2  // Center sensor
#define IR_RIGHT_C A3 // Right center sensor
#define IR_RIGHT A4   // Rightmost sensor

// ===== ULTRASONIC SENSOR PINS =====
#define TRIG_PIN 22
#define ECHO_PIN 23

// ===== SERVO MOTOR PINS =====
#define BASE_SERVO_PIN 9
#define GRIPPER_SERVO_PIN 10

// ===== GLOBAL VARIABLES =====
Servo baseServo;
Servo gripperServo;

// IR sensor values
int irLeft, irLeftC, irCenter, irRightC, irRight;

// Ultrasonic sensor
long duration;
int distance;

// Robot states
bool hasObject = false;
bool foundObject = false;
bool atDropZone = false;

// Servo positions
int gripperOpen = 120;
int gripperClosed = 60;
int armForward = 85;
int armPickup = 60;
int armDrop = 120;

// Line following thresholds
int blackThreshold = 500;  // Adjust based on your surface

// ===== SETUP FUNCTION =====
void setup() {
  // Initialize motor pins
  pinMode(MOTOR_A1, OUTPUT);
  pinMode(MOTOR_A2, OUTPUT);
  pinMode(MOTOR_B1, OUTPUT);
  pinMode(MOTOR_B2, OUTPUT);
  
  // Initialize ultrasonic sensor
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  
  // Attach servos
  baseServo.attach(BASE_SERVO_PIN);
  gripperServo.attach(GRIPPER_SERVO_PIN);
  
  // Initialize servos to starting position
  initializeServos();
  
  // Start serial communication for debugging
  Serial.begin(9600);
  Serial.println("Logistic Robot Started!");
  delay(2000);
}

// ===== MAIN LOOP =====
void loop() {
  // Read all sensors
  readSensors();
  
  // Debug print sensor values
  printSensorData();
  
  // Main state machine
  if (!hasObject) {
    // STATE 1: Looking for object
    followLine();
    
    if (distance < 8 && distance > 2) { // Object detected in range
      Serial.println("OBJECT DETECTED! Stopping to pick up...");
      stopMotor();
      delay(500);
      pickObject();
      hasObject = true;
      delay(1000);
    }
  } else {
    // STATE 2: Has object, looking for drop zone
    followLine();
    
    // Check for drop zone (T-junction - all sensors see black)
    if (irLeft > blackThreshold && irLeftC > blackThreshold && 
        irCenter > blackThreshold && irRightC > blackThreshold && 
        irRight > blackThreshold) {
      Serial.println("DROP ZONE DETECTED! Delivering object...");
      stopMotor();
      delay(500);
      dropObject();
      hasObject = false;
      Serial.println("Mission Complete! Robot stopped.");
      while(true) { // Stop forever after delivery
        stopMotor();
        delay(1000);
      }
    }
  }
}

// ===== SENSOR FUNCTIONS =====
void readSensors() {
  // Read IR sensors
  irLeft = analogRead(IR_LEFT);
  irLeftC = analogRead(IR_LEFT_C);
  irCenter = analogRead(IR_CENTER);
  irRightC = analogRead(IR_RIGHT_C);
  irRight = analogRead(IR_RIGHT);
  
  // Read ultrasonic distance
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  
  duration = pulseIn(ECHO_PIN, HIGH);
  distance = duration * 0.034 / 2;
}

void printSensorData() {
  Serial.print("IR: ");
  Serial.print(irLeft);
  Serial.print(" ");
  Serial.print(irLeftC);
  Serial.print(" ");
  Serial.print(irCenter);
  Serial.print(" ");
  Serial.print(irRightC);
  Serial.print(" ");
  Serial.print(irRight);
  Serial.print(" | DIST: ");
  Serial.print(distance);
  Serial.println(" cm");
}

// ===== SERVO FUNCTIONS =====
void initializeServos() {
  gripperServo.write(gripperOpen);  // Open gripper
  delay(500);
  baseServo.write(armForward);      // Arm forward position
  delay(1000);
}

void pickObject() {
  Serial.println("Starting pick sequence...");
  
  // Step 1: Position arm for pickup
  baseServo.write(armPickup);
  delay(1000);
  
  // Step 2: Close gripper
  gripperServo.write(gripperClosed);
  delay(1000);
  
  // Step 3: Lift object
  baseServo.write(armForward);
  delay(1000);
  
  Serial.println("Pickup completed!");
}

void dropObject() {
  Serial.println("Starting drop sequence...");
  
  // Step 1: Position arm for drop
  baseServo.write(armDrop);
  delay(1000);
  
  // Step 2: Open gripper
  gripperServo.write(gripperOpen);
  delay(1000);
  
  // Step 3: Return arm to forward position
  baseServo.write(armForward);
  delay(1000);
  
  Serial.println("Drop completed!");
}

// ===== LINE FOLLOWING ALGORITHM =====
void followLine() {
  // Simple line following with 5 sensors
  if (irCenter < blackThreshold) {
    // Center sensor on line - move forward
    moveForward(150);
  }
  else if (irLeftC < blackThreshold) {
    // Left center on line - slight left turn
    turnLeft(100);
  }
  else if (irRightC < blackThreshold) {
    // Right center on line - slight right turn
    turnRight(100);
  }
  else if (irLeft < blackThreshold) {
    // Far left on line - sharp left turn
    turnLeft(150);
  }
  else if (irRight < blackThreshold) {
    // Far right on line - sharp right turn
    turnRight(150);
  }
  else {
    // No line detected - stop or search
    stopMotor();
    // Optional: add line search routine here
  }
}

// ===== MOTOR CONTROL FUNCTIONS =====
void moveForward(int speed) {
  analogWrite(MOTOR_A1, speed);
  analogWrite(MOTOR_A2, 0);
  analogWrite(MOTOR_B1, speed);
  analogWrite(MOTOR_B2, 0);
}

void turnLeft(int speed) {
  analogWrite(MOTOR_A1, 0);
  analogWrite(MOTOR_A2, speed/2);
  analogWrite(MOTOR_B1, speed);
  analogWrite(MOTOR_B2, 0);
}

void turnRight(int speed) {
  analogWrite(MOTOR_A1, speed);
  analogWrite(MOTOR_A2, 0);
  analogWrite(MOTOR_B1, 0);
  analogWrite(MOTOR_B2, speed/2);
}

void stopMotor() {
  analogWrite(MOTOR_A1, 0);
  analogWrite(MOTOR_A2, 0);
  analogWrite(MOTOR_B1, 0);
  analogWrite(MOTOR_B2, 0);
}