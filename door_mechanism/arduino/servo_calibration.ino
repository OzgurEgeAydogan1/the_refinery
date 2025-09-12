// Script for calibrating min and max angles for each servo using the switch to toggle between min and max

#include <Servo.h>

// Declare pins
int doorOpenPin = 2;
int lockPin = 3;
int doorRPin = 5; // Right, from Tron's perspective
int doorLPin = 6; // Left, from Tron's perspective

// Declare servos
Servo lockServo;
Servo doorRServo;
Servo doorLServo;

// State variables
int doorOpenState = 0;

void setup() {
  // Set up sensors
  pinMode(doorOpenPin, INPUT);
  
  // Set up servos
  pinMode(lockPin, OUTPUT);
  pinMode(doorRPin, OUTPUT);
  pinMode(doorLPin, OUTPUT);

  lockServo.attach(lockPin);
  doorRServo.attach(doorRPin);
  doorLServo.attach(doorLPin);
}

void loop() {
  // Read switch state
  doorOpenState = digitalRead(doorOpenPin);

  if (doorOpenState == LOW) {
    lockServo.writeMicroseconds(DS3225MG_270_degreesToMicroseconds(0));   // door locked
    doorRServo.writeMicroseconds(DS3225MG_270_degreesToMicroseconds(90)); // door closed
    doorLServo.writeMicroseconds(DS3225MG_270_degreesToMicroseconds(0));  // door closed
  } else {
    lockServo.writeMicroseconds(DS3225MG_270_degreesToMicroseconds(180)); // door unlocked
    doorRServo.writeMicroseconds(DS3225MG_270_degreesToMicroseconds(0));  // door open
    doorLServo.writeMicroseconds(DS3225MG_270_degreesToMicroseconds(90)); // door open
  }
}

int DS3225MG_270_degreesToMicroseconds(int angle_deg) {
  // 250 max angle value was manually calibrated by eye and may be a few degrees off.
  // Additionally, this value may change depending on the power source.
  return map(angle_deg, 0, 250, 500, 2500);
}