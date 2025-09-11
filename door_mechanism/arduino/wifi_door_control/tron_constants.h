#ifndef TRON_CONSTANTS_H
#define TRON_CONSTANTS_H

// ===== Servo Pins =====
const int LOCK_PIN = 3;
const int DOOR_R_PIN = 5; // Right
const int DOOR_L_PIN = 6; // Left

// ===== Helper function =====
int DS3225MG_270_degreesToMicroseconds(int angle_deg) {
  // Calibrated mapping (0–250 deg → 500–2500 µs)
  // This was calibrated by eye, so may need adjustment and also may
  // change based on power source
  return map(angle_deg, 0, 250, 500, 2500);
}

// ===== Calibration constants =====
const int LOCK_LOCKED_US = DS3225MG_270_degreesToMicroseconds(0);
const int LOCK_UNLOCKED_US = DS3225MG_270_degreesToMicroseconds(180);
const int DOOR_R_CLOSED_US = DS3225MG_270_degreesToMicroseconds(90);
const int DOOR_R_OPEN_US = DS3225MG_270_degreesToMicroseconds(0);
const int DOOR_L_CLOSED_US = DS3225MG_270_degreesToMicroseconds(0);
const int DOOR_L_OPEN_US = DS3225MG_270_degreesToMicroseconds(90);

#endif // TRON_CONSTANTS_H