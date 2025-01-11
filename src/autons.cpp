#include "main.h"

/////
// For installation, upgrading, documentations, and tutorials, check out our website!
// https://ez-robotics.github.io/EZ-Template/
/////

// These are out of 127
const int DRIVE_SPEED = 110;
const int TURN_SPEED = 90;
const int SWING_SPEED = 90;

///
// Constants
///
void default_constants() {
  // chassis.pid_heading_constants_set(11, 0, 20);
  // chassis.pid_drive_constants_set(20, 0, 100);
  // chassis.pid_turn_constants_set(3, 0.05, 20, 15);
  // chassis.pid_swing_constants_set(6, 0, 65);
  chassis.pid_heading_constants_set(11, 0, 20);
  chassis.pid_drive_constants_set(35, 0, 100);
  chassis.pid_turn_constants_set(3, 0.03, 25, 7);
  chassis.pid_swing_constants_set(6, 0, 65);

  // chassis.pid_turn_exit_condition_set(80_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  // chassis.pid_swing_exit_condition_set(80_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  // chassis.pid_drive_exit_condition_set(80_ms, 1_in, 250_ms, 3_in, 500_ms, 500_ms);
  chassis.pid_turn_exit_condition_set(1, 4, 500, 7, 750, 750);
  chassis.pid_swing_exit_condition_set(1, 3, 500, 7, 750, 750);
  chassis.pid_drive_exit_condition_set(1, 1, 500, 3, 750, 750);

  chassis.pid_turn_chain_constant_set(3);
  chassis.pid_swing_chain_constant_set(3);
  chassis.pid_drive_chain_constant_set(3);

  // chassis.slew_drive_constants_set(7, 80);
}

// reset all the sensors and set anything before the auton starts
void presets() {
  chassis.pid_targets_reset(); // Resets PID targets to 0
  chassis.drive_imu_reset(); // Reset gyro position to 0
  chassis.drive_sensor_reset(); // Reset drive sensors to 0
  chassis.drive_brake_set(MOTOR_BRAKE_HOLD); // Set motors to hold. This helps autonomous consistency
}

// drive for distance (inches) at speed (0 to 127). speed defualted to 127
void drive_for(double distance, int speed = 127) {
  chassis.pid_drive_set(distance, speed);
  chassis.pid_wait();
}

// turn to angle (degrees) at speed (0 to 127). speed defaulted to 127
void turn_to(double angle, int speed = 127) {
  chassis.pid_turn_set(angle, speed);
  chassis.pid_wait();
}

// set inertial heading to 0, run turn_to() function
void turn_for(double angle, int speed) {
  chassis.drive_imu_reset();
  turn_to(angle, speed);
}

void move_to(double target, double kP) {
  double pos, error;
  double timer = 0;
  while (error > 2.5 && timer < 300) {
    double pos = rotation.get_position() * 0.01; // 0.01 because centidegrees
    double error = target - pos;
    lady_brown.move(error * kP);
    timer++;
    pros::delay(10);
  }
}

void temp() {
  presets();
  default_constants();

  // clamp1.set_value(true);
  drive_for(-28, 100);
  drive_for(-14, 30);
}

void red_right() {
  presets();
  default_constants();

  clamp1.set_value(true);
  drive_for(-24, 100);
  drive_for(-10, 30);
  clamp1.set_value(false);
  delay(350);
  intake.move(-127);
  delay(750);

  turn_to(-90, 110);
  drive_for(25, 110);
  delay(500);
  turn_to(90, 110);
  drive_for(28, 127);
  drive_for(15, 40);
  intake.move(0);
}

void red_left() {
  presets();
  default_constants();

  clamp1.set_value(true);
  drive_for(-25, 100);
  drive_for(-10, 30);
  clamp1.set_value(false);
  delay(350);
  intake.move(-127);
  delay(750);
  intake.move(0);

  turn_to(135, 100);
  intake.move(-127);
  drive_for(15, 90);
  // chassis.pid_swing_set(ez::RIGHT_SWING, 90, 70, 50);
  // chassis.pid_wait();
  turn_to(95, 90);
  drive_for(19, 35);
  delay(500);
  turn_to(-20, 80);
  drive_for(24, 110);
  delay(750);
  turn_to(-100, 120);
  drive_for(28, 127);
  drive_for(12, 50);
  intake.move(0);
}

void blue_right() {
  presets();
  default_constants();

  clamp1.set_value(true);
  drive_for(-25, 100);
  drive_for(-10, 30);
  clamp1.set_value(false);
  delay(350);
  intake.move(-127);
  delay(750);
  intake.move(0);

  turn_to(-135, 100);
  intake.move(-127);
  drive_for(15, 90);
  // chassis.pid_swing_set(ez::RIGHT_SWING, 90, 70, 50);
  // chassis.pid_wait();
  turn_to(-92.5, 90);
  drive_for(19, 35);
  delay(500);
  turn_to(20, 80);
  drive_for(24, 110);
  delay(750);
  turn_to(100, 120);
  drive_for(28, 127);
  drive_for(12, 50);
  intake.move(0);
}

void blue_left() {
  presets();
  default_constants();

  clamp1.set_value(true);
  drive_for(-24, 100);
  drive_for(-10, 30);
  clamp1.set_value(false);
  delay(350);
  intake.move(-127);
  delay(750);

  turn_to(90, 110);
  drive_for(25, 110);
  delay(500);
  turn_to(-90, 110);
  drive_for(28, 127);
  drive_for(15, 40);
  intake.move(0);
}
