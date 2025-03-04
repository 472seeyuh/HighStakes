#include "main.h"

/////
// For installation, upgrading, documentations, and tutorials, check out our website!
// https://ez-robotics.github.io/EZ-Template/
/////

// These are out of 127
const int DRIVE_SPEED = 110;
const int TURN_SPEED = 90;
const int SWING_SPEED = 110;

///
// Constants
///
void default_constants() {
  // P, I, D, and Start I
  chassis.pid_drive_constants_set(50.0, 0.0, 80.0);         // Fwd/rev constants, used for odom and non odom motions
  chassis.pid_heading_constants_set(11.0, 0.0, 20.0);        // Holds the robot straight while going forward without odom
  chassis.pid_turn_constants_set(3.0, 0.03, 25.0, 7.0);     // Turn in place constants
  chassis.pid_swing_constants_set(6.0, 0.0, 65.0);           // Swing constants
  chassis.pid_odom_angular_constants_set(6.5, 0.0, 52.5);    // Angular control for odom motions
  chassis.pid_odom_boomerang_constants_set(5.8, 0.0, 32.5);  // Angular control for boomerang motions

  // Exit conditions
  chassis.pid_turn_exit_condition_set(0_ms, 4_deg, 500_ms, 7_deg, 750_ms, 750_ms);
  chassis.pid_swing_exit_condition_set(0_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_drive_exit_condition_set(0_ms, 1_in, 500_ms, 3_in, 750_ms, 750_ms);
  chassis.pid_odom_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 750_ms);
  chassis.pid_odom_drive_exit_condition_set(90_ms, 1_in, 250_ms, 3_in, 500_ms, 750_ms);
  chassis.pid_turn_chain_constant_set(3_deg);
  chassis.pid_swing_chain_constant_set(5_deg);
  chassis.pid_drive_chain_constant_set(3_in);

  // Slew constants
  chassis.slew_turn_constants_set(3_deg, 70);
  chassis.slew_drive_constants_set(3_in, 70);
  chassis.slew_swing_constants_set(3_in, 80);

  // The amount that turns are prioritized over driving in odom motions
  // - if you have tracking wheels, you can run this higher.  1.0 is the max
  chassis.odom_turn_bias_set(0.9);

  chassis.odom_look_ahead_set(7_in);           // This is how far ahead in the path the robot looks at
  chassis.odom_boomerang_distance_set(16_in);  // This sets the maximum distance away from target that the carrot point can be
  chassis.odom_boomerang_dlead_set(0.625);     // This handles how aggressive the end of boomerang motions are

  chassis.pid_angle_behavior_set(ez::shortest);  // Changes the default behavior for turning, this defaults it to the shortest path there
}

// reset all the sensors and set anything before the auton starts
void presets() {
  chassis.pid_targets_reset();                // Resets PID targets to 0
  chassis.drive_imu_reset();                  // Reset gyro position to 0
  chassis.drive_sensor_reset();               // Reset drive sensors to 0
  chassis.odom_xyt_set(0_in, 0_in, 0_deg);    // Set the current position, you can start at a specific position with this
  chassis.drive_brake_set(MOTOR_BRAKE_HOLD);  // Set motors to hold.  This helps autonomous consistency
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

void move_lady_brown(double target, double kP) {
  int counter = 0;
  while (true) {
    double pos = rotation.get_position() * 0.01; // 0.01 because centidegrees
    double error = target - pos;
    if (abs(error) < 5 || counter > 35) break;
    lady_brown.move(error * kP);
    counter++;
    pros::delay(20);
  }
  // lady_brown.move(0);
}

void color_sort_blue() {
  while (true) {
    double hue = optical.get_hue();
    if (hue > 215 && hue < 235) {
        pros::delay(85);
        intake.move(60);
        pros::delay(400);
        intake.move(-127);
    }
    pros::delay(1);
  }
}

void color_sort_red() {
  while (true) {
    double hue = optical.get_hue();
    if (hue > 350 || hue < 10) {
        pros::delay(75);
        intake.move(60);
        pros::delay(400);
        intake.move(-127);
    }
    pros::delay(1);
  }
}

void auton_skills() {
  presets();
  default_constants();
  
  pros::Task color_sort(color_sort_blue);
  // pros::Task lady_brown_macro(lady_brown_angle);
  rotation.reset_position();
  
  // clamp
  clamp1.set_value(true);
  move_lady_brown(180, 2.0);
  drive_for(-12, 70);
  move_lady_brown(-15, 2.0);
  drive_for(-14, 60);

  clamp1.set_value(false);
  delay(200);

  // get the first and second ring
  intake.move(-127);
  turn_to(-112.5, 110);
  drive_for(16, 127);
  drive_for(-2, 127);
  turn_to(-214, 127);
  drive_for(23, 127);
  intake.move(-127);
  drive_for(-7, 127);
  turn_to(220, 127);
  drive_for(50, 127);
  delay(350);

  // align for wall stake
  intake.move(-127);
  turn_to(36, 127);
  drive_for(21, 127);
  delay(50);
  turn_to(135, 127);

  // wall stake 1
  intake.move(-127);
  move_lady_brown(5, 1.5);
  drive_for(23, 50);
  delay(300);
  intake.move(15);
  move_lady_brown(160, 2.0);

  // run it down to the corner
  drive_for(-12, 127);
  move_lady_brown(-15, 2.0);
  turn_to(-317, 127);
  intake.move(-127);
  drive_for(60, 100);
  delay(500);

  // get the final ring
  intake.move(-127);
  turn_to(175, 127);
  drive_for(19, 127);
  drive_for(-10, 127);
  delay(250);
  intake.move(-127);

  // put the goal in the corner
  turn_to(270, 127);
  clamp1.set_value(true);
  drive_for(-12, 127);
  intake.move(0);

  drive_for(9.5, 127);
  turn_to(-225, 127);

  // align for other side
  intake.move(127);
  drive_for(-55, 127);
  drive_for(-17, 50);
  clamp1.set_value(false);
  intake.move(0);
  delay(200);

  // get the first two rings
  turn_to(-140, 127);
  intake.move(-127);
  drive_for(19, 127);
  turn_to(315, 127);
  intake.move(-127);
  drive_for(25, 127);
  drive_for(-9, 127);

  // get the third ring
  intake.move(-127);
  turn_to(-122.5, 127);
  drive_for(52, 127);
  delay(300);

  // wall stake 2
  turn_to(54, 127);
  drive_for(23, 127);
  intake.move(-127);
  turn_to(-46, 127);
  move_lady_brown(5, 1.5);
  drive_for(21, 50);
  intake.move(15);
  move_lady_brown(150, 2.0);

  // realign
  drive_for(-11, 127);
  move_lady_brown(-15, 2.0);
  intake.move(-127);

  // run it back down
  turn_to(47.5, 127);
  drive_for(59, 110);
  turn_to(-90, 127);
  drive_for(18, 127);
  drive_for(-8, 127);
  delay(250);

  // unclamp
  turn_to(-180, 127);
  clamp1.set_value(true);
  drive_for(-12, 127);
  intake.move(0);

  // align for the other side of the field
  drive_for(9.5, 127);
  turn_to(-140, 127);
  
  rotation.reset_position();
  move_lady_brown(15, 1.5);
  drive_for(42, 127);
  turn_to(-180, 127);
  intake.move(-127);
  drive_for(30, 127);

  turn_to(0, 127);
  drive_for(-14, 127);
  drive_for(-20, 50);
  clamp1.set_value(false);
  delay(250);
  turn_to(-130, 127);
  drive_for(8, 127);
  intake.move(15);
  move_lady_brown(200, 2.0);

  drive_for(-7, 127);
  move_lady_brown(-15, 2.0);
  turn_to(-275, 127);
  intake.move(-127);
  drive_for(33, 127);
  delay(200);

  // turn_to(190, 127);
  // drive_for(37, 127);
  // delay(200);
  // diddy_mech.set_value(false);

  turn_to(180, 127);
  clamp1.set_value(true);
  drive_for(-55, 127);
  drive_for(20, 127);
  turn_to(-65, 127);
  intake.move(127);
  drive_for(100, 127);
  drive_for(-10, 127);
  turn_to(-100, 127);
  move_lady_brown(200, 2.0);
  drive_for(-60, 127);
  move_lady_brown(-15, 2.0);
}

void red_right() {
  presets();
  default_constants();

  pros::Task color_sort(color_sort_blue);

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
  turn_to(-180, 127);
  // turn_to(90, 110);
  // drive_for(28, 127);
  // drive_for(15, 40);
  // intake.move(0);
}

void red_left() {
  presets();
  default_constants();

  pros::Task color_sort(color_sort_blue);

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
  turn_to(-180, 127);
  // turn_to(-100, 120);
  // drive_for(28, 127);
  // drive_for(12, 50);
  // intake.move(0);
}

void blue_right() {
  presets();
  default_constants();

  pros::Task color_sort(color_sort_red);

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
  turn_to(-180, 127);
  // turn_to(100, 120);
  // drive_for(28, 127);
  // drive_for(12, 50);
  // intake.move(0);
}

void blue_left() {
  presets();
  default_constants();

  pros::Task color_sort(color_sort_red);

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
  turn_to(-180, 127);
  // turn_to(-90, 110);
  // drive_for(28, 127);
  // drive_for(15, 40);
  // intake.move(0);
}

void stop_if_detected() {
  while (true) {
    double hue = optical.get_hue();
    if ((hue > 215 && hue < 235) || (hue > 350 || hue < 10)) {
      intake.move(0);
    }
    pros::delay(10);
  }
}

void goal_rush_red() {
  presets();
  default_constants();

  pros::Task color_sort(color_sort_blue);
  // pros::Task detect_ring(stop_if_detected);

  clamp1.set_value(true);
  intake.move(-127);
  diddy_mech.set_value(true);
  drive_for(27, 90);
  turn_to(-7, 127);
  drive_for(18, 50);

  diddy_mech.set_value(false);
  delay(250);
  intake.move(0);
  delay(250);
  drive_for(-30, 70);
  diddy_mech.set_value(true);
  drive_for(-6, 127);
  turn_to(-165, 100);
  diddy_mech.set_value(false);
  drive_for(-24, 50);
  clamp1.set_value(false);
  delay(200);
  intake.move(-127);
  delay(300);
  turn_to(320, 127);

  drive_for(-8, 127);
  intake.move(0);
  clamp1.set_value(true);
  turn_to(-40, 127);
  drive_for(7, 127);
  turn_to(90, 127);
  drive_for(-24, 70);
  clamp1.set_value(false);
  delay(200);
  turn_to(136.5, 127);

  intake.move(-127);
  drive_for(45, 127);
  delay(300);
  turn_to(-245, 127);
  diddy_mech.set_value(true);
  drive_for(7.5, 60);
  delay(100);
  turn_to(-5, 70);
  diddy_mech.set_value(false);
  // drive_for(16, 127);
}

void goal_rush_blue() {
  presets();
  default_constants();

  pros::Task color_sort(color_sort_blue);
  // pros::Task detect_ring(stop_if_detected);

  clamp1.set_value(true);
  intake.move(-127);
  diddy_mech.set_value(true);
  drive_for(27, 90);
  turn_to(7, 127);
  drive_for(18, 50);

  diddy_mech.set_value(false);
  delay(250);
  intake.move(0);
  delay(250);
  drive_for(-30, 70);
  diddy_mech.set_value(true);
  drive_for(-6, 127);
  turn_to(165, 100);
  diddy_mech.set_value(false);
  drive_for(-24, 50);
  clamp1.set_value(false);
  delay(200);
  intake.move(-127);
  delay(300);
  turn_to(-320, 127);

  drive_for(-8, 127);
  intake.move(0);
  clamp1.set_value(true);
  turn_to(40, 127);
  drive_for(7, 127);
  turn_to(-90, 127);
  drive_for(-24, 70);
  clamp1.set_value(false);
  delay(200);
  turn_to(-136.5, 127);

  intake.move(-127);
  drive_for(45, 127);
  delay(300);
  turn_to(245, 127);
  diddy_mech.set_value(true);
  drive_for(7.5, 60);
  delay(100);
  turn_to(5, 70);
  diddy_mech.set_value(false);
  // drive_for(16, 127);
}

// ///
// // Drive Example
// ///
// void drive_example() {
//   // The first parameter is target inches
//   // The second parameter is max speed the robot will drive at
//   // The third parameter is a boolean (true or false) for enabling/disabling a slew at the start of drive motions
//   // for slew, only enable it when the drive distance is greater than the slew distance + a few inches

//   chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
//   chassis.pid_wait();

//   chassis.pid_drive_set(-12_in, DRIVE_SPEED);
//   chassis.pid_wait();

//   chassis.pid_drive_set(-12_in, DRIVE_SPEED);
//   chassis.pid_wait();
// }

// ///
// // Turn Example
// ///
// void turn_example() {
//   // The first parameter is the target in degrees
//   // The second parameter is max speed the robot will drive at

//   chassis.pid_turn_set(90_deg, TURN_SPEED);
//   chassis.pid_wait();

//   chassis.pid_turn_set(45_deg, TURN_SPEED);
//   chassis.pid_wait();

//   chassis.pid_turn_set(0_deg, TURN_SPEED);
//   chassis.pid_wait();
// }

// ///
// // Combining Turn + Drive
// ///
// void drive_and_turn() {
//   chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
//   chassis.pid_wait();

//   chassis.pid_turn_set(45_deg, TURN_SPEED);
//   chassis.pid_wait();

//   chassis.pid_turn_set(-45_deg, TURN_SPEED);
//   chassis.pid_wait();

//   chassis.pid_turn_set(0_deg, TURN_SPEED);
//   chassis.pid_wait();

//   chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
//   chassis.pid_wait();
// }

// ///
// // Wait Until and Changing Max Speed
// ///
// void wait_until_change_speed() {
//   // pid_wait_until will wait until the robot gets to a desired position

//   // When the robot gets to 6 inches slowly, the robot will travel the remaining distance at full speed
//   chassis.pid_drive_set(24_in, 30, true);
//   chassis.pid_wait_until(6_in);
//   chassis.pid_speed_max_set(DRIVE_SPEED);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
//   chassis.pid_wait();

//   chassis.pid_turn_set(45_deg, TURN_SPEED);
//   chassis.pid_wait();

//   chassis.pid_turn_set(-45_deg, TURN_SPEED);
//   chassis.pid_wait();

//   chassis.pid_turn_set(0_deg, TURN_SPEED);
//   chassis.pid_wait();

//   // When the robot gets to -6 inches slowly, the robot will travel the remaining distance at full speed
//   chassis.pid_drive_set(-24_in, 30, true);
//   chassis.pid_wait_until(-6_in);
//   chassis.pid_speed_max_set(DRIVE_SPEED);  // After driving 6 inches at 30 speed, the robot will go the remaining distance at DRIVE_SPEED
//   chassis.pid_wait();
// }

// ///
// // Swing Example
// ///
// void swing_example() {
//   // The first parameter is ez::LEFT_SWING or ez::RIGHT_SWING
//   // The second parameter is the target in degrees
//   // The third parameter is the speed of the moving side of the drive
//   // The fourth parameter is the speed of the still side of the drive, this allows for wider arcs

//   chassis.pid_swing_set(ez::LEFT_SWING, 45_deg, SWING_SPEED, 45);
//   chassis.pid_wait();

//   chassis.pid_swing_set(ez::RIGHT_SWING, 0_deg, SWING_SPEED, 45);
//   chassis.pid_wait();

//   chassis.pid_swing_set(ez::RIGHT_SWING, 45_deg, SWING_SPEED, 45);
//   chassis.pid_wait();

//   chassis.pid_swing_set(ez::LEFT_SWING, 0_deg, SWING_SPEED, 45);
//   chassis.pid_wait();
// }

// ///
// // Motion Chaining
// ///
// void motion_chaining() {
//   // Motion chaining is where motions all try to blend together instead of individual movements.
//   // This works by exiting while the robot is still moving a little bit.
//   // To use this, replace pid_wait with pid_wait_quick_chain.
//   chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
//   chassis.pid_wait();

//   chassis.pid_turn_set(45_deg, TURN_SPEED);
//   chassis.pid_wait_quick_chain();

//   chassis.pid_turn_set(-45_deg, TURN_SPEED);
//   chassis.pid_wait_quick_chain();

//   chassis.pid_turn_set(0_deg, TURN_SPEED);
//   chassis.pid_wait();

//   // Your final motion should still be a normal pid_wait
//   chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
//   chassis.pid_wait();
// }

// ///
// // Auto that tests everything
// ///
// void combining_movements() {
//   chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
//   chassis.pid_wait();

//   chassis.pid_turn_set(45_deg, TURN_SPEED);
//   chassis.pid_wait();

//   chassis.pid_swing_set(ez::RIGHT_SWING, -45_deg, SWING_SPEED, 45);
//   chassis.pid_wait();

//   chassis.pid_turn_set(0_deg, TURN_SPEED);
//   chassis.pid_wait();

//   chassis.pid_drive_set(-24_in, DRIVE_SPEED, true);
//   chassis.pid_wait();
// }

// ///
// // Interference example
// ///
// void tug(int attempts) {
//   for (int i = 0; i < attempts - 1; i++) {
//     // Attempt to drive backward
//     printf("i - %i", i);
//     chassis.pid_drive_set(-12_in, 127);
//     chassis.pid_wait();

//     // If failsafed...
//     if (chassis.interfered) {
//       chassis.drive_sensor_reset();
//       chassis.pid_drive_set(-2_in, 20);
//       pros::delay(1000);
//     }
//     // If the robot successfully drove back, return
//     else {
//       return;
//     }
//   }
// }

// // If there is no interference, the robot will drive forward and turn 90 degrees.
// // If interfered, the robot will drive forward and then attempt to drive backward.
// void interfered_example() {
//   chassis.pid_drive_set(24_in, DRIVE_SPEED, true);
//   chassis.pid_wait();

//   if (chassis.interfered) {
//     tug(3);
//     return;
//   }

//   chassis.pid_turn_set(90_deg, TURN_SPEED);
//   chassis.pid_wait();
// }

// ///
// // Odom Drive PID
// ///
// void odom_drive_example() {
//   // This works the same as pid_drive_set, but it uses odom instead!
//   // You can replace pid_drive_set with pid_odom_set and your robot will
//   // have better error correction.

//   chassis.pid_odom_set(24_in, DRIVE_SPEED, true);
//   chassis.pid_wait();

//   chassis.pid_odom_set(-12_in, DRIVE_SPEED);
//   chassis.pid_wait();

//   chassis.pid_odom_set(-12_in, DRIVE_SPEED);
//   chassis.pid_wait();
// }

// ///
// // Odom Pure Pursuit
// ///
// void odom_pure_pursuit_example() {
//   // Drive to 0, 30 and pass through 6, 10 and 0, 20 on the way, with slew
//   chassis.pid_odom_set({{{6_in, 10_in}, fwd, DRIVE_SPEED},
//                         {{0_in, 20_in}, fwd, DRIVE_SPEED},
//                         {{0_in, 30_in}, fwd, DRIVE_SPEED}},
//                        true);
//   chassis.pid_wait();

//   // Drive to 0, 0 backwards
//   chassis.pid_odom_set({{0_in, 0_in}, rev, DRIVE_SPEED},
//                        true);
//   chassis.pid_wait();
// }

// ///
// // Odom Pure Pursuit Wait Until
// ///
// void odom_pure_pursuit_wait_until_example() {
//   chassis.pid_odom_set({{{0_in, 24_in}, fwd, DRIVE_SPEED},
//                         {{12_in, 24_in}, fwd, DRIVE_SPEED},
//                         {{24_in, 24_in}, fwd, DRIVE_SPEED}},
//                        true);
//   chassis.pid_wait_until_index(1);  // Waits until the robot passes 12, 24
//   // Intake.move(127);  // Set your intake to start moving once it passes through the second point in the index
//   chassis.pid_wait();
//   // Intake.move(0);  // Turn the intake off
// }

// ///
// // Odom Boomerang
// ///
// void odom_boomerang_example() {
//   chassis.pid_odom_set({{0_in, 24_in, 45_deg}, fwd, DRIVE_SPEED},
//                        true);
//   chassis.pid_wait();

//   chassis.pid_odom_set({{0_in, 0_in, 0_deg}, rev, DRIVE_SPEED},
//                        true);
//   chassis.pid_wait();
// }

// ///
// // Odom Boomerang Injected Pure Pursuit
// ///
// void odom_boomerang_injected_pure_pursuit_example() {
//   chassis.pid_odom_set({{{0_in, 24_in, 45_deg}, fwd, DRIVE_SPEED},
//                         {{12_in, 24_in}, fwd, DRIVE_SPEED},
//                         {{24_in, 24_in}, fwd, DRIVE_SPEED}},
//                        true);
//   chassis.pid_wait();

//   chassis.pid_odom_set({{0_in, 0_in, 0_deg}, rev, DRIVE_SPEED},
//                        true);
//   chassis.pid_wait();
// }

// ///
// // Calculate the offsets of your tracking wheels
// ///
// void measure_offsets() {
//   // Number of times to test
//   int iterations = 10;

//   // Our final offsets
//   double l_offset = 0.0, r_offset = 0.0, b_offset = 0.0, f_offset = 0.0;

//   // Reset all trackers if they exist
//   if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->reset();
//   if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->reset();
//   if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->reset();
//   if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->reset();
  
//   for (int i = 0; i < iterations; i++) {
//     // Reset pid targets and get ready for running an auton
//     chassis.pid_targets_reset();
//     chassis.drive_imu_reset();
//     chassis.drive_sensor_reset();
//     chassis.drive_brake_set(MOTOR_BRAKE_HOLD);
//     chassis.odom_xyt_set(0_in, 0_in, 0_deg);
//     double imu_start = chassis.odom_theta_get();
//     double target = i % 2 == 0 ? 90 : 270;  // Switch the turn target every run from 270 to 90

//     // Turn to target at half power
//     chassis.pid_turn_set(target, 63, ez::raw);
//     chassis.pid_wait();
//     pros::delay(250);

//     // Calculate delta in angle
//     double t_delta = util::to_rad(fabs(util::wrap_angle(chassis.odom_theta_get() - imu_start)));

//     // Calculate delta in sensor values that exist
//     double l_delta = chassis.odom_tracker_left != nullptr ? chassis.odom_tracker_left->get() : 0.0;
//     double r_delta = chassis.odom_tracker_right != nullptr ? chassis.odom_tracker_right->get() : 0.0;
//     double b_delta = chassis.odom_tracker_back != nullptr ? chassis.odom_tracker_back->get() : 0.0;
//     double f_delta = chassis.odom_tracker_front != nullptr ? chassis.odom_tracker_front->get() : 0.0;

//     // Calculate the radius that the robot traveled
//     l_offset += l_delta / t_delta;
//     r_offset += r_delta / t_delta;
//     b_offset += b_delta / t_delta;
//     f_offset += f_delta / t_delta;
//   }

//   // Average all offsets
//   l_offset /= iterations;
//   r_offset /= iterations;
//   b_offset /= iterations;
//   f_offset /= iterations;

//   // Set new offsets to trackers that exist
//   if (chassis.odom_tracker_left != nullptr) chassis.odom_tracker_left->distance_to_center_set(l_offset);
//   if (chassis.odom_tracker_right != nullptr) chassis.odom_tracker_right->distance_to_center_set(r_offset);
//   if (chassis.odom_tracker_back != nullptr) chassis.odom_tracker_back->distance_to_center_set(b_offset);
//   if (chassis.odom_tracker_front != nullptr) chassis.odom_tracker_front->distance_to_center_set(f_offset);
// }

// // . . .
// // Make your own autonomous functions here!
// // . . .
