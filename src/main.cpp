#include "main.h"

/////
// For installation, upgrading, documentations, and tutorials, check out our website!
// https://ez-robotics.github.io/EZ-Template/
/////

// Chassis constructor
ez::Drive chassis(
    // These are your drive motors, the first motor is used for sensing!
    {-16, -15, -14},     // Left Chassis Ports (negative port will reverse it!)
    {13, 12, -11},  // Right Chassis Ports (negative port will reverse it!)

    7,      // IMU Port
    3.25,  // Wheel Diameter (Remember, 4" wheels without screw holes are actually 4.125!)
    360);   // Wheel RPM

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
  // Print our branding over your terminal :D
  ez::ez_template_print();

  pros::delay(500);  // Stop the user from doing anything while legacy ports configure

  // Configure your chassis controls
  chassis.opcontrol_curve_buttons_toggle(true);  // Enables modifying the controller curve with buttons on the joysticks
  chassis.opcontrol_drive_activebrake_set(0);    // Sets the active brake kP. We recommend ~2.  0 will disable.
  chassis.opcontrol_curve_default_set(0, 0);     // Defaults for curve. If using tank, only the first parameter is used. (Comment this line out if you have an SD card!)

  // Set the drive to your own constants from autons.cpp!
  default_constants();

  // These are already defaulted to these buttons, but you can change the left/right curve buttons here!
  // chassis.opcontrol_curve_buttons_left_set(pros::E_CONTROLLER_DIGITAL_LEFT, pros::E_CONTROLLER_DIGITAL_RIGHT);  // If using tank, only the left side is used.
  // chassis.opcontrol_curve_buttons_right_set(pros::E_CONTROLLER_DIGITAL_Y, pros::E_CONTROLLER_DIGITAL_A);

  // Autonomous Selector using LLEMU
  ez::as::auton_selector.autons_add({
      Auton("Example Drive\n\nDrive forward and come back.", drive_example),
      Auton("Example Turn\n\nTurn 3 times.", turn_example),
      Auton("Drive and Turn\n\nDrive forward, turn, come back. ", drive_and_turn),
      Auton("Drive and Turn\n\nSlow down during drive.", wait_until_change_speed),
      Auton("Swing Example\n\nSwing in an 'S' curve", swing_example),
      Auton("Motion Chaining\n\nDrive forward, turn, and come back, but blend everything together :D", motion_chaining),
      Auton("Combine all 3 movements", combining_movements),
      Auton("Interference\n\nAfter driving forward, robot performs differently if interfered or not.", interfered_example),
  });

  // Initialize chassis and auton selector
  chassis.initialize();
  ez::as::initialize();
  master.rumble(".");
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {
  // . . .
}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {
  // . . .
}

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
void autonomous() {
  chassis.pid_targets_reset();                // Resets PID targets to 0
  chassis.drive_imu_reset();                  // Reset gyro position to 0
  chassis.drive_sensor_reset();               // Reset drive sensors to 0
  chassis.drive_brake_set(MOTOR_BRAKE_HOLD);  // Set motors to hold.  This helps autonomous consistency

  ez::as::auton_selector.selected_auton_call();  // Calls selected auton from autonomous selector
}

/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */
void opcontrol() {
  // This is preference to what you like to drive on
  pros::motor_brake_mode_e_t driver_preference_brake = MOTOR_BRAKE_BRAKE;

  chassis.drive_brake_set(driver_preference_brake);

  bool intake_forward_set = true;
  bool intake_forward_can_toggle = true;

  bool intake_backward_set = true;
  bool intake_backward_can_toggle = true;

  bool clamp_set = false;
  bool clamp_can_toggle = true;

  bool intake_rise_set = false;
  bool intake_rise_can_toggle = true;

  bool distance_sensor_toggle = false;
  bool distance_sensor_can_toggle = true;

  while (true) {
    double fwd = master.get_analog(ANALOG_LEFT_Y);
    double turn = master.get_analog(ANALOG_RIGHT_X);
    // double turn = pow(master.get_analog(ANALOG_RIGHT_X), 3.0) / 10000.0;
    if (fabs(fwd) > deadzone || fabs(turn) > deadzone) {
      LDA.move(fwd + turn);
      RDA.move(fwd - turn);
      LDB.move(fwd + turn);
      RDB.move(fwd - turn);
      LDC.move(fwd + turn);
      RDC.move(fwd - turn);
    } else {
      LDA.brake();
      RDA.brake();
      LDB.brake();
      RDB.brake();
      LDC.brake();
      RDC.brake();
    }

    // L2 to stop/spin intake forward
    if (master.get_digital(DIGITAL_L2) && intake_forward_can_toggle) {
      if (intake_forward_set) 
        intake.move(127);
      else 
        intake.brake();
      intake_forward_set = !intake_forward_set;
      intake_forward_can_toggle = false;
    }
    if (!master.get_digital(DIGITAL_L2)) intake_forward_can_toggle = true;

    // L1 to stop/spin intake backward
    if (master.get_digital(DIGITAL_L1) && intake_backward_can_toggle) {
      if (intake_backward_set) 
        intake.move(-127);
      else 
        intake.brake();
      intake_backward_set = !intake_backward_set;
      intake_backward_can_toggle = false;
    }
    if (!master.get_digital(DIGITAL_L1)) intake_backward_can_toggle = true;

    // R1 to toggle the clamp
    if (master.get_digital(DIGITAL_R1) && clamp_can_toggle) {
      clamp_set = !clamp_set;
      clamp1.set_value(clamp_set);
      clamp_can_toggle = false;
    }
    if (!master.get_digital(DIGITAL_R1)) clamp_can_toggle = true;

    // R2 to toggle intake rise
    if (master.get_digital(DIGITAL_R2) && intake_rise_can_toggle) {
      intake_rise_set = !intake_rise_set;
      intake_rise.set_value(intake_rise_set);
      intake_rise_can_toggle = false;
    }
    if (!master.get_digital(DIGITAL_R2)) intake_rise_can_toggle = true;

    // toggle distance sensor
    if (master.get_digital(DIGITAL_A) && distance_sensor_can_toggle) distance_sensor_toggle = !distance_sensor_toggle;

    if (distance_sensor_toggle) {
      intake_bottom.move(127);
      if (distance_sensor.get() <= 75) intake_top.move(127);
      else intake_top.brake();
    }

    pros::delay(ez::util::DELAY_TIME);  // This is used for timer calculations!  Keep this ez::util::DELAY_TIME
  }
}