#include "main.h"

/////
// For installation, upgrading, documentations, and tutorials, check out our website!
// https://ez-robotics.github.io/EZ-Template/
/////

// Chassis constructor
ez::Drive chassis(
    // These are your drive motors, the first motor is used for sensing!
    {-20, -19, -18},     // Left Chassis Ports (negative port will reverse it!)
    {8, 9, 10},  // Right Chassis Ports (negative port will reverse it!)

    4,      // IMU Port
    3.25,  // Wheel Diameter (Remember, 4" wheels without screw holes are actually 4.125!)
    450);   // Wheel RPM

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
  // Print our branding over your terminal :D
  ez::ez_template_print();

  // pros::delay(500);  // Stop the user from doing anything while legacy ports configure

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
      Auton("\n\nRed Right\n\nScore preload and one more red ring", red_right),
      Auton("\n\nRed Left\n\nScore preload and three more red rings", red_left),
      Auton("\n\nBlue Right\n\nScore preload and three more blue rings", blue_right),
      Auton("\n\nBlue Left\n\nScore preload and one more blue ring" , blue_left)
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
  // presets();
  // default_constants();

  // clamp1.set_value(true);
  // drive_for(-25, 100);
  // drive_for(-10, 30);
  // clamp1.set_value(false);
  // delay(350);
  // intake.move(-127);
  // delay(750);
  // intake.move(0);

  // turn_to(135, 100);
  // intake.move(-127);
  // drive_for(15, 90);
  // // chassis.pid_swing_set(ez::RIGHT_SWING, 90, 70, 50);
  // // chassis.pid_wait();
  // turn_to(92.5, 90);
  // drive_for(19, 35);
  // delay(500);
  // turn_to(-20, 80);
  // drive_for(24, 110);
  // delay(750);
  // turn_to(-100, 120);
  // drive_for(28, 127);
  // drive_for(12, 50);
  // intake.move(0);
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
  pros::motor_brake_mode_e_t driver_preference_brake = MOTOR_BRAKE_COAST;

  chassis.drive_brake_set(driver_preference_brake);
  intake.set_brake_mode(MOTOR_BRAKE_COAST);
  LDA.set_brake_mode(MOTOR_BRAKE_COAST);
  LDB.set_brake_mode(MOTOR_BRAKE_COAST);
  LDC.set_brake_mode(MOTOR_BRAKE_COAST);
  RDA.set_brake_mode(MOTOR_BRAKE_COAST);
  RDB.set_brake_mode(MOTOR_BRAKE_COAST);
  RDC.set_brake_mode(MOTOR_BRAKE_COAST);

  bool intake_forward_set = true;
  bool intake_forward_can_toggle = true;

  bool intake_backward_set = true;
  bool intake_backward_can_toggle = true;

  bool clamp_set = false;
  bool clamp_can_toggle = true;

  bool wall_stake_set = false;
  bool wall_stake_can_toggle = true;

  bool doinker_set = false;
  bool doinker_can_toggle = true;

  bool redirect_set = true;
  bool redirect_can_toggle = true;

  bool intake_rise_set = false;
  bool intake_rise_can_toggle = true;

  bool distance_sensor_toggle = false;
  bool distance_sensor_can_toggle = true;
  bool set_to_false = false;
  int distance_sensor_increment = 100;

  bool sorter_set = false; // false to sort blue, vice versa
  bool sorter_can_toggle = true;

  double pos, error, target = 5, kP = 1.75;
  bool move_can_toggle = true;
  bool score_set = true;
  bool prime_set = true;

  rotation.reset_position();

  bool blue_sort = true;
  int pre_sort_wait = 0;
  int sort_wait = 0;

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

    // Taken: L1, L2, R1, R2, A, B
    // -------------------- L1 to stop/spin intake backward --------------------
    if (master.get_digital(DIGITAL_L1) && intake_backward_can_toggle) {
      if (intake_backward_set) 
        intake.move(-127);
      else 
        intake.brake();
      intake_backward_set = !intake_backward_set;
      intake_backward_can_toggle = false;
    }
    if (!master.get_digital(DIGITAL_L1)) intake_backward_can_toggle = true;

    // -------------------- L2 to stop/spin intake forward --------------------
    if (master.get_digital(DIGITAL_L2) && intake_forward_can_toggle) {
      if (intake_forward_set) 
        intake.move(127);
      else 
        intake.brake();
      intake_forward_set = !intake_forward_set;
      intake_forward_can_toggle = false;
    }
    if (!master.get_digital(DIGITAL_L2)) intake_forward_can_toggle = true;

    // -------------------- R1 to toggle the clamp --------------------
    if (master.get_digital(DIGITAL_R1) && clamp_can_toggle) {
      clamp_set = !clamp_set;
      clamp1.set_value(clamp_set);
      clamp_can_toggle = false;
    }
    if (!master.get_digital(DIGITAL_R1)) clamp_can_toggle = true;

    // -------------------- R2 to toggle the wall stake mech --------------------
    // if (master.get_digital(DIGITAL_R2) && wall_stake_can_toggle) {
    //   wall_stake_set = !wall_stake_set;
    //   wall_stake_mech.set_value(wall_stake_set);
    //   wall_stake_can_toggle = false;
    // }
    // if (!master.get_digital(DIGITAL_R2)) wall_stake_can_toggle = true;

    // -------------------- toggle lady brown positions --------------------
    if (move_can_toggle) {
      if (master.get_digital(DIGITAL_A)) {
        if (prime_set) {
          target = 32.5;
        } else {
          target = 5;
        }
        prime_set = !prime_set;
        move_can_toggle = false;
      } else if (master.get_digital(DIGITAL_R2)) {
        if (score_set) {
          target = 200;
        } else {
          target = 5;
        }
        score_set = !score_set;
        move_can_toggle = false;
      }
    }
    if (!master.get_digital(DIGITAL_A) && !master.get_digital(DIGITAL_R2)) move_can_toggle = true;

    double pos = rotation.get_position() * 0.01; // 0.01 because centidegrees
    double error = target - pos;
    lady_brown.move(error * kP);

    // -------------------- B to toggle diddy mech --------------------
    if (master.get_digital(DIGITAL_B) && doinker_can_toggle) {
      doinker_set = !doinker_set;
      diddy_mech.set_value(doinker_set);
      doinker_can_toggle = false;
    }
    if (!master.get_digital(DIGITAL_B)) doinker_can_toggle = true;

    // // -------------------- R2 to toggle intake rise --------------------
    // if (master.get_digital(DIGITAL_R2) && intake_rise_can_toggle) {
    //   intake_rise_set = !intake_rise_set;
    //   intake_rise.set_value(intake_rise_set);
    //   intake_rise_can_toggle = false;
    // }
    // if (!master.get_digital(DIGITAL_R2)) intake_rise_can_toggle = true;

    // // -------------------- A to toggle distance sensor --------------------
    // if (master.get_digital(DIGITAL_A) && distance_sensor_can_toggle) {
    //   distance_sensor_toggle = !distance_sensor_toggle;
    //   distance_sensor_can_toggle = false;
    //   if (distance_sensor_toggle) set_to_false = true;
    // }
    // if (distance_sensor_toggle) {
    //   intake_bottom.move(-127);
    //   if (distance_sensor.get() <= 35) { // if it detects a bagel
    //     distance_sensor_increment = 0;
    //     intake_top.move(-127);
    //   } else intake_top.move(0); // if it doesnt detect it anymore
    // }
    // if (!master.get_digital(DIGITAL_A)) distance_sensor_can_toggle = true;

    // if (!distance_sensor_toggle && set_to_false) {
    //   intake.move(0);
    //   set_to_false = false;
    // }

    // // TODO code the sorter
    // // -------------------- up to toggle intake sorter for red --------------------
    // if (master.get_digital(DIGITAL_UP) && sorter_can_toggle) {
    //   sorter_set = true;
    //   sorter_can_toggle = false;
    // } else if (master.get_digital(DIGITAL_DOWN) && sorter_can_toggle) {
    //   sorter_set = false;
    //   sorter_can_toggle = false;
    // }
    // if (!master.get_digital(DIGITAL_DOWN)) sorter_can_toggle = true;

    // c::optical_rgb_s_t color = optical.get_rgb();
    // if (blue_sort && color.blue > 200) {
    //   pre_sort_wait++;
    //   if (pre_sort_wait > 5) {
    //     intake.move(0);
    //     sort_wait++;
    //   }
    // }

    // if (master.get_digital(DIGITAL_DOWN)) {
    //   autonomous();
    // }

    pros::delay(ez::util::DELAY_TIME);  // This is used for timer calculations!  Keep this ez::util::DELAY_TIME
  }
}