#include "main.h"

/////
// For installation, upgrading, documentations, and tutorials, check out our website!
// https://ez-robotics.github.io/EZ-Template/
/////

// Chassis constructor
ez::Drive chassis(
    // These are your drive motors, the first motor is used for sensing!
    {-20, -19, -18},  // Left Chassis Ports (negative port will reverse it!)
    {8, 9, 10},       // Right Chassis Ports (negative port will reverse it!)

    16,    // IMU Port
    3.25,  // Wheel Diameter (Remember, 4" wheels without screw holes are actually 4.125!)
    450);  // Wheel RPM = cartridge * (motor gear / wheel gear)

// Uncomment the trackers you're using here!
// - `8` and `9` are smart ports (making these negative will reverse the sensor)
//  - you should get positive values on the encoders going FORWARD and RIGHT
// - `2.75` is the wheel diameter
// - `4.0` is the distance from the center of the wheel to the center of the robot
// ez::tracking_wheel horiz_tracker(8, 2.75, 4.0);  // This tracking wheel is perpendicular to the drive wheels
// ez::tracking_wheel vert_tracker(9, 2.75, 4.0);   // This tracking wheel is parallel to the drive wheels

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

  // Look at your horizontal tracking wheel and decide if it's in front of the midline of your robot or behind it
  //  - change `back` to `front` if the tracking wheel is in front of the midline
  //  - ignore this if you aren't using a horizontal tracker
  // chassis.odom_tracker_back_set(&horiz_tracker);
  // Look at your vertical tracking wheel and decide if it's to the left or right of the center of the robot
  //  - change `left` to `right` if the tracking wheel is to the right of the centerline
  //  - ignore this if you aren't using a vertical tracker
  // chassis.odom_tracker_left_set(&vert_tracker);

  // Configure your chassis controls
  chassis.opcontrol_curve_buttons_toggle(true);   // Enables modifying the controller curve with buttons on the joysticks
  chassis.opcontrol_drive_activebrake_set(0.0);   // Sets the active brake kP. We recommend ~2.  0 will disable.
  chassis.opcontrol_curve_default_set(0.0, 0.0);  // Defaults for curve. If using tank, only the first parameter is used. (Comment this line out if you have an SD card!)

  // Set the drive to your own constants from autons.cpp!
  default_constants();
  optical.set_led_pwm(100);
  optical.set_integration_time(1);

  // These are already defaulted to these buttons, but you can change the left/right curve buttons here!
  // chassis.opcontrol_curve_buttons_left_set(pros::E_CONTROLLER_DIGITAL_LEFT, pros::E_CONTROLLER_DIGITAL_RIGHT);  // If using tank, only the left side is used.
  // chassis.opcontrol_curve_buttons_right_set(pros::E_CONTROLLER_DIGITAL_Y, pros::E_CONTROLLER_DIGITAL_A);

  // Autonomous Selector using LLEMU
  ez::as::auton_selector.autons_add({Auton("\n\nAuton Skills\n\nAutonomous Skills", auton_skills),
                                     Auton("\n\nRed Right\n\nScore preload and one more red ring", red_right),
                                     Auton("\n\nRed Left\n\nScore preload and three more red rings", red_left),
                                     Auton("\n\nBlue Right\n\nScore preload and three more blue rings", blue_right),
                                     Auton("\n\nBlue Left\n\nScore preload and one more blue ring", blue_left),
                                     Auton("\n\nRed Left Goal Rush\n\nGoal rush for red left side", goal_rush_red),
                                     Auton("\n\nBlue Left Goal Rush\n\nGoal rush for blue left side", goal_rush_blue)});

  // Initialize chassis and auton selector
  chassis.initialize();
  ez::as::initialize();
  master.rumble(chassis.drive_imu_calibrated() ? "." : "---");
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
  presets();
  /*
  Odometry and Pure Pursuit are not magic

  It is possible to get perfectly consistent results without tracking wheels,
  but it is also possible to have extremely inconsistent results without tracking wheels.
  When you don't use tracking wheels, you need to:
   - avoid wheel slip
   - avoid wheelies
   - avoid throwing momentum around (super harsh turns, like in the example below)
  You can do cool curved motions, but you have to give your robot the best chance
  to be consistent
  */

  ez::as::auton_selector.selected_auton_call();  // Calls selected auton from autonomous selector
  // chassis.pid_drive_set(18, 110);
}

/**
 * Simplifies printing tracker values to the brain screen
 */
void screen_print_tracker(ez::tracking_wheel *tracker, std::string name, int line) {
  std::string tracker_value = "", tracker_width = "";
  // Check if the tracker exists
  if (tracker != nullptr) {
    tracker_value = name + " tracker: " + util::to_string_with_precision(tracker->get());             // Make text for the tracker value
    tracker_width = "  width: " + util::to_string_with_precision(tracker->distance_to_center_get());  // Make text for the distance to center
  }
  ez::screen_print(tracker_value + tracker_width, line);  // Print final tracker text
}

/**
 * Ez screen task
 * Adding new pages here will let you view them during user control or autonomous
 * and will help you debug problems you're having
 */
void ez_screen_task() {
  while (true) {
    // Only run this when not connected to a competition switch
    if (!pros::competition::is_connected()) {
      // Blank page for odom debugging
      if (chassis.odom_enabled() && !chassis.pid_tuner_enabled()) {
        // If we're on the first blank page...
        if (ez::as::page_blank_is_on(0)) {
          // Display X, Y, and Theta
          ez::screen_print("x: " + util::to_string_with_precision(chassis.odom_x_get()) +
                               "\ny: " + util::to_string_with_precision(chassis.odom_y_get()) +
                               "\na: " + util::to_string_with_precision(chassis.odom_theta_get()),
                           1);  // Don't override the top Page line

          // Display all trackers that are being used
          screen_print_tracker(chassis.odom_tracker_left, "l", 4);
          screen_print_tracker(chassis.odom_tracker_right, "r", 5);
          screen_print_tracker(chassis.odom_tracker_back, "b", 6);
          screen_print_tracker(chassis.odom_tracker_front, "f", 7);
        }
      }
    }

    // Remove all blank pages when connected to a comp switch
    else {
      if (ez::as::page_blank_amount() > 0)
        ez::as::page_blank_remove_all();
    }

    pros::delay(ez::util::DELAY_TIME);
  }
}
pros::Task ezScreenTask(ez_screen_task);

/**
 * Gives you some extras to run in your opcontrol:
 * - run your autonomous routine in opcontrol by pressing DOWN and B
 *   - to prevent this from accidentally happening at a competition, this
 *     is only enabled when you're not connected to competition control.
 * - gives you a GUI to change your PID values live by pressing X
 */
void ez_template_extras() {
  // Only run this when not connected to a competition switch
  if (!pros::competition::is_connected()) {
    // PID Tuner
    // - after you find values that you're happy with, you'll have to set them in auton.cpp

    // Enable / Disable PID Tuner
    //  When enabled:
    //  * use A and Y to increment / decrement the constants
    //  * use the arrow keys to navigate the constants
    if (master.get_digital_new_press(DIGITAL_X))
      chassis.pid_tuner_toggle();

    // Trigger the selected autonomous routine
    if (master.get_digital(DIGITAL_B) && master.get_digital(DIGITAL_DOWN)) {
      pros::motor_brake_mode_e_t preference = chassis.drive_brake_get();
      autonomous();
      chassis.drive_brake_set(preference);
    }

    // Allow PID Tuner to iterate
    chassis.pid_tuner_iterate();
  }

  // Disable PID Tuner when connected to a comp switch
  else {
    if (chassis.pid_tuner_enabled())
      chassis.pid_tuner_disable();
  }
}

void monitor_intake_stall() {
  bool can_move = true;
  while (true) {
    double velocity = abs(intake.get_actual_velocity());
    if (velocity <= 5 && can_move) {
      intake.move_absolute(intake.get_position() + 40, 40);
      can_move = false;
    }
    if (velocity > 50) can_move = true;
    pros::delay(10);
  }
}

bool sortingyn = false;
void color_sort_task() {
  bool blue_sort = true;  // true to sort out blue, false to sort out red
  bool sort_on = true;
  while (true) {
    if (master.get_digital_new_press(DIGITAL_DOWN)) sort_on = !sort_on;

    if (master.get_digital_new_press(DIGITAL_RIGHT)) blue_sort = !blue_sort;

    if (sort_on) {
      double hue = optical.get_hue();
      double velocity = intake.get_actual_velocity();
      // printf("Proximity: %d\n", proximity);
      if (blue_sort && hue > 215 && hue < 235) {
        sortingyn = true;
        pros::delay(75);
        intake.move(60);
        pros::delay(300);
        intake.move(-127);
        sortingyn = false;
      } else if (!blue_sort && (hue > 350 || hue < 10)) {
        sortingyn = true;
        pros::delay(75);
        intake.move(60);
        pros::delay(300);
        intake.move(-127);
        sortingyn = false;
      }
    }
    delay(1);
  }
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
  // chassis.drive_brake_set(MOTOR_BRAKE_COAST);

  pros::Task motor_stall(monitor_intake_stall);
  pros::Task color_sort(color_sort_task);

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

  bool doinker_set = false;
  bool doinker_can_toggle = true;

  bool redirect_set = true;
  bool redirect_can_toggle = true;

  bool distance_sensor_toggle = false;
  bool distance_sensor_can_toggle = true;
  bool set_to_false = false;
  int distance_sensor_increment = 100;

  bool sorter_set = false;  // false to sort blue, vice versa
  bool sorter_can_toggle = true;

  double pos, error, target = 5, kP = 2.0;
  bool move_can_toggle = true;
  bool score_set = true;
  int alliance_score_set = 2;  // 1 is default, 2 is aligning, 3 is score
  bool reset = true;
  int prime_set = 2;  // 1 is default, 2 is primed 1, 3 is primed 2

  rotation.reset_position();
  optical.set_led_pwm(100);
  optical.set_integration_time(3);

  bool blue_sort = true;
  bool sort_can_toggle = true;
  bool in_wait = false;
  int sort_wait = 0;

  while (true) {
    double fwd = master.get_analog(ANALOG_LEFT_Y);
    double turn = pow(master.get_analog(ANALOG_RIGHT_X), 3) / 10000;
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

    // -------------------- L1 to stop/spin intake backward --------------------
    if (master.get_digital(DIGITAL_L1) && intake_backward_can_toggle) {
      if (intake_backward_set) {
        if (!sortingyn) {
          intake.move(-127);
        }
      } else {
        if (!sortingyn) {
          intake.move(0);
        }
      }
      intake_backward_set = !intake_backward_set;
      intake_backward_can_toggle = false;
    }
    if (!master.get_digital(DIGITAL_L1)) intake_backward_can_toggle = true;

    // -------------------- L2 to stop/spin intake forward --------------------
    if (master.get_digital(DIGITAL_L2) && intake_forward_can_toggle) {
      if (intake_forward_set) {
        if (!sortingyn) {
          intake.move(127);
        }
      } else {
        if (!sortingyn) {
          intake.move(0);
        }
      }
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

    // -------------------- B to toggle doinker --------------------
    if (master.get_digital(DIGITAL_B) && doinker_can_toggle) {
      doinker_set = !doinker_set;
      diddy_mech.set_value(doinker_set);
      doinker_can_toggle = false;
    }
    if (!master.get_digital(DIGITAL_B)) doinker_can_toggle = true;

    // -------------------- toggle lady brown positions --------------------
    if (move_can_toggle) {
      if (master.get_digital(DIGITAL_A)) {
        if (prime_set == 1) {
          target = 0;
          prime_set = 2;
          kP = 2.0;
        } else if (prime_set == 2) {
          target = 18.5;
          prime_set = 3;
          kP = 2.0;
        } else if (prime_set == 3) {
          target = 35;
          prime_set = 1;
          kP = 2.0;
        }
        alliance_score_set = 2;
        score_set = true;
        move_can_toggle = false;
      } else if (master.get_digital(DIGITAL_R2)) {
        if (score_set) {
          target = 160;
          kP = 2.0;
        } else {
          target = 0;
          kP = 1.5;
        }
        prime_set = 2;
        score_set = !score_set;
        alliance_score_set = 3;
        move_can_toggle = false;
      } else if (master.get_digital(DIGITAL_Y)) {
        if (alliance_score_set == 1) {
          target = 0;
          alliance_score_set = 2;
          kP = 1.5;
        } else if (alliance_score_set == 2) {
          target = 150;
          alliance_score_set = 3;
          kP = 0.5;
        } else if (alliance_score_set == 3) {
          target = 230;
          alliance_score_set = 1;
          kP = 1.5;
        }
        score_set = true;
        prime_set = 2;
        move_can_toggle = false;
      }
    }
    if (!master.get_digital(DIGITAL_A) && !master.get_digital(DIGITAL_R2) && !master.get_digital(DIGITAL_Y)) {
      move_can_toggle = true;
    }

    double pos = rotation.get_position() * 0.01;  // 0.01 because centidegrees
    double error = target - pos;
    lady_brown.move(error * kP);

    // if (master.get_digital(DIGITAL_RIGHT) && sort_can_toggle) {
    //   blue_sort = !blue_sort;
    //   sort_can_toggle = false;
    // }
    // if (!master.get_digital(DIGITAL_RIGHT)) sort_can_toggle = true;

    // pros::c::optical_rgb_s_t rgb_value = optical.get_rgb();

    // if (rgb_value.blue > 200 && blue_sort) {
    //   intake.move(0);
    //   in_wait = true;
    // }
    // if (rgb_value.red > 200 && !blue_sort) {
    //   intake.move(0);
    //   in_wait = true;
    // }

    // if (in_wait) {
    //   sort_wait++;
    //   if (sort_wait >= 15) {
    //     intake.move(-127);
    //     sort_wait = 0;
    //     in_wait = false;
    //   }
    // }

    pros::delay(ez::util::DELAY_TIME);  // 20ms
  }
}
