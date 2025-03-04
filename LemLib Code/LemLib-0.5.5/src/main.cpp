#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "ports.cpp"

// controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);

// motor groups
pros::MotorGroup leftMotors({-20, -19, -18},
                            pros::MotorGearset::blue); // left motor group - ports 3 (reversed), 4, 5 (reversed)
pros::MotorGroup rightMotors({8, 9, 10}, pros::MotorGearset::blue); // right motor group - ports 6, 7, 9 (reversed)

// Inertial Sensor on port 10
pros::Imu imu(16);

// tracking wheels
// horizontal tracking wheel encoder. Rotation sensor, port 20, not reversed
pros::Rotation horizontalEnc(-17);
// vertical tracking wheel encoder. Rotation sensor, port 11, reversed
pros::Rotation verticalEnc(-12);
// horizontal tracking wheel. 2.75" diameter, 5.75" offset, back of the robot (negative)
lemlib::TrackingWheel horizontal(&horizontalEnc, lemlib::Omniwheel::NEW_275, -2);
// vertical tracking wheel. 2.75" diameter, 2.5" offset, left of the robot (negative)
lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_275, -2.5);

// drivetrain settings
lemlib::Drivetrain drivetrain(&leftMotors, // left motor group
                              &rightMotors, // right motor group
                              11.5, // 10 inch track width
                              lemlib::Omniwheel::NEW_325, // using new 4" omnis
                              450, // drivetrain rpm is 450
                              0 // horizontal drift is 2. If we had traction wheels, it would have been 8
);

// lateral motion controller
lemlib::ControllerSettings linearController(25, // proportional gain (kP)
                                            0, // integral gain (kI)
                                            175, // derivative gain (kD)
                                            3, // anti windup
                                            1, // small error range, in inches
                                            100, // small error range timeout, in milliseconds
                                            3, // large error range, in inches
                                            500, // large error range timeout, in milliseconds
                                            20 // maximum acceleration (slew)
);

// angular motion controller
lemlib::ControllerSettings angularController(3, // proportional gain (kP)
                                             0, // integral gain (kI)
                                             23, // derivative gain (kD)
                                             3, // anti windup
                                             1, // small error range, in degrees
                                             100, // small error range timeout, in milliseconds
                                             3, // large error range, in degrees
                                             500, // large error range timeout, in milliseconds
                                             0 // maximum acceleration (slew)
);
// 2, // proportional gain (kP)
// 0, // integral gain (kI)
// 10, // derivative gain (kD)
// 3, // anti windup
// 1, // small error range, in degrees
// 100, // small error range timeout, in milliseconds
// 3, // large error range, in degrees
// 500, // large error range timeout, in milliseconds
// 0 // maximum acceleration (slew)

// sensors for odometry
lemlib::OdomSensors sensors(nullptr, // vertical tracking wheel
                            nullptr, // vertical tracking wheel 2, set to nullptr as we don't have a second one
                            &horizontal, // horizontal tracking wheel
                            nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &imu // inertial sensor
);

// input curve for throttle input during driver control
lemlib::ExpoDriveCurve throttleCurve(3, // joystick deadband out of 127
                                     10, // minimum output where drivetrain will move out of 127
                                     1.019 // expo curve gain
);

// input curve for steer input during driver control
lemlib::ExpoDriveCurve steerCurve(3, // joystick deadband out of 127
                                  10, // minimum output where drivetrain will move out of 127
                                  1.019 // expo curve gain
);

// create the chassis
lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors, &throttleCurve, &steerCurve);

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
    pros::lcd::initialize(); // initialize brain screen
    chassis.calibrate(); // calibrate sensors

    // the default rate is 50. however, if you need to change the rate, you
    // can do the following.
    // lemlib::bufferedStdout().setRate(...);
    // If you use bluetooth or a wired connection, you will want to have a rate of 10ms

    // for more information on how the formatting for the loggers
    // works, refer to the fmtlib docs

    // thread to for brain screen and position logging
    pros::Task screenTask([&]() {
        while (true) {
            // print robot location to the brain screen
            pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
            pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
            pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
            // log position telemetry
            lemlib::telemetrySink()->info("Chassis pose: {}", chassis.getPose());
            // delay to save resources
            pros::delay(50);
        }
    });
}

/**
 * Runs while the robot is disabled
 */
void disabled() {}

/**
 * runs after initialize if the robot is connected to field control
 */
void competition_initialize() {}

// get a path used for pure pursuit
// this needs to be put outside a function
ASSET(example_txt); // '.' replaced with "_" to make c++ happy

void move_lady_brown(double target, double kP) {
    lady_brown.set_brake_mode(MOTOR_BRAKE_HOLD);
    int counter = 0;
    while (true) {
        double pos = rotation.get_position() * 0.01; // 0.01 because centidegrees
        double error = target - pos;
        if (abs(error) < 3 || counter > 30) break;
        lady_brown.move(error * kP);
        counter++;
        pros::delay(20);
    }
    lady_brown.move(1);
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
    }
}

void monitor_intake_stall() {
    bool can_move = true;
    while (true) {
        double velocity = abs(intake.get_actual_velocity());
        if (velocity <= 5 && can_move && (rotation.get_position() * 0.01) > 15) {
            intake.move_absolute(intake.get_position() + 40, 60);
            can_move = false;
        }
        if (velocity > 50) can_move = true;
        pros::delay(5);
    }
}

bool sortingyn = false;

void color_sort_task() {
    bool blue_sort = true; // true to sort out blue, false to sort out red
    bool sort_on = true;
    while (true) {
        if (controller.get_digital_new_press(DIGITAL_DOWN)) sort_on = !sort_on;

        if (controller.get_digital_new_press(DIGITAL_RIGHT)) blue_sort = !blue_sort;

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

void print_position() {
    while (true) {
        // pros::lcd::clear_line(3);
        // pros::lcd::clear_line(4);
        // pros::lcd::clear_line(5);
        pros::screen::print(pros::E_TEXT_LARGE_CENTER, 1, "%s", "x: " + std::to_string(chassis.getPose().x));
        pros::screen::print(pros::E_TEXT_LARGE_CENTER, 4, "%s", "y: " + std::to_string(chassis.getPose().y));
        pros::screen::print(pros::E_TEXT_LARGE_CENTER, 7, "%s", "theta: " + std::to_string(chassis.getPose().theta));
        pros::delay(25);
    }
}

/**
 * Runs during auto
 *
 * This is an example autonomous routine which demonstrates a lot of the features LemLib has to offer
 */
void autonomous() {
    chassis.setPose(0, 0, 180);

    chassis.setPose(-60, 0, 270);
    rotation.reset_position();
    lady_brown_left.set_brake_mode(MOTOR_BRAKE_HOLD);
    lady_brown_right.set_brake_mode(MOTOR_BRAKE_HOLD);
    lady_brown.set_brake_mode(MOTOR_BRAKE_HOLD);

    pros::Task position(print_position);
    pros::Task intake_stall(monitor_intake_stall);

    move_lady_brown(150, 2.0);
    move_lady_brown(3, 2.0);
    chassis.moveToPoint(-49, 0, 550, {.forwards=false});
    chassis.waitUntilDone();
    clamp1.set_value(true);

    chassis.turnToHeading(180, 550);

    chassis.moveToPoint(-47, 26, 900, {.forwards=false, .maxSpeed=110});
    delay(650);
    clamp1.set_value(false);
    chassis.waitUntilDone();

    chassis.moveToPoint(-48, 16, 700);
    intake.move(-127);
    chassis.turnToPoint(28, 49, 550);

    intake.move(-127);
    chassis.moveToPoint(28, 45, 2000);
    delay(1500);
    move_lady_brown(20, 1.5);
    chassis.waitUntilDone();

    chassis.moveToPoint(5, 40, 1000, {.forwards=false});
    chassis.waitUntilDone();

    move_lady_brown(85, 2.0);
    chassis.turnToPoint(5, 60, 500); 
    chassis.waitUntilDone();

    intake.move(-127);
    chassis.moveToPoint(5, 60, 1350, {.maxSpeed=60});
    chassis.waitUntilDone();

    intake.move(-127);
    move_lady_brown(160, 2.0);
    intake.move(-127);
    chassis.moveToPoint(5, 46, 700, {.forwards=false});

    intake.move(-127);
    chassis.turnToHeading(270, 600);
    chassis.waitUntilDone();

    chassis.moveToPoint(-54, 48, 1750, {.maxSpeed=90});
    move_lady_brown(3, 2.0);
    chassis.waitUntilDone();

    chassis.turnToPoint(-49, 60, 600);
    chassis.moveToPoint(-49, 60, 750);

    intake.move(-127);
    chassis.moveToPoint(-52, 56, 750, {.forwards=false});
    chassis.waitUntilDone();

    chassis.turnToHeading(135, 500);
    chassis.waitUntilDone();
    clamp1.set_value(true);

    intake.move(-127);
    chassis.moveToPoint(-59, 59, 500, {.forwards=false});
    chassis.waitUntilDone();

    // parte dos

    chassis.turnToPoint(36, 48, 400);
    chassis.moveToPoint(36, 48, 1750);
    intake.move(-127);
    chassis.waitUntilDone();
    chassis.moveToPoint(44, 48, 1000, {.maxSpeed=70});
    move_lady_brown(20, 2.0);
    chassis.waitUntilDone();

    chassis.turnToHeading(345, 600);
    chassis.moveToPoint(56, 16, 1100, {.forwards=false, .maxSpeed=70});
    delay(850);
    clamp1.set_value(false);
    chassis.waitUntilDone();

    chassis.moveToPoint(46, 26, 500);

    chassis.turnToPoint(63, 66, 500);
    diddy_mech1.set_value(true);
    chassis.waitUntilDone();

    chassis.moveToPoint(63, 66, 1000);
    chassis.turnToHeading(235, 1000, {.direction=AngularDirection::CCW_COUNTERCLOCKWISE});
    chassis.waitUntilDone();

    clamp1.set_value(true);
    diddy_mech1.set_value(false);
    // chassis.turnToHeading(225, 300);
    chassis.moveToPoint(58, 52, 1000, {.forwards=false});








    // chassis.moveToPoint(48, 48, 600);

    // chassis.turnToHeading(0, 650);
    // chassis.moveToPoint(44, -8, 2500, {.forwards=false, .maxSpeed=100});
    // delay(2000);
    // clamp1.set_value(false);
    // intake.move(-127);
    // chassis.waitUntilDone();

    // chassis.turnToPoint(60, 0, 750);
    // chassis.moveToPoint(48, 0, 1000, {.maxSpeed=70});

    // move_lady_brown(210, 2.0);

    // part 2
    // chassis.turnToHeading(0, 750);
    // chassis.waitUntilDone();

    // chassis.moveToPoint(-48, -24, 2000, {.forwards=false});
    // delay(1500);
    // clamp1.set_value(false);


    // chassis.moveToPose(24, 48, 90, 3000, {.lead=0.35, .minSpeed=70});
    // delay(1250);
    // move_lady_brown(18, 1.5);
    // chassis.waitUntilDone();

    // chassis.moveToPoint(12, 42, 2000);
    // chassis.waitUntilDone();

    // move_lady_brown(70, 1.5);
    // chassis.turnToHeading(0, 500);
    // chassis.waitUntilDone();

    // intake.move(-127);
    // chassis.moveToPoint(6, 64, 2500, {.maxSpeed=60});
    // chassis.waitUntilDone();
    // move_lady_brown(150, 2.5);

    // chassis.moveToPoint(6, 42, 750);
    // chassis.waitUntilDone();

    // chassis.turnToHeading(270, 500);
    // chassis.waitUntilDone();

    // chassis.moveToPoint(-60, 42, 1500);
    // chassis.waitUntilDone();
    // chassis.moveToPose(-48, 24, 180, 3000, {.forwards = false, .lead = 0.25, .minSpeed = 20});
    // chassis.waitUntilDone();
    // chassis.moveToPoint(-48, 26, 600, {.forwards = false});
    // pros::delay(200);
    // clamp1.set_value(0);
    // chassis.waitUntilDone();

    // chassis.turnToHeading(90, 750);
    // chassis.waitUntilDone();
    // intake.move(-127);

    // chassis.moveToPoint(-4, 26, 750);
    // chassis.waitUntilDone();
    // chassis.moveToPoint(-18, 26, 750, {.forwards=false});
    // chassis.waitUntilDone();

    // chassis.turnToHeading(60, 400);
    // chassis.waitUntilDone();

    // chassis.moveToPose(48, 49, 85, 4000, {.lead=0.5, .minSpeed=127});
    // chassis.waitUntilDone();
    // move_lady_brown(18, 1.5);

    // chassis.turnToHeading(255, 700);
    // chassis.waitUntilDone();

    // chassis.moveToPoint(8, 42.5, 1000);
    // chassis.waitUntilDone();
    // move_lady_brown(75, 2.0);

    // chassis.turnToHeading(0, 400);
    // chassis.waitUntilDone();
    // intake.move(-127);

    // chassis.moveToPoint(8, 75, 1250, {.maxSpeed=65});
    // chassis.waitUntilDone();
    // delay(100);
    // move_lady_brown(190, 2.0);

    // intake.move(-127);
    // chassis.moveToPoint(8, 55, 750, {.forwards=false});
    // chassis.waitUntilDone();
    // move_lady_brown(3, 2.0);

    // intake.move(-127);
    // chassis.turnToHeading(270, 500);
    // chassis.waitUntilDone();

    // chassis.moveToPose(-60, 55, 250, 2000, {.maxSpeed=90, .minSpeed=70});

    // chassis.turnToHeading(0, 700);
    // chassis.waitUntilDone();

    // chassis.moveToPoint(6, 45, 750);
    // chassis.waitUntilDone();
    // move_lady_brown(150, 2.0);

    // Move to x: 20 and y: 15, and face heading 90. Timeout set to 4000 ms
    // chassis.moveToPose(20, 15, 90, 4000);
    // // Move to x: 0 and y: 0 and face heading 270, going backwards. Timeout set to 4000ms
    // chassis.moveToPose(0, 0, 270, 4000, {.forwards = false});
    // // cancel the movement after it has traveled 10 inches
    // chassis.waitUntil(10);
    // chassis.cancelMotion();
    // // Turn to face the point x:45, y:-45. Timeout set to 1000
    // // dont turn faster than 60 (out of a maximum of 127)
    // chassis.turnToPoint(45, -45, 1000, {.maxSpeed = 60});
    // // Turn to face a direction of 90º. Timeout set to 1000
    // // will always be faster than 100 (out of a maximum of 127)
    // // also force it to turn clockwise, the long way around
    // chassis.turnToHeading(90, 1000, {.direction = AngularDirection::CW_CLOCKWISE, .minSpeed = 100});
    // // Follow the path in path.txt. Lookahead at 15, Timeout set to 4000
    // // following the path with the back of the robot (forwards = false)
    // // see line 116 to see how to define a path
    // chassis.follow(example_txt, 15, 4000, false);
    // // wait until the chassis has traveled 10 inches. Otherwise the code directly after
    // // the movement will run immediately
    // // Unless its another movement, in which case it will wait
    // chassis.waitUntil(10);
    // pros::lcd::print(4, "Traveled 10 inches during pure pursuit!");
    // // wait until the movement is done
    // chassis.waitUntilDone();
    // pros::lcd::print(4, "pure pursuit finished!");
}

/**
 * Runs in driver control
 */
void opcontrol() {
    // controller
    pros::Task motor_stall(monitor_intake_stall);
    pros::Task color_sort(color_sort_task);
    pros::Task position(print_position);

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

    bool doinker_set1 = false;
    bool doinker_can_toggle1 = true;

    bool doinker_set2 = false;
    bool doinker_can_toggle2 = true;

    bool redirect_set = true;
    bool redirect_can_toggle = true;

    bool distance_sensor_toggle = false;
    bool distance_sensor_can_toggle = true;
    bool set_to_false = false;
    int distance_sensor_increment = 100;

    bool sorter_set = false; // false to sort blue, vice versa
    bool sorter_can_toggle = true;

    double pos, error, target = 5, kP = 2.0;
    bool move_can_toggle = true;
    bool score_set = true;
    int alliance_score_set = 2; // 1 is default, 2 is aligning, 3 is score
    bool reset = true;
    int prime_set = 2; // 1 is default, 2 is primed 1, 3 is primed 2

    rotation.reset_position();
    optical.set_led_pwm(100);
    optical.set_integration_time(3);

    bool blue_sort = true;
    bool sort_can_toggle = true;
    bool in_wait = false;
    int sort_wait = 0;
    // loop to continuously update motors
    while (true) {
        // get joystick positions
        double fwd = controller.get_analog(ANALOG_LEFT_Y);
        double turn = pow(controller.get_analog(ANALOG_RIGHT_X), 3) / 10000;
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
        if (controller.get_digital(DIGITAL_L1) && intake_backward_can_toggle) {
            if (intake_backward_set) {
                if (!sortingyn) { intake.move(-127); }
            } else {
                if (!sortingyn) { intake.move(0); }
            }
            intake_backward_set = !intake_backward_set;
            intake_backward_can_toggle = false;
        }
        if (!controller.get_digital(DIGITAL_L1)) intake_backward_can_toggle = true;

        // -------------------- L2 to stop/spin intake forward --------------------
        if (controller.get_digital(DIGITAL_L2) && intake_forward_can_toggle) {
            if (intake_forward_set) {
                if (!sortingyn) { intake.move(127); }
            } else {
                if (!sortingyn) { intake.move(0); }
            }
            intake_forward_set = !intake_forward_set;
            intake_forward_can_toggle = false;
        }
        if (!controller.get_digital(DIGITAL_L2)) intake_forward_can_toggle = true;

        // -------------------- R1 to toggle the clamp --------------------
        if (controller.get_digital(DIGITAL_R1) && clamp_can_toggle) {
            clamp_set = !clamp_set;
            clamp1.set_value(clamp_set);
            clamp_can_toggle = false;
        }
        if (!controller.get_digital(DIGITAL_R1)) clamp_can_toggle = true;

        // -------------------- B to toggle doinker --------------------
        if (controller.get_digital(DIGITAL_B) && doinker_can_toggle1) {
            doinker_set1 = !doinker_set1;
            diddy_mech1.set_value(doinker_set1);
            doinker_can_toggle1 = false;
        }
        if (!controller.get_digital(DIGITAL_B)) doinker_can_toggle1 = true;

        // -------------------- X to toggle doinker --------------------
        if (controller.get_digital(DIGITAL_X) && doinker_can_toggle2) {
            doinker_set2 = !doinker_set2;
            diddy_mech2.set_value(doinker_set2);
            doinker_can_toggle2 = false;
        }
        if (!controller.get_digital(DIGITAL_X)) doinker_can_toggle2 = true;

        // -------------------- toggle lady brown positions --------------------
        if (move_can_toggle) {
            if (controller.get_digital(DIGITAL_A)) {
                if (prime_set == 1) {
                    target = 0;
                    prime_set = 2;
                    kP = 2.0;
                } else if (prime_set == 2) {
                    target = 18.5;
                    prime_set = 3;
                    kP = 2.0;
                } else if (prime_set == 3) {
                    target = 36;
                    prime_set = 1;
                    kP = 2.0;
                }
                alliance_score_set = 2;
                score_set = true;
                move_can_toggle = false;
            } else if (controller.get_digital(DIGITAL_R2)) {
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
            } else if (controller.get_digital(DIGITAL_Y)) {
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
        if (!controller.get_digital(DIGITAL_A) && !controller.get_digital(DIGITAL_R2) &&
            !controller.get_digital(DIGITAL_Y)) {
            move_can_toggle = true;
        }

        double pos = rotation.get_position() * 0.01; // 0.01 because centidegrees
        double error = target - pos;
        lady_brown.move(error * kP);

        // delay to save resources
        pros::delay(10);
    }
}
