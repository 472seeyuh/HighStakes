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
lemlib::TrackingWheel horizontal(&horizontalEnc, 2, -1.75);
// vertical tracking wheel. 2.75" diameter, 2.5" offset, left of the robot (negative)
lemlib::TrackingWheel vertical(&verticalEnc, 2, 1);

// drivetrain settings
lemlib::Drivetrain drivetrain(&leftMotors, // left motor group
                              &rightMotors, // right motor group
                              11.5, // 10 inch track width
                              lemlib::Omniwheel::NEW_325, // using new 4" omnis
                              450, // drivetrain rpm is 450
                              0 // horizontal drift is 2. If we had traction wheels, it would have been 8
);

// lateral motion controller
lemlib::ControllerSettings linearController(10, // proportional gain (kP)
                                            0, // integral gain (kI)
                                            45, // derivative gain (kD)
                                            3, // anti windup
                                            1, // small error range, in inches
                                            100, // small error range timeout, in milliseconds
                                            3, // large error range, in inches
                                            500, // large error range timeout, in milliseconds
                                            20 // maximum acceleration (slew)
);

// angular motion controller
lemlib::ControllerSettings angularController(4, // proportional gain (kP)
                                             0, // integral gain (kI)
                                             31, // derivative gain (kD)
                                             3, // anti windup
                                             2, // small error range, in degrees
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
lemlib::OdomSensors sensors(&vertical, // vertical tracking wheel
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

    optical.set_led_pwm(100);
    optical.set_integration_time(1);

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

// void move_lady_brown(double target, double kP) {
//     lady_brown.set_brake_mode(MOTOR_BRAKE_BRAKE);
//     int counter = 0;
//     while (true) {
//         double pos = rotation.get_position() * 0.01; // 0.01 because centidegrees
//         double error = target - pos;
//         if (abs(error) < 2 || counter > 30) break;
//         lady_brown.move(error * kP);
//         counter++;
//         pros::delay(20);
//     }
//     lady_brown.move(1);
// }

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
        pros::delay(15);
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

double target = 0;
double kP = 2.0;
void move_lady_brown() {
    while (true) {
        double pos = rotation.get_position() * 0.01; // 0.01 because centidegrees
        double error = target - pos;
        lady_brown.move(error * kP);
        delay(10);
    }
}

void skills_auto() {
    rotation.reset_position();
    optical.set_led_pwm(100);
    optical.set_integration_time(3);
    lady_brown_left.set_brake_mode(MOTOR_BRAKE_HOLD);
    lady_brown_right.set_brake_mode(MOTOR_BRAKE_HOLD);
    lady_brown.set_brake_mode(MOTOR_BRAKE_HOLD);

    pros::Task position(print_position);
    pros::Task intake_stall(monitor_intake_stall);
    pros::Task color_sort(color_sort_blue);
    pros::Task lb_movement(move_lady_brown);

    chassis.setPose(-61.5, 0, 270); // skills auto

    target = 150;
    delay(500);
    target = 5;
    chassis.moveToPoint(-48, 0, 650, {.forwards=false});
    chassis.waitUntilDone();
    clamp1.set_value(true);

    chassis.turnToHeading(180, 650);

    chassis.moveToPoint(-48, 28, 950, {.forwards=false, .maxSpeed=60});
    delay(750);
    clamp1.set_value(false);
    chassis.waitUntilDone();

    chassis.turnToPoint(-24, 24, 550);
    chassis.moveToPoint(-24, 24, 800);
    intake.move(-127);
    chassis.moveToPoint(-30, 24, 500, {.forwards=false});

    // go rlly far
    chassis.turnToHeading(45, 300);
    chassis.moveToPoint(27, 48, 2000);
    delay(1000);
    target = 22;
    chassis.waitUntilDone();

    // back up to wall stake
    chassis.moveToPoint(0, 40, 1000, {.forwards=false});
    intake.move(-127);
    chassis.turnToPoint(0, 63, 600);
    intake.move_absolute(intake.get_position() + 40, 60);
    target = 90;
    intake.move(0);

    // do the wall stake
    chassis.moveToPoint(0, 63, 1250, {.maxSpeed=60});
    intake.move(-127);
    delay(800);
    intake.move(0);
    chassis.waitUntilDone();
    target = 150;
    delay(500);

    // reverse
    chassis.moveToPoint(0, 48, 800, {.forwards=false});
    intake.move(-127);
    chassis.turnToPoint(-60, 48, 550);
    target = 5;

    chassis.moveToPoint(-60, 48, 2000, {.maxSpeed=60});
    intake.move(-127);
    chassis.turnToPoint(-48, 60, 800);
    chassis.moveToPoint(-48, 60, 750);
    chassis.turnToPoint(48, 48, 500, {}, false);
    clamp1.set_value(true);
    chassis.moveToPoint(-60, 64, 500, {.forwards=false});
    intake.move(70);

    // rotate RAHHHHHHHHHHH
    chassis.moveToPoint(36, 48, 1350);
    intake.move(-127);
    chassis.moveToPoint(48, 48, 1000, {.maxSpeed=70});
    target = 23;
    chassis.waitUntilDone();
    delay(200);

    chassis.turnToHeading(330, 700);
    chassis.moveToPoint(59, 24, 1250, {.forwards=false, .maxSpeed=60});
    delay(1000);
    clamp1.set_value(false);
    chassis.turnToPoint(60, 60, 500);
    diddy_mech1.set_value(true);
    chassis.moveToPoint(60, 60, 1000, {.maxSpeed=70});
    chassis.turnToPoint(48, 36, 1750, {.direction=AngularDirection::CCW_COUNTERCLOCKWISE, .maxSpeed=60}, false);
    delay(1250);
    diddy_mech1.set_value(false);
    clamp1.set_value(true);
    chassis.moveToPoint(60, 60, 500, {.forwards=false, .maxSpeed=70});
    chassis.moveToPoint(48, 36, 850);
    chassis.turnToHeading(0, 750);
    chassis.moveToPoint(44, 0, 1500, {.forwards=false, .maxSpeed=60}, false);
    
    // set pose IMPORTANTE
    chassis.setPose(48, 0, chassis.getPose().theta);

    clamp1.set_value(false);
    delay(200);

    chassis.turnToPoint(70, 0, 550);
    intake.move(-127);
    chassis.moveToPoint(70, 0, 750, {.maxSpeed=70});
    intake.move(-127);
    chassis.moveToPoint(53, 0, 750, {.forwards=false});
    intake.move_absolute(intake.get_position() + 40, 60);
    target = 200;
    chassis.waitUntilDone();
    delay(500);
    
    // part 3 get the 2nd stack
    chassis.moveToPoint(48, 0, 650, {.forwards=false});
    chassis.turnToPoint(24, 24, 850);
    target = 5;

    chassis.moveToPoint(24, 24, 1000);
}

void blue_left() {
    chassis.setPose(52, 24, 90);

    clamp1.set_value(true);
    chassis.moveToPoint(22, 24, 1000, {.forwards=false, .maxSpeed=70});
    chassis.waitUntilDone();
    clamp1.set_value(false);
    delay(200);

    chassis.turnToHeading(300, 750);
    intake.move(-127);
    chassis.moveToPoint(0, 40, 1200, {.maxSpeed=100});
    chassis.moveToPoint(0, 56, 1500, {.maxSpeed=100});
}

/**
 * Runs during auto
 *
 * This is an example autonomous routine which demonstrates a lot of the features LemLib has to offer
 */
void autonomous() {
    rotation.reset_position();
    optical.set_led_pwm(100);
    optical.set_integration_time(3);
    lady_brown_left.set_brake_mode(MOTOR_BRAKE_HOLD);
    lady_brown_right.set_brake_mode(MOTOR_BRAKE_HOLD);
    lady_brown.set_brake_mode(MOTOR_BRAKE_HOLD);

    pros::Task position(print_position);
    pros::Task intake_stall(monitor_intake_stall);
    pros::Task color_sort(color_sort_blue);
    pros::Task lb_movement(move_lady_brown);

    chassis.setPose(-60, 24, 270);
    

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

    bool intake_backward_set = true;

    bool clamp_set = false;

    bool doinker_set1 = false;

    bool doinker_set2 = false;

    bool distance_sensor_toggle = false;
    bool set_to_false = false;
    int distance_sensor_increment = 100;

    double pos, error, target = 5, kP = 2.0;
    bool score_set = true;
    int alliance_score_set = 2; // 1 is default, 2 is aligning, 3 is score
    bool reset = true;
    int prime_set = 2; // 1 is default, 2 is primed 1, 3 is primed 2

    rotation.reset_position();
    optical.set_led_pwm(100);
    optical.set_integration_time(1);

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
        if (controller.get_digital_new_press(DIGITAL_L1)) {
            if (intake_backward_set) {
                if (!sortingyn) { intake.move(-127); }
            } else {
                if (!sortingyn) { intake.move(0); }
            }
            intake_backward_set = !intake_backward_set;
        }

        // -------------------- L2 to stop/spin intake forward --------------------
        if (controller.get_digital_new_press(DIGITAL_L2)) {
            if (intake_forward_set) {
                if (!sortingyn) { intake.move(127); }
            } else {
                if (!sortingyn) { intake.move(0); }
            }
            intake_forward_set = !intake_forward_set;
        }

        // -------------------- R1 to toggle the clamp --------------------
        if (controller.get_digital_new_press(DIGITAL_R1)) {
            clamp_set = !clamp_set;
            clamp1.set_value(clamp_set);
        }

        // -------------------- B to toggle doinker --------------------
        if (controller.get_digital_new_press(DIGITAL_B)) {
            doinker_set1 = !doinker_set1;
            diddy_mech1.set_value(doinker_set1);
        }

        // -------------------- X to toggle doinker --------------------
        if (controller.get_digital_new_press(DIGITAL_X)) {
            doinker_set2 = !doinker_set2;
            diddy_mech2.set_value(doinker_set2);
        }

        // -------------------- toggle lady brown positions --------------------
        if (controller.get_digital_new_press(DIGITAL_A)) {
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
        } else if (controller.get_digital_new_press(DIGITAL_R2)) {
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
        } else if (controller.get_digital_new_press(DIGITAL_Y)) {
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
        }

        double pos = rotation.get_position() * 0.01; // 0.01 because centidegrees
        double error = target - pos;
        lady_brown.move(error * kP);

        // delay to save resources
        pros::delay(10);
    }
}
