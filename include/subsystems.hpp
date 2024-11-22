#pragma once

#include "api.h"
using namespace pros;

// motors, sensors, etc. should go here.

// drivetrain motors
inline Motor LDA(-3), LDB(-2), LDC(-1),
             RDA(6), RDB(8), RDC(9);

// intake motors
inline Motor intake_top(-4), intake_bottom(10);
inline MotorGroup intake({-4, 10}); // for some reason pros makes it so you define a motor group with ports, not with motor variables

// deadzone of joystick
const double deadzone = 15.0;

inline ADIDigitalOut clamp1('A');
inline ADIDigitalOut wall_stake_mech('B');

inline Imu inertial(20);
inline Distance distance_sensor(18);
inline Optical optical_sensor(19);
