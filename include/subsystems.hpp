#pragma once

#include "api.h"
using namespace pros;

// motors, sensors, etc. should go here.

// drivetrain motors
inline Motor LDA(1), LDB(-2), LDC(3);
inline Motor RDA(-4), RDB(5), RDC(-6);

// intake motors
inline Motor intake_top(7), intake_bottom(8);
inline MotorGroup intake({7, 8}); // for some reason pros makes it so you define a motor group with ports, not with motor variables

const int deadzone = 10;

inline Imu inertial(21);

inline adi::DigitalOut clamp1('A'), clamp2('B');
