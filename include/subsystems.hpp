#pragma once

#include "api.h"
using namespace pros;

// motors, sensors, etc. should go here.

// drivetrain motors
inline Motor LDA(-16), LDB(-15), LDC(-14);
inline Motor RDA(12), RDB(11), RDC(10);

// intake motors
inline Motor intake_top(-2), intake_bottom(1);
inline MotorGroup intake({-2, 1}); // for some reason pros makes it so you define a motor group with ports, not with motor variables

// deadzone of joystick
const double deadzone = 15.0;

inline ADIDigitalOut clamp1('H');
inline ADIDigitalOut intake_rise('G');
inline ADIDigitalOut sorter('A');

inline Imu inertial(21);
inline Distance distance_sensor(18);
inline Optical optical_sensor(19);
