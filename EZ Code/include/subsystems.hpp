#pragma once

#include "EZ-Template/api.hpp"
#include "api.h"

using namespace pros;

extern Drive chassis;

// Your motors, sensors, etc. should go here.  Below are examples

// drivetrain motors
inline Motor LDA(-20), LDB(-19), LDC(-18),
             RDA(8), RDB(9), RDC(10);

// intake motors
inline Motor intake(-2);
inline Motor lady_brown_left(3), lady_brown_right(-6);
inline MotorGroup lady_brown({3, -6}); // for some reason pros makes it so you define a motor group with ports, not with motor variables

// deadzone of joystick
const double deadzone = 10.0;

inline ADIDigitalOut clamp1('A');
inline ADIDigitalOut diddy_mech('B');

inline Imu inertial(16);
inline Rotation rotation(14);
inline Optical optical(11);
