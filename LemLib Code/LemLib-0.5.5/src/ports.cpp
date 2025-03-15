#include "lemlib/api.hpp"
#include "api.h"

using namespace pros;

// drivetrain motors
inline Motor LDA(-20), LDB(-19), LDC(-18),
             RDA(8), RDB(9), RDC(10);

// intake motors
inline Motor intake(-2);
inline Motor lady_brown_left(3), lady_brown_right(-6);
inline MotorGroup lady_brown({3, -6}); // for some reason pros makes it so you define a motor group with ports, not with motor variables

// deadzone of joystick
const double deadzone = 5.0;

inline ADIDigitalOut clamp1('A');
inline ADIDigitalOut diddy_mech1('B');
inline ADIDigitalOut diddy_mech2('F');

inline Imu inertial(16);
inline Rotation rotation(14);
inline Optical optical(11);
inline Distance distance_left(15);
inline Distance distance_back(21);
