#pragma once

#include "EZ-Template/drive/drive.hpp"

extern Drive chassis;

// useful functions
void presets();
void brake_all();

// match autos
void red_right();
void red_left();
void blue_right();
void blue_left();

void solo_awp_red();
void solo_awp_blue();

// usage functions
void drive_for(double distance, int speed);
void turn_for(double angle, int speed);
void turn_to(double angle, int speed);

void default_constants();