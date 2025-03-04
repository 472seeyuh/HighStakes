#pragma once

void default_constants();

// useful functions
void presets();
void brake_all();

// test
void temp();

// match autos
void red_right();
void red_left();
void blue_right();
void blue_left();

void goal_rush_red();
void goal_rush_blue();

void auton_skills();

void solo_awp_red();
void solo_awp_blue();

// usage functions
void drive_for(double distance, int speed);
void turn_for(double angle, int speed);
void turn_to(double angle, int speed);
void move_to(double target, double kP);
