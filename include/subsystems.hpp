#pragma once

#include "EZ-Template/api.hpp"
#include "api.h"

extern ez::Drive chassis;

// Your motors, sensors, etc. should go here.  Below are examples

inline pros::Motor l_lift(1);
inline pros::Motor r_lift(-10);

inline pros::Motor toggle(3);
inline pros::Motor claw(2);

inline pros::Optical color(5);

// inline pros::Motor intake(1);
// inline pros::adi::DigitalIn limit_switch('A');
