#pragma once

#include "EZ-Template/api.hpp"
#include "api.h"

extern ez::Drive chassis;

// Your motors, sensors, etc. should go here.  Below are examples

// LIFT ---------------------------

inline pros::Motor l_lift(1);
inline pros::Motor r_lift(-10);

void set_lift(int input) {
  l_lift.move(input);
  r_lift.move(input);
}

ez::PID liftPID{0.45, 0, 0, 0, "Lift"};

inline void lift_wait() {
  while (liftPID.exit_condition({l_lift, r_lift}, true) == ez::RUNNING) {
    pros::delay(ez::util::DELAY_TIME);
  }
}

// TOGGLE ---------------------------
inline pros::Motor toggle(9);

// CLAW ---------------------------
inline pros::Motor claw(2);

// SENSOR ---------------------------
inline pros::Optical color(5);

// inline pros::Motor intake(1);
// inline pros::adi::DigitalIn limit_switch('A');
