#include "main.h"
// Chassis constructor
ez::Drive chassis(

    {-11, -12, 13},  // Left Chassis Ports (negative port will reverse it!)
    {21, 18, -17},   // Right Chassis Ports (negative port will reverse it!)

    16,     // IMU Port
    2.750,  // Wheel Diameter (Remember, 4" wheels without screw holes are actually 4.125!)
    450);   // Wheel RPM = cartridge * (motor gear / wheel gear)

// - `4.0` is the distance from the center of the wheel to the center of the robot
ez::tracking_wheel horiz_tracker(-15, 2.125, -0.92);  // This tracking wheel is perpendicular to the drive wheels
ez::tracking_wheel vert_tracker(-14, 2.125, 0.49);    // This tracking wheel is parallel to the drive wheels

void initialize() {
  // Print our branding over your terminal :D
  ez::ez_template_print();
  pros::delay(500);  // Stop the user from doing anything while legacy ports configure

  // Look at your horizontal tracking wheel and decide if it's in front of the midline of your robot or behind it
  //  - change `back` to `front` if the tracking wheel is in front of the midline
  //  - ignore this if you aren't using a horizontal tracker
  chassis.odom_tracker_back_set(&horiz_tracker);
  // Look at your vertical tracking wheel and decide if it's to the left or right of the center of the robot
  //  - change `left` to `right` if the tracking wheel is to the right of the centerline
  //  - ignore this if you aren't using a vertical tracker
  chassis.odom_tracker_right_set(&vert_tracker);

  // chassis.odom_tracker_left_set(&left_tracker);
  // chassis.odom_tracker_right_set(&right_tracker);

  // Configure your chassis controls
  // chassis.opcontrol_curve_buttons_toggle(true);  // Uncomment to enable modifying the controller curve with buttons on the joysticks (off by default)
  chassis.opcontrol_drive_activebrake_set(0.0);   // Sets the active brake kP. We recommend ~2.  0 will disable.
  chassis.opcontrol_curve_default_set(0.0, 0.0);  // Defaults for curve. If using tank, only the first parameter is used. (Comment this line out if you have an
                                                  // SD card!)

  // Set the drive to your own constants from autons.cpp!
  default_constants();

  // These are already defaulted to these buttons, but you can change the left/right curve buttons here!
  // chassis.opcontrol_curve_buttons_left_set(pros::E_CONTROLLER_DIGITAL_LEFT, pros::E_CONTROLLER_DIGITAL_RIGHT);  // If using tank, only the left side is used.
  // chassis.opcontrol_curve_buttons_right_set(pros::E_CONTROLLER_DIGITAL_Y, pros::E_CONTROLLER_DIGITAL_A);

  // Autonomous Selector using LLEMU
  ez::as::auton_selector.autons_add(
      {{"Close Auton (Preplaced)\n\nI Love Danny Salnik", close_auton},
       {"Far Auton (Preplaced)\n\nI Love Alex Chung", far_auton},
       {"Close Wall\n\nI Love Jovanhy", close_wall},
       {"Far Wall\n\nI Love JP", far_wall},
       {"Skills\n\nMr. Palardy's the goat!", skills},
       {"Drive\n\nDrive forward and come back", drive_example},
       {"Turn\n\nTurn 3 times.", turn_example},
       {"Drive and Turn\n\nDrive forward, turn, come back", drive_and_turn},
       {"Drive and Turn\n\nSlow down during drive", wait_until_change_speed},
       {"Swing Turn\n\nSwing in an 'S' curve", swing_example},
       {"Motion Chaining\n\nDrive forward, turn, and come back, but blend everything together :D", motion_chaining},
       {"Combine all 3 movements", combining_movements},
       {"Interference\n\nAfter driving forward, robot performs differently if interfered or not", interfered_example},
       {"Simple Odom\n\nThis is the same as the drive example, but it uses odom instead!", odom_drive_example},
       {"Pure Pursuit\n\nGo to (0, 30) and pass through (6, 10) on the way.  Come back to (0, 0)", odom_pure_pursuit_example},
       {"Pure Pursuit Wait Until\n\nGo to (24, 24) but start running an intake once the robot passes (12, 24)", odom_pure_pursuit_wait_until_example},
       {"Boomerang\n\nGo to (0, 24, 45) then come back to (0, 0, 0)", odom_boomerang_example},
       {"Boomerang Pure Pursuit\n\nGo to (0, 24, 45) on the way to (24, 24) then come back to (0, 0, 0)", odom_boomerang_injected_pure_pursuit_example},
       {"Measure Offsets\n\nThis will turn the robot a bunch of times and calculate your offsets for your tracking wheels.", measure_offsets},
       {"TEST\n\nblablabla", auton_test}});

  // Initialize chassis and auton selector
  chassis.initialize();
  ez::as::initialize();
  master.rumble(chassis.drive_imu_calibrated() ? "." : "---");
  l_lift.tare_position();
  liftPID.exit_condition_set(80, 50, 300, 150, 500, 500);
  chassis.pid_tuner_add({"Lift PID", &liftPID.constants});
}

void disabled() {
  // . . .
}

void competition_initialize() {
  // . . .
}

void autonomous() {
  chassis.pid_targets_reset();                   // Resets PID targets to 0
  chassis.drive_imu_reset();                     // Reset gyro position to 0
  chassis.drive_sensor_reset();                  // Reset drive sensors to 0
  chassis.odom_xyt_set(0_in, 0_in, 0_deg);       // Set the current position, you can start at a specific position with this
  chassis.drive_brake_set(MOTOR_BRAKE_HOLD);     // Set motors to hold.  This helps autonomous consistency
  ez::as::auton_selector.selected_auton_call();  // Calls selected auton from autonomous selector
}

void screen_print_tracker(ez::tracking_wheel* tracker, std::string name, int line) {
  std::string tracker_value = "", tracker_width = "";
  // Check if the tracker exists
  if (tracker != nullptr) {
    tracker_value = name + " tracker: " + ez::util::to_string_with_precision(tracker->get());             // Make text for the tracker value
    tracker_width = "  width: " + ez::util::to_string_with_precision(tracker->distance_to_center_get());  // Make text for the distance to center
  }
  ez::screen_print(tracker_value + tracker_width, line);  // Print final tracker text
}

void ez_motor_temperatures() {  // A basic display for chassis motors.
  if (chassis.left_motors.size() * 2 < 12) {
    for (int i = 0; i < chassis.left_motors.size(); i++) {
      ez::screen_print("Motor " + std::to_string(chassis.left_motors[i].get_port()) + ": " +
                           std::to_string(static_cast<int>(chassis.left_motors[i].get_temperature())) + " *C*\t" + "Motor " +
                           std::to_string(chassis.right_motors[i].get_port()) + ": " +
                           std::to_string(static_cast<int>(chassis.right_motors[i].get_temperature())) + " *C",
                       i);  // i iterates the line number
    }
  }
}
/**                   Temperature key
 *  Level 1 - Temp greater than 55 deg C or 131 deg F - 50% Power
 *  Level 2 - Temp greater than 60 deg C or 140 deg F - 25% Power - Less than 25% power is useless on a comp robot
 *  Level 3 - Temp greater than 65 deg C or 149 deg F - 12.5% Power
 *  Level 4 - Temp greater than 70 deg C or 158 deg F - 0% Power
 */

void ez_screen_task() {
  while (true) {
    // Only run this when not connected to a competition switch
    if (!pros::competition::is_connected()) {
      // Blank page for odom debugging
      if (chassis.odom_enabled() && !chassis.pid_tuner_enabled()) {
        // If we're on the first blank page...
        if (ez::as::page_blank_is_on(0)) {
          // Display X, Y, and Theta
          ez::screen_print("x: " + ez::util::to_string_with_precision(chassis.odom_x_get()) +
                               "\ny: " + ez::util::to_string_with_precision(chassis.odom_y_get()) +
                               "\na: " + ez::util::to_string_with_precision(chassis.odom_theta_get()),
                           1);  // Don't override the top Page line

          // Display all trackers that are being used
          screen_print_tracker(chassis.odom_tracker_left, "l", 4);
          screen_print_tracker(chassis.odom_tracker_right, "r", 5);
          screen_print_tracker(chassis.odom_tracker_back, "b", 6);
          screen_print_tracker(chassis.odom_tracker_front, "f", 7);
        } else if (ez::as::page_blank_is_on(1))
          ez_motor_temperatures();

        // . . .
        // Add your own blank pages here!
        // . . .
      }
    }

    // Remove all blank pages when connected to a comp switch
    else {
      if (ez::as::page_blank_amount() > 0) ez::as::page_blank_remove_all();
    }

    pros::delay(ez::util::DELAY_TIME);
  }
}
pros::Task ezScreenTask(ez_screen_task);

void ez_template_extras() {
  // Only run this when not connected to a competition switch
  if (!pros::competition::is_connected()) {
    // PID Tuner
    // - after you find values that you're happy with, you'll have to set them in auton.cpp

    // Enable / Disable PID Tuner
    //  When enabled:
    //  * use A and Y to increment / decrement the constants
    //  * use the arrow keys to navigate the constants
    if (master.get_digital_new_press(DIGITAL_X)) chassis.pid_tuner_toggle();

    // Trigger the selected autonomous routine
    if (master.get_digital(DIGITAL_B) && master.get_digital(DIGITAL_DOWN)) {
      pros::motor_brake_mode_e_t preference = chassis.drive_brake_get();
      autonomous();
      chassis.drive_brake_set(preference);
    }

    // Allow PID Tuner to iterate
    chassis.pid_tuner_iterate();
  }

  // Disable PID Tuner when connected to a comp switch
  else {
    if (chassis.pid_tuner_enabled()) chassis.pid_tuner_disable();
  }
}

bool manualLiftControl = false;

void opcontrol() {
  // This is preference to what you like to drive on
  chassis.drive_brake_set(MOTOR_BRAKE_COAST);
  int roller_state = 0;
  while (true) {
    ez_template_extras();
    chassis.opcontrol_arcade_standard(ez::SPLIT);  // Standard split arcade

    // CLAW ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

    if (master.get_digital_new_press(DIGITAL_B)) {
      if (roller_state == 1) {
        roller_state = -1;  // Switch from intaking to outtaking
      } else {
        // If stopped (0) or outtaking (-1), switch to intaking (1)
        roller_state = 1;
      }
    }

    // Check if A was newly pressed to stop completely
    if (master.get_digital_new_press(DIGITAL_A)) {
      roller_state = 0;
    }

    // Apply motor power based on the current state
    if (roller_state == 1) {
      claw.move(-127);  // Full speed intake (reverse sign if spinning backwards)
    } else if (roller_state == -1) {
      claw.move(127);  // Full speed outtake
    } else {
      claw.move(0);  // Stop motor
    }

    // LIFT ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
    if (master.get_digital(DIGITAL_L1)) {
      set_lift(127);
      manualLiftControl = true;
    } else if (master.get_digital(DIGITAL_L2)) {
      set_lift(-127);
      manualLiftControl = true;
    } else if (manualLiftControl) {
      set_lift(0);
    }

    // TOGGLE ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
    if (master.get_digital(DIGITAL_R1)) {
      toggle.move(127);
    } else if (master.get_digital(DIGITAL_R2)) {
      toggle.move(-127);
    } else {
      toggle.move(0);
    }

    pros::delay(ez::util::DELAY_TIME);  // This is used for timer calculations!  Keep this ez::util::DELAY_TIME
  }
}

void lift_task() {
  pros::delay(2000);
  while (true) {
    pros::delay(ez::util::DELAY_TIME);
    if (manualLiftControl) continue;
    set_lift(liftPID.compute(l_lift.get_position()));
  }
}
pros::Task LiftTask(lift_task);
