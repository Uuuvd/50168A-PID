#include "vex.h"

// Units: distances in inches (1 inch = 2.54 cm), angles in degrees, maximum voltage 12 V.
// Heading 0 is the starting direction of this auton. Positive angles are clockwise; negative distance reverses.
void default_constants() {
  // Arguments: (maximum voltage, kP, kI, kD, startI). startI is the error range for accumulating integral,
  // not a delay. These old robot values are starting points; tune them on the new robot.
  chassis.set_drive_constants(12, 1.5, 0, 10, 0); // Forward/backward distance control.
  chassis.set_heading_constants(9, .4, 0, 1, 0);  // Hold heading while driving.
  chassis.set_turn_constants(8, .4, .03, 3, 15);   // Turn in place with the two sides driving in opposite directions.
  chassis.set_swing_constants(12, .3, .001, 2, 15); // Swing turn using one side of the drivetrain.

  // Arguments: (allowed error, time within that error in ms, maximum runtime in ms).
  // Distance error is in inches; angle error is in degrees. A timeout does not mean the target was reached.
  // Require distance error below 0.5 in for over 300 ms; validate actual stops on the robot.
  chassis.set_drive_exit_conditions(0.5, 300, 5000);
  chassis.set_turn_exit_conditions(1, 50, 3000);
  chassis.set_swing_exit_conditions(1, 50, 3000);

  // Parameters for the new point/pose motions. Use these features only with odometry enabled.
  chassis.drive_min_voltage = 0; // Allow each segment to settle; positive values are used for motion chaining.
  chassis.boomerang_lead = .5;
  chassis.boomerang_setback = 0;
}

void override_R_auton() {
  Grab.set(true);
  wait(45, msec);
  chassis.drive_distance(10, 0);   // forward 10.0 in, reached at 2.2 s
  wait(.2,sec);
  chassis.drive_with_voltage(-8, -8);
  wait(1.1,sec);
  chassis.drive_distance(11.9, 0);
  chassis.turn_to_angle(80);
  dr4b_move_to(59);
  wait(500, msec);
  dr4b_move_to(46, 100, false);
  chassis.drive_distance(12.6, 80);
  wait(80,msec);
  dr4b_move_to(10, 100, false);
  wait(1, sec);
  Grab.set(false);
  wait(300, msec);
  chassis.drive_distance(-24, 80);
}

void override_L_auton(){
  Grab.set(true);
  wait(45, msec);
  chassis.drive_distance(10, 0);   // forward 10.0 in, reached at 2.2 s
  wait(.2,sec);
  chassis.drive_with_voltage(-8, -8);
  wait(1.1,sec);
  chassis.drive_distance(11.9, 0);
  chassis.turn_to_angle(-80);
  dr4b_move_to(59);
  wait(500, msec);
  dr4b_move_to(46, 100, false);
  chassis.drive_distance(12.6, -80);
  wait(80,msec);
  dr4b_move_to(10, 100, false);
  wait(1, sec);
  Grab.set(false);
  wait(300, msec);
  chassis.drive_distance(-24, -80);
}

// All six High Stakes routes are retained below. Calls are migrated; these are not Override routes.
// The new drive_distance(distance) defaults to the measured heading; the old version used the last target.
// Use explicit distance/heading arguments and stop after each segment to preserve the old route intent.
// Grab is the clamp pneumatic; Rotate is the former Doinker lever.
// The old conveyor was replaced by the DR4B, so its commands were removed; the waits around them remain.
// wait(..., sec) uses seconds; wait(..., msec) uses milliseconds. Do not confuse the units.

void override_R_RED_auton(){
  Grab.set(true);
  wait(45, msec);
  chassis.drive_distance(10, 0);   // forward 10.0 in, reached at 2.2 s
  wait(.2,sec);
  chassis.drive_with_voltage(-8, -8);
  wait(1.1,sec); // Let the extra reverse move finish before driving forward.
  chassis.drive_distance(10, 0);
  wait(.2,sec);
  chassis.drive_with_voltage(-8, -8);
  wait(1.1,sec);
  chassis.drive_distance(11.9, 0);
  chassis.turn_to_angle(80);
  dr4b_move_to(59);
  wait(500, msec);
  dr4b_move_to(46, 100, false);
  chassis.drive_distance(12.6, 80);
  wait(80,msec);
  dr4b_move_to(10, 100, false);
  wait(1, sec);
  Grab.set(false);
  wait(300, msec);
  chassis.drive_distance(-24, 80);
}

void override_L_RED_auton(){
  Grab.set(true);
  wait(45, msec);
  chassis.drive_distance(10, 0);   // forward 10.0 in, reached at 2.2 s
  wait(.2,sec);
  chassis.drive_with_voltage(-8, -8);
  wait(1.1,sec);
  chassis.drive_distance(10, 0);   // forward 10.0 in, reached at 2.2 s
  wait(.2,sec);
  chassis.drive_with_voltage(-8, -8);
  wait(1.1,sec);
  chassis.drive_distance(11.9, 0);
  chassis.turn_to_angle(-80);
  dr4b_move_to(59);
  wait(500, msec);
  dr4b_move_to(46, 100, false);
  chassis.drive_distance(12.6, -80);
  wait(80,msec);
  dr4b_move_to(10, 100, false);
  wait(1, sec);
  Grab.set(false);
  wait(300, msec);
  chassis.drive_distance(-24, -80);
}


namespace {
double budget(timer& clock, double requested) {
  return std::max(0.0, std::min(requested, 14500.0 - clock.time(msec)));
}
bool drive(timer& clock, float inches, float angle, float volts, double limit) {
  const double ms = budget(clock, limit);
  if (ms < 150) return false;
  const float left = chassis.get_left_position_in(), right = chassis.get_right_position_in();
  chassis.drive_distance(inches, angle, volts, 2.5, 0.4, 120, ms);
  chassis.drive_stop(brake);
  return std::fabs((chassis.get_left_position_in() - left +
                    chassis.get_right_position_in() - right) * 0.5f - inches) <= 0.8f &&
         std::fabs(reduce_negative_180_to_180(chassis.get_absolute_heading() - angle)) <= 2;
}
bool lift(timer& clock, double angle) {
  const double ms = budget(clock, 1800);
  if (ms < 100) return false;
  dr4b_move_to(angle, 60, false);
  return dr4b_wait_for(angle, ms);
}

bool hit_toggle(timer& clock, int reverse_ms) {
  if (!drive(clock, 10, 0, 7, 2000) || budget(clock, reverse_ms) < reverse_ms) return false;
  chassis.drive_with_voltage(-7, -7);
  wait(reverse_ms, msec);
  chassis.drive_stop(brake);
  wait(80, msec);
  return true;
}

} // namespace

// menu: Blue Toggle+Pin
void blue_toggle_pin_auton() {
  constexpr float rear_to_pivot = 8.5f;   // Measure on the robot.
  constexpr float pivot_to_pin = 8.0f;    // Forward reach at release height, claw retracted.
  constexpr float pivot_from_wall = 15;   // Turn before the neutral Goal in front of the wall.
  constexpr double clearance_deg = 59, release_deg = 46; // Trial DR4B bar angles.
  const float goal_inward = 140.50f - 116.98f;
  const float goal_right = 116.99f - 70.19f;
  const float dx = goal_inward - pivot_from_wall;
  const float heading = std::atan2(goal_right, dx) * 57.29578f;
  const float approach = std::hypot(dx, goal_right) - pivot_to_pin;

  timer clock;
  Rotate.set(false);
  Grab.set(true);
  wait(150, msec);
  if (!hit_toggle(clock, 900)) return;

  // Rear contact re-establishes the distance datum. Subsequent travel is encoder-relative.
  if (!drive(clock, pivot_from_wall - rear_to_pivot, 0, 6, 1600)) return;
  const double turn_ms = budget(clock, 1600);
  if (turn_ms < 150) return;
  chassis.turn_to_angle(heading, 6, 1, 80, turn_ms);
  chassis.drive_stop(brake);
  if (std::fabs(reduce_negative_180_to_180(chassis.get_absolute_heading() - heading)) > 1.5) return;
  if (!lift(clock, clearance_deg)) return;
  if (!drive(clock, approach - 5, heading, 8, 3000)) return;
  if (!drive(clock, 5, heading, 4, 1400)) return;
  if (!lift(clock, release_deg) || budget(clock, 300) < 300) return;
  Grab.set(false);
  wait(250, msec);
  if (lift(clock, clearance_deg)) drive(clock, -6, heading, 5, 1400);
}

// menu: Red Toggle+Pin
void red_toggle_pin_auton() {
  constexpr float rear_to_pivot = 8.5f;   // Measure on the robot.
  constexpr float pivot_to_pin = 8.0f;    // Forward reach at release height, claw retracted.
  constexpr float pivot_from_wall = 15;   // Turn before the neutral Goal in front of the wall.
  constexpr double clearance_deg = 59, release_deg = 46; // Trial DR4B bar angles.
  const float goal_inward = 23.57f;
  const float goal_right = 70.19f - 23.53f;
  const float dx = goal_inward - pivot_from_wall;
  const float heading = std::atan2(goal_right, dx) * 57.29578f;
  const float approach = std::hypot(dx, goal_right) - pivot_to_pin;

  timer clock;
  Rotate.set(false);
  Grab.set(true);
  wait(150, msec);
  if (!hit_toggle(clock, 900)) return;
  if (!hit_toggle(clock, 900)) return;

  // Rear contact re-establishes the distance datum. Subsequent travel is encoder-relative.
  if (!drive(clock, pivot_from_wall - rear_to_pivot, 0, 6, 1600)) return;
  const double turn_ms = budget(clock, 1600);
  if (turn_ms < 150) return;
  chassis.turn_to_angle(heading, 6, 1, 80, turn_ms);
  chassis.drive_stop(brake);
  if (std::fabs(reduce_negative_180_to_180(chassis.get_absolute_heading() - heading)) > 1.5) return;
  if (!lift(clock, clearance_deg)) return;
  if (!drive(clock, approach - 5, heading, 8, 3000)) return;
  if (!drive(clock, 5, heading, 4, 1400)) return;
  if (!lift(clock, release_deg) || budget(clock, 300) < 300) return;
  Grab.set(false);
  wait(250, msec);
  if (lift(clock, clearance_deg)) drive(clock, -6, heading, 5, 1400);
}

void L_left_AWP(){
  chassis.drive_distance(-10, 0);
  chassis.drive_stop(hold);
  chassis.drive_distance(-9, 0);
  chassis.drive_stop(hold);
  Grab.set(true);
  wait(.5,sec);
  chassis.turn_to_angle(90);
  chassis.drive_stop(hold);
  chassis.drive_distance(12, 90);
  chassis.drive_stop(hold);
  wait(1.3,sec);
  chassis.turn_to_angle(180);
  chassis.drive_stop(hold);
  chassis.drive_distance(6, 180);
  chassis.drive_stop(hold);
  wait(1.2,sec);
  chassis.drive_distance(-4, 180);
  chassis.drive_stop(hold);
  chassis.turn_to_angle(-90);
  chassis.drive_stop(hold);
  chassis.drive_distance(14, -90);
  chassis.drive_stop(hold);
  chassis.drive_distance(5, -90);
  chassis.drive_stop(hold);
}

void L_right_AWP(){
  chassis.drive_distance(-10, 0);
  chassis.drive_stop(hold);
  chassis.drive_distance(-9, 0);
  chassis.drive_stop(hold);
  Grab.set(true);
  wait(.5,sec);
  chassis.turn_to_angle(270);
  chassis.drive_stop(hold);
  chassis.drive_distance(12, 270);
  chassis.drive_stop(hold);
  wait(1.2,sec);
  chassis.turn_to_angle(90);
  chassis.drive_stop(hold);
  chassis.drive_distance(16, 90);
  chassis.drive_stop(hold);
  chassis.drive_distance(5, 90);
  chassis.drive_stop(hold);
}


// menu: hidden
void skills_auton(){
  Grab.set(false);
  Rotate.set(false);
  wait(.75,sec);
  //End Wall Stake
  chassis.drive_distance(6, 0);
  chassis.drive_stop(hold);
  chassis.turn_to_angle(270);
  chassis.drive_stop(hold);
  chassis.drive_distance(24, 270);
  chassis.drive_stop(hold);
  chassis.turn_to_angle(225);
  chassis.drive_stop(hold);
  chassis.drive_distance(9, 225);
  chassis.drive_stop(hold);
  chassis.drive_distance(-7, 225);//End Right Bottom Stake
  chassis.drive_stop(hold);
  chassis.turn_to_angle(90);//Turn North, to Right Top Stake
  chassis.drive_stop(hold);
  chassis.drive_distance(40, 90);//Approach Right Top Stake
  chassis.drive_stop(hold);
  chassis.drive_distance(10, 90);
  chassis.drive_stop(hold);
  chassis.turn_to_angle(140);//Turn to Corner
  chassis.drive_stop(hold);
  chassis.drive_distance(9, 140);
  chassis.drive_stop(hold);
  chassis.drive_distance(-9, 140);//End Right Top Stake; IS CONSISTENT, DO NOT CHANGE
  chassis.drive_stop(hold);
  chassis.turn_to_angle(0);//Turn to Left Top Stake
  chassis.drive_stop(hold);
  chassis.drive_distance(53, 0);//Removes ringsin the way
  chassis.drive_stop(hold);
  wait(1,msec);
  Rotate.set(true);
  chassis.drive_with_voltage(12, -12); // Retained from the old route: the next line immediately overrides this command, so it is not a sustained spin.
  chassis.drive_distance(-3, 0);
  chassis.drive_stop(hold);
  wait(1.7, sec);//spin to get rid of rings
  chassis.drive_with_voltage(0,0);
  Rotate.set(false);
  chassis.turn_to_angle(110); // Grab facing the mogo
  chassis.drive_stop(hold);
  chassis.drive_distance(-8, 110); // Back up to grab mogo
  chassis.drive_stop(hold);
  wait(1,msec);
  chassis.drive_distance(-1, 110);
  chassis.drive_stop(hold);
  wait(.5,msec); // The old code waits 0.5 milliseconds. If half a second was intended, verify on the robot before using sec.
  Grab.set(true);
  wait(.1,sec);
  chassis.turn_to_angle(265);//Adjusted angle to facing the corner
  chassis.drive_stop(hold);
  chassis.drive_distance(-18, 265);
  chassis.drive_stop(hold);
  Grab.set(false);
  chassis.drive_distance(10, 265);//End Left Top Stake
  chassis.drive_stop(hold);
  chassis.turn_to_angle(270);
  chassis.drive_stop(hold);
  chassis.drive_distance(35, 270);
  chassis.drive_stop(hold);
  wait(1, msec);//slow down when approaching Left Bottom Stake
  chassis.drive_distance(5, 270);//work on these
  chassis.drive_stop(hold);
  chassis.turn_to_angle(320);
  chassis.drive_stop(hold);
  chassis.drive_distance(16, 320);
  chassis.drive_stop(hold);
}


void red_AWP(){
 Rotate.set(false);
 /*
 double FieldLength = 153;
 double tileLength = FieldLength/6;
 double tileDiagonalLength = sqrt(2 * pow(tileLength,2.0));
 */
 chassis.drive_distance(-7.5, 0);
 chassis.drive_stop(hold);
 chassis.turn_to_angle(270);
 chassis.drive_stop(hold);
 //chassis.drive_distance(-1);
 wait(.7,sec);
 chassis.turn_to_angle(130);  
 chassis.drive_stop(hold);
 chassis.drive_distance(-24, 130);
 chassis.drive_stop(hold);
 chassis.drive_distance(-5, 130);
 chassis.drive_stop(hold);
 chassis.drive_distance(-3, 130);
 chassis.drive_stop(hold);
 Grab.set(true);
 wait(5,msec);
 chassis.drive_distance(-9, 130);
 chassis.drive_stop(hold);
 chassis.turn_to_angle(0);
 chassis.drive_stop(hold);
 chassis.drive_distance(26, 0);
 chassis.drive_stop(hold);
 wait(5,msec);
 chassis.turn_to_angle(65);
 chassis.drive_stop(hold);
 Rotate.set(true);
 chassis.drive_distance(30, 65);
 chassis.drive_stop(hold);
 chassis.drive_with_voltage(12, -12);
 wait(1.2, sec);
 chassis.drive_with_voltage(0,0);
 chassis.turn_to_angle(215);
 chassis.drive_stop(hold);
 Rotate.set(false);
 chassis.drive_distance(36, 215);
 chassis.drive_stop(hold);
 chassis.drive_distance(14, 215);
 chassis.drive_stop(hold);
 }
