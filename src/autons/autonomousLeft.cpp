#include "../motors.h"
#include "autonomous.h"
#include "pros/rtos.hpp"

// forward is claw side

void autonomousLeft() {

  // start on right side of the toggle
  // chassis.setPose(-64, -14, 90);

  chassis.setPose(-12, -66, 90);

  // spin the toggle one full turn before anything else
  toggleMotor.tare_position();
  toggleMotor.move_absolute(1440, 200); // degrees, rpm (green max is 200)
  pros::delay(3000);

  lift::setHeight(14);

  // turn to goal
  chassis.turnToPoint(-24, -48, 500, {.forwards = true, .maxSpeed = 127}, false);
  // move to goal
  chassis.moveToPoint(-24, -48, 1000, {.forwards = true, .maxSpeed = 127}, false);

  // score

  lift::setHeight(0);

  // back out of goal
  chassis.turnToPoint(-14, -63, 500, {.forwards = false, .maxSpeed = 127}, false);
  chassis.moveToPoint(-14, -63, 1000, {.forwards = false, .maxSpeed = 127}, false);

  // move toward pin
  chassis.turnToPoint(-14, -36, 500, {.forwards = true, .maxSpeed = 127}, false);
  chassis.moveToPoint(-14, -36, 1000, {.forwards = true, .maxSpeed = 127}, false);

  // move into pin
  chassis.turnToPoint(-20, -29, 500, {.forwards = true, .maxSpeed = 127}, false);
  chassis.moveToPoint(-20, -29, 1000, {.forwards = true, .maxSpeed = 127}, false);

  // grab pin

  // move to goal
  chassis.turnToPoint(-24, -48, 500, {.forwards = true, .maxSpeed = 127}, false);
  chassis.moveToPoint(-24, -48, 1000, {.forwards = true, .maxSpeed = 127}, false);

  // score
}
