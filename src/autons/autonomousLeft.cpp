#include "../motors.h"
#include "autonomous.h"
#include "pros/rtos.hpp"

// forward is claw side

void autonomousLeft() {

  // starting pose
  chassis.setPose(-65, -12, 90);

  // move to goal
  chassis.turnToPoint(-48, -24, 500, {.forwards = true, .maxSpeed = 127}, false);
  chassis.moveToPoint(-48, -24, 1000, {.forwards = true, .maxSpeed = 127}, false);

  // score
  // lower lift
  lift::setHeight(0);
  // open claw
  clawPiston.set_value(true);

  // spin the toggle one full turn before anything else
  toggleMotor.tare_position();
  toggleMotor.move_absolute(1440, 200);
  pros::delay(3000);

  // back out
  chassis.turnToPoint(-65, -12, 500, {.forwards = true, .maxSpeed = 127}, false);
  chassis.moveToPoint(-65, -12, 1000, {.forwards = true, .maxSpeed = 127}, false);

  // move to pin
  chassis.turnToPoint(-36, -12, 500, {.forwards = true, .maxSpeed = 127}, false);
  chassis.moveToPoint(-36, -12, 1000, {.forwards = true, .maxSpeed = 127}, false);

  // move to pin
  chassis.turnToPoint(-27.2, -21.4, 500, {.forwards = true, .maxSpeed = 127}, false);
  chassis.moveToPoint(-27.2, -21.4, 1000, {.forwards = true, .maxSpeed = 127}, false);

  // grab pin

  // move to goal
  chassis.turnToPoint(-48, -24, 500, {.forwards = true, .maxSpeed = 127}, false);
  chassis.moveToPoint(-48, -24, 1000, {.forwards = true, .maxSpeed = 127}, false);

  // score
}
