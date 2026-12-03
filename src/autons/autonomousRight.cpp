#include "../motors.h"
#include "autonomous.h"
#include "pros/rtos.hpp"

// forward is claw side

void autonomousRight() {

  // PRE LOAD PIN
  const double RAISE_PIN_HEIGHT = 14;
  const double LOWER_PIN_HEIGHT = 2;

  // STANDING CUP + PIN
  const double PICKUP_CUPPIN_HEIGHT = 0;
  const double RAISE_CUPPIN_HEIGHT = 20;
  const double LOWER_CUPPIN_HEIGHT = 24;

  // start on right side of the toggle
  // chassis.setPose(-64, -14, 90);

  chassis.setPose(-12, -66, 90);

  // spin the toggle one full turn before anything else
  toggleMotor.tare_position();
  toggleMotor.move_absolute(1440, 200);
  pros::delay(3000);

  lift::setHeight(RAISE_PIN_HEIGHT);

  // turn to goal
  chassis.turnToPoint(-24, -48, 500, {.forwards = true, .maxSpeed = 127}, false);
  // move to goal
  chassis.moveToPoint(-24, -48, 1000, {.forwards = true, .maxSpeed = 127}, false);

  // score
  // lower lift
  lift::setHeight(LOWER_PIN_HEIGHT);
  // open claw
  clawPiston.set_value(true);

  // back out of goal
  chassis.turnToPoint(-14, -63, 500, {.forwards = false, .maxSpeed = 127}, false);
  chassis.moveToPoint(-14, -63, 1000, {.forwards = false, .maxSpeed = 127}, false);

  lift::setHeight(PICKUP_CUPPIN_HEIGHT);

  // move toward pin
  chassis.turnToPoint(-14, -36, 500, {.forwards = true, .maxSpeed = 127}, false);
  chassis.moveToPoint(-14, -36, 1000, {.forwards = true, .maxSpeed = 127}, false);

  // move into pin
  chassis.turnToPoint(-20, -29, 500, {.forwards = true, .maxSpeed = 127}, false);
  chassis.moveToPoint(-20, -29, 1000, {.forwards = true, .maxSpeed = 127}, false);

  // grab pin
  // auto claw HERE
  clawPiston.set_value(false);
  lift::setHeight(RAISE_CUPPIN_HEIGHT);

  // move to goal
  chassis.turnToPoint(-24, -48, 500, {.forwards = true, .maxSpeed = 127}, false);
  chassis.moveToPoint(-24, -48, 1000, {.forwards = true, .maxSpeed = 127}, false);

  // score
  // lower lift
  lift::setHeight(LOWER_CUPPIN_HEIGHT);
  // open claw
  clawPiston.set_value(true);
}
