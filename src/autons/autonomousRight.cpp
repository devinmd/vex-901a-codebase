#include "../motors.h"
#include "autonomous.h"
#include "pros/rtos.hpp"

// forward is claw side

void autonomousRight() {

  // PRE LOAD PIN
  const double RAISE_PIN_HEIGHT = 12;
  const double LOWER_PIN_HEIGHT = 0;

  // STANDING CUP + PIN
  const double PICKUP_CUPPIN_HEIGHT = 0;
  const double RAISE_CUPPIN_HEIGHT = 20;
  const double LOWER_CUPPIN_HEIGHT = 24;

  // start on right side of the toggle
  // chassis.setPose(-64, -14, 90);

  chassis.setPose(-12, -66, 0);
  chassis.moveToPoint(-12, -65, 500, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0}, false);

  // spin the toggle one full turn before anything else
  toggleMotor.tare_position();
  toggleMotor.move_absolute(1800, 200);
  pros::delay(1500);

  lift::setHeight(RAISE_PIN_HEIGHT);

  // turn to goal
  // chassis.turnToPoint(-24, -48, 500, {.forwards = true, .maxSpeed = 90}, false);
  // move to goal
  chassis.moveToPoint(-24, -48, 1000, {.forwards = true, .maxSpeed = 90, .minSpeed = 0, .earlyExitRange = 0}, false);

  // score
  // lower lift
  lift::setHeight(LOWER_PIN_HEIGHT);

  pros::delay(500);
  // open claw
  clawPiston.set_value(true);
  pros::delay(1000);

  // back out of goal
  chassis.turnToPoint(-14, -63, 500, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0}, false);
  chassis.moveToPoint(-14, -63, 1000, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0}, false);
}