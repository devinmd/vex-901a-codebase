#include "../motors.h"
#include "autonomous.h"
#include "pros/rtos.hpp"

// forward is claw side

void autonomousLeft() {


  // PRE LOAD PIN
  const double RAISE_PIN_HEIGHT = 12;
  const double LOWER_PIN_HEIGHT = 0;

  // STANDING CUP + PIN
  const double PICKUP_CUPPIN_HEIGHT = 0;
  const double RAISE_CUPPIN_HEIGHT = 20;
  const double LOWER_CUPPIN_HEIGHT = 24;

  // start on right side of the toggle
  // chassis.setPose(-64, -14, 90);

  chassis.setPose(-66, -12, 90);
  chassis.moveToPoint(-65, -12, 500, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0}, false);

  // spin the toggle one full turn before anything else
  toggleMotor.tare_position();
  toggleMotor.move_absolute(1800, 200);
  pros::delay(1500);

  lift::setHeight(RAISE_PIN_HEIGHT);

  // starting pose

  // move to goal
  // chassis.turnToPoint(-48, -24, 500, {.forwards = true, .maxSpeed = 127}, false);
  chassis.moveToPoint(-48, -24, 1000, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0}, false);

  // score
  // lower lift
  lift::setHeight(0);
  pros::delay(500);
  // open claw
  clawPiston.set_value(true);

  pros::delay(1000);

  chassis.moveToPoint(-60,-12, 3000, {.forwards = false, .maxSpeed = 90, .minSpeed = 0, .earlyExitRange = 0}, false);
  chassis.turnToPoint(-36,-12,1000, {.forwards = true, .maxSpeed = 90, .minSpeed = 0, .earlyExitRange = 0}, false);
  chassis.moveToPoint(-36,-12, 3000, {.forwards = true, .maxSpeed = 90, .minSpeed = 0, .earlyExitRange = 0}, false);

  int undershootx = 6;
  int undershooty = 4;
  chassis.turnToPoint(-24,-24,500, {.forwards = true, .maxSpeed = 90, .minSpeed = 0, .earlyExitRange = 0}, false);
  chassis.moveToPoint(-24-undershootx,-24+undershooty,1000, {.forwards = true, .maxSpeed = 90, .minSpeed = 0, .earlyExitRange = 0}, false);

  clawPiston.set_value(false);
  pros::delay(500);
  lift::setHeight(15);
  pros::delay(500);


  chassis.turnToPoint(-48,-24,500, {.forwards = true, .maxSpeed = 90, .minSpeed = 0, .earlyExitRange = 0}, false);
  chassis.moveToPoint(-48,-24,1000, {.forwards = true, .maxSpeed = 90, .minSpeed = 0, .earlyExitRange = 0}, false);

  lift::setHeight(8);
  pros::delay(500);
  clawPiston.set_value(true);

  chassis.moveToPoint(-30,-16,1000, {.forwards = false, .maxSpeed = 90, .minSpeed = 0, .earlyExitRange = 0}, false);

  chassis.turnToPoint(-54,-54,500, {.forwards = true, .maxSpeed = 90, .minSpeed = 0, .earlyExitRange = 0}, false);
  chassis.moveToPoint(-54,-54,1000, {.forwards = true, .maxSpeed = 90, .minSpeed = 0, .earlyExitRange = 0}, false);
  chassis.turnToPoint(-70,-64,500, {.forwards = true, .maxSpeed = 90, .minSpeed = 0, .earlyExitRange = 0}, false);



  // back out
  // chassis.turnToPoint(-65, -12, 500, {.forwards = true, .maxSpeed = 127}, false);
  // chassis.moveToPoint(-65, -12, 1000, {.forwards = true, .maxSpeed = 127}, false);

  // move to pin
  // chassis.turnToPoint(-36, -12, 500, {.forwards = true, .maxSpeed = 127}, false);
  // chassis.moveToPoint(-36, -12, 1000, {.forwards = true, .maxSpeed = 127}, false);

  // move to pin
  // chassis.turnToPoint(-27.2, -21.4, 500, {.forwards = true, .maxSpeed = 127}, false);
  // chassis.moveToPoint(-27.2, -21.4, 1000, {.forwards = true, .maxSpeed = 127}, false);

  // grab pin

  // move to goal
  // chassis.turnToPoint(-48, -24, 500, {.forwards = true, .maxSpeed = 127}, false);
  // chassis.moveToPoint(-48, -24, 1000, {.forwards = true, .maxSpeed = 127}, false);

  // score
}
