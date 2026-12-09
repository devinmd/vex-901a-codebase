#include "../motors.h"
#include "autonomous.h"
#include "pros/rtos.hpp"

void autonomousSkills() {

  const double RAISE_PIN_HEIGHT = 14;

  // start
  chassis.setPose(-63, -12, 90);

  // flip toggle
  toggleMotor.tare_position();
  toggleMotor.move_absolute(1440, 200);
  pros::delay(3000);

  // move to goal
  chassis.turnToPoint(-48, -24, 500, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0}, false);
  chassis.moveToPoint(-48, -24, 1000, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0}, false);

  // raise lift
  lift::setHeight(RAISE_PIN_HEIGHT);

  // score
  // lower lift
  lift::setHeight(0);

  // open claw
  clawPiston.set_value(true);

  // back away
  chassis.turnToPoint(-63, -12, 500, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0}, false);
  chassis.moveToPoint(-63, -12, 1000, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0}, false);

  // drive to matchloader
  chassis.turnToPoint(-56, -60, 500, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0}, false);
  chassis.moveToPoint(-56, -60, 1000, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0}, false);

  // cycle matchloader
  int cycles = 3;
  int height = 10;
  for (int i = 0; i < cycles; i++) {
    // drive into matchloader
    chassis.turnToPoint(-65, -60, 500, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0}, false);
    chassis.moveToPoint(-65, -60, 1000, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0}, false);

    // grab cup+pin
    // close claw
    clawPiston.set_value(false);
    // raise lift slightly
    lift::setHeight(5);

    // back away from matchloader
    chassis.turnToPoint(-56, -60, 500, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0}, false);
    chassis.moveToPoint(-56, -60, 1000, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0}, false);

    // raise lift
    lift::setHeight(i * height);

    // drive to goal
    chassis.turnToPoint(-48, -24, 500, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0}, false);
    chassis.moveToPoint(-48, -24, 1000, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0}, false);

    // lower lift
    lift::setHeight(lift::getHeight() - 10);
    // open claw
    clawPiston.set_value(true);
  }
}