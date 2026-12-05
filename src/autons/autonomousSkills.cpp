#include "../motors.h"
#include "autonomous.h"
#include "pros/rtos.hpp"

void autonomousSkills() {

  const double RAISE_PIN_HEIGHT = 16;
  const int CLAW_TIME_MS = 250; // time for the claw piston to open or close

  // start, holding the preload
  clawPiston.set_value(false);
  chassis.setPose(-59.69, -12.06, 131.89);

  chassis.moveToPose(-49.6, -20.12, 147.33, 3000, {.maxSpeed = 110});
  chassis.waitUntilDone();

  // raise lift, and wait until it's up before letting go
  lift::setHeight(RAISE_PIN_HEIGHT, 2000, false);

  // score: open claw
  clawPiston.set_value(true);
  pros::delay(CLAW_TIME_MS);

  // flip toggle
  // toggleMotor.tare_position();
  // toggleMotor.move_absolute(1440, 200);
  // pros::delay(3000);

  // back away, lowering the lift on the way
  lift::setHeight(0);
  chassis.turnToPoint(-63, -12, 1000, {.forwards = true, .maxSpeed = 127}, false);
  chassis.moveToPoint(-63, -12, 1500, {.forwards = true, .maxSpeed = 127}, false);

  // drive to matchloader
  chassis.turnToPoint(-56, -60, 1000, {.forwards = true, .maxSpeed = 127}, false);
  chassis.moveToPoint(-56, -60, 3000, {.forwards = true, .maxSpeed = 127}, false);

  // cycle matchloader
  int cycles = 3;
  int height = 10;
  for (int i = 0; i < cycles; i++) {
    // drive into matchloader (claw open, lift at the bottom)
    lift::setHeight(0);
    chassis.turnToPoint(-65, -60, 1000, {.forwards = true, .maxSpeed = 127}, false);
    chassis.moveToPoint(-65, -60, 1000, {.forwards = true, .maxSpeed = 127}, false);

    // grab cup+pin
    clawPiston.set_value(false);
    pros::delay(CLAW_TIME_MS);
    // raise lift slightly
    lift::setHeight(5, 1000, false);

    // back away from matchloader
    chassis.turnToPoint(-56, -60, 1000, {.forwards = true, .maxSpeed = 127}, false);
    chassis.moveToPoint(-56, -60, 1000, {.forwards = true, .maxSpeed = 127}, false);

    // raise lift (higher each cycle; starts at `height`, not 0)
    lift::setHeight((i + 1) * height);

    // drive to goal while the lift rises
    chassis.turnToPoint(-48, -24, 1000, {.forwards = true, .maxSpeed = 127}, false);
    chassis.moveToPoint(-48, -24, 2500, {.forwards = true, .maxSpeed = 127}, false);
    lift::waitUntilDone();

    // lower lift onto the goal, then open claw
    lift::setHeight(lift::getHeight() - 10, 1500, false);
    clawPiston.set_value(true);
    pros::delay(CLAW_TIME_MS);

    // go back toward the matchloader for the next one
    chassis.turnToPoint(-56, -60, 1000, {.forwards = true, .maxSpeed = 127}, false);
    chassis.moveToPoint(-56, -60, 2500, {.forwards = true, .maxSpeed = 127}, false);
  }
}
