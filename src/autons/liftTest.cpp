#include "../motors.h"
#include "autonomous.h"
#include "pros/rtos.hpp"
#include <cmath>
#include <cstdio>

/*

Lift test, for finding out why the lift struggles. START WITH THE LIFT AT THE BOTTOM
(where it was when the program started, that's its 0)

the lift always carries its own weight, so there's no "no load" test like the
drivetrain. instead it compares going up against going down at the same speed:
  - going up the motors fight gravity + friction
  - going down gravity helps, so the motors only deal with friction
so if going DOWN still takes a lot of current, the lift has a lot of friction.
if only going UP is hard, it's mostly the weight (or the gear ratio)

1. both motors raise the lift at a set speed, then lower it at the same speed
2. each motor raises the lift alone at full power (the other one coasts)
   a motor that's much slower or can't lift it alone is weak, and a motor that
   draws much more current than the other in step 1 is doing more of the work

V5 motors are limited to 2.5 A, a motor sitting near 2.5 A is maxed out

the lift only goes between 0 and LIFT_TEST_TOP_DEG, then lowers back to 0
results show on brain lines 3-7 and the full table in the PROS terminal
press B to stop early (it still lowers back to 0)

*/

// main.cpp's screen task skips lines 3-4 (PID gains) while this is true
extern bool test_results_showing;

namespace {

const int TEST_RPM = 100;            // speed for the up/down comparison (green max is 200)
const double LIFT_TEST_TOP_DEG = 600; // highest the test raises the lift, keep this below the lift's real top
const double MEASURE_FROM_DEG = 150;  // start measuring here, so speeding up from 0 isn't counted
const int MOVE_TIMEOUT_MS = 4000;     // give up on a move after this
const int SAMPLE_MS = 10;
const int FULL_VOLTAGE_MV = 12000;
const int START_DELAY_MS = 3000;

bool aborted = false;

bool abort_pressed() {
  if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_B)) {
    aborted = true;
  }
  return aborted;
}

double lift_deg() { return lift_motors.get_position(); }

// averages of one motor over a measured stretch
struct Reading {
  double rpm = 0;
  double current_a = 0;
  double torque_nm = 0;
};

struct Averager {
  double rpm[2] = {0, 0};
  double current[2] = {0, 0};
  double torque[2] = {0, 0};
  int samples = 0;

  void sample() {
    for (int i = 0; i < 2; i++) {
      rpm[i] += std::abs(lift_motors.get_actual_velocity(i));
      current[i] += lift_motors.get_current_draw(i) / 1000.0;
      torque[i] += lift_motors.get_torque(i);
    }
    samples++;
  }

  Reading result(int i) const {
    Reading r;
    if (samples > 0) {
      r.rpm = rpm[i] / samples;
      r.current_a = current[i] / samples;
      r.torque_nm = torque[i] / samples;
    }
    return r;
  }
};

// lowers back to 0 with the motor's position control, so it stops at 0
void return_to_bottom() {
  lift_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
  lift_motors.move_absolute(0, TEST_RPM);
  const std::uint32_t start = pros::millis();
  while (lift_deg() > 5 && pros::millis() - start < MOVE_TIMEOUT_MS) {
    pros::delay(SAMPLE_MS);
  }
}

// raises at TEST_RPM to the top, measuring on the way
Averager test_up() {
  Averager avg;
  lift_motors.move_velocity(TEST_RPM);
  const std::uint32_t start = pros::millis();
  while (lift_deg() < LIFT_TEST_TOP_DEG && pros::millis() - start < MOVE_TIMEOUT_MS && !abort_pressed()) {
    if (lift_deg() > MEASURE_FROM_DEG) {
      avg.sample();
    }
    pros::delay(SAMPLE_MS);
  }
  lift_motors.move_velocity(0); // stop and hold
  return avg;
}

// lowers at TEST_RPM from the top, measuring on the way
Averager test_down() {
  Averager avg;
  lift_motors.move_velocity(-TEST_RPM);
  const std::uint32_t start = pros::millis();
  while (lift_deg() > MEASURE_FROM_DEG && pros::millis() - start < MOVE_TIMEOUT_MS && !abort_pressed()) {
    // skip the first bit while it speeds up
    if (lift_deg() < LIFT_TEST_TOP_DEG - (MEASURE_FROM_DEG)) {
      avg.sample();
    }
    pros::delay(SAMPLE_MS);
  }
  lift_motors.move_velocity(0);
  return avg;
}

// one motor raises the lift alone at full power, the other coasts along
Reading test_solo(int index) {
  const int other = 1 - index;
  pros::Motor motor(lift_motors.get_port(index));
  pros::Motor partner(lift_motors.get_port(other));
  partner.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  partner.move_voltage(0);

  double rpm = 0;
  double current = 0;
  double torque = 0;
  int samples = 0;

  motor.move_voltage(FULL_VOLTAGE_MV);
  const std::uint32_t start = pros::millis();
  while (lift_deg() < LIFT_TEST_TOP_DEG && pros::millis() - start < MOVE_TIMEOUT_MS && !abort_pressed()) {
    if (lift_deg() > MEASURE_FROM_DEG) {
      rpm += std::abs(motor.get_actual_velocity());
      current += motor.get_current_draw() / 1000.0;
      torque += motor.get_torque();
      samples++;
    }
    pros::delay(SAMPLE_MS);
  }
  motor.move_velocity(0); // this motor holds it until both are back on HOLD

  Reading r;
  if (samples > 0) {
    r.rpm = rpm / samples;
    r.current_a = current / samples;
    r.torque_nm = torque / samples;
  }
  return r;
}

} // namespace

void testLift() {
  aborted = false;
  test_results_showing = true;
  for (int line = 3; line <= 7; line++) {
    pros::lcd::clear_line(line);
  }

  // timed with the clock and only redrawn a few times a second, printing to the
  // brain screen is slow so redrawing every loop made the countdown drag on
  pros::lcd::print(3, "LIFT TEST - lift must be at the bottom");
  const std::uint32_t countdown_start = pros::millis();
  std::uint32_t last_draw = 0;
  while (pros::millis() - countdown_start < START_DELAY_MS && !abort_pressed()) {
    const std::uint32_t elapsed = pros::millis() - countdown_start;
    if (last_draw == 0 || elapsed - last_draw >= 250) {
      pros::lcd::print(4, "starting in %.1f s (B to cancel)", (START_DELAY_MS - elapsed) / 1000.0);
      last_draw = elapsed == 0 ? 1 : elapsed;
    }
    pros::delay(SAMPLE_MS);
  }
  pros::lcd::print(4, aborted ? "cancelled" : "running... (B to stop)");

  Averager up, down;
  Reading solo[2];

  if (!aborted) {
    pros::lcd::print(5, "raising at %d rpm...", TEST_RPM);
    up = test_up();
    pros::delay(300);
  }
  if (!aborted) {
    pros::lcd::print(5, "lowering at %d rpm...", TEST_RPM);
    down = test_down();
    return_to_bottom();
    pros::delay(300);
  }
  for (int i = 0; i < 2 && !aborted; i++) {
    pros::lcd::print(5, "motor %d lifting alone...", std::abs(lift_motors.get_port(i)));
    solo[i] = test_solo(i);
    return_to_bottom(); // puts both motors back on HOLD and lowers to 0
    pros::delay(300);
  }

  return_to_bottom();

  const int port[2] = {std::abs(lift_motors.get_port(0)), std::abs(lift_motors.get_port(1))};
  const double temp[2] = {lift_motors.get_temperature(0), lift_motors.get_temperature(1)};
  const Reading up_r[2] = {up.result(0), up.result(1)};
  const Reading down_r[2] = {down.result(0), down.result(1)};

  // brain screen
  pros::lcd::print(3, "%sUP   %.0frpm  M%d %.2fA  M%d %.2fA", aborted ? "(STOPPED) " : "", up_r[0].rpm, port[0],
                   up_r[0].current_a, port[1], up_r[1].current_a);
  pros::lcd::print(4, "DOWN %.0frpm  M%d %.2fA  M%d %.2fA", down_r[0].rpm, port[0], down_r[0].current_a, port[1],
                   down_r[1].current_a);
  pros::lcd::print(5, "ALONE M%d %.0frpm %.2fA", port[0], solo[0].rpm, solo[0].current_a);
  pros::lcd::print(6, "ALONE M%d %.0frpm %.2fA", port[1], solo[1].rpm, solo[1].current_a);
  pros::lcd::print(7, "temp M%d %.0fC  M%d %.0fC  (2.5A = maxed)", port[0], temp[0], port[1], temp[1]);

  // PROS terminal
  printf("\nLIFT TEST%s (target %d rpm)\n", aborted ? " (stopped early)" : "", TEST_RPM);
  for (int i = 0; i < 2; i++) {
    printf("motor %d: up %.0f rpm %.2f A %.2f Nm | down %.0f rpm %.2f A %.2f Nm | alone %.0f rpm %.2f A %.2f Nm | %.0f C\n",
           port[i], up_r[i].rpm, up_r[i].current_a, up_r[i].torque_nm, down_r[i].rpm, down_r[i].current_a,
           down_r[i].torque_nm, solo[i].rpm, solo[i].current_a, solo[i].torque_nm, temp[i]);
  }
}
