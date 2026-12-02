#include "../motors.h"
#include "autonomous.h"
#include "pros/rtos.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>

/*

Drivetrain test, for finding which side (or which motor) has extra friction
or a bad motor. PUT THE ROBOT UP ON A STAND SO THE WHEELS SPIN FREELY

for each side:
  1. full power for 2 sec, records each motor's speed and current
  2. cuts power and times how long the side coasts before stopping
     (longer coast = less friction, a side that stops fast is dragging)
then each motor runs alone at full power (its partner on the same side just
coasts along) to check if one motor is weaker than the others

reading the results (brain lines 3-7, full table in the PROS terminal):
  - higher current at full power = that motor/side is working harder = more friction
  - shorter coast time = more friction on that side
  - solo: a motor with lower rpm or higher current than the rest is weak, or
    something it drives is binding
  - hot motors (printed in the terminal) are also a sign of friction or a bad motor

press B to stop early

*/

// main.cpp's screen task skips lines 3-4 (PID gains) while this is true
extern bool test_results_showing;

namespace {

const int FULL_VOLTAGE_MV = 12000;
const int SAMPLE_MS = 10;
const int SIDE_SPIN_MS = 2000; // how long each side runs at full power
const int SOLO_SPIN_MS = 1500; // how long each motor runs alone
const int MEASURE_AFTER_MS = 800; // ignore the speed up at the start, average after this
const double STOPPED_RPM = 10;    // slower than this counts as stopped
const int COAST_MAX_MS = 6000;    // give up timing the coast after this
const int START_DELAY_MS = 3000;  // time to step back before it starts

bool aborted = false;

bool abort_pressed() {
  if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_B)) {
    aborted = true;
  }
  return aborted;
}

void stop_all() {
  left_mg.move_voltage(0);
  right_mg.move_voltage(0);
}

// average speed of a motor group (rpm)
double group_rpm(const pros::MotorGroup &mg) {
  double total = 0;
  for (int i = 0; i < mg.size(); i++) {
    total += std::abs(mg.get_actual_velocity(i));
  }
  return total / mg.size();
}

// waits until the group stops spinning, returns how long it took in seconds
double time_coast(const pros::MotorGroup &mg) {
  const std::uint32_t start = pros::millis();
  while (group_rpm(mg) > STOPPED_RPM && pros::millis() - start < COAST_MAX_MS) {
    if (abort_pressed()) {
      break;
    }
    pros::delay(SAMPLE_MS);
  }
  return (pros::millis() - start) / 1000.0;
}

struct MotorResult {
  int port = 0;
  double side_current_a = 0; // amps while the whole side runs
  double solo_rpm = 0;       // speed running alone
  double solo_current_a = 0; // amps running alone
  double temperature_c = 0;  // after the test
};

struct SideResult {
  const char *name;
  pros::MotorGroup *mg;
  double rpm = 0;
  double coast_s = 0;
  MotorResult motors[2];
};

// runs the whole side at full power, then times the coast
void test_side(SideResult &side) {
  pros::MotorGroup &mg = *side.mg;
  pros::lcd::print(5, "testing %s side...", side.name);

  double rpm_total = 0;
  double current_total[2] = {0, 0};
  int samples = 0;

  mg.move_voltage(FULL_VOLTAGE_MV);
  for (int t = 0; t < SIDE_SPIN_MS && !abort_pressed(); t += SAMPLE_MS) {
    if (t >= MEASURE_AFTER_MS) {
      rpm_total += group_rpm(mg);
      for (int i = 0; i < mg.size() && i < 2; i++) {
        current_total[i] += mg.get_current_draw(i) / 1000.0;
      }
      samples++;
    }
    pros::delay(SAMPLE_MS);
  }

  mg.move_voltage(0); // coast brake mode lets it spin down on its own
  side.coast_s = time_coast(mg);

  if (samples > 0) {
    side.rpm = rpm_total / samples;
    for (int i = 0; i < mg.size() && i < 2; i++) {
      side.motors[i].side_current_a = current_total[i] / samples;
    }
  }
}

// runs one motor alone at full power, its partner on the same side coasts
void test_solo(SideResult &side, int index) {
  pros::MotorGroup &mg = *side.mg;
  MotorResult &result = side.motors[index];
  result.port = mg.get_port(index);

  pros::lcd::print(5, "testing motor %d alone...", std::abs(result.port));

  pros::Motor motor(result.port); // signed port keeps the same direction as the group

  double rpm_total = 0;
  double current_total = 0;
  int samples = 0;

  motor.move_voltage(FULL_VOLTAGE_MV);
  for (int t = 0; t < SOLO_SPIN_MS && !abort_pressed(); t += SAMPLE_MS) {
    if (t >= MEASURE_AFTER_MS) {
      rpm_total += std::abs(motor.get_actual_velocity());
      current_total += motor.get_current_draw() / 1000.0;
      samples++;
    }
    pros::delay(SAMPLE_MS);
  }
  motor.move_voltage(0);
  time_coast(mg);

  if (samples > 0) {
    result.solo_rpm = rpm_total / samples;
    result.solo_current_a = current_total / samples;
  }
}

} // namespace

void testDrivetrain() {
  aborted = false;
  test_results_showing = true;
  for (int line = 3; line <= 7; line++) {
    pros::lcd::clear_line(line);
  }

  // wait so the driver can step back, B cancels
  // timed with the clock and only redrawn a few times a second, printing to the
  // brain screen is slow so redrawing every loop made the countdown drag on
  pros::lcd::print(3, "DRIVETRAIN TEST - WHEELS OFF GROUND");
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

  // coast so the spin down can be timed, put it back after
  const pros::MotorBrake left_brake = left_mg.get_brake_mode(0);
  const pros::MotorBrake right_brake = right_mg.get_brake_mode(0);
  left_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
  right_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);

  SideResult sides[2] = {{"LEFT", &left_mg}, {"RIGHT", &right_mg}};

  for (SideResult &side : sides) {
    if (!aborted) {
      test_side(side);
    }
  }
  for (SideResult &side : sides) {
    for (int i = 0; i < side.mg->size() && i < 2 && !aborted; i++) {
      test_solo(side, i);
    }
  }

  stop_all();
  left_mg.set_brake_mode_all(left_brake);
  right_mg.set_brake_mode_all(right_brake);

  for (SideResult &side : sides) {
    for (int i = 0; i < side.mg->size() && i < 2; i++) {
      side.motors[i].port = side.mg->get_port(i);
      side.motors[i].temperature_c = side.mg->get_temperature(i);
    }
  }

  // brain screen
  pros::lcd::print(3, "%sCoast L %.2fs  R %.2fs", aborted ? "(STOPPED) " : "", sides[0].coast_s,
                   sides[1].coast_s);
  int line = 4;
  for (SideResult &side : sides) {
    for (int i = 0; i < 2; i++) {
      const MotorResult &m = side.motors[i];
      pros::lcd::print(line++, "%c%d side %.2fA | solo %.0frpm %.2fA", side.name[0], std::abs(m.port),
                       m.side_current_a, m.solo_rpm, m.solo_current_a);
    }
  }

  // PROS terminal
  printf("\nDRIVETRAIN TEST%s\n", aborted ? " (stopped early)" : "");
  for (SideResult &side : sides) {
    printf("%s side: %.0f rpm at full power, coasted %.2f s\n", side.name, side.rpm, side.coast_s);
    for (int i = 0; i < 2; i++) {
      const MotorResult &m = side.motors[i];
      printf("  motor %d: side test %.2f A | solo %.0f rpm %.2f A | %.0f C\n", std::abs(m.port), m.side_current_a,
             m.solo_rpm, m.solo_current_a, m.temperature_c);
    }
  }
}
