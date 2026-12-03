
//
#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "pros/adi.hpp"
#include "pros/misc.h"
#include "pros/motor_group.hpp"
#include "pros/motors.h"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"
#include "pros/rtos.hpp"
#include "pros/screen.hpp"
#include <algorithm>
#include <cmath>
#include <cerrno>

//
#include "./autons/autonomous.h"
#include "lift.h"
#include "motors.h"

// claw auto close state, here so the brain screen can show it
bool claw_auto_close_armed = true; // the lift starts at the bottom, so it's ready for the first grab
bool rearm_when_clear = false;     // driver opened the claw, re-arm once the object is gone

// drivetrain/lift test results use brain lines 3-7, so the PID gains stop printing while they show
bool test_results_showing = false;

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
// select autonomous here
void autonomous() {
  autonomousLeft();
  // autonomousSkills();
  // autonomousMain();
  // tuneAngularPID();
  // tuneLateralPID();
  // autoTuneAngularPID(); // tune angular first
  // autoTuneLateralPID();
}

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
  pros::lcd::initialize();
  chassis.calibrate();

  // brake the drive when there's no power, instead of coasting, so both sides
  // stop at the same time (coasting let one side roll further and turn the robot)
  left_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
  right_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);

  lift::initialize(); // the lift must start at the bottom

  // tonguePiston.set_value(true);    // lifts tongue
  // conveyorPiston.set_value(false); // raise conveyor

  // brain screen, always on (lines 5-7 are left for the PID tuner)
  pros::Task screen_task([]() {
    while (true) {
      // print odometry pose
      const lemlib::Pose pose = chassis.getPose();
      pros::lcd::print(0, "X %.2f  Y %.2f  Theta %.2f", pose.x, pose.y, pose.theta);
      pros::lcd::print(1, "Lift: %.1f deg  %.2f in", lift_motors.get_position(), lift::getHeight());
      const std::int32_t claw_distance_mm = claw_distance_sensor.get();
      const char *auto_close_state = claw_auto_close_armed ? "ARMED" : rearm_when_clear ? "waiting for clear"
                                                                                        : "off";
      pros::lcd::print(2, "Claw distance: %d mm  %s", claw_distance_mm, auto_close_state);

      // the gains the chassis is using, these update after running the tuner
      if (!test_results_showing) {
        pros::lcd::print(3, "Angular kP %.3f kD %.3f", angular_controller.kP, angular_controller.kD);
        pros::lcd::print(4, "Lateral kP %.3f kD %.3f", lateral_controller.kP, lateral_controller.kD);
      }

      pros::delay(50);
    }
  });
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {}

/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */

// forward is the tongue side

// drive
const double TURN_MULTIPLIER = 0.95;
const double LEFT_DRIVE_SCALE = 1.0;  // the left side runs a bit faster than the right, lower this if it still drifts right, raise it (max 1.0) if it drifts left
const double RIGHT_DRIVE_SCALE = 1.0; // use this one instead if the right side ends up being the faster one

// heading hold: when driving without steering, the IMU keeps the robot pointed
// the same way, so it drives straight even though the right side has more friction
const bool HEADING_HOLD_ENABLED = true;
const double HEADING_HOLD_KP = 3.0;          // turn stick units added per degree off, raise if it still drifts, lower if it wobbles
const double HEADING_HOLD_MAX_CORRECTION = 40; // most it can steer on its own, in turn stick units (out of 127)
const int STICK_DEADBAND = 5;                // stick values smaller than this count as centered
const int HEADING_HOLD_SETTLE_MS = 250;      // after steering, wait this long for the robot to stop rotating before locking the heading

// curvature drive (same mixing as LemLib's chassis.curvature) with each side
// scaled so the robot drives straight
void curvature_drive(int throttle, int turn) {
  // turning in place, the scale doesn't matter here so let LemLib handle it
  if (throttle == 0) {
    chassis.curvature(throttle, turn);
    return;
  }

  // same drive curve LemLib uses by default
  const float curved_throttle = lemlib::defaultDriveCurve.curve(throttle);
  const float curved_turn = lemlib::defaultDriveCurve.curve(turn);

  // turning is scaled by how fast the robot is going
  // (exactly LemLib's formula, positive turn speeds up the left side)
  double left_power = curved_throttle + std::abs(curved_throttle) * curved_turn / 127.0;
  double right_power = curved_throttle - std::abs(curved_throttle) * curved_turn / 127.0;

  // keep the turn ratio when a side would go over full power
  const double max_power = std::max(std::abs(left_power), std::abs(right_power));
  if (max_power > 127) {
    left_power = left_power * 127 / max_power;
    right_power = right_power * 127 / max_power;
  }

  left_mg.move(left_power * LEFT_DRIVE_SCALE);
  right_mg.move(right_power * RIGHT_DRIVE_SCALE);
}

// lift
// manual lowering (L1) brakes near the bottom so gravity doesn't carry it past 0
const double LIFT_SLOWDOWN_DEG = 400; // lift motor degrees, starts slowing down below this
const int LIFT_MIN_DOWN_RPM = 25;     // slowest it goes right before 0
const double LIFT_STOP_DEG = 10;      // within this of 0, it just holds at 0

// claw
const int CLAW_AUTO_CLOSE_DISTANCE_MM = 90;       // distance sensor reading, the claw closes when an object is this close or closer
const double CLAW_AUTO_CLOSE_MAX_LIFT_DEG = 100;  // lift motor degrees, only auto close below this (objects standing on the ground)
const double CLAW_AUTO_CLOSE_REARM_HEIGHT_IN = 7; // claw height from the floor, auto close re-arms when the lift comes back down below this

// motor power limits
const int FULL_POWER = 127;

// grab macro (DOWN): forward, close the claw, back up, raise the lift
const double GRAB_FORWARD_IN = 2;    // drives this far forward (claw side) first
const int GRAB_CLAW_CLOSE_MS = 200;  // waits this long for the claw to close before backing up
const double GRAB_BACK_IN = 4;       // then backs up this far
const double GRAB_LIFT_RAISE_IN = 2; // then raises the lift this much from where it is
const int GRAB_DRIVE_TIMEOUT_MS = 800;

// drives straight forward (positive) or backward (negative) from wherever the
// robot is, returns false if the driver cancelled it (DOWN or moving a stick)
bool drive_relative(double inches) {
  const lemlib::Pose start = chassis.getPose();
  const double heading_rad = start.theta * M_PI / 180;
  const double target_x = start.x + inches * std::sin(heading_rad);
  const double target_y = start.y + inches * std::cos(heading_rad);

  chassis.moveToPoint(target_x, target_y, GRAB_DRIVE_TIMEOUT_MS, {.forwards = inches > 0}, true);
  pros::delay(20); // let the motion start before checking on it
  while (chassis.isInMotion()) {
    const bool stick_moved = std::abs(controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y)) > STICK_DEADBAND ||
                             std::abs(controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X)) > STICK_DEADBAND;
    if (stick_moved || controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
      chassis.cancelMotion();
      return false;
    }
    pros::delay(10);
  }
  return true;
}

void opcontrol() {
  int direction = 1; // 1 = normal throttle, -1 = inverted
  bool last_x = false;

  // heading hold
  double hold_heading = 0;         // heading to keep while driving straight
  std::uint32_t last_steer_ms = 0; // last time the driver was steering (or stopped)
  bool lift_auto_moving = false;   // lift is moving itself (A lowering to the bottom)
  bool lowering_to_bottom = false; // A is lowering the lift to the bottom

  // claw
  bool claw_closed = true;
  bool last_lift_low = true;

  while (true) {
    const double lift_motor_position = lift_motors.get_position();

    //
    // DRIVETRAIN (curvature drive with heading hold)
    const int left_y = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    const int right_x = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
    double turn = TURN_MULTIPLIER * right_x;

    const double heading = imu.get_rotation(); // keeps counting past 360, so no wrap around to deal with
    const bool imu_ok = std::isfinite(heading);
    const bool steering = std::abs(right_x) > STICK_DEADBAND;
    const bool driving = std::abs(left_y) > STICK_DEADBAND;

    if (steering || !driving || !imu_ok) {
      // the driver is turning or stopped, so follow wherever the robot points
      last_steer_ms = pros::millis();
      hold_heading = heading;
    } else if (pros::millis() - last_steer_ms < HEADING_HOLD_SETTLE_MS) {
      // just let go of the turn stick, let the robot finish rotating first
      // so it doesn't snap back
      hold_heading = heading;
    } else if (HEADING_HOLD_ENABLED) {
      // driving straight, steer back toward the held heading
      // (positive turn steers right, and the heading goes up turning right)
      const double correction = HEADING_HOLD_KP * (hold_heading - heading);
      turn = std::clamp(correction, -HEADING_HOLD_MAX_CORRECTION, HEADING_HOLD_MAX_CORRECTION);
    }

    curvature_drive(left_y * direction, turn);

    //
    // LIFT (R1 up, L1 down)
    const bool lift_up = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
    const bool lift_down = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1);

    if (lift_up || lift_down) {
      // driver takes over from any auto move
      lift_auto_moving = false;
      lowering_to_bottom = false;
    }

    //
    // LOWER TO BOTTOM (A), the driver opens the claw (Y) at the right time on the way down
    // pressing A again (or R1/L1 above) cancels it and holds the lift where it is
    if (lowering_to_bottom && lift::isDone()) {
      lowering_to_bottom = false; // reached the bottom, so the next A press starts a new one
    }

    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
      if (lowering_to_bottom) {
        lift_auto_moving = false; // the manual lift code below stops and holds it
        lowering_to_bottom = false;
      } else {
        lift::setHeight(0);
        lift_auto_moving = true;
        lowering_to_bottom = true;
      }
    }

    if (lift_up) {
      lift_motors.move(FULL_POWER);
    } else if (lift_down) {
      if (lift_motor_position > LIFT_SLOWDOWN_DEG) {
        lift_motors.move(-FULL_POWER);
      } else if (lift_motor_position > LIFT_STOP_DEG) {
        // velocity control actively brakes against gravity (plain power doesn't,
        // the lift just falls), and the speed shrinks the closer it gets to 0
        const double down_rpm = std::max<double>(LIFT_MIN_DOWN_RPM, LIFT_MAX_VELOCITY_RPM * lift_motor_position / LIFT_SLOWDOWN_DEG);
        lift_motors.move_velocity(-down_rpm);
      } else {
        lift_motors.move_absolute(0, LIFT_MIN_DOWN_RPM); // at the bottom, hold at 0
      }
    } else if (!lift_auto_moving) {
      lift_motors.move(0);
    }

    //
    // TOGGLE ROLLER (RIGHT)
    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
      toggleMotor.move(127);
    } else {
      toggleMotor.move(0);
    }

    //
    // TOGGLE CLAW (Y)
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
      claw_closed = !claw_closed;
      clawPiston.set_value(!claw_closed); // piston out opens the claw
      // opening needs the object to leave before auto close works again,
      // otherwise it would grab right back onto what was just let go
      if (!claw_closed) {
        claw_auto_close_armed = false;
      }
      rearm_when_clear = !claw_closed;

      // the cup is let go, so finish lowering at full speed
      if (!claw_closed && lowering_to_bottom) {
        lift::setHeight(0, LIFT_TIMEOUT_MS, true, LIFT_MAX_VELOCITY_RPM);
      }
    }

    //
    // AUTO CLAW
    // It fires once and re-arms when either
    //  - the lift comes back down below CLAW_AUTO_CLOSE_REARM_HEIGHT_IN, or
    //  - the driver opens the claw (Y) and the object is gone from the sensor
    // so the driver can open the claw to drop something without it closing again
    const bool lift_low = lift::getHeight() + LIFT_BOTTOM_HEIGHT_IN < CLAW_AUTO_CLOSE_REARM_HEIGHT_IN;
    if (lift_low && !last_lift_low) {
      claw_auto_close_armed = true;
    }
    last_lift_low = lift_low;

    const std::int32_t claw_distance_mm = claw_distance_sensor.get(); // 9999 when nothing is in range
    const bool object_in_claw = claw_distance_mm != PROS_ERR && claw_distance_mm <= CLAW_AUTO_CLOSE_DISTANCE_MM;
    if (rearm_when_clear && !object_in_claw) {
      claw_auto_close_armed = true;
      rearm_when_clear = false;
    }

    // only when the claw is open, so holding an object doesn't use up the arm
    if (claw_auto_close_armed && !claw_closed && object_in_claw && lift_motor_position < CLAW_AUTO_CLOSE_MAX_LIFT_DEG) {
      claw_closed = true;
      clawPiston.set_value(!claw_closed); // piston out opens the claw
      claw_auto_close_armed = false;
    }

    //
    // GRAB MACRO (DOWN): forward 2 in, close the claw, back 4 in, raise the lift 2 in
    // moving a stick or pressing DOWN again stops it, the claw/lift steps only
    // happen if the drive before them finished
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
      if (drive_relative(GRAB_FORWARD_IN)) {
        claw_closed = true;
        clawPiston.set_value(!claw_closed); // piston out opens the claw
        claw_auto_close_armed = false;      // same as the auto close firing
        rearm_when_clear = false;
        pros::delay(GRAB_CLAW_CLOSE_MS);

        if (drive_relative(-GRAB_BACK_IN)) {
          lift::setHeight(lift::getHeight() + GRAB_LIFT_RAISE_IN);
          lift_auto_moving = true; // R1/L1 still take over
          lowering_to_bottom = false;
        }
      }
    }

    //
    // INVERT THROTTLE (X, toggles on press)
    const bool x_pressed = controller.get_digital(pros::E_CONTROLLER_DIGITAL_X);
    if (x_pressed && !last_x) {
      direction = -direction;
    }
    last_x = x_pressed;

    //
    // PID AUTO TUNER (LEFT angular, RIGHT lateral)
    // only works when not plugged into a field or competition switch, so it
    // can't start during a match. B stops it early
    // if (!pros::competition::is_connected()) {
    //   if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
    //     autoTuneAngularPID();
    //   } else if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
    //     autoTuneLateralPID();
    //   }
    // }

    //
    // // DRIVETRAIN TEST (DOWN), wheels must be off the ground, B stops it
    // // only works when not plugged into a field or competition switch
    // if (!pros::competition::is_connected() && controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
    //   testDrivetrain();
    // }

    // //
    // // LIFT TEST (UP), lift must be at the bottom, B stops it
    // // only works when not plugged into a field or competition switch
    // if (!pros::competition::is_connected() && controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
    //   testLift();
    //   lift_auto_moving = false; // the test leaves the lift holding at 0
    //   lowering_to_bottom = false;
    // }

    pros::delay(20);
  }
}
