#ifndef AUTONOMOUS_H
#define AUTONOMOUS_H

#include "main.h"
#include "../motors.h"
#include "../lift.h"

// Autonomous functions
void autonomousMain();
void autonomousLeft();
void autonomousRight();
void autonomousSkills();
void autoTuneAngularPID();
void autonomousRightLeft();
void autoTuneLateralPID();
void testDrivetrain(); // wheels off the ground, finds friction or a bad motor
void testLift();       // lift at the bottom, finds friction or a weak lift motor


#endif // AUTONOMOUS_H