#include "vex.h"

using namespace vex;

// It's The Brain
brain Brain;

// Controller
controller Controller1;

// Odometry sensors
rotation RotationX = rotation(PORT1, false);
rotation RotationY = rotation(PORT2, false);
inertial Inertial = inertial(PORT3);

//Drive Train Motors
motor RightFront = motor(PORT9, false);
motor RightMiddle = motor(PORT11, true);
motor RightBack = motor(PORT12, false);

motor LeftFront = motor(PORT13, true);
motor LeftMiddle = motor(PORT14, false);
motor LeftBack = motor(PORT15, true);

// Cascade lift
motor CascadeLift = motor(PORT10, false);

//intake
motor Intake = motor(PORT8, false);

// Motor groups
motor_group Right = motor_group(RightFront, RightMiddle, RightBack);
motor_group Left = motor_group(LeftFront, LeftMiddle, LeftBack);

//pnuematics

digital_out Pistonclaw(Brain.ThreeWirePort.A);

void vexcodeInit(void) {
}