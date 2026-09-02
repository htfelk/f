using namespace vex;
#include <cmath>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "v5.h"
#include "v5_vcs.h"

extern brain Brain;

extern controller Controller1;

// Odometry sensors
extern rotation RotationX;
extern rotation RotationY;
extern inertial Inertial;

//Drive Train
extern motor RightFront;
extern motor RightMiddle;
extern motor RightBack;

extern motor LeftFront;
extern motor LeftMiddle;
extern motor LeftBack;

// Cascade lift
extern motor CascadeLift;

//Intake
extern motor Intake;

// Left drive and right Drive
extern motor_group Right;
extern motor_group Left;

// Drivetrain
extern drivetrain RoboDrive;

//pnuematics

extern digital_out Pistonclaw;




/**
 * Used to initialize code/tasks/devices added using tools in VEXcode Pro.
 *
 * This should be called at the start of your int main function.
 */
void vexcodeInit(void);
