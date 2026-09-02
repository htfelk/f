/*----------------------------------------------------------------------------*/
/*                                                                            */
/*    Module:       main.cpp                                                  */
/*    Author:       harrisfelkins                                             */
/*    Created:      9/2/2026, 9:07:12 AM                                      */
/*    Description:  V5 project                                                */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "robotconfig.h"

using namespace vex;

// A global instance of competition
competition Competition;

const double TrackingWheelDiameter = 2.75;
const double TrackingWheelGearRatio = 1.0;
const double InchesPerRotation = TrackingWheelDiameter * 3.141592653589793 *
                                 TrackingWheelGearRatio;

double RobotX = 0.0;
double RobotY = 0.0;
double PreviousXRotation = 0.0;
double PreviousYRotation = 0.0;

double clampPower(double power) {
  if (power > 100.0) {
    return 100.0;
  }
  if (power < -100.0) {
    return -100.0;
  }
  return power;
}

void updateOdometry(void) {
  double currentXRotation = RotationX.position(deg);
  double currentYRotation = RotationY.position(deg);
  double forwardDistance = (currentXRotation - PreviousXRotation) / 360.0 *
                            InchesPerRotation;
  double sidewaysDistance = (currentYRotation - PreviousYRotation) / 360.0 *
                             InchesPerRotation;
  double headingRadians = Inertial.heading(deg) * 3.141592653589793 / 180.0;

  RobotX += forwardDistance * sin(headingRadians) +
            sidewaysDistance * cos(headingRadians);
  RobotY += forwardDistance * cos(headingRadians) -
            sidewaysDistance * sin(headingRadians);
  PreviousXRotation = currentXRotation;
  PreviousYRotation = currentYRotation;
}

void resetOdometry(void) {
  RotationX.resetPosition();
  RotationY.resetPosition();
  RobotX = 0.0;
  RobotY = 0.0;
  PreviousXRotation = 0.0;
  PreviousYRotation = 0.0;
}

void driveToPoint(double targetX, double targetY) {
  const double DriveGain = 4.0;
  const double TurnGain = 1.2;
  const double PositionTolerance = 1.0;

  while (true) {
    updateOdometry();
    double xError = targetX - RobotX;
    double yError = targetY - RobotY;
    double distance = sqrt(xError * xError + yError * yError);

    if (distance <= PositionTolerance) {
      Left.stop(brake);
      Right.stop(brake);
      return;
    }

    double targetHeading = atan2(xError, yError) * 180.0 /
                           3.141592653589793;
    double headingError = targetHeading - Inertial.heading(deg);
    while (headingError > 180.0) {
      headingError -= 360.0;
    }
    while (headingError < -180.0) {
      headingError += 360.0;
    }

    double forwardPower = clampPower(distance * DriveGain);
    double turnPower = clampPower(headingError * TurnGain);
    int leftPower = (int)clampPower(forwardPower + turnPower);
    int rightPower = (int)clampPower(forwardPower - turnPower);

    if (leftPower >= 0) {
      Left.spin(fwd, leftPower, percent);
    } else {
      Left.spin(reverse, -leftPower, percent);
    }
    if (rightPower >= 0) {
      Right.spin(fwd, rightPower, percent);
    } else {
      Right.spin(reverse, -rightPower, percent);
    }
    wait(20, msec);
  }
}

/*---------------------------------------------------------------------------*/
/*                          Pre-Autonomous Functions                         */
/*                                                                           */
/*  You may want to perform some actions before the competition starts.      */
/*  Do them in the following function.  You must return from this function   */
/*  or the autonomous and usercontrol tasks will not be started.  This       */
/*  function is only called once after the V5 has been powered on and        */
/*  not every time that the robot is disabled.                               */
/*---------------------------------------------------------------------------*/

void pre_auton(void) {

  // All activities that occur before the competition starts
  // Example: clearing encoders, setting servo positions, ...
  Inertial.calibrate();
  while (Inertial.isCalibrating()) {
    wait(20, msec);
  }
  resetOdometry();
}

/*---------------------------------------------------------------------------*/
/*                                                                           */
/*                              Autonomous Task                              */
/*                                                                           */
/*  This task is used to control your robot during the autonomous phase of   */
/*  a VEX Competition.                                                       */
/*                                                                           */
/*  You must modify the code to add your own robot specific commands here.   */
/*---------------------------------------------------------------------------*/

void autonomous(void) {
  // ..........................................................................
  // Insert autonomous user code here.
  // ..........................................................................
  driveToPoint(24.0, 0.0);
}

/*---------------------------------------------------------------------------*/
/*                                                                           */
/*                              User Control Task                            */
/*                                                                           */
/*  This task is used to control your robot during the user control phase of */
/*  a VEX Competition.                                                       */
/*                                                                           */
/*  You must modify the code to add your own robot specific commands here.   */
/*---------------------------------------------------------------------------*/

void usercontrol(void) {
  // User control code here, inside the loop
  bool previousR1Pressed = false;
  bool pistonExtended = false;

  while (1) {
    // This is the main execution loop for the user control program.
    // Each time through the loop your program should update motor + servo
    // values based on feedback from the joysticks.

    int forward = Controller1.Axis3.position(percent);
    int turn = Controller1.Axis1.position(percent);

    updateOdometry();

    int leftPower = forward + turn;
    int rightPower = forward - turn;

    if (leftPower >= 0) {
      Left.spin(fwd, leftPower, percent);
    } else {
      Left.spin(reverse, -leftPower, percent);
    }

    if (rightPower >= 0) {
      Right.spin(fwd, rightPower, percent);
    } else {
      Right.spin(reverse, -rightPower, percent);
    }

    if (forward == 0 && turn == 0) {
      Left.stop(brake);
      Right.stop(brake);
    }

    if (Controller1.ButtonL1.pressing()) {
      CascadeLift.spin(fwd, 100, percent);
    } else if (Controller1.ButtonL2.pressing()) {
      CascadeLift.spin(reverse, 100, percent);
    } else {
      CascadeLift.stop(brake);
    }

    if (Controller1.ButtonR2.pressing()) {
      Intake.spin(fwd, 100, percent);
    } else {
      Intake.stop(brake);
    }

    bool r1Pressed = Controller1.ButtonR1.pressing();
    if (r1Pressed && !previousR1Pressed) {
      pistonExtended = !pistonExtended;
      Pistonclaw.set(pistonExtended);
    }
    previousR1Pressed = r1Pressed;

    wait(20, msec); // Sleep the task for a short amount of time to
                    // prevent wasted resources.
  }
}

//
// Main will set up the competition functions and callbacks.
//
int main() {
  // Set up callbacks for autonomous and driver control periods.
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);

  // Run the pre-autonomous function.
  pre_auton();

  // Prevent main from exiting with an infinite loop.
  while (true) {
    wait(100, msec);
  }
}
