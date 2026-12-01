/*
Copyright 2026 FIRST Tech Challenge Team 32975

Permission is hereby granted, free of charge, to any person obtaining a copy of this software and
associated documentation files (the "Software"), to deal in the Software without restriction,
including without limitation the rights to use, copy, modify, merge, publish, distribute,
sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all copies or substantial
portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT
NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM,
DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
*/
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Autonomous(name = "_2027 groupA (nathans)", group = "Autonomous")
public class Auton extends LinearOpMode {

    private IMU imu;
    private DcMotorEx frontLeftMotor;
    private DcMotorEx frontRightMotor;
    private DcMotorEx backLeftMotor;
    private DcMotorEx backRightMotor;

    static final double COUNTS_PER_MOTOR_REV = 560.0; // REV HD Hex 20:1
    static final double WHEEL_DIAMETER_INCHES = 78.0 / 25.4;
    static final double BASE_COUNTS_PER_INCH = (COUNTS_PER_MOTOR_REV / (WHEEL_DIAMETER_INCHES * Math.PI));

    static final double FORWARD_CALIBRATION = 0.84;
    static final double BACKWARD_CALIBRATION = 0.825;

    @Override
    public void runOpMode() {
        // --- 1. HARDWARE MAPPING ---
        imu = hardwareMap.get(IMU.class, "imu");

        frontLeftMotor = hardwareMap.get(DcMotorEx.class, "frontLeftMotor");
        backLeftMotor = hardwareMap.get(DcMotorEx.class, "backLeftMotor");
        frontRightMotor = hardwareMap.get(DcMotorEx.class, "frontRightMotor");
        backRightMotor = hardwareMap.get(DcMotorEx.class, "backRightMotor");

        frontLeftMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeftMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        frontRightMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        backRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP)));

        telemetry.addData("Status", "Initialized & Ready");
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {

            // // Drive forward 24 inches while locking heading to 0 degrees
            // driveAtAngle(24.0, 0.5, 0.0);
            // sleep(300);

            // // Turn 90 degrees relative to current heading (positive = left/counter-clockwise, negative = right)
            // turnBy(-90.0, 0.4);
            // sleep(300);

            // // Drive forward 12 inches while holding the new -90 heading
            // driveAtAngle(12.0, 0.5, -90.0);
            // sleep(300);

            // // Drive backward back to start
            // driveAtAngle(-12.0, 0.5, -90.0);
            imu.resetYaw();
            driveAtAngle(120,0.5,0);
            sleep(300);
            driveAtAngle(24,.5,-90);
            sleep(300);
            turnBy(180,.5);
        }
    }

    // =========================================================================
    // HELPER METHODS
    // =========================================================================
    public void driveAtAngle(double targetInches, double maxPower, double targetHeadingDegrees) {
        double calibration = (targetInches > 0) ? FORWARD_CALIBRATION : BACKWARD_CALIBRATION;
        double countsPerInch = BASE_COUNTS_PER_INCH * calibration;
        int targetCounts = (int)(targetInches * countsPerInch);

        frontLeftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        frontLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        double kP_Drive = 0.002;
        double minDrivePower = 0.08;
        double distanceTolerance = 15;
        double kP_Turn = 0.025;

        boolean reachedTarget = false;

        while (opModeIsActive() && !reachedTarget) {
            double currentAverage = (
                    Math.abs(frontLeftMotor.getCurrentPosition()) +
                            Math.abs(frontRightMotor.getCurrentPosition()) +
                            Math.abs(backLeftMotor.getCurrentPosition()) +
                            Math.abs(backRightMotor.getCurrentPosition())
            ) / 4.0;

            double distanceError = Math.abs(targetCounts) - currentAverage;

            if (Math.abs(distanceError) < distanceTolerance) {
                reachedTarget = true;
                break;
            }

            double drivePower = distanceError * kP_Drive;
            drivePower = Math.max(-maxPower, Math.min(maxPower, drivePower));

            if (Math.abs(drivePower) < minDrivePower) {
                drivePower = minDrivePower;
            }

            if (targetInches < 0) {
                drivePower = -drivePower;
            }

            double currentHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            double headingError = targetHeadingDegrees - currentHeading;

            while (headingError > 180) headingError -= 360;
            while (headingError <= -180) headingError += 360;

            double turnPower = headingError * kP_Turn;

            double flPower = drivePower - turnPower;
            double blPower = drivePower - turnPower;
            double frPower = drivePower + turnPower;
            double brPower = drivePower + turnPower;

            double maxActual = Math.max(Math.max(Math.abs(flPower), Math.abs(frPower)),
                    Math.max(Math.abs(blPower), Math.abs(brPower)));
            if (maxActual > 1.0) {
                flPower /= maxActual;
                blPower /= maxActual;
                frPower /= maxActual;
                brPower /= maxActual;
            }

            frontLeftMotor.setPower(flPower);
            backLeftMotor.setPower(blPower);
            frontRightMotor.setPower(frPower);
            backRightMotor.setPower(brPower);

            telemetry.addData("Distance Error", distanceError);
            telemetry.addData("Heading Error", headingError);
            telemetry.update();
        }

        frontLeftMotor.setPower(0);
        frontRightMotor.setPower(0);
        backLeftMotor.setPower(0);
        backRightMotor.setPower(0);

        turnToAngle(targetHeadingDegrees, 0.4);
    }

    public void turnBy(double targetAngle, double maxSpeed) {
        double curAngle = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        double newTarget = curAngle + targetAngle;

        while (newTarget > 180) newTarget -= 360;
        while (newTarget <= -180) newTarget += 360;

        turnToAngle(newTarget, maxSpeed);
    }

    public void turnToAngle(double targetAngleDegrees, double maxSpeed) {
        frontLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        double kP = 0.012;
        double kD = 0.0025;
        double tolerance = 1.0;
        double minPower = 0.08;

        double previousError = 0;
        double startTime = getRuntime();
        double settledTime = 0;

        while (opModeIsActive() && (getRuntime() - startTime) < 2.0) {
            double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            double error = targetAngleDegrees - heading;

            while (error > 180) error -= 360;
            while (error <= -180) error += 360;

            double derivative = error - previousError;
            previousError = error;

            double turnPower = (error * kP) + (derivative * kD);
            turnPower = Math.max(-maxSpeed, Math.min(maxSpeed, turnPower));

            if (Math.abs(error) > tolerance) {
                if (turnPower > 0) {
                    turnPower = Math.max(minPower, turnPower);
                } else {
                    turnPower = Math.min(-minPower, turnPower);
                }
            } else {
                turnPower = 0;
                if (settledTime == 0) settledTime = getRuntime();
                if ((getRuntime() - settledTime) > 0.15) break;
            }

            if (Math.abs(error) > tolerance) settledTime = 0;

            frontLeftMotor.setPower(-turnPower);
            backLeftMotor.setPower(-turnPower);
            frontRightMotor.setPower(turnPower);
            backRightMotor.setPower(turnPower);

            telemetry.addData("Status", "Squaring up...");
            telemetry.addData("Target", targetAngleDegrees);
            telemetry.addData("Heading", heading);
            telemetry.addData("Error", error);
            telemetry.update();

            sleep(10);
        }

        frontLeftMotor.setPower(0);
        backLeftMotor.setPower(0);
        frontRightMotor.setPower(0);
        backRightMotor.setPower(0);
    }
}