package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Autonomous(name = "_2026 Auto: Just Move", group = "Autonomous")
public class AutonHelper extends LinearOpMode {

    private IMU imu;
    private DcMotor frontLeftMotor;
    private DcMotor frontRightMotor;
    private DcMotor backLeftMotor;
    private DcMotor backRightMotor;
    private DcMotorEx flywheel;
    private DcMotor upperMotor;
    private DcMotor lowerMotor;
    private Servo servo;

    static final double COUNTS_PER_MOTOR_REV = 527.8;
    static final double WHEEL_DIAMETER_INCHES = 75.0 / 25.4;
    static final double COUNTS_PER_INCH = COUNTS_PER_MOTOR_REV / (WHEEL_DIAMETER_INCHES * Math.PI);

    boolean isRed;
    @Override
    public void runOpMode() {
        imu = hardwareMap.get(IMU.class, "imu");
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        servo = hardwareMap.get(Servo.class, "feeder");

        frontLeftMotor = hardwareMap.dcMotor.get("frontLeftMotor");
        backLeftMotor = hardwareMap.dcMotor.get("backLeftMotor");
        frontRightMotor = hardwareMap.dcMotor.get("frontRightMotor");
        backRightMotor = hardwareMap.dcMotor.get("backRightMotor");

        frontLeftMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeftMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        frontRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP)));

        waitForStart();

        if (opModeIsActive()) {

            driveAtAngle(24,45,.4);
            turnToAngle(90, .5);
        }
    }

    public void driveAtAngle(double distanceInches, double angleDegrees, double speed) {
        double angleRad = Math.toRadians(angleDegrees);

        double x = Math.sin(angleRad);
        double y = Math.cos(angleRad);

        // Calculate the power proportions for each wheel
        double frontLeftProp = y + x;
        double frontRightProp = y - x;
        double backLeftProp = y - x;
        double backRightProp = y + x;

        // Normalize the proportions so the highest value is 1.0
        double max = Math.max(Math.max(Math.abs(frontLeftProp), Math.abs(frontRightProp)),
                Math.max(Math.abs(backLeftProp), Math.abs(backRightProp)));

        frontLeftProp /= max;
        frontRightProp /= max;
        backLeftProp /= max;
        backRightProp /= max;

        int moveCounts = (int)(distanceInches * COUNTS_PER_INCH);

        frontLeftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        double targetFL = moveCounts * Math.abs(frontLeftProp);
        double targetFR = moveCounts * Math.abs(frontRightProp);
        double targetBL = moveCounts * Math.abs(backLeftProp);
        double targetBR = moveCounts * Math.abs(backRightProp);
        double targetAverage = (targetFL + targetFR + targetBL + targetBR) / 4.0;

        frontLeftMotor.setPower(speed * frontLeftProp);
        frontRightMotor.setPower(speed * frontRightProp);
        backLeftMotor.setPower(speed * backLeftProp);
        backRightMotor.setPower(speed * backRightProp);

        double currentAverage = 0;

        while (opModeIsActive() && currentAverage < targetAverage) {

            currentAverage = (Math.abs(frontLeftMotor.getCurrentPosition()) +
                    Math.abs(frontRightMotor.getCurrentPosition()) +
                    Math.abs(backLeftMotor.getCurrentPosition()) +
                    Math.abs(backRightMotor.getCurrentPosition())) / 4.0;

            telemetry.addData("Auto Status", "Driving at %f degrees", angleDegrees);
            telemetry.addData("Target Average", targetAverage);
            telemetry.addData("Current Average", currentAverage);
            telemetry.update();
        }

        frontLeftMotor.setPower(0);
        frontRightMotor.setPower(0);
        backLeftMotor.setPower(0);
        backRightMotor.setPower(0);

        frontLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void turnToAngle(double targetAngleDegrees, double maxSpeed) {

        frontLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // ===== PID CONSTANTS =====
        double kP = 0.012;
        double kD = 0.0025;

        double tolerance = 2.0;
        double minPower = 0.06;

        double previousError = 0;

        double startTime = getRuntime();
        double settledTime = 0;

        while (opModeIsActive() && (getRuntime() - startTime) < 3.5) {

            double heading = imu.getRobotYawPitchRollAngles()
                    .getYaw(AngleUnit.DEGREES);

            double error = targetAngleDegrees - heading;

            // Normalize to [-180, 180]
            while (error > 180) error -= 360;
            while (error <= -180) error += 360;

            // ===== DERIVATIVE =====
            double derivative = error - previousError;
            previousError = error;

            // ===== PD OUTPUT =====
            double turnPower = (error * kP) + (derivative * kD);

            // Clamp output
            turnPower = Math.max(-maxSpeed,
                    Math.min(maxSpeed, turnPower));

            // Small minimum power only if outside tolerance
            if (Math.abs(error) > tolerance) {

                if (turnPower > 0) {
                    turnPower = Math.max(minPower, turnPower);
                } else {
                    turnPower = Math.min(-minPower, turnPower);
                }

            } else {

                // Inside tolerance
                turnPower = 0;

                // Require stable settle time
                if (settledTime == 0) {
                    settledTime = getRuntime();
                }

                // Stay inside tolerance for 150ms
                if ((getRuntime() - settledTime) > 0.15) {
                    break;
                }
            }

            // Reset settle timer if error grows again
            if (Math.abs(error) > tolerance) {
                settledTime = 0;
            }

            // Apply motor powers
            frontLeftMotor.setPower(-turnPower);
            backLeftMotor.setPower(-turnPower);

            frontRightMotor.setPower(turnPower);
            backRightMotor.setPower(turnPower);

            telemetry.addData("Target", targetAngleDegrees);
            telemetry.addData("Heading", heading);
            telemetry.addData("Error", error);
            telemetry.addData("Power", turnPower);
            telemetry.update();

            sleep(10);
        }

        // Stop motors
        frontLeftMotor.setPower(0);
        backLeftMotor.setPower(0);
        frontRightMotor.setPower(0);
        backRightMotor.setPower(0);
    }
    /**
     * Drives straight forward until the REV Color Sensor detects the wall.
     *
     * @param speed The motor power (keep this relatively slow, e.g., 0.3)
     * @param stopDistanceInches How far away from the wall the robot should stop
     */
    // public void driveUntilWall(double speed, double stopDistanceInches) {
    //     double startTime = getRuntime();

    //     // Use RUN_USING_ENCODER to keep the wheels spinning at a steady, locked speed
    //     frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    //     frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    //     backLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    //     backRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

    //     // Apply forward power
    //     frontLeftMotor.setPower((speed));
    //     frontRightMotor.setPower((speed));
    //     backLeftMotor.setPower((speed));
    //     backRightMotor.setPower((speed));

    //     // Keep looping and driving UNTIL the distance drops below your target
    //     while (opModeIsActive() && colorsensor_DistanceSensor.getDistance(DistanceUnit.INCH) > stopDistanceInches && (getRuntime() - startTime) < 1.0) {
    //         telemetry.addData("Auto Status", "Looking for the wall...");
    //         telemetry.addData("Current Distance", colorsensor_DistanceSensor.getDistance(DistanceUnit.INCH));
    //         telemetry.update();
    //     }

    //     // The exact millisecond the sensor sees the wall, stop all motors
    //     frontLeftMotor.setPower(0);
    //     frontRightMotor.setPower(0);
    //     backLeftMotor.setPower(0);
    //     backRightMotor.setPower(0);

    //     // Reset modes
    //     frontLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    //     frontRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    //     backLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    //     backRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    // }
}