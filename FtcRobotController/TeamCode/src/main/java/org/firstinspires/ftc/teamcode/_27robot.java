package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import java.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "_2027robotCOMP")
public class _27robot extends LinearOpMode {
    private DcMotor frontLeftMotor;
    private DcMotor frontRightMotor;
    private DcMotor backLeftMotor;
    private DcMotor backRightMotor;
    private DcMotorEx Flywheel;
    private DcMotor upperMotor;
    private DcMotor lowerMotor;
    private Servo feeder;

    ElapsedTime Timer = new ElapsedTime();
    boolean readyToShoot = false;

    // Settling tolerances for the flywheel
    double velocityTolerance = 40;
    double settleTimeSeconds = 0.25;

    double leftStickY;
    double leftStickX;
    double rightStickY;
    double rightStickX;
    double feedPos = .7;
    double shotSpeed = 1585;

    @Override
    public void runOpMode() {
        frontLeftMotor = hardwareMap.dcMotor.get("frontLeftMotor");
        backLeftMotor = hardwareMap.dcMotor.get("backLeftMotor");
        frontRightMotor = hardwareMap.dcMotor.get("frontRightMotor");
        backRightMotor = hardwareMap.dcMotor.get("backRightMotor");
        Flywheel = hardwareMap.get(DcMotorEx.class , "flywheel");
        upperMotor = hardwareMap.dcMotor.get("intakelower");
        lowerMotor = hardwareMap.dcMotor.get("intakeupper");
        feeder = hardwareMap.servo.get("feeder");

        backLeftMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        backRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        waitForStart();

        if (opModeIsActive()) {
            while (opModeIsActive()) {
                leftStickY = gamepad1.right_stick_y;
                leftStickX = gamepad1.right_stick_x;
                rightStickY = gamepad1.left_stick_y;
                rightStickX = gamepad1.left_stick_x;

                // --- DRIVE LOGIC ---
                MecanumDrive();

                // --- WEAPONS LOGIC (Gamepad 2) ---
                // 1. Check override command (spit uses both intake and flywheel)
                if (gamepad2.x) {
                    spit();
                } else {
                    // 2. Independent Intake Control (Left Trigger)
                    if (gamepad2.left_trigger > .5) {
                        intake();
                    } else {
                        stopIntake();
                    }

                    // 3. Independent Flywheel & Feeder Control (Right Trigger / Right Bumper)
                    // Runs in conjunction with intake()! If shoot() becomes ready, it overrides the intake rollers to feed.
                    if (gamepad2.right_trigger > .5) {
                        shoot();
                    } else if (gamepad2.right_bumper) {
                        rev();
                    } else {
                        stopFlywheel();
                    }
                }

                telemetry.addData("Current Flywheel Velocity", "%.1f", Flywheel.getVelocity());
                telemetry.addData("Target Shot Speed", "%.0f", shotSpeed);
                telemetry.addData("Shooter Status", readyToShoot ? "READY / FIRING!" : String.format("Settling (%.2fs / %.2fs)", Timer.seconds(), settleTimeSeconds));

                telemetry.update();
            }
        }
    }

    public void TankDrive() {
        frontLeftMotor.setPower(leftStickY);
        backLeftMotor.setPower(leftStickY);
        frontRightMotor.setPower(rightStickY);
        backRightMotor.setPower(rightStickY);
    }

    public void ArcadeDrive() {
        double drive = rightStickY;
        double turn = rightStickX;
        double left = drive + turn;
        double right = drive - turn;
        //send power to motor
        frontLeftMotor.setPower(left);
        frontRightMotor.setPower(right);
        backLeftMotor.setPower(left);
        backRightMotor.setPower(right);
    }

    public void MecanumDrive() {
        double drive = -rightStickY;
        double strafe = -rightStickX;
        double turn = leftStickX;

        double denominator = Math.max(Math.abs(drive) + Math.abs(strafe) + Math.abs(turn), 1);
        double flPower = (drive + strafe + turn) / denominator;
        double blPower = (drive - strafe + turn) / denominator;
        double frPower = (drive - strafe - turn) / denominator;
        double brPower = (drive + strafe - turn) / denominator;

        telemetry.addData("FLPower ", flPower);
        telemetry.addData("FRPower ", frPower);
        telemetry.addData("BLPower ", blPower);
        telemetry.addData("BRPower ", brPower);
        frontLeftMotor.setPower(flPower);
        backLeftMotor.setPower(blPower);
        frontRightMotor.setPower(frPower);
        backRightMotor.setPower(brPower);
    }

    public void intake() {
        upperMotor.setPower(.5);
        lowerMotor.setPower(.5);
    }

    public void stopIntake() {
        upperMotor.setPower(0);
        lowerMotor.setPower(0);
    }

    public void spit() {
        readyToShoot = false;
        Timer.reset();
        upperMotor.setPower(-.5);
        lowerMotor.setPower(-.5);
        Flywheel.setPower(-.5);
        feeder.setPosition(0);
    }

    public void shoot() {
        Flywheel.setVelocity(shotSpeed);
        double currentVel = Flywheel.getVelocity();

        if (!readyToShoot) {
            // Check if velocity is inside the +/- 40 tolerance window (1545 to 1625 at 1585 target)
            if (currentVel > (shotSpeed - velocityTolerance) && currentVel < (shotSpeed + velocityTolerance)) {
                // Once it stays inside the window continuously for 0.25s, latch readyToShoot
                if (Timer.seconds() >= settleTimeSeconds) {
                    readyToShoot = true;
                }
            } else {
                // Outside the window (spinning up or overshooting) — keep resetting the timer
                Timer.reset();
            }
        }

        // Once settled and latched, open feeder and run intake motors to feed the flywheel
        if (readyToShoot) {
            feeder.setPosition(0);
            upperMotor.setPower(.5);
            lowerMotor.setPower(1);
        } else {
            feeder.setPosition(feedPos);
        }
    }

    public void rev() {
        feeder.setPosition(feedPos);
        Flywheel.setVelocity(shotSpeed);
        double currentVel = Flywheel.getVelocity();

        // Pre-settle the flywheel while holding right bumper so pulling right trigger fires immediately
        if (!readyToShoot) {
            if (currentVel > (shotSpeed - velocityTolerance) && currentVel < (shotSpeed + velocityTolerance)) {
                if (Timer.seconds() >= settleTimeSeconds) {
                    readyToShoot = true;
                }
            } else {
                Timer.reset();
            }
        }
    }

    public void stopFlywheel() {
        readyToShoot = false;
        Timer.reset();
        feeder.setPosition(feedPos);
        Flywheel.setVelocity(shotSpeed / 2.0);
    }

    public void stopMotors() {
        stopIntake();
        stopFlywheel();
    }

    public double distToDrive(double dist) {
        return (537.7 * 20) / (3.07 * 3.141592);
    }

//    public double driveDist() {
//        backRightMotor.setMotor(DcMotor.RunMode.RUN_TO_POSITION);
//        frontRightMotor.setMotor(DcMotor.RunMode.RUN_TO_POSITION);
//        backLeftMotor.setMotor(DcMotor.RunMode.RUN_TO_POSITION);
//        frontLeftMotor.setMotor(DcMotor.RunMode.RUN_TO_POSITION);
//        upperMotor.setMotor(DcMotor.RunMode.RUN_TO_POSITION);
//        lowerMotor.setMotor(DcMotor.RunMode.RUN_TO_POSITION);
//
//        backRightMotor.setTargetPosition((int) distToDrive(20));
//        frontLeftMotor.setTargetPosition((int) distToDrive(20));
//        frontRightMotor.setTargetPosition((int) distToDrive(20));
//        backLeftMotor.setTargetPosition((int) distToDrive(20));
//
//        backRightMotor.setPower(1);
//        BackLeftMotor.setPower(1);
//        BackLeftMotor.setPower(1);
//        frontRightMotor.setPower(1);
//        lowerMotor.setPower(.5);
//        upperMotor.setpower(.25);
//
//        backRightMotor.setMotor(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//        backLeftMotor.setMotor(DcMotor.Runmode.RUN_WITHOUT_ENCODER);
//        frontLeftMotor.setMotor(DcMotor.Runmode.RUN_WITHOUT_ENCODER);
//        frontRightMotor.setMotor(DcMotor.Runmode.RUN_WITHOUT_ENCODER);
//        lowerMotor.setMotor(DcMotor.Runmode.RUN_WITHOUT_ENCODER);
//        upperMotor.setMotor(DcMotor.Runmode, RUN_WITHOUT_ENCODER);
//    }
}