package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.List;

@TeleOp(name = "Eyeballs Main TeleOp", group = "Mechanism")
public class TurretTesting extends LinearOpMode {

    private <T> T getHardware(Class<T> classOrInterface, String name) {
        try {
            return hardwareMap.get(classOrInterface, name);
        } catch (Exception e) {
            telemetry.addData("Missing Device", name);
            return null;
        }
    }

    @Override
    public void runOpMode() {

        // ==================================
        // 1. DRIVETRAIN & MECHANISM CONSTANTS
        // ==================================

        final double STICK_DEADBAND = 0.08;

        // Outtake (Flywheel) Constants
        final double OUTTAKE_TARGET_VELOCITY = 1300.0; // ~2786 RPM
        final double TICKS_PER_REV = 28.0;

        // Intake & Transfer Constant Powers
        final double INTAKE_SET_POWER = 0.50;
        final double TRANSFER_MOTOR_POWER = 1.0;

        // ==================================
        // 2. TURRET & LIMELIGHT CONSTANTS
        // ==================================

        double kp = 0.025;
        double txDeadband = 2.0;
        double maxTurretPower = 1.0;
        double minTurretPower = 0.15;

        final int MAX_POSITIVE_TICKS = 500;
        final int MAX_NEGATIVE_TICKS = -500;

        // ==================================
        // 3. HARDWARE INITIALIZATION
        // ==================================

        // Pedro Pathing Drivetrain
        Drivetrain drivetrain = Constants.createDrivetrain(hardwareMap);

        // Turret Motor
        DcMotorEx turretdrivemotor = hardwareMap.get(DcMotorEx.class, "turretdrivemotor");
        turretdrivemotor.setDirection(DcMotor.Direction.REVERSE);
        turretdrivemotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretdrivemotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretdrivemotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Limelight 3A
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);
        limelight.start();

        // Outtake / Flywheel Motor (Port 0)
        DcMotorEx outtakeMotor = hardwareMap.get(DcMotorEx.class, "outtake");
        outtakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtakeMotor.setVelocityPIDFCoefficients(15.0, 0.5, 0.0, 13.0);
        outtakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Intake Motor (Port 1)
        DcMotor intakeMotor = hardwareMap.get(DcMotor.class, "intake");
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Transfer Wheel Motor
        DcMotor transferMotor = getHardware(DcMotor.class, "transfer");
        if (transferMotor != null) {
            transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        // Servos A, B, and C
        Servo servoA = getHardware(Servo.class, "servoA");
        Servo servoB = getHardware(Servo.class, "servoB");
        Servo servoC = getHardware(Servo.class, "servoC");

        if (servoA != null) servoA.setPosition(1.0);
        if (servoB != null) servoB.setPosition(1.0);
        if (servoC != null) servoC.setPosition(1.0);

        // Pollen Bar Servo
        Servo pollenBar = getHardware(Servo.class, "pollenBar");
        if (pollenBar == null) {
            pollenBar = getHardware(Servo.class, "pollenBarServo");
        }
        if (pollenBar != null) pollenBar.setPosition(0.5);

        boolean pollenBarToggled = false;
        boolean lastGamepad1A = false;

        telemetry.addLine("Eyeballs Main TeleOp Ready!");
        telemetry.addLine("Single Controller (Gamepad 1) | Turret Auto-Tracking ALWAYS ON");
        telemetry.update();

        waitForStart();

        // ==================================
        // 4. MAIN CONTROL LOOP
        // ==================================

        while (opModeIsActive()) {

            // Read current turret encoder position
            int turretTicks = turretdrivemotor.getCurrentPosition();

            // ----------------------------------
            // DRIVETRAIN CONTROL (Gamepad 1)
            // ----------------------------------

            double rawForward = -gamepad1.left_stick_y;
            double rawStrafe = -gamepad1.left_stick_x;
            double rawTurn = -gamepad1.right_stick_x;

            double forward = Math.abs(rawForward) > STICK_DEADBAND ? rawForward : 0.0;
            double strafe = Math.abs(rawStrafe) > STICK_DEADBAND ? rawStrafe : 0.0;
            double turn = Math.abs(rawTurn) > STICK_DEADBAND ? rawTurn : 0.0;

            drivetrain.drive(new DrivePowers(forward, strafe, turn), true);

            // ----------------------------------
            // LIMELIGHT DETECTION
            // ----------------------------------

            LLResult result = limelight.getLatestResult();

            double txSum = 0;
            int validTagCount = 0;
            boolean targetFound = false;
            double averageTX = 0;

            if (result != null && result.isValid()) {
                List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();

                for (LLResultTypes.FiducialResult tag : tags) {
                    int tagID = tag.getFiducialId();
                    double tagTX = tag.getTargetXDegrees();

                    if ((tagID >= 30 && tagID <= 33) || (tagID >= 34 && tagID <= 37)) {
                        txSum += tagTX;
                        validTagCount++;
                    }
                }

                if (validTagCount > 0) {
                    targetFound = true;
                    averageTX = txSum / validTagCount;
                }
            }

            // ----------------------------------
            // ALWAYS-ON TURRET AUTO-TRACKING & LIMITS
            // ----------------------------------

            double turretPower = 0;

            if (targetFound && Math.abs(averageTX) > txDeadband) {
                turretPower = kp * averageTX;
                turretPower = Math.max(-maxTurretPower, Math.min(maxTurretPower, turretPower));

                if (Math.abs(turretPower) < minTurretPower) {
                    turretPower = Math.copySign(minTurretPower, turretPower);
                }
            }

            // Enforce Rotation Limits
            boolean limitHit = false;

            if (turretTicks >= MAX_POSITIVE_TICKS && turretPower > 0) {
                turretPower = 0;
                limitHit = true;
            } else if (turretTicks <= MAX_NEGATIVE_TICKS && turretPower < 0) {
                turretPower = 0;
                limitHit = true;
            }

            turretdrivemotor.setPower(turretPower);

            // ----------------------------------
            // INTAKE, OUTTAKE & TRANSFER (Gamepad 1)
            // ----------------------------------

            // Right Trigger -> Intake Motor
            boolean rightTriggerActive = gamepad1.right_trigger > STICK_DEADBAND;
            intakeMotor.setPower(rightTriggerActive ? INTAKE_SET_POWER : 0.0);

            // Left Trigger -> Outtake Flywheel Velocity + Transfer Motor
            boolean leftTriggerActive = gamepad1.left_trigger > STICK_DEADBAND;

            if (leftTriggerActive) {
                outtakeMotor.setVelocity(OUTTAKE_TARGET_VELOCITY);
            } else {
                outtakeMotor.setPower(0);
            }

            if (transferMotor != null) {
                transferMotor.setPower(leftTriggerActive ? TRANSFER_MOTOR_POWER : 0.0);
            }

            // ----------------------------------
            // SERVOS (Gamepad 1)
            // ----------------------------------

            // Left Bumper -> Servo A
            if (servoA != null) {
                servoA.setPosition(gamepad1.left_bumper ? 0.5 : 1.0);
            }

            // A Button -> Pollen Bar Toggle
            if (gamepad1.a && !lastGamepad1A) {
                pollenBarToggled = !pollenBarToggled;
            }
            lastGamepad1A = gamepad1.a;
            if (pollenBar != null) {
                pollenBar.setPosition(pollenBarToggled ? 0.0 : 0.5);
            }

            // ----------------------------------
            // TELEMETRY
            // ----------------------------------

            double actualRPM = (outtakeMotor.getVelocity() / TICKS_PER_REV) * 60.0;

            telemetry.addData("Target Found", "%b (%d tags)", targetFound, validTagCount);
            if (targetFound) {
                telemetry.addData("Average TX", "%.2f deg", averageTX);
            }
            telemetry.addData("Turret Power / Ticks", "%.2f / %d (Limit: %b)", turretPower, turretTicks, limitHit);
            telemetry.addData("Outtake RPM", "%.0f / 2786 RPM", actualRPM);
            telemetry.addData("Intake / Transfer", "%s / %s", rightTriggerActive ? "ON" : "OFF", leftTriggerActive ? "ON" : "OFF");
            telemetry.update();
        }

        // ==================================
        // 5. CLEANUP
        // ==================================

        drivetrain.stop();
        turretdrivemotor.setPower(0);
        intakeMotor.setPower(0);
        outtakeMotor.setPower(0);
        if (transferMotor != null) transferMotor.setPower(0);
        limelight.stop();
    }
}

// code over, if you dont see this ur code is broken
