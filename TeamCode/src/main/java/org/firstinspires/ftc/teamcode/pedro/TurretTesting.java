package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Turret Testing", group = "Mechanism")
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
        // Pedro Pathing Drivetrain initialization
        Drivetrain drivetrain = Constants.createDrivetrain(hardwareMap);

        // --- OG Turret Constants & Setup ---
        // 5-turn servo (1800 deg) with 28T -> 80T gear reduction (2.857:1)
        // 360 deg turret (+/- 180 deg) = 0.5714 range centered at 0.50
        final double SERVO_MIN = 0.214;
        final double SERVO_MAX = 0.786;
        final double DEADBAND = 0.08;

        // Hardcoded tuned values
        final double MAX_SERVO_SPEED = 0.14;
        final double OUTTAKE_TARGET_VELOCITY = 1300.0; // ~2786 RPM
        final double TICKS_PER_REV = 28.0;

        // Controlled Slow Speeds for Motors
        final double INTAKE_SET_POWER = 0.40;          // Slow constant speed for intake motor
        final double TRANSFER_MOTOR_POWER = 0.40;      // Slow constant speed for transfer wheel motor

        // Viper Slide Auto-Stop Limits
        final int SLIDE_MIN_TICKS = 0;
        final int SLIDE_MAX_TICKS = 2400;

        double currentServoPos = 0.50;

        // --- OG Turret Servo Hardware Setup ---
        ServoImplEx turretServoOne = hardwareMap.get(ServoImplEx.class, "turretServoOne");
        ServoImplEx turretServoTwo = hardwareMap.get(ServoImplEx.class, "turretServoTwo");

        PwmControl.PwmRange goBildaRange = new PwmControl.PwmRange(500, 2500);
        turretServoOne.setPwmRange(goBildaRange);
        turretServoTwo.setPwmRange(goBildaRange);

        turretServoOne.setDirection(Servo.Direction.REVERSE);
        turretServoTwo.setDirection(Servo.Direction.REVERSE);

        turretServoOne.setPosition(currentServoPos);
        turretServoTwo.setPosition(currentServoPos);

        // --- Motors Setup ---
        // Port 0: Outtake Motor
        DcMotorEx outtakeMotor = hardwareMap.get(DcMotorEx.class, "outtake");
        outtakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtakeMotor.setVelocityPIDFCoefficients(15.0, 0.5, 0.0, 13.0);
        outtakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Port 1: Intake Motor
        DcMotor intakeMotor = hardwareMap.get(DcMotor.class, "intake");
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Port 2: Viper Slide Motor (Encoder enabled with Auto-Stop)
        DcMotorEx viperSlideMotor = hardwareMap.get(DcMotorEx.class, "viperSlide");
        viperSlideMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        viperSlideMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        viperSlideMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Transfer Wheel Motor
        DcMotor transferMotor = getHardware(DcMotor.class, "transferMotor");
        if (transferMotor == null) {
            transferMotor = getHardware(DcMotor.class, "transfer");
        }
        if (transferMotor == null) {
            transferMotor = getHardware(DcMotor.class, "transferWheel");
        }
        if (transferMotor != null) {
            transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        // --- Servos Setup ---
        // Servos A, B, and C
        Servo servoA = getHardware(Servo.class, "servoA");
        Servo servoB = getHardware(Servo.class, "servoB");
        Servo servoC = getHardware(Servo.class, "servoC");

        if (servoA != null) servoA.setPosition(0.5);
        if (servoB != null) servoB.setPosition(0.5);
        if (servoC != null) servoC.setPosition(0.5);

        // Pollen Bar Servo
        Servo pollenBar = getHardware(Servo.class, "pollenBar");
        if (pollenBar == null) {
            pollenBar = getHardware(Servo.class, "pollenBarServo");
        }
        if (pollenBar != null) pollenBar.setPosition(0.5);

        boolean pollenBarToggled = false;
        boolean lastAState = false;

        ElapsedTime timer = new ElapsedTime();

        waitForStart();
        timer.reset();

        while (opModeIsActive()) {
            double dt = Math.min(timer.seconds(), 0.05);
            timer.reset();

            // --- Pedro Pathing Drivetrain Control (Gamepad 1) ---
            double rawForward = -gamepad1.left_stick_y;
            double rawStrafe = -gamepad1.left_stick_x;
            double rawTurn = -gamepad1.right_stick_x;

            double forward = Math.abs(rawForward) > DEADBAND ? rawForward : 0.0;
            double strafe = Math.abs(rawStrafe) > DEADBAND ? rawStrafe : 0.0;
            double turn = Math.abs(rawTurn) > DEADBAND ? rawTurn : 0.0;

            drivetrain.drive(new DrivePowers(forward, strafe, turn), true);

            // --- Right Trigger -> Intake Motor at Constant Slow Set Power (0.40) ---
            double rightTrigger = Math.max(gamepad1.right_trigger, gamepad2.right_trigger);
            boolean rightTriggerActive = rightTrigger > DEADBAND;
            intakeMotor.setPower(rightTriggerActive ? INTAKE_SET_POWER : 0.0);

            // --- Left Trigger -> Outtake Motor (Port 0) AND Transfer Motor (Slow Power 0.40) ---
            double leftTrigger = Math.max(gamepad1.left_trigger, gamepad2.left_trigger);
            boolean leftTriggerActive = leftTrigger > DEADBAND;

            if (leftTriggerActive) {
                outtakeMotor.setVelocity(OUTTAKE_TARGET_VELOCITY);
            } else {
                outtakeMotor.setPower(0);
            }

            if (transferMotor != null) {
                transferMotor.setPower(leftTriggerActive ? TRANSFER_MOTOR_POWER : 0.0);
            }

            // --- Left Bumper -> Servo A ONLY (0.5 to 1.0) ---
            boolean leftBumperPressed = gamepad1.left_bumper || gamepad2.left_bumper;
            if (servoA != null) {
                servoA.setPosition(leftBumperPressed ? 1.0 : 0.5);
            }

            // --- Bottom Button (A Button) -> Pollen Bar Toggle ONLY ---
            boolean bottomButtonPressed = gamepad1.a || gamepad2.a;
            if (bottomButtonPressed && !lastAState) {
                pollenBarToggled = !pollenBarToggled;
            }
            lastAState = bottomButtonPressed;
            if (pollenBar != null) {
                pollenBar.setPosition(pollenBarToggled ? 0.0 : 0.5);
            }

            // --- Viper Slide Motor (Port 2) - Auto-Stop Protection ---
            boolean topButtonPressed = gamepad1.y || gamepad2.y;
            boolean leftButtonPressed = gamepad1.x || gamepad2.x;

            int currentSlidePos = viperSlideMotor.getCurrentPosition();
            double slidePower = 0.0;

            if (topButtonPressed && currentSlidePos < SLIDE_MAX_TICKS) {
                slidePower = 0.8;  // Extend
            } else if (leftButtonPressed && currentSlidePos > SLIDE_MIN_TICKS) {
                slidePower = -0.8; // Retract
            }
            viperSlideMotor.setPower(slidePower);

            // --- OG Turret Servo Control (D-Pad Left / Right) ---
            double turretDir = 0.0;
            if (gamepad1.dpad_left || gamepad2.dpad_left) {
                turretDir = -1.0;
            } else if (gamepad1.dpad_right || gamepad2.dpad_right) {
                turretDir = 1.0;
            }

            if (Math.abs(turretDir) > DEADBAND) {
                currentServoPos += Math.signum(turretDir) * MAX_SERVO_SPEED * dt;
                currentServoPos = Range.clip(currentServoPos, SERVO_MIN, SERVO_MAX);

                turretServoOne.setPosition(currentServoPos);
                turretServoTwo.setPosition(currentServoPos);
            }

            // --- Telemetry ---
            double currentAngleDeg = (currentServoPos - 0.50) * 630.0;
            double actualRPM = (outtakeMotor.getVelocity() / TICKS_PER_REV) * 60.0;

            telemetry.addData("Drive (Fwd/Str/Trn)", "%.2f / %.2f / %.2f", forward, strafe, turn);
            telemetry.addData("Intake (Power 0.40)", rightTriggerActive ? "ON" : "OFF");
            telemetry.addData("Transfer Motor (Power 0.40)", leftTriggerActive ? "ON" : "OFF");
            telemetry.addData("Turret Angle (deg)", "%.1f", currentAngleDeg);
            telemetry.addData("Outtake Actual RPM", "%.0f / 2786 RPM", actualRPM);
            telemetry.addData("Viper Slide Pos", "%d / %d", currentSlidePos, SLIDE_MAX_TICKS);
            telemetry.update();
        }

        drivetrain.stop();
        intakeMotor.setPower(0);
        outtakeMotor.setPower(0);
        viperSlideMotor.setPower(0);
        if (transferMotor != null) transferMotor.setPower(0);
    }
}
