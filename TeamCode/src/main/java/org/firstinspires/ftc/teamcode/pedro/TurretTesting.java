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

    @Override
    public void runOpMode() {
        // Pedro Pathing Drivetrain initialization
        Drivetrain drivetrain = Constants.createDrivetrain(hardwareMap);

        // 5-turn servo (1800 deg) with 28T -> 80T gear reduction (2.857:1)
        // 360 deg turret (+/- 180 deg) = 0.5714 range centered at 0.50
        final double SERVO_MIN = 0.214;
        final double SERVO_MAX = 0.786;
        final double DEADBAND = 0.10; // 10% deadband to prevent controller stick drift

        // Hardcoded tuned values
        final double MAX_SERVO_SPEED = 0.14;
        final double OUTTAKE_TARGET_VELOCITY = 1300.0; // ~2786 RPM
        final double TICKS_PER_REV = 28.0;

        double currentServoPos = 0.50;
        double previousServoPos = -1.0;

        DcMotor intakeMotor = hardwareMap.get(DcMotor.class, "intake");
        DcMotorEx outtakeMotor = hardwareMap.get(DcMotorEx.class, "outtake");

        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtakeMotor.setVelocityPIDFCoefficients(15.0, 0.5, 0.0, 13.0);
        outtakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        ServoImplEx turretServoOne = hardwareMap.get(ServoImplEx.class, "turretServoOne");
        ServoImplEx turretServoTwo = hardwareMap.get(ServoImplEx.class, "turretServoTwo");

        PwmControl.PwmRange goBildaRange = new PwmControl.PwmRange(500, 2500);
        turretServoOne.setPwmRange(goBildaRange);
        turretServoTwo.setPwmRange(goBildaRange);

        turretServoOne.setDirection(Servo.Direction.REVERSE);
        turretServoTwo.setDirection(Servo.Direction.REVERSE);

        turretServoOne.setPosition(currentServoPos);
        turretServoTwo.setPosition(currentServoPos);

        ElapsedTime timer = new ElapsedTime();

        waitForStart();
        timer.reset();

        while (opModeIsActive()) {
            double dt = Math.min(timer.seconds(), 0.05);
            timer.reset();

            // Drivetrain controls with deadband (prevents stick drift from sticking drive on)
            double rawForward = -gamepad1.left_stick_y;
            double rawStrafe = -gamepad1.left_stick_x;
            double rawTurn = -gamepad1.right_stick_x;

            double forward = Math.abs(rawForward) > DEADBAND ? rawForward : 0.0;
            double strafe = Math.abs(rawStrafe) > DEADBAND ? rawStrafe : 0.0;
            double turn = Math.abs(rawTurn) > DEADBAND ? rawTurn : 0.0;

            drivetrain.drive(new DrivePowers(forward, strafe, turn), true);

            // Intake control (left bumper on gamepad1 or gamepad2)
            boolean intakeActive = gamepad1.left_bumper || gamepad2.left_bumper;
            intakeMotor.setPower(intakeActive ? 1.0 : 0.0);

            // Outtake velocity control (right trigger on gamepad1 or gamepad2)
            double triggerVal = Math.max(gamepad1.right_trigger, gamepad2.right_trigger);
            if (triggerVal > DEADBAND) {
                outtakeMotor.setVelocity(OUTTAKE_TARGET_VELOCITY);
            } else {
                outtakeMotor.setPower(0);
            }

            // Turret control: Gamepad 2 Left Stick X (if active) or Gamepad 1 D-Pad Left/Right
            double turretStick = 0.0;
            if (Math.abs(gamepad2.left_stick_x) > DEADBAND) {
                turretStick = gamepad2.left_stick_x;
            } else if (gamepad1.dpad_right) {
                turretStick = 1.0;
            } else if (gamepad1.dpad_left) {
                turretStick = -1.0;
            }

            if (Math.abs(turretStick) > DEADBAND) {
                currentServoPos += Math.signum(turretStick) * MAX_SERVO_SPEED * dt;
                currentServoPos = Range.clip(currentServoPos, SERVO_MIN, SERVO_MAX);
            }

            // Only send hardware servo position updates when position actually changes
            if (Math.abs(currentServoPos - previousServoPos) > 1e-4) {
                turretServoOne.setPosition(currentServoPos);
                turretServoTwo.setPosition(currentServoPos);
                previousServoPos = currentServoPos;
            }

            // Telemetry
            double currentAngleDeg = (currentServoPos - 0.50) * 630.0;
            double actualRPM = (outtakeMotor.getVelocity() / TICKS_PER_REV) * 60.0;

            telemetry.addData("Drive Forward", "%.2f", forward);
            telemetry.addData("Drive Strafe", "%.2f", strafe);
            telemetry.addData("Drive Turn", "%.2f", turn);
            telemetry.addData("Turret Angle (deg)", "%.1f", currentAngleDeg);
            telemetry.addData("Outtake Actual RPM", "%.0f / 2786 RPM", actualRPM);
            telemetry.update();
        }

        drivetrain.stop();
        intakeMotor.setPower(0);
        outtakeMotor.setPower(0);
    }
}
