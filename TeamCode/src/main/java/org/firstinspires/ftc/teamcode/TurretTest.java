package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import java.util.List;

@TeleOp(name = "Eyeballs Auto Tracking")
public class TurretTest extends LinearOpMode {

    @Override
    public void runOpMode() {

        // ==================================
        // 1. HARDWARE CONFIGURATION
        // ==================================

        DcMotorEx flywheel = hardwareMap.get(
                DcMotorEx.class, "flywheel"
        );

        DcMotorEx turretdrivemotor = hardwareMap.get(
                DcMotorEx.class, "turretdrivemotor"
        );

        Limelight3A limelight = hardwareMap.get(
                Limelight3A.class, "limelight"
        );


        // ==================================
        // 2. MOTOR CONFIGURATION
        // ==================================

        flywheel.setDirection(DcMotor.Direction.REVERSE);

        turretdrivemotor.setDirection(
                DcMotor.Direction.REVERSE
        );

        flywheel.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );

        turretdrivemotor.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER
        );

        turretdrivemotor.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );

        flywheel.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );


        // ==================================
        // 3. LIMELIGHT CONFIGURATION
        // ==================================

        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);
        limelight.start();


        // ==================================
        // 4. TRACKING VARIABLES
        // ==================================

        boolean autoTracking = false;
        boolean previousA = false;

        double kp = 0.025;

        double deadband = 2;

        double maxPower = 1;

        double minPower = 0.15;


        telemetry.addLine("Eyeballs Ready!");
        telemetry.addLine("Press A to toggle tracking");
        telemetry.update();

        waitForStart();


        // ==================================
        // 5. MAIN CONTROL LOOP
        // ==================================

        while (opModeIsActive()) {

            // ----------------------------------
            // AUTOMATIC TRACKING TOGGLE
            // ----------------------------------

            if (gamepad1.a && !previousA) {
                autoTracking = !autoTracking;
            }

            previousA = gamepad1.a;


            // ----------------------------------
            // LIMELIGHT DETECTION
            // ----------------------------------

            LLResult result = limelight.getLatestResult();

            double txSum = 0;

            int validTagCount = 0;

            boolean targetFound = false;

            double averageTX = 0;

            if (result != null && result.isValid()) {

                List<LLResultTypes.FiducialResult> tags =
                        result.getFiducialResults();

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
            // TURRET CONTROL
            // ----------------------------------

            double turretPower = 0;

            if (autoTracking) {

                if (targetFound) {

                    // Calculate proportional correction.
                    if (Math.abs(averageTX) > deadband) {

                        turretPower = kp * averageTX;

                        // Limit maximum movement power.
                        turretPower = Math.max(
                                -maxPower,
                                Math.min(maxPower, turretPower)
                        );

                        // Overcome static friction.
                        if (Math.abs(turretPower) < minPower) {

                            turretPower =
                                    Math.copySign(
                                            minPower,
                                            turretPower
                                    );
                        }
                    }

                } else {

                    // No target: STOP.
                    turretPower = 0;
                }

            } else {

                // Manual control.
                turretPower =
                        gamepad1.left_trigger
                                - gamepad1.right_trigger;
            }

            turretdrivemotor.setPower(turretPower);


            // ----------------------------------
            // FLYWHEEL CONTROL
            // ----------------------------------

            double flywheelPower = gamepad1.right_stick_y;

            flywheel.setPower(flywheelPower);


            // ----------------------------------
            // ENCODER INFORMATION
            // ----------------------------------

            int turretTicks =
                    turretdrivemotor.getCurrentPosition();

            double turretVelocity =
                    turretdrivemotor.getVelocity();

            double flywheelVelocity =
                    flywheel.getVelocity();


            // ----------------------------------
            // TELEMETRY
            // ----------------------------------

            telemetry.addData(
                    "Automatic Tracking",
                    autoTracking ? "ENABLED" : "DISABLED"
            );

            telemetry.addData(
                    "Target Found",
                    targetFound
            );

            telemetry.addData(
                    "Tags Detected",
                    validTagCount
            );

            if (targetFound) {

                telemetry.addData(
                        "Average TX",
                        "%.2f degrees",
                        averageTX
                );
            }

            telemetry.addData(
                    "Turret Power",
                    "%.3f",
                    turretPower
            );

            telemetry.addData(
                    "Turret Encoder",
                    turretTicks
            );

            telemetry.addData(
                    "Turret Velocity",
                    turretVelocity
            );

            telemetry.addData(
                    "Flywheel Power",
                    flywheelPower
            );

            telemetry.addData(
                    "Flywheel Velocity",
                    flywheelVelocity
            );

            telemetry.update();
        }

        // ==================================
        // 6. CLEANUP
        // ==================================

        turretdrivemotor.setPower(0);
        flywheel.setPower(0);

        limelight.stop();
    }
}
//pls add rotation limit code thx