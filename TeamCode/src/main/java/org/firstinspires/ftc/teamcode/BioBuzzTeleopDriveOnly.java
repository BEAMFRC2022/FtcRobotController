package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

@TeleOp(name = "BioBuzz Teleop Drive Only", group = "TeleOp")
public class BioBuzzTeleopDriveOnly extends LinearOpMode {

    public static final String VERSION = "1.04";

    double speed_fast = 0.8;
    double speed_slow = 0.5;
    
    double SAFE_DRIVE_SPEED   = speed_fast;
    double SAFE_STRAFE_SPEED  = speed_fast;
    double SAFE_YAW_SPEED     = speed_fast;
    double HEADING_HOLD_TIME  = 10.0;

    ElapsedTime stopTime = new ElapsedTime();
    boolean autoHeading  = false;

    // Limelight camera hardware (enabled on Drive Only robot)
    private Limelight3A limelight = null;
    private static final boolean ENABLE_LIMELIGHT = true;

    // Configuration loaded from Control Hub storage (no recompile needed for tuning)
    private BioBuzzConfig config;

    // Instance of SimplifiedOdometryRobot helper
    SimplifiedOdometryRobot robot = new SimplifiedOdometryRobot(this);

    @Override
    public void runOpMode() {
        // Load configuration from Control Hub
        config = BioBuzzConfig.load();

        // Initialize drive hardware & telemetry
        robot.initialize(true);

        // Set telemetry transmission interval for smooth updates
        telemetry.setMsTransmissionInterval(11);

        // Wait for driver to press start while initializing Limelight
        while (opModeInInit()) {
            if (ENABLE_LIMELIGHT && limelight == null) {
                try {
                    limelight = hardwareMap.get(Limelight3A.class, "limelight");
                    limelight.pipelineSwitch(0);
                    limelight.start();
                    telemetry.addData("Limelight Status", "Initialized Successfully!");
                } catch (Exception e) {
                    telemetry.addData("Limelight Status", "Waiting for Limelight (Check DS Config)...");
                }
            } else if (ENABLE_LIMELIGHT) {
                LLStatus status = limelight.getStatus();
                if (status != null) {
                    telemetry.addData("Limelight Status", "Connected (FPS: %d, Temp: %.1f°C)", (int)status.getFps(), status.getTemp());
                } else {
                    telemetry.addData("Limelight Status", "Connected & Ready");
                }
            } else {
                telemetry.addData("Limelight Status", "Disabled (Camera not enabled in code)");
            }

            telemetry.addData("Version", VERSION);
            telemetry.addData("Limelight", ENABLE_LIMELIGHT ? "Enabled" : "Disabled (Camera not enabled in code)");
            telemetry.addData(">", "Touch Play to drive BioBuzz (Drive Only)");
            telemetry.addData("Drive Motors", robot.frontleftmotor != null ? "Connected" : "NOT FOUND (check config)");

            robot.readSensors();
            telemetry.update();
        }

        waitForStart();

        while (opModeIsActive()) {
            robot.readSensors();

            // Reset gyro heading on gamepad1 options + share
            if (gamepad1.options && gamepad1.share) {
                robot.resetOdometry();
            }

            // DRIVING SECTION ----------------------------------------------------------------------
            // Forward: gamepad1.left_stick_y, Strafe: -gamepad1.left_stick_x, Turn: -gamepad1.right_stick_x
            double drive  =  gamepad1.left_stick_y * SAFE_DRIVE_SPEED;
            double strafe = -gamepad1.left_stick_x * SAFE_STRAFE_SPEED;
            double yaw    = -gamepad1.right_stick_x * SAFE_YAW_SPEED;

            // Orthogonal DPAD movements
            if (gamepad1.dpad_left) {
                strafe = SAFE_DRIVE_SPEED / 2.0;
            } else if (gamepad1.dpad_right) {
                strafe = -SAFE_DRIVE_SPEED / 2.0;
            } else if (gamepad1.dpad_up) {
                drive = -SAFE_DRIVE_SPEED / 2.0;
            } else if (gamepad1.dpad_down) {
                drive = SAFE_STRAFE_SPEED / 2.0;
            }

            // LIMELIGHT VISION NAVIGATION & AUTO-AIM
            LLResult result = null;
            boolean autoAiming   = ENABLE_LIMELIGHT && gamepad1.b; // Hold Gamepad 1 B to auto-aim at target (Tags 38-41)
            boolean autoApproach = ENABLE_LIMELIGHT && gamepad1.a; // Hold Gamepad 1 A to auto-approach target

            if (limelight != null) {
                result = limelight.getLatestResult();
            }

            String currentMode = "Manual Driving";

            if (result != null && result.isValid()) {
                double tx = result.getTx(); // Horizontal angle error
                double ty = result.getTy(); // Vertical angle error
                Pose3D botpose = result.getBotpose();

                if (autoAiming) {
                    double Kp_turn = config.kpTurn; // Smooth turning gain from config
                    yaw = Range.clip(-tx * Kp_turn, -0.4, 0.4); // Capped at 40% power
                    autoHeading = false;
                    currentMode = "Auto-Aiming (Holding B)";
                } else if (autoApproach) {
                    double targetTy = config.targetTy; // Target vertical angle from config
                    double Kp_drive = config.kpDrive; 
                    double Kp_turn  = config.kpTurn;  
                    
                    // Inverted sign: if ty < targetTy (too close), drive back (positive drive). 
                    // If ty > targetTy (too far), drive forward (negative drive).
                    drive = Range.clip((targetTy - ty) * Kp_drive, -config.maxAutoSpeed, config.maxAutoSpeed);
                    yaw   = Range.clip(-tx * Kp_turn, -config.maxAutoSpeed, config.maxAutoSpeed);
                    
                    autoHeading = false;
                    currentMode = "Auto-Approaching (Holding A)";
                }

                telemetry.addData("Vision Target", "VALID (AprilTag Found)");
                telemetry.addData("TX (Heading Error)", "%.2f deg", tx);
                telemetry.addData("TY (Distance Error)", "%.2f deg", ty);
                if (botpose != null) {
                    telemetry.addData("Robot Field Position", "X: %.2f, Y: %.2f", botpose.getPosition().x, botpose.getPosition().y);
                }
            } else {
                if (limelight == null) {
                    telemetry.addData("Vision Status", "Limelight Not Configured");
                } else {
                    telemetry.addData("Vision Status", "Searching for Target (Tags 38-41)...");
                }
            }

            // Heading Hold Logic when not auto-aiming/turning
            if (!autoAiming && !autoApproach) {
                if (Math.abs(yaw) > 0.05) {
                    autoHeading = false;
                } else {
                    if (!autoHeading && Math.abs(robot.getTurnRate()) < 2.0) {
                        robot.yawController.reset(robot.getHeading());
                        autoHeading = true;
                    }
                }

                if (autoHeading) {
                    yaw = robot.yawController.getOutput(robot.getHeading());
                }
            }

            // Speed toggles (Y / A buttons when not auto-aiming/approaching)
            if (!autoAiming && !autoApproach) {
                if (gamepad1.y) {
                    SAFE_DRIVE_SPEED = speed_slow;
                    SAFE_STRAFE_SPEED = speed_slow;
                    SAFE_YAW_SPEED = speed_slow;
                } else if (gamepad1.a) {
                    SAFE_DRIVE_SPEED = speed_fast;
                    SAFE_STRAFE_SPEED = speed_fast;
                    SAFE_YAW_SPEED = speed_fast;
                }
            }

            // Drive the Mecanum wheels
            robot.moveRobot(drive, strafe, yaw);

            // Gyro drift reset timer
            if ((drive == 0) && (strafe == 0) && (yaw == 0)) {
                if (stopTime.time() > HEADING_HOLD_TIME) {
                    robot.yawController.reset(robot.getHeading());
                }
            } else {
                stopTime.reset();
            }

            // Drive Telemetry
            telemetry.addData("Version", VERSION);
            telemetry.addData("Drive Mode", currentMode);
            telemetry.addData("Config targetTy", config.targetTy);
            telemetry.addData("Limelight", ENABLE_LIMELIGHT ? "Enabled" : "Disabled");
            telemetry.addData("Drive Motors (FL, BL, FR, BR)", "%.2f, %.2f, %.2f, %.2f", 
                    robot.frontLeftPower, robot.backLeftPower, robot.frontRightPower, robot.backRightPower);
            telemetry.addData("Drive Sticks (Y, X, Yaw)", "%.2f, %.2f, %.2f", drive, strafe, yaw);
            telemetry.update();
        }
    }
}
