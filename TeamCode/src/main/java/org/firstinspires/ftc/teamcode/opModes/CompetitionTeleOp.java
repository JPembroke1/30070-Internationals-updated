package org.firstinspires.ftc.teamcode.opModes;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.opModes.subClasses.Intake;
import org.firstinspires.ftc.teamcode.opModes.subClasses.Outtake;
import org.firstinspires.ftc.teamcode.opModes.subClasses.RobotHardware;
import org.firstinspires.ftc.teamcode.opModes.subClasses.Turret;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.List;
import java.util.Locale;

@Configurable
@TeleOp(name = "00 - Competition TeleOp", group = "Competition")
public class CompetitionTeleOp extends OpMode {

    private Follower follower;
    private Intake intake;
    private Outtake outtake;
    private Turret turret;
    private RobotHardware robotHardware;
    private Limelight3A limelight;

    private List<LynxModule> allHubs;

    public static double BLUE_GOAL_X = 6.0;
    public static double BLUE_GOAL_Y = 138.0;

    public static double RED_GOAL_X = 138.0;
    public static double RED_GOAL_Y = 138.0;

    public static double BLUE_RESET_X = 24.0;
    public static double BLUE_RESET_Y = 138.0;
    public static double BLUE_RESET_HEADING_DEG = 145.0;

    public static double RED_RESET_X = 120.0;
    public static double RED_RESET_Y = 138.0;
    public static double RED_RESET_HEADING_DEG = 35.0;

    public static double TELEOP_GOAL_X = 6.0;
    public static double TELEOP_GOAL_Y = 138.0;

    public static double TELEOP_RESET_X = 24.0;
    public static double TELEOP_RESET_Y = 138.0;
    public static double TELEOP_RESET_HEADING_DEG = 145.0;

    public static double FAR_TRIANGLE_LEFT_X_IN = 56.0;
    public static double FAR_TRIANGLE_LEFT_Y_IN = 8.5;

    public static double FAR_TRIANGLE_TOP_X_IN = 72.0;
    public static double FAR_TRIANGLE_TOP_Y_IN = 22.0;

    public static double FAR_TRIANGLE_RIGHT_X_IN = 86.0;
    public static double FAR_TRIANGLE_RIGHT_Y_IN = 8.5;

    public static double FAR_ZONE_ENTER_DISTANCE_IN = 8.0;
    public static double FAR_ZONE_EXIT_DISTANCE_IN = 12.0;

    public static double FAR_ZONE_TARGET_TPS = 2750.0;
    public static double FAR_ZONE_HOOD_DISTANCE_CM = 200.0;
    public static double FAR_ZONE_FEEDER_POWER = 0.3;

    private boolean farZoneActive = false;
    private double farZoneDistanceIn = 0.0;

    public static boolean USE_LIMELIGHT = true;
    public static int LIMELIGHT_PIPELINE = 0;
    public static int LIMELIGHT_POLL_RATE_HZ = 100;

    private boolean limelightInitialised = false;
    private boolean limelightConnected = false;
    private boolean limelightRunning = false;
    private boolean limelightHasTarget = false;

    private double limelightTx = 0.0;
    private double limelightTy = 0.0;
    private double limelightTa = 0.0;
    private double limelightTxNC = 0.0;
    private double limelightTyNC = 0.0;

    private double limelightPipelineIndex = -1.0;
    private long limelightMsSinceUpdate = -1;

    private String limelightStatusName = "Unknown";
    private double limelightTempC = 0.0;
    private double limelightCpu = 0.0;
    private int limelightFps = 0;
    private int limelightStatusPipelineIndex = -1;
    private String limelightPipelineType = "Unknown";

    private double limelightCaptureLatency = 0.0;
    private double limelightTargetingLatency = 0.0;
    private double limelightParseLatency = 0.0;
    private double limelightTotalLatency = 0.0;

    private String limelightLastErrorClass = "None";
    private String limelightLastErrorMessage = "None";

    private String allianceLabel = "UNKNOWN";

    private boolean previousG1DpadUp = false;
    private boolean previousG1DpadRight = false;
    private boolean previousLeftBumper = false;

    private boolean previousG2DpadLeft = false;
    private boolean previousG2DpadRight = false;
    private boolean previousG2Square = false;

    private boolean previousSquare = false;
    private boolean previousTriangle = false;
    private boolean previousG2Triangle = false;

    public static boolean START_IN_AUTO_AIM = true;

    private boolean autoAimMode = true;

    public static double TELEOP_TURRET_AIM_OFFSET = -0.00;
    public static double TELEOP_TURRET_AIM_OFFSET_STEP = 0.005;
    public static double TELEOP_TURRET_AIM_OFFSET_MIN = -0.20;
    public static double TELEOP_TURRET_AIM_OFFSET_MAX = 0.20;

    public static double DRIVE_SPEED = 1.0;
    public static double INTAKE_TURN_MULTIPLIER = 0.45;
    public static double FEED_DRIVE_MULTIPLIER = 0.50;

    public static boolean USE_STATIC_TARGET_TPS = false;
    public static double STATIC_TARGET_TPS = 1500.0;

    private boolean shooterEnabled = false;

    public static double SHOOT_TRIGGER_THRESHOLD = 0.2;

    public static double SHOOT_INTAKE_LEFT_POWER = 0.5;
    public static double SHOOT_INTAKE_RIGHT_POWER = 0.5;

    public static double COLLECT_INTAKE_LEFT_POWER = 1.0;
    public static double COLLECT_INTAKE_RIGHT_POWER = 1.0;

    public static boolean USE_POSE_DELTA_VELOCITY = true;

    private Pose previousVelocityPose = null;
    private double previousVelocityTime = 0.0;

    private double estimatedFieldVelocityX = 0.0;
    private double estimatedFieldVelocityY = 0.0;
    private double estimatedFieldSpeed = 0.0;

    @Override
    public void init() {
        configureBulkCaching();
        clearBulkCache();

        applyAllianceFromPoseStorage();

        follower = Constants.createFollower(hardwareMap);

        if (PoseStorage.currentPose != null) {
            follower.setStartingPose(PoseStorage.currentPose);
        } else {
            follower.setStartingPose(getTeleOpResetPose());
        }

        outtake = new Outtake();
        intake = new Intake();
        turret = new Turret();
        robotHardware = new RobotHardware(hardwareMap);

        outtake.init(hardwareMap);
        intake.init(hardwareMap);
        turret.init(hardwareMap);

        initialiseLimelight();

        shooterEnabled = false;
        autoAimMode = START_IN_AUTO_AIM;
        farZoneActive = false;
        farZoneDistanceIn = 0.0;

        applyTeleOpTurretOffset();
        updateTurretTargetFromTeleOpGoal();

        robotHardware.reset_all();
        intake.intakeStop();
        outtake.stopOuttake();

        resetVelocityEstimate(follower.getPose());

        if (!autoAimMode) {
            turret.setForward();
        }

        telemetry.addLine("===== COMPETITION TELEOP INITIALISED =====");
        telemetry.addData("Alliance", allianceLabel);
        telemetry.addData("Goal", format("%.2f", TELEOP_GOAL_X) + ", " + format("%.2f", TELEOP_GOAL_Y));
        telemetry.addData("Reset", format("%.2f", TELEOP_RESET_X) + ", " + format("%.2f", TELEOP_RESET_Y));
        telemetry.addData("Reset Heading", format("%.1f", TELEOP_RESET_HEADING_DEG));
        telemetry.addData("Bulk Caching", "MANUAL");
        telemetry.addData("Drive Input", "Normal FTC joystick signs");
        telemetry.addData("Hood Regression", "Always active from TeleOp loop");
        telemetry.addData("TeleOp Turret Offset", "%.3f", TELEOP_TURRET_AIM_OFFSET);
        telemetry.addData("Limelight Enabled", USE_LIMELIGHT);
        telemetry.addData("Limelight Init", limelightInitialised);
        telemetry.addData("Limelight Connected", limelightConnected);
        telemetry.addData("Limelight Running", limelightRunning);
        telemetry.addData("Limelight Pipeline Requested", LIMELIGHT_PIPELINE);
        telemetry.addData("LL Error Class", limelightLastErrorClass);
        telemetry.addData("LL Error Message", limelightLastErrorMessage);
        telemetry.update();
    }

    @Override
    public void start() {
        clearBulkCache();

        follower.startTeleopDrive();

        shooterEnabled = false;
        autoAimMode = START_IN_AUTO_AIM;
        farZoneActive = false;
        farZoneDistanceIn = 0.0;

        applyAllianceFromPoseStorage();
        applyTeleOpTurretOffset();
        updateTurretTargetFromTeleOpGoal();

        robotHardware.reset_all();
        intake.intakeStop();
        outtake.stopOuttake();

        startLimelight();

        Pose currentPose = follower.getPose();
        resetVelocityEstimate(currentPose);

        double distCM = distanceToTeleOpGoalCM(currentPose);
        updateFarZoneState(currentPose);
        updateHoodRegressionAlwaysOn(distCM);

        if (!autoAimMode) {
            turret.setForward();
        }
    }

    @Override
    public void loop() {
        clearBulkCache();

        updateLimelight();

        handlePoseReset();
        handleTurretModeControls();
        handleGamepad2TurretOffsetControls();
        handleShooterControls();

        applyTeleOpTurretOffset();
        updateTurretTargetFromTeleOpGoal();

        driveRobot();

        follower.update();

        Pose currentPose = follower.getPose();
        PoseStorage.setPose(currentPose);

        updateEstimatedFieldVelocity(currentPose);

        intake.update();

        double distCM = distanceToTeleOpGoalCM(currentPose);

        updateFarZoneState(currentPose);
        updateTurretAim(currentPose);

        updateHoodRegressionAlwaysOn(distCM);
        updateShooterOnlyWhenEnabled(distCM);

        outtake.updatePIDF();

        handleIntakeAndFeedControls();

        updateTelemetry(distCM);
    }

    @Override
    public void stop() {
        clearBulkCache();

        PoseStorage.setPose(follower.getPose());

        shooterEnabled = false;
        autoAimMode = false;
        farZoneActive = false;

        outtake.stopOuttake();
        outtake.updatePIDF();

        intake.intakeStop();
        robotHardware.reset_all();

        turret.setForward();

        stopLimelight();
    }

    private void configureBulkCaching() {
        allHubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
    }

    private void clearBulkCache() {
        if (allHubs == null) {
            return;
        }

        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
    }

    private void initialiseLimelight() {
        resetLimelightData();

        if (!USE_LIMELIGHT) {
            limelightLastErrorClass = "Disabled";
            limelightLastErrorMessage = "USE_LIMELIGHT is false";
            return;
        }

        try {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");

            limelight.setPollRateHz(LIMELIGHT_POLL_RATE_HZ);
            limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
            limelight.start();

            limelightInitialised = true;
            limelightConnected = limelight.isConnected();
            limelightRunning = limelight.isRunning();

            limelightLastErrorClass = "None";
            limelightLastErrorMessage = "None";
        } catch (Exception e) {
            limelight = null;

            limelightInitialised = false;
            limelightConnected = false;
            limelightRunning = false;
            limelightHasTarget = false;

            limelightLastErrorClass = e.getClass().getSimpleName();
            limelightLastErrorMessage = e.getMessage();
        }
    }

    private void startLimelight() {
        if (!USE_LIMELIGHT || limelight == null) {
            return;
        }

        try {
            limelight.setPollRateHz(LIMELIGHT_POLL_RATE_HZ);
            limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
            limelight.start();

            limelightConnected = limelight.isConnected();
            limelightRunning = limelight.isRunning();

            limelightLastErrorClass = "None";
            limelightLastErrorMessage = "None";
        } catch (Exception e) {
            limelightConnected = false;
            limelightRunning = false;
            limelightHasTarget = false;

            limelightLastErrorClass = e.getClass().getSimpleName();
            limelightLastErrorMessage = e.getMessage();
        }
    }

    private void updateLimelight() {
        if (!USE_LIMELIGHT || limelight == null) {
            limelightConnected = false;
            limelightRunning = false;
            limelightHasTarget = false;
            resetLimelightVisionValues();
            return;
        }

        try {
            limelightConnected = limelight.isConnected();
            limelightRunning = limelight.isRunning();
            limelightMsSinceUpdate = limelight.getTimeSinceLastUpdate();

            LLStatus status = limelight.getStatus();

            if (status != null) {
                limelightStatusName = status.getName();
                limelightTempC = status.getTemp();
                limelightCpu = status.getCpu();
                limelightFps = (int) status.getFps();
                limelightStatusPipelineIndex = status.getPipelineIndex();
                limelightPipelineType = status.getPipelineType();
            }

            LLResult result = limelight.getLatestResult();

            if (result != null && result.isValid()) {
                limelightHasTarget = true;

                limelightTx = result.getTx();
                limelightTy = result.getTy();
                limelightTxNC = result.getTxNC();
                limelightTyNC = result.getTyNC();
                limelightTa = result.getTa();
                limelightPipelineIndex = result.getPipelineIndex();

                limelightCaptureLatency = result.getCaptureLatency();
                limelightTargetingLatency = result.getTargetingLatency();
                limelightParseLatency = result.getParseLatency();
                limelightTotalLatency = limelightCaptureLatency + limelightTargetingLatency;
            } else {
                limelightHasTarget = false;
                resetLimelightTargetValuesOnly();
            }

            limelightLastErrorClass = "None";
            limelightLastErrorMessage = "None";
        } catch (Exception e) {
            limelightConnected = false;
            limelightRunning = false;
            limelightHasTarget = false;

            resetLimelightVisionValues();

            limelightLastErrorClass = e.getClass().getSimpleName();
            limelightLastErrorMessage = e.getMessage();
        }
    }

    private void stopLimelight() {
        if (limelight == null) {
            return;
        }

        try {
            limelight.stop();
        } catch (Exception e) {
            limelightLastErrorClass = e.getClass().getSimpleName();
            limelightLastErrorMessage = e.getMessage();
        }

        limelightRunning = false;
        limelightHasTarget = false;
    }

    private void resetLimelightData() {
        limelightInitialised = false;
        limelightConnected = false;
        limelightRunning = false;
        limelightHasTarget = false;

        limelightStatusName = "Unknown";
        limelightTempC = 0.0;
        limelightCpu = 0.0;
        limelightFps = 0;
        limelightStatusPipelineIndex = -1;
        limelightPipelineType = "Unknown";

        resetLimelightVisionValues();

        limelightLastErrorClass = "None";
        limelightLastErrorMessage = "None";
    }

    private void resetLimelightVisionValues() {
        limelightMsSinceUpdate = -1;
        limelightPipelineIndex = -1.0;
        resetLimelightTargetValuesOnly();
    }

    private void resetLimelightTargetValuesOnly() {
        limelightTx = 0.0;
        limelightTy = 0.0;
        limelightTxNC = 0.0;
        limelightTyNC = 0.0;
        limelightTa = 0.0;

        limelightCaptureLatency = 0.0;
        limelightTargetingLatency = 0.0;
        limelightParseLatency = 0.0;
        limelightTotalLatency = 0.0;
    }

    private void applyAllianceFromPoseStorage() {
        if (PoseStorage.isRed()) {
            allianceLabel = "RED";

            TELEOP_GOAL_X = RED_GOAL_X;
            TELEOP_GOAL_Y = RED_GOAL_Y;

            TELEOP_RESET_X = RED_RESET_X;
            TELEOP_RESET_Y = RED_RESET_Y;
            TELEOP_RESET_HEADING_DEG = RED_RESET_HEADING_DEG;

            return;
        }

        if (PoseStorage.isBlue()) {
            allianceLabel = "BLUE";

            TELEOP_GOAL_X = BLUE_GOAL_X;
            TELEOP_GOAL_Y = BLUE_GOAL_Y;

            TELEOP_RESET_X = BLUE_RESET_X;
            TELEOP_RESET_Y = BLUE_RESET_Y;
            TELEOP_RESET_HEADING_DEG = BLUE_RESET_HEADING_DEG;

            return;
        }

        allianceLabel = "UNKNOWN - DEFAULT BLUE";

        TELEOP_GOAL_X = BLUE_GOAL_X;
        TELEOP_GOAL_Y = BLUE_GOAL_Y;

        TELEOP_RESET_X = BLUE_RESET_X;
        TELEOP_RESET_Y = BLUE_RESET_Y;
        TELEOP_RESET_HEADING_DEG = BLUE_RESET_HEADING_DEG;
    }

    private void driveRobot() {
        double forward = -gamepad1.left_stick_y * DRIVE_SPEED;
        double strafe = -gamepad1.left_stick_x * DRIVE_SPEED;
        double turn = -gamepad1.right_stick_x * DRIVE_SPEED;

        if (isCollectIntakeActive()) {
            turn *= INTAKE_TURN_MULTIPLIER;
        }

        if (isFeedRequested()) {
            forward *= FEED_DRIVE_MULTIPLIER;
            strafe *= FEED_DRIVE_MULTIPLIER;
            turn *= FEED_DRIVE_MULTIPLIER;
        }

        follower.setTeleOpDrive(forward, strafe, turn);
    }

    private void handleTurretModeControls() {
        boolean currentLeftBumper = gamepad1.left_bumper;
        boolean currentDpadUp = gamepad1.dpad_up;

        if (currentLeftBumper && !previousLeftBumper) {
            autoAimMode = !autoAimMode;

            if (!autoAimMode) {
                turret.setForward();
            }
        }

        if (currentDpadUp && !previousG1DpadUp) {
            autoAimMode = true;
            updateTurretTargetFromTeleOpGoal();
        }

        previousLeftBumper = currentLeftBumper;
        previousG1DpadUp = currentDpadUp;
    }

    private void updateTurretAim(Pose currentPose) {
        if (autoAimMode) {
            turret.aimTurret(
                    currentPose,
                    estimatedFieldVelocityX,
                    estimatedFieldVelocityY
            );
        } else {
            turret.setForward();
        }
    }

    private void handleGamepad2TurretOffsetControls() {
        boolean currentG2DpadLeft = gamepad2.dpad_left;
        boolean currentG2DpadRight = gamepad2.dpad_right;
        boolean currentG2Square = gamepad2.x;

        if (currentG2DpadLeft && !previousG2DpadLeft) {
            TELEOP_TURRET_AIM_OFFSET -= TELEOP_TURRET_AIM_OFFSET_STEP;
            TELEOP_TURRET_AIM_OFFSET = clamp(
                    TELEOP_TURRET_AIM_OFFSET,
                    TELEOP_TURRET_AIM_OFFSET_MIN,
                    TELEOP_TURRET_AIM_OFFSET_MAX
            );
        }

        if (currentG2DpadRight && !previousG2DpadRight) {
            TELEOP_TURRET_AIM_OFFSET += TELEOP_TURRET_AIM_OFFSET_STEP;
            TELEOP_TURRET_AIM_OFFSET = clamp(
                    TELEOP_TURRET_AIM_OFFSET,
                    TELEOP_TURRET_AIM_OFFSET_MIN,
                    TELEOP_TURRET_AIM_OFFSET_MAX
            );
        }

        if (currentG2Square && !previousG2Square) {
            TELEOP_TURRET_AIM_OFFSET = 0.0;
        }

        previousG2DpadLeft = currentG2DpadLeft;
        previousG2DpadRight = currentG2DpadRight;
        previousG2Square = currentG2Square;
    }

    private void applyTeleOpTurretOffset() {
        Turret.AIM_OFFSET = TELEOP_TURRET_AIM_OFFSET;
    }

    private void handleShooterControls() {
        boolean currentSquare = gamepad1.x;
        boolean currentTriangle = gamepad1.y;
        boolean currentG2Triangle = gamepad2.y;

        if (currentSquare && !previousSquare) {
            shooterEnabled = true;
        }

        boolean gamepad1TrianglePressed = currentTriangle && !previousTriangle;
        boolean gamepad2TrianglePressed = currentG2Triangle && !previousG2Triangle;

        if (gamepad1TrianglePressed || gamepad2TrianglePressed) {
            resetShooterIntakeHoodAndTurret();
        }

        previousSquare = currentSquare;
        previousTriangle = currentTriangle;
        previousG2Triangle = currentG2Triangle;
    }

    private void resetShooterIntakeHoodAndTurret() {
        shooterEnabled = false;
        autoAimMode = false;
        farZoneActive = false;

        outtake.stopOuttake();
        intake.intakeStop();

        robotHardware.reset_all();

        turret.setForward();
    }

    private void handlePoseReset() {
        boolean currentDpadRight = gamepad1.dpad_right;

        if (currentDpadRight && !previousG1DpadRight) {
            Pose resetPose = getTeleOpResetPose();

            follower.setPose(resetPose);
            PoseStorage.setPose(resetPose);

            resetVelocityEstimate(resetPose);

            autoAimMode = true;
            updateTurretTargetFromTeleOpGoal();
        }

        previousG1DpadRight = currentDpadRight;
    }

    private void updateHoodRegressionAlwaysOn(double distCM) {
        if (farZoneActive) {
            robotHardware.linearHoodRegression(FAR_ZONE_HOOD_DISTANCE_CM);
        } else {
            robotHardware.linearHoodRegression(distCM);
        }
    }

    private void updateShooterOnlyWhenEnabled(double distCM) {
        if (shooterEnabled) {
            if (farZoneActive) {
                outtake.setFarZoneTargetTPS(FAR_ZONE_TARGET_TPS);
            } else {
                if (USE_STATIC_TARGET_TPS) {
                    outtake.setTargetTPS(STATIC_TARGET_TPS);
                } else {
                    outtake.linearRegression(distCM);
                }
            }
        } else {
            outtake.stopOuttake();
        }
    }

    private void handleIntakeAndFeedControls() {
        if (isFeedRequested() && shooterEnabled) {
            robotHardware.release();

            if (farZoneActive) {
                intake.intake(FAR_ZONE_FEEDER_POWER, FAR_ZONE_FEEDER_POWER);
            } else {
                intake.intake(SHOOT_INTAKE_LEFT_POWER, SHOOT_INTAKE_RIGHT_POWER);
            }

            return;
        }

        if (isCollectIntakeActive()) {
            robotHardware.block();
            intake.intake(COLLECT_INTAKE_LEFT_POWER, COLLECT_INTAKE_RIGHT_POWER);
            return;
        }

        robotHardware.block();
        intake.intakeStop();
    }

    private boolean isCollectIntakeActive() {
        return gamepad1.right_bumper;
    }

    private boolean isFeedRequested() {
        return gamepad1.right_trigger > SHOOT_TRIGGER_THRESHOLD;
    }

    private void updateFarZoneState(Pose robotPose) {
        if (robotPose == null) {
            farZoneActive = false;
            farZoneDistanceIn = 0.0;
            return;
        }

        farZoneDistanceIn = distanceToTriangleEdges(
                robotPose.getX(),
                robotPose.getY()
        );

        if (!farZoneActive && farZoneDistanceIn <= FAR_ZONE_ENTER_DISTANCE_IN) {
            farZoneActive = true;
        } else if (farZoneActive && farZoneDistanceIn >= FAR_ZONE_EXIT_DISTANCE_IN) {
            farZoneActive = false;
        }
    }

    private double distanceToTriangleEdges(double px, double py) {
        double distanceLeftToTop = distanceToLineSegment(
                px,
                py,
                FAR_TRIANGLE_LEFT_X_IN,
                FAR_TRIANGLE_LEFT_Y_IN,
                FAR_TRIANGLE_TOP_X_IN,
                FAR_TRIANGLE_TOP_Y_IN
        );

        double distanceTopToRight = distanceToLineSegment(
                px,
                py,
                FAR_TRIANGLE_TOP_X_IN,
                FAR_TRIANGLE_TOP_Y_IN,
                FAR_TRIANGLE_RIGHT_X_IN,
                FAR_TRIANGLE_RIGHT_Y_IN
        );

        double distanceRightToLeft = distanceToLineSegment(
                px,
                py,
                FAR_TRIANGLE_RIGHT_X_IN,
                FAR_TRIANGLE_RIGHT_Y_IN,
                FAR_TRIANGLE_LEFT_X_IN,
                FAR_TRIANGLE_LEFT_Y_IN
        );

        return Math.min(
                distanceLeftToTop,
                Math.min(distanceTopToRight, distanceRightToLeft)
        );
    }

    private double distanceToLineSegment(
            double px,
            double py,
            double ax,
            double ay,
            double bx,
            double by
    ) {
        double abX = bx - ax;
        double abY = by - ay;

        double apX = px - ax;
        double apY = py - ay;

        double abLengthSquared = (abX * abX) + (abY * abY);

        if (abLengthSquared == 0.0) {
            return Math.hypot(px - ax, py - ay);
        }

        double t = ((apX * abX) + (apY * abY)) / abLengthSquared;
        t = clamp(t, 0.0, 1.0);

        double closestX = ax + (t * abX);
        double closestY = ay + (t * abY);

        return Math.hypot(px - closestX, py - closestY);
    }

    private void updateEstimatedFieldVelocity(Pose currentPose) {
        if (!USE_POSE_DELTA_VELOCITY || currentPose == null) {
            estimatedFieldVelocityX = 0.0;
            estimatedFieldVelocityY = 0.0;
            estimatedFieldSpeed = 0.0;
            return;
        }

        double currentTime = getRuntime();

        if (previousVelocityPose == null) {
            resetVelocityEstimate(currentPose);
            return;
        }

        double dt = currentTime - previousVelocityTime;

        if (dt <= 0.001) {
            estimatedFieldVelocityX = 0.0;
            estimatedFieldVelocityY = 0.0;
            estimatedFieldSpeed = 0.0;
            return;
        }

        double dx = currentPose.getX() - previousVelocityPose.getX();
        double dy = currentPose.getY() - previousVelocityPose.getY();

        estimatedFieldVelocityX = dx / dt;
        estimatedFieldVelocityY = dy / dt;
        estimatedFieldSpeed = Math.hypot(
                estimatedFieldVelocityX,
                estimatedFieldVelocityY
        );

        previousVelocityPose = currentPose;
        previousVelocityTime = currentTime;
    }

    private void resetVelocityEstimate(Pose pose) {
        previousVelocityPose = pose;
        previousVelocityTime = getRuntime();

        estimatedFieldVelocityX = 0.0;
        estimatedFieldVelocityY = 0.0;
        estimatedFieldSpeed = 0.0;
    }

    private Pose getTeleOpGoalPose() {
        return new Pose(
                TELEOP_GOAL_X,
                TELEOP_GOAL_Y,
                0
        );
    }

    private Pose getTeleOpResetPose() {
        return new Pose(
                TELEOP_RESET_X,
                TELEOP_RESET_Y,
                Math.toRadians(TELEOP_RESET_HEADING_DEG)
        );
    }

    private void updateTurretTargetFromTeleOpGoal() {
        turret.setTargetPose(getTeleOpGoalPose());
    }

    private double distanceToTeleOpGoalCM(Pose robotPose) {
        if (robotPose == null) {
            return 0.0;
        }

        Pose goalPose = getTeleOpGoalPose();

        double dx = goalPose.getX() - robotPose.getX();
        double dy = goalPose.getY() - robotPose.getY();

        return Math.hypot(dx, dy) * 2.54;
    }

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private String format(String pattern, double value) {
        return String.format(Locale.US, pattern, value);
    }

    private void updateTelemetry(double distCM) {
        boolean atSpeed = outtake.isAtSpeed(0.95);

        String shooterState = shooterEnabled ? "ON" : "OFF";
        String readyState = atSpeed ? "READY" : "SPIN UP";
        String turretState = autoAimMode ? "AUTO" : "FORWARD";
        String feedState = isFeedRequested() ? "FEED" : "IDLE";
        String collectState = isCollectIntakeActive() ? "COLLECT" : "IDLE";
        String limelightState = limelightHasTarget ? "TARGET" : "NO TARGET";
        String farZoneState = farZoneActive ? "FAR ZONE" : "NORMAL";
        String shooterMode = farZoneActive ? "FAR FIXED" : "REGRESSION";
        String hoodMode = farZoneActive ? "FAR HOOD" : "REGRESSION HOOD";

        telemetry.addLine("===== DRIVER HUD =====");

        telemetry.addLine(
                allianceLabel +
                        " | SHOOTER:" + shooterState +
                        " | " + readyState +
                        " | AIM:" + turretState
        );

        telemetry.addLine(
                "FEED:" + feedState +
                        " | INTAKE:" + collectState +
                        " | ZONE:" + farZoneState
        );

        telemetry.addLine("");

        telemetry.addLine("===== SHOOTER / HOOD =====");

        telemetry.addLine(
                "SHOOTER:" + shooterMode +
                        " | HOOD:" + hoodMode +
                        " | DIST:" + format("%.0f", distCM) + "cm"
        );

        telemetry.addLine(
                "TPS:" + format("%.0f", Outtake.currentTPS) +
                        "/" + format("%.0f", Outtake.target) +
                        " | READY:" + atSpeed
        );

        telemetry.addLine(
                "FAR TPS:" + format("%.0f", FAR_ZONE_TARGET_TPS) +
                        " | FAR EDGE:" + format("%.1f", farZoneDistanceIn) + "in"
        );

        telemetry.addLine("");

        telemetry.addLine("===== AIMING =====");

        telemetry.addLine(
                "GOAL:" + format("%.1f", TELEOP_GOAL_X) +
                        "," + format("%.1f", TELEOP_GOAL_Y) +
                        " | TELE OFFSET:" + format("%.3f", TELEOP_TURRET_AIM_OFFSET)
        );

        telemetry.addLine(
                "ACTIVE OFFSET:" + format("%.3f", Turret.AIM_OFFSET) +
                        " | STEP:" + format("%.3f", TELEOP_TURRET_AIM_OFFSET_STEP)
        );

        telemetry.addLine(
                "OFFSET RANGE:" + format("%.3f", TELEOP_TURRET_AIM_OFFSET_MIN) +
                        " to " + format("%.3f", TELEOP_TURRET_AIM_OFFSET_MAX) +
                        " | FIELD SPEED:" + format("%.1f", estimatedFieldSpeed) + "in/s"
        );

        telemetry.addLine("");

        telemetry.addLine("===== LIMELIGHT =====");

        telemetry.addLine(
                "STATE:" + limelightState +
                        " | INIT:" + limelightInitialised +
                        " | CONN:" + limelightConnected +
                        " | RUN:" + limelightRunning
        );

        telemetry.addLine(
                "NAME:" + limelightStatusName +
                        " | FPS:" + limelightFps +
                        " | CPU:" + format("%.1f", limelightCpu) + "%"
        );

        telemetry.addLine(
                "TEMP:" + format("%.1f", limelightTempC) +
                        "C | PIPE:" + limelightStatusPipelineIndex +
                        " | TYPE:" + limelightPipelineType
        );

        telemetry.addLine(
                "TX:" + format("%.2f", limelightTx) +
                        " | TXNC:" + format("%.2f", limelightTxNC) +
                        " | TY:" + format("%.2f", limelightTy) +
                        " | TYNC:" + format("%.2f", limelightTyNC)
        );

        telemetry.addLine(
                "TA:" + format("%.2f", limelightTa) +
                        " | RESULT PIPE:" + format("%.0f", limelightPipelineIndex) +
                        " | AGE:" + limelightMsSinceUpdate + "ms"
        );

        telemetry.addLine(
                "LAT:" + format("%.1f", limelightTotalLatency) +
                        "ms | CAP:" + format("%.1f", limelightCaptureLatency) +
                        " | TAR:" + format("%.1f", limelightTargetingLatency) +
                        " | PARSE:" + format("%.1f", limelightParseLatency)
        );

        telemetry.addLine(
                "ERROR:" + limelightLastErrorClass +
                        " | " + limelightLastErrorMessage
        );

        telemetry.addLine("");

        telemetry.addLine("===== INTAKE SENSOR / LED =====");

        telemetry.addLine(
                "RAW:" + Intake.rawSensorState +
                        " | TRIGGERED:" + Intake.sensorTriggered +
                        " | LED:" + format("%.3f", Intake.lastLedPosition)
        );

        telemetry.addLine(
                "SENSOR HIGH TRIG:" + Intake.sensorTriggeredWhenHigh +
                        " | LED TEST:" + Intake.ledTestMode
        );

        telemetry.addLine("");

        telemetry.addLine("===== DRIVE =====");

        telemetry.addLine("Drive Input: Normal FTC joystick signs");
        telemetry.addLine("Cross/Square/Triangle/Circle names treated as PlayStation layout");

        telemetry.update();
    }
}