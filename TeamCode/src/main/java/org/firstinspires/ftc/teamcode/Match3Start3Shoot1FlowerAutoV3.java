package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/*
 * Match3Start3Shoot1FlowerAutoV3
 * -----------------------------------------------------------------------------
 * Match 3 Autonomous OpMode for Start 3 position (the hive-down side).
 * From Start 3 our own alliance's hive tags are not visible at the start, so during INIT
 * (Pipeline 0, all tags) the only tags seen belong to the OPPOSING alliance. Our alliance
 * is set to the opposite of the last color seen.
 * After START, switches to our alliance's pipeline and waits up to 10 seconds for our hive
 * to rise (at least 3 of our tags appear).
 *   - Hive rises:       shoot, get pollen at the Start 3 flower (flower bar GATHERING,
 *                       intake on, drive hard into the flower, back off 1/4 in., 4 bar cycles), return to
 *                       the shoot position, shoot a 2nd time, park. Both shots are taken
 *                       1 in. off the back wall, turned to 85 deg (steps 2 and 14).
 *   - Hive never rises: move off the wall, drive under the hive to the Start 1 shoot point
 *                       (the Match3Start1FlowerAutonomousV3 start location), shoot, drive back
 *                       under the hive like Start 1, pass through the Start 3 flower approach
 *                       point, and park.
 * Flower bar (servo "flowerBar"): STOWED for the whole auto except GATHERING for the drive
 * into the flower, the pause, and the drive back out.
 * Both flippers open before the flower and close after the pollen pick (step 11).
 * The flippers do not cycle; the flower bar does (FLOWER_BAR_CYCLE_...).
 * Flower coordinates are the same as Match2Start1FlowerAutonomous.
 * At the conclusion of autonomous, saves the final Pinpoint pose into
 * PoseStorage.currentPose so that TeleOp can carry over exact field position.
 * -----------------------------------------------------------------------------
 */

@Autonomous(name="Start3Shoot1AutoV3", group="Linear OpMode", preselectTeleOp="LimeLightTeleopV3")
public class Match3Start3Shoot1FlowerAutoV3 extends LinearOpMode {

    // Declare OpMode members for hardware.
    private ElapsedTime runtime = new ElapsedTime();
    private DcMotor frontLeftDrive = null;
    private DcMotor backLeftDrive = null;
    private DcMotor frontRightDrive = null;
    private DcMotor backRightDrive = null;
    private DcMotor intake         = null;
    private DcMotorEx pollenShooter = null;
    private Servo     rightFlipper = null;
    private Servo     leftFlipper  = null;
    private Servo pollenGate = null;
    private Servo flowerBar  = null;

    // goBILDA Pinpoint Odometry Computer
    private GoBildaPinpointDriver pinpoint = null;

    // Limelight 3A, used during INIT to detect alliance color
    private Limelight3A limelight = null;
    private String allianceColor = "NONE"; // "RED", "BLUE", or "NONE"

    // Shooter RPM scales with distance to goal (same as Match3LimeLightTeleopV3):
    //   RPM = RPMGain * RPMSlope * distance(inches) + RPMOffset
    private double pollenShooterRPMSlope = 3.3;
    private double pollenShooterRPMOffset = 2511.3-15.0;  // ~2615 RPM at 36 in (was 2400, match 2 data was 2366)
    private double pollenShooterRPMGain = 1.0; // fixed in auto (no dpad adjustment)
    private static final double SHOOTER_RPM_MAX_DISTANCE_INCHES = 65.0; // distance used in RPM calculation is limited to this
    private int pollenShooterSpeed = 2366 * 28 / 60; // RPM converted to ticks/sec (recomputed every loop from distance)
    private boolean shooterOn = false; // when true, the shooter velocity is updated every loop from distance
    private double targetDistanceInches = 0.0; // distance from launcher exit to nearest hive opening (inches)

    // Launcher exit offset from robot center (same as Match3LimeLightTeleopV3)
    private double laucherToRobotCenterX=-9.0;
    private double laucherToRobotCenterY=0.0;  //was -4.0 on match2 robot

    private double pollenFilteredRPM = 0;
    private static final double SHOOTER_RPM_FILTER_ALPHA = 0.15; // lower = smoother/slower to settle

    // Pinpoint Pod Offsets (in Inches)
    private double xPodOffsetInches = -3.600; // X pod offset + is left sideways from robot center (-84 mm)
    private double yPodOffsetInches = -(17.0/2.0-2.0); // Y pod offset + is forward from robot center (-168 mm)

    // =========================================================================================
    // SERVO POSITIONS - every servo position this OpMode uses. Edit these here.
    //   Values shared with other V3 files must match (Match3LimeLightTeleopV3 is the reference).
    //   Flower bar: TUNE with Match3FlowerBarTunerV3. Lower servo value = bar higher.
    // =========================================================================================
    // Gates and flippers
    private final double pollenGateClosed=1.0;
    private final double pollenGateOpen=0.6;
    private final double flipperRightStowedPosition=0.75;
    private final double flipperRightOpenPosition=0.0;
    private final double flipperLeftStowedPosition=0.8;
    private final double flipperLeftOpenPosition=0.05;

    // Flower bar
    //   STOWED:    uppermost. Start, shooting, and driving. The intake can run with the bar STOWED.
    //   GATHERING: lowest. Used for retrieving pollen from a flower.
    private final double flowerBarStowedPosition=0.14;
    private final double flowerBarGatheringPosition=0.60;

    // Bar cycling during the flower pause: raise the bar FLOWER_BAR_CYCLE_OFFSET above GATHERING
    // (lower servo value = higher) and back down, FLOWER_BAR_CYCLE_COUNT times.
    // TUNE offset and move time with Match3FlowerBarTunerV3.
    private static final double FLOWER_BAR_CYCLE_OFFSET = 0.03; // how far the bar raises above GATHERING
    private static final double FLOWER_BAR_CYCLE_MOVE_MS = 200;  // time for each direction (up or down)
    private static final int    FLOWER_BAR_CYCLE_COUNT = 4;      // number of up+down cycles
    // ===================================== end SERVO POSITIONS ===============================

    // =========================================================================================
    // FIELD POSITIONS - every point this auto drives to. Edit these on the field.
    //   Pinpoint field inches: (0,0) = field center, +X = right (toward blue), +Y = away from
    //   the audience. Heading 0 = facing +X, + = counter-clockwise. Positions are the ROBOT CENTER.
    //   Listed in the order the robot visits them; (step N) = case number in runAutonomousSequence.
    // =========================================================================================
    // Start pose (Start 3). Both shots (steps 2-3 and 14-15) are taken 1 in. off the wall from
    // here, turned to 85 deg (shoot position = autoStartY - 1.0, heading 85.0).
    // At the start pose the front of the robot touches the back wall and the left wheel touches the flower base. Flower center X = -24,
    // base 6 in. wide (AndyMark drawing) -> base edge at -21; robot center 9 in. right of that.
    private double autoStartXInches = -24.0+3.0+9.0; // -12.0 (was -9.5, which assumed the robot sat next to the Y axis)
    private double autoStartYInches =  71.0-9.0;
    private double autoStartHeadingDegrees = 90.0;

    // W3, 8 in. off the back wall (step 4, and pass-through in steps 13 and 16)
    private double offWallXInches = autoStartXInches;
    private double offWallYInches = autoStartYInches - 8.0;
    private double offWallHeadingDegrees = 90.0;

    // Flower F1 entry point (no step drives here: the approach and back-out points are offsets from it). Flower center X = -24; robot center 2 in. to the RIGHT of it
    // (facing +Y, robot right = +X) for the new bar (was -30+5+2.5, field tuned 11-28)
    private double flowerXInches = -24.0+1.5;
    private double flowerYInches = 59.0+2.0;
    private double flowerHeadingDegrees = 90.0; // flower entry is always the nearest of 0, 90, 180, -90

    // Flower approach (step 6, and pass-through in step 23) and back-out (step 12): this far short (-Y) of the flower entry.
    // The back-out stops 2 in. further out (field tweak 11-28).
    private static final double FLOWER_APPROACH_OFFSET_INCHES = 14.0;
    private double flowerApproachXInches = flowerXInches;
    private double flowerApproachYInches = flowerYInches - FLOWER_APPROACH_OFFSET_INCHES;
    private double flowerBackOutXInches = flowerXInches;
    private double flowerBackOutYInches = flowerYInches - FLOWER_APPROACH_OFFSET_INCHES - 2.0;

    // ---- Hive never rose (steps 17-23) - same points as Match3Start1FlowerAutonomousV3 ----
    // Turn spot just past the hive (steps 17 and 22)
    private double turnXInches = -9.5 - 3.0;                       // -12.5
    private double turnYInches = (24.0+18.0+9.0) - 21.0;           // 30.0
    private double turnHeadingDegrees = 90.0;

    // Under-hive stop, facing the audience (steps 18 and 21)
    private double underHiveXInches = -9.5;
    private double underHiveYInches = (24.0+18.0+9.0) - 21.0;     // 30.0
    private double underHiveHeadingDegrees = -90.0;

    // Start 1 shoot point, launcher toward the hive (steps 19-20)
    private double start1ShootXInches = -9.5;
    private double start1ShootYInches = -71.0+9.0;
    private double start1ShootHeadingDegrees = -90.0;

    // Park, facing the back wall (step 24): robot left side 4.5 in. from the red wall
    // (was 7.0; keeps the physical park spot used before the start X fix)
    private double autoLeaveXInches = -71.0+4.5+9.0;
    private double autoLeaveYInches =  44.0+9.0;
    private double autoLeaveHeadingDegrees = 90.0;
    // ===================================== end FIELD POSITIONS ===============================

    // Chosen once the hive rise wait is over: true = hive never rose, skip the flower and
    // shoot from the Start 1 shoot point instead
    private boolean skipFlower = false;

    // Shooting tuning
    private static final double SHOOT_GATE_OPEN_MS = 2250;    // gate stays open this long (4 pollen take ~2 sec), then closes
    private static final double SHOOT_MAX_RPM_WAIT_MS = 1000; // open the gate by this mark even if RPM isn't OK
    private double gateOpenedAtMs = -1;                       // time the gate opened during shooting (-1 = not yet)
    private boolean rpmReady = false;                         // RPM_OK() result, checked every loop so the 1 sec dwell is met before the hive rises

    // Hive rise detection tuning
    private static final double HIVE_RISE_WAIT_MS = 10000;  // how long to wait for the hive to rise (was 12000, shortened to leave time for a 2nd shot)
    private static final int    HIVE_RISE_MIN_TAGS = 3;     // at least this many of our tags must be seen
    private static final double HIVE_RISE_DWELL_MS = 250;   // tags must be seen this long in a row (Limelight data flickers), was 500
    private double hiveTagsSeenSinceMs = -1;
    private int hiveTagCount = 0;

    // Flower pollen retrieval tuning
    private static final double FLOWER_BAR_MOVE_MS = 500;     // time allowed for the bar to reach GATHERING before driving into the flower
    private static final double FLOWER_GATHER_DWELL_MS = 1600; // pause in the flower with the bar GATHERING and intake on; = bar cycle time (4 x 2 x 200 ms), so no idle time after the last cycle

    // Flower back-off: after stalling against the flower, back straight up this far so the
    // brakes stop pressing the bar into the flower and the bar can cycle.
    private static final double FLOWER_BACKOFF_INCHES = 0.25;     // distance to back off from the stalled position
    private static final double FLOWER_BACKOFF_POWER = 0.20;      // just above the 0.17 static-friction floor
    private static final double FLOWER_BACKOFF_TIMEOUT_MS = 250;  // give up after this long even if not 0.25 in. yet
    private boolean backoffActive = false;
    private double backoffStartXInches;
    private double backoffStartYInches;
    private double backoffStartTimeMs;

    // Heading correction tuning
    private static final double MIN_TURN_POWER = 0.17; // measured minimum power to overcome drivetrain static friction
    private static final double MAX_TURN_POWER = 0.6;  // correction power ceiling (was 0.4, large turns were slow)
    private static final double HEADING_KP = 1.43;     // tuned so ~10 deg error yields ~0.25 power

    // Axial (forward/back) control tuning for moveToWaypoint.
    private static final double AXIAL_KP = 0.027;          // power per inch of forward/back error
    private static final double AXIAL_MIN_POWER = 0.15;    // floor so the last few inches don't crawl (was 0.12)
    private static final double AXIAL_MAX_POWER = 0.6;     // power ceiling

    // Drive into the flower (driveUntilStall): straight forward at a fixed power, no heading
    // correction (the open flippers hit the wall and square the robot up), until it stalls.
    // Placed after AXIAL_MIN_POWER because Java won't let a constant use one declared below it.
    private static final double STALL_PUSH_POWER = AXIAL_MIN_POWER + 0.10; // 0.25 push power (kept low for initial testing; planned 0.30 = +0.15)
    private static final double STALL_ARM_INCHES = 3.0;        // must travel this far before a stall can be detected (a slow start can't trigger it)
    private static final double STALL_CONFIRM_MS = 100;        // speed must stay under STOP_VELOCITY_THRESHOLD this long to count as a stall
    private static final double STALL_HEADING_CHANGE_DEG = 5.0; // once armed, heading this far off the start AND less square to the wall = hit off center and rotating: stop
    private static final double FLOWER_PUSH_MS = 200;          // keep pushing this long after the stall, to press firmly into the flower
    private static final double FLOWER_DRIVE_IN_TIMEOUT_MS = 1500; // backup: end the drive-in after this long no matter what
    private boolean stallDriveActive = false;
    private boolean stallArmed = false;
    private double stallDriveStartXInches;
    private double stallDriveStartYInches;
    private double stallDriveStartTimeMs;
    private double stallDriveStartHeadingRad;
    private double stallDriveStartSquareErrorDeg;               // how far off square to the wall the robot was at the start
    private double stallSlowSinceMs = -1;
    private double stallDetectedAtMs = -1;
    private String stallDriveResult = "-";                     // telemetry: how the last drive-in ended

    // Strafe (left/right) control tuning for moveToWaypoint.
    private static final double STRAFE_KP = 0.035;         // power per inch of left/right error
    private static final double STRAFE_MIN_POWER = 0.22;   // floor so the last few inches don't crawl (was 0.16, stalled strafes)
    private static final double STRAFE_MAX_POWER = 0.6;    // power ceiling

    // Move tolerances
    private static final double POSITION_TOLERANCE_INCHES = 1.5;
    private static final double HEADING_TOLERANCE_DEGREES = 2.0;
    private static final double PRECISE_POSITION_TOLERANCE_INCHES = 1.0;
    private static final double PRECISE_HEADING_TOLERANCE_DEGREES = 1.5;
    private static final double PASS_THROUGH_POSITION_TOLERANCE_INCHES = 3.0; // pass-through waypoint, no full stop
    private static final double PASS_THROUGH_HEADING_TOLERANCE_DEGREES = 5.0; // pass-through waypoint, no full stop

    // Zero-power bands
    private static final double ZERO_POWER_BAND_FRACTION = 0.5;

    // "Fully stopped" thresholds
    private static final double STOP_VELOCITY_THRESHOLD_INCHES_PER_SEC = 2.5;
    private static final double STOP_ANGULAR_VELOCITY_THRESHOLD_DEG_PER_SEC = 8.0;
    private static final double SETTLE_DWELL_MS = 150;

    // RPM_OK tuning
    private static final double RPM_TOLERANCE_PERCENT = 0.015;
    private static final double RPM_TOLERANCE_MIN_FLOOR = 20;
    private static final double RPM_OK_DWELL_MS = 1000;
    private double rpmInBandSinceMs = -1;

    // moveToWaypoint non-blocking state
    private boolean moveActive = false;
    private double activeTargetHeadingDeg;
    private double activeTargetXInches;
    private double activeTargetYInches;
    private double activeTimeoutMs;
    private boolean activeRequireFullStop;
    private double activePositionToleranceInches;
    private double activeHeadingToleranceDegrees;
    private double moveStartTimeMs;
    private double settleStartTimeMs = -1;

    // Autonomous sequencer state.
    private int autoStep = 0;
    private double stepStartTimeMs = -1;

    @Override
    public void runOpMode() {

        // Initialize the hardware variables.
        frontRightDrive = hardwareMap.get(DcMotor.class, "rightFront");
        frontLeftDrive = hardwareMap.get(DcMotor.class, "leftFront");
        backRightDrive = hardwareMap.get(DcMotor.class, "rightRear");
        backLeftDrive = hardwareMap.get(DcMotor.class, "leftRear");
        intake = hardwareMap.get(DcMotor.class, "intake");
        pollenShooter = hardwareMap.get(DcMotorEx.class, "pollenShooter");
        rightFlipper = hardwareMap.get(Servo.class, "rightFlipper");
        leftFlipper = hardwareMap.get(Servo.class, "leftFlipper");
        pollenGate = hardwareMap.get(Servo.class, "pollenGate");
        flowerBar = hardwareMap.get(Servo.class, "flowerBar");

        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);
        intake.setDirection(DcMotor.Direction.FORWARD);
        pollenShooter.setDirection(DcMotorEx.Direction.REVERSE);
        rightFlipper.setDirection(Servo.Direction.FORWARD);
        leftFlipper.setDirection(Servo.Direction.REVERSE);
        pollenGate.setDirection(Servo.Direction.FORWARD);

        pollenGate.setPosition(pollenGateClosed); // blocked
        flowerBar.setPosition(flowerBarStowedPosition); // stowed is always the starting position
        leftFlipper.setPosition(flipperLeftStowedPosition); // stowed until the flower

        pollenShooter.setVelocityPIDFCoefficients(450, 0, 0, 13.0);
        pollenShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pollenShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontLeftDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeftDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRightDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Initialize goBILDA Pinpoint with pod offsets and starting pose
        initPinpoint(xPodOffsetInches, yPodOffsetInches, autoStartXInches, autoStartYInches, autoStartHeadingDegrees);

        // Initialize Limelight 3A (Pipeline 0 sees all tags, used to detect alliance color)
        try {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            limelight.pipelineSwitch(0);
            limelight.start();
        } catch (Exception e) {
            telemetry.addData("Limelight Warning", "Limelight hardware not found: " + e.getMessage());
        }

        // Display repeating position telemetry during INIT phase until driver presses START
        while (!isStarted() && !isStopRequested()) {
            pinpoint.update();
            updateTargetDistance(); // keep distance telemetry accurate during INIT

            // From Start 3 only the OPPOSING alliance's tags are visible, so our alliance is the
            // opposite of the last color seen. Keep it, so a missed frame doesn't reset it.
            String seenAlliance = detectAllianceColor();
            if (!seenAlliance.equals("NONE")) {
                allianceColor = oppositeAlliance(seenAlliance);
            }

            updateTelemetry("Initialized - Waiting for Start");
            sleep(20);
        }

        waitForStart();
        runtime.reset();

        // Alliance color is now final - switch Limelight to only see our alliance's tags
        selectAlliancePipeline();

        // Run the autonomous sequence until it completes or the match period ends
        while (opModeIsActive()) {
            pinpoint.update();
            updateShooterRpmFilter();
            updateShooterSpeed(); // shooter RPM follows distance to goal every loop
            rpmReady = RPM_OK();  // check every loop so the RPM dwell is already met when the hive rises

            runAutonomousSequence();

            saveEndPoseToStorage();
            updateTelemetry("Running");
        }

        stopAllDriveMotors(true);
        // Only re-save if the auto finished on its own. After STOP (or the 30s timer) the Pinpoint
        // I2C read returns all zeros, which would overwrite the good pose saved in the loop above.
        if (!isStopRequested()) {
            sleep(500); // Wait for robot to physically settle after braking
            pinpoint.update();
            saveEndPoseToStorage();
        }
    }

    /**
     * Saves the final robot position and heading from Pinpoint into PoseStorage for TeleOp.
     */
    private void saveEndPoseToStorage() {
        if (pinpoint != null) {
            PoseStorage.currentPose = pinpoint.getPosition();
            PoseStorage.hasValidPose = true;
        }
        PoseStorage.allianceColor = allianceColor;
    }

    /**
     * Looks at all AprilTags the Limelight sees and picks the one closest to the center of the
     * camera view. Red tags are IDs 30-37, blue tags are IDs 38-45.
     * Needs Pipeline 0 (all tags) to be active.
     * @return "RED", "BLUE", or "NONE" if no hive tag is seen
     */
    private String detectAllianceColor() {
        if (limelight == null) {
            return "NONE";
        }

        LLResult llResult = limelight.getLatestResult();
        if (llResult == null || !llResult.isValid()) {
            return "NONE";
        }

        int closestTagId = -1;
        double closestOffsetDegrees = Double.MAX_VALUE;
        for (LLResultTypes.FiducialResult fiducial : llResult.getFiducialResults()) {
            // Angle between the tag and the center of the camera view
            double offsetDegrees = Math.hypot(fiducial.getTargetXDegrees(), fiducial.getTargetYDegrees());
            if (offsetDegrees < closestOffsetDegrees) {
                closestOffsetDegrees = offsetDegrees;
                closestTagId = fiducial.getFiducialId();
            }
        }

        if (closestTagId >= 30 && closestTagId <= 37) {
            return "RED";
        } else if (closestTagId >= 38 && closestTagId <= 45) {
            return "BLUE";
        }
        return "NONE";
    }

    /**
     * Returns the other alliance color: "RED" -> "BLUE", "BLUE" -> "RED", anything else -> "NONE".
     */
    private String oppositeAlliance(String color) {
        if (color.equals("RED")) {
            return "BLUE";
        } else if (color.equals("BLUE")) {
            return "RED";
        }
        return "NONE";
    }

    /**
     * Counts how many of OUR alliance's hive tags the Limelight sees right now.
     * Red tags are IDs 30-37, blue tags are IDs 38-45. Tags of the other color are ignored,
     * so this stays correct even if the Limelight is still on Pipeline 0.
     * @return number of our tags seen, or 0 if no Limelight / no alliance / no valid result
     */
    private int countAllianceTags() {
        if (limelight == null || allianceColor.equals("NONE")) {
            return 0;
        }

        LLResult llResult = limelight.getLatestResult();
        if (llResult == null || !llResult.isValid()) {
            return 0;
        }

        int minId = allianceColor.equals("RED") ? 30 : 38;
        int maxId = allianceColor.equals("RED") ? 37 : 45;
        int count = 0;
        for (LLResultTypes.FiducialResult fiducial : llResult.getFiducialResults()) {
            int id = fiducial.getFiducialId();
            if (id >= minId && id <= maxId) {
                count++;
            }
        }
        return count;
    }

    /**
     * Non-blocking hive rise check - call once per loop. Returns true once at least
     * HIVE_RISE_MIN_TAGS of our tags have been seen for HIVE_RISE_DWELL_MS in a row.
     * Limelight data comes and goes, so one good frame isn't enough to count as a rise.
     * If there is no Limelight or our alliance is unknown, this never returns true.
     */
    private boolean hiveRiseDetected() {
        hiveTagCount = countAllianceTags();
        double nowMs = runtime.milliseconds();
        if (hiveTagCount < HIVE_RISE_MIN_TAGS) {
            hiveTagsSeenSinceMs = -1;
            return false;
        }
        if (hiveTagsSeenSinceMs < 0) {
            hiveTagsSeenSinceMs = nowMs;
        }
        return (nowMs - hiveTagsSeenSinceMs) >= HIVE_RISE_DWELL_MS;
    }

    /**
     * Switches the Limelight to the pipeline that only sees our alliance's tags.
     * Pipeline 1 = red tags only, Pipeline 2 = blue tags only.
     * If the alliance is NONE, stays on Pipeline 0 (all tags).
     */
    private void selectAlliancePipeline() {
        if (limelight == null) {
            return;
        }
        if (allianceColor.equals("RED")) {
            limelight.pipelineSwitch(1);
        } else if (allianceColor.equals("BLUE")) {
            limelight.pipelineSwitch(2);
        }
    }

    private void updateTelemetry(String status) {
        Pose2D pose = pinpoint.getPosition();
        telemetry.addData("Status", status);
        telemetry.addData("Alliance", allianceColor);
        telemetry.addData("X (in)", pose.getX(DistanceUnit.INCH));
        telemetry.addData("Y (in)", pose.getY(DistanceUnit.INCH));
        telemetry.addData("Heading (deg)", pose.getHeading(AngleUnit.DEGREES));
        telemetry.addData("Target Distance (in)", "%.1f", targetDistanceInches);
        telemetry.addData("Auto Step", autoStep);
        telemetry.addData("Flower drive-in", stallDriveResult);
        telemetry.addData("Hive Tags Seen", hiveTagCount);
        telemetry.addData("RPMcommand=", pollenShooterSpeed * 60 / 28);
        telemetry.addData("RPMActual=", pollenFilteredRPM);
        telemetry.update();
    }

    private void stopAllDriveMotors(boolean intakeAlsoStop) {
        frontLeftDrive.setPower(0);
        frontRightDrive.setPower(0);
        backLeftDrive.setPower(0);
        backRightDrive.setPower(0);
        if (intakeAlsoStop) {
            intake.setPower(0);
        }
    }

    private double computeHeadingCorrectionPower(double headingErrorRad, double zeroPowerBandDegrees, boolean robotMoving) {
        if (Math.abs(Math.toDegrees(headingErrorRad)) < zeroPowerBandDegrees) {
            return 0.0;
        }
        double rawYaw = headingErrorRad * HEADING_KP;
        rawYaw = Math.max(-MAX_TURN_POWER, Math.min(MAX_TURN_POWER, rawYaw));
        // The MIN_TURN_POWER floor is only needed to break static friction when the robot is stopped.
        // While the robot is already moving, use plain proportional power so small heading
        // corrections during a strafe don't overshoot and wobble.
        if (!robotMoving && Math.abs(rawYaw) < MIN_TURN_POWER) {
            rawYaw = Math.signum(headingErrorRad) * MIN_TURN_POWER;
        }
        return rawYaw;
    }

    private double computeAxisPower(double errorInches, double kp, double minPower,
                                    double zeroPowerBandInches) {
        if (Math.abs(errorInches) < zeroPowerBandInches) {
            return 0.0;
        }
        double power = errorInches * kp;
        if (Math.abs(power) < minPower) {
            power = Math.signum(errorInches) * minPower;
        }
        return power;
    }

    private boolean moveToWaypoint(double targetHeadingDegrees, double targetXInches,
                                    double targetYInches, double timeoutMs, boolean requireFullStop,
                                    double positionToleranceInches, double headingToleranceDegrees) {

        double nowMs = runtime.milliseconds();

        boolean isSameMove = moveActive
                && activeTargetHeadingDeg == targetHeadingDegrees
                && activeTargetXInches == targetXInches
                && activeTargetYInches == targetYInches
                && activeTimeoutMs == timeoutMs
                && activeRequireFullStop == requireFullStop
                && activePositionToleranceInches == positionToleranceInches
                && activeHeadingToleranceDegrees == headingToleranceDegrees;

        if (!isSameMove) {
            moveActive = true;
            activeTargetHeadingDeg = targetHeadingDegrees;
            activeTargetXInches = targetXInches;
            activeTargetYInches = targetYInches;
            activeTimeoutMs = timeoutMs;
            activeRequireFullStop = requireFullStop;
            activePositionToleranceInches = positionToleranceInches;
            activeHeadingToleranceDegrees = headingToleranceDegrees;
            moveStartTimeMs = nowMs;
            settleStartTimeMs = -1;
        }

        Pose2D pose = pinpoint.getPosition();
        double currentXInches = pose.getX(DistanceUnit.INCH);
        double currentYInches = pose.getY(DistanceUnit.INCH);
        double currentHeadingRad = pose.getHeading(AngleUnit.RADIANS);

        double targetHeadingRad = Math.toRadians(targetHeadingDegrees);
        double errX = targetXInches - currentXInches;
        double errY = targetYInches - currentYInches;
        double headingErrorRad = AngleUnit.normalizeRadians(targetHeadingRad - currentHeadingRad);

        double distanceInches = Math.hypot(errX, errY);
        boolean positionOk = distanceInches < positionToleranceInches;
        boolean headingOk = Math.abs(Math.toDegrees(headingErrorRad)) < headingToleranceDegrees;

        boolean timedOut = (nowMs - moveStartTimeMs) >= timeoutMs;

        // Robot velocity, used for the full-stop check and for the turn power floor.
        double velX = pinpoint.getVelX(DistanceUnit.INCH);
        double velY = pinpoint.getVelY(DistanceUnit.INCH);
        double speedInchesPerSec = Math.hypot(velX, velY);
        double angularVelDegPerSec = Math.abs(pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
        boolean robotStopped = speedInchesPerSec < STOP_VELOCITY_THRESHOLD_INCHES_PER_SEC
                && angularVelDegPerSec < STOP_ANGULAR_VELOCITY_THRESHOLD_DEG_PER_SEC;

        boolean velocityOk = true;
        if (requireFullStop) {
            velocityOk = robotStopped;
        }

        boolean toleranceMet = positionOk && headingOk && velocityOk;

        boolean done;
        if (timedOut) {
            done = true;
        } else if (!requireFullStop) {
            done = positionOk && headingOk;
        } else if (toleranceMet) {
            if (settleStartTimeMs < 0) {
                settleStartTimeMs = nowMs;
            }
            done = (nowMs - settleStartTimeMs) >= SETTLE_DWELL_MS;
        } else {
            settleStartTimeMs = -1;
            done = false;
        }

        if (done) {
            stopAllDriveMotors(false);
            moveActive = false;
            return true;
        }

        double robotAxial = errX * Math.cos(currentHeadingRad) + errY * Math.sin(currentHeadingRad);
        double robotStrafeLeft = -errX * Math.sin(currentHeadingRad) + errY * Math.cos(currentHeadingRad);

        double translationZeroBand = positionToleranceInches * ZERO_POWER_BAND_FRACTION;
        double headingZeroBand = headingToleranceDegrees * ZERO_POWER_BAND_FRACTION;

        double axialPower  = computeAxisPower(robotAxial,      AXIAL_KP,  AXIAL_MIN_POWER,  translationZeroBand);
        double strafePower = computeAxisPower(robotStrafeLeft, STRAFE_KP, STRAFE_MIN_POWER, translationZeroBand);

        double scale = Math.max(Math.abs(axialPower) / AXIAL_MAX_POWER, Math.abs(strafePower) / STRAFE_MAX_POWER);
        if (scale > 1.0) {
            axialPower  /= scale;
            strafePower /= scale;
        }
        double yawPower = computeHeadingCorrectionPower(headingErrorRad, headingZeroBand, !robotStopped);

        double frontLeftPower = axialPower - strafePower - yawPower;
        double frontRightPower = axialPower + strafePower + yawPower;
        double backLeftPower = axialPower + strafePower - yawPower;
        double backRightPower = axialPower - strafePower + yawPower;

        double max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
        max = Math.max(max, Math.abs(backLeftPower));
        max = Math.max(max, Math.abs(backRightPower));

        if (max > 1.0) {
            frontLeftPower /= max;
            frontRightPower /= max;
            backLeftPower /= max;
            backRightPower /= max;
        }

        frontLeftDrive.setPower(frontLeftPower);
        frontRightDrive.setPower(frontRightPower);
        backLeftDrive.setPower(backLeftPower);
        backRightDrive.setPower(backRightPower);

        return false;
    }

    /**
     * Non-blocking: call every loop until it returns true (same pattern as moveToWaypoint).
     * Drives straight forward (robot-relative) at the given power with no heading correction.
     *   1. No stall check until the robot has moved STALL_ARM_INCHES from where it started,
     *      so a slow start is never mistaken for a stall.
     *   2. Once armed, speed under STOP_VELOCITY_THRESHOLD_INCHES_PER_SEC for STALL_CONFIRM_MS = stalled.
     *   3. Keeps pushing for FLOWER_PUSH_MS after the stall, then stops the drive motors.
     *   Also once armed: if the heading turns more than STALL_HEADING_CHANGE_DEG from the start
     *   AND the robot is now less square to the wall (wallSquareHeadingDeg) than at the start,
     *   it hit the flower off center and is rotating instead of stalling. Stop right away
     *   (no extra push, which would only rotate it further). A turn that makes the robot MORE
     *   square (the open flippers squaring it up on the wall) is ignored.
     * timeoutMs is a backup in case the robot never moves far enough to arm, or never stalls.
     */
    private boolean driveUntilStall(double power, double timeoutMs, double wallSquareHeadingDeg) {
        double nowMs = runtime.milliseconds();
        Pose2D pose = pinpoint.getPosition();
        double currentXInches = pose.getX(DistanceUnit.INCH);
        double currentYInches = pose.getY(DistanceUnit.INCH);

        if (!stallDriveActive) {
            // First call: remember where the drive-in started
            stallDriveActive = true;
            stallArmed = false;
            stallDriveStartXInches = currentXInches;
            stallDriveStartYInches = currentYInches;
            stallDriveStartTimeMs = nowMs;
            stallDriveStartHeadingRad = pose.getHeading(AngleUnit.RADIANS);
            stallDriveStartSquareErrorDeg = Math.abs(Math.toDegrees(AngleUnit.normalizeRadians(
                    stallDriveStartHeadingRad - Math.toRadians(wallSquareHeadingDeg))));
            stallSlowSinceMs = -1;
            stallDetectedAtMs = -1;
            stallDriveResult = "driving";
        }

        double elapsedMs = nowMs - stallDriveStartTimeMs;
        if (elapsedMs >= timeoutMs) {
            stopAllDriveMotors(false);
            stallDriveActive = false;
            stallDriveResult = String.format("TIMEOUT at %.0f ms (armed=%b)", elapsedMs, stallArmed);
            return true;
        }

        if (stallDetectedAtMs < 0) {
            // Arm the stall check only after the robot has really moved
            double movedInches = Math.hypot(currentXInches - stallDriveStartXInches, currentYInches - stallDriveStartYInches);
            if (!stallArmed && movedInches >= STALL_ARM_INCHES) {
                stallArmed = true;
            }
            if (stallArmed) {
                // Hit off center: the robot rotates away from square instead of stalling
                double currentHeadingRad = pose.getHeading(AngleUnit.RADIANS);
                double headingChangeDeg = Math.abs(Math.toDegrees(AngleUnit.normalizeRadians(
                        currentHeadingRad - stallDriveStartHeadingRad)));
                double squareErrorDeg = Math.abs(Math.toDegrees(AngleUnit.normalizeRadians(
                        currentHeadingRad - Math.toRadians(wallSquareHeadingDeg))));
                if (headingChangeDeg > STALL_HEADING_CHANGE_DEG && squareErrorDeg > stallDriveStartSquareErrorDeg) {
                    stopAllDriveMotors(false);
                    stallDriveActive = false;
                    stallDriveResult = String.format("ROTATED %.1f deg (%.1f off square) at %.0f ms", headingChangeDeg, squareErrorDeg, elapsedMs);
                    return true;
                }
                double speedInchesPerSec = Math.hypot(pinpoint.getVelX(DistanceUnit.INCH), pinpoint.getVelY(DistanceUnit.INCH));
                if (speedInchesPerSec < STOP_VELOCITY_THRESHOLD_INCHES_PER_SEC) {
                    if (stallSlowSinceMs < 0) {
                        stallSlowSinceMs = nowMs;
                    }
                    if (nowMs - stallSlowSinceMs >= STALL_CONFIRM_MS) {
                        stallDetectedAtMs = nowMs; // stalled against the flower - start the push
                    }
                } else {
                    stallSlowSinceMs = -1;
                }
            }
        } else if (nowMs - stallDetectedAtMs >= FLOWER_PUSH_MS) {
            stopAllDriveMotors(false);
            stallDriveActive = false;
            stallDriveResult = String.format("STALL at %.0f ms", stallDetectedAtMs - stallDriveStartTimeMs);
            return true;
        }

        // Straight forward, same power on all four wheels (no heading correction)
        frontLeftDrive.setPower(power);
        frontRightDrive.setPower(power);
        backLeftDrive.setPower(power);
        backRightDrive.setPower(power);
        return false;
    }

    /**
     * Non-blocking: call every loop until it returns true (same pattern as moveToWaypoint).
     * Drives straight backward (robot-relative) until the robot is distanceInches from where
     * it was on the first call, or timeoutMs runs out, then stops the drive motors.
     */
    private boolean backOffFromStall(double distanceInches, double power, double timeoutMs) {
        double nowMs = runtime.milliseconds();
        Pose2D pose = pinpoint.getPosition();
        double currentXInches = pose.getX(DistanceUnit.INCH);
        double currentYInches = pose.getY(DistanceUnit.INCH);

        if (!backoffActive) {
            // First call: remember where the robot stalled
            backoffActive = true;
            backoffStartXInches = currentXInches;
            backoffStartYInches = currentYInches;
            backoffStartTimeMs = nowMs;
        }

        double movedInches = Math.hypot(currentXInches - backoffStartXInches, currentYInches - backoffStartYInches);
        if (movedInches >= distanceInches || (nowMs - backoffStartTimeMs) >= timeoutMs) {
            stopAllDriveMotors(false); // brakes now just hold position, no longer pressing the bar
            backoffActive = false;
            return true;
        }

        // Straight back, robot-relative, so this works for any flower heading
        frontLeftDrive.setPower(-power);
        frontRightDrive.setPower(-power);
        backLeftDrive.setPower(-power);
        backRightDrive.setPower(-power);
        return false;
    }

    private void updateShooterRpmFilter() {
        double rawRpm = pollenShooter.getVelocity() * 60.0 / 28.0;
        pollenFilteredRPM += SHOOTER_RPM_FILTER_ALPHA * (rawRpm - pollenFilteredRPM);
    }

    private boolean RPM_OK() {
        double commandedRpm = pollenShooterSpeed * 60.0 / 28.0;
        double tolerance = Math.max(commandedRpm * RPM_TOLERANCE_PERCENT, RPM_TOLERANCE_MIN_FLOOR);
        boolean inBand = Math.abs(pollenFilteredRPM - commandedRpm) < tolerance;

        double nowMs = runtime.milliseconds();
        if (inBand) {
            if (rpmInBandSinceMs < 0) {
                rpmInBandSinceMs = nowMs;
            }
            return (nowMs - rpmInBandSinceMs) >= RPM_OK_DWELL_MS;
        } else {
            rpmInBandSinceMs = -1;
            return false;
        }
    }

    private void runAutonomousSequence() {
        double nowMs = runtime.milliseconds();
        if (stepStartTimeMs < 0) {
            stepStartTimeMs = nowMs;
        }
        double elapsedInStep = nowMs - stepStartTimeMs;

        switch (autoStep) {
            case 0:
                // Spin up the shooter now so it's ready if the hive rises
                shooterOn = true;
                advanceStep();
                break;

            case 1:
                // Wait up to 10 sec for our hive to rise (at least 3 of our tags appear)
                if (hiveRiseDetected()) {
                    skipFlower = false;
                    jumpToStep(2); // hive rose - shoot
                } else if (elapsedInStep >= HIVE_RISE_WAIT_MS && allianceColor.equals("NONE")) {
                    // No alliance detected - the hive can't be checked, so shoot anyway once the wait is over
                    skipFlower = false;
                    jumpToStep(2); // shoot
                } else if (elapsedInStep >= HIVE_RISE_WAIT_MS) {
                    // Hive never rose - skip the flower, shoot from the Start 1 shoot point instead.
                    // Shooter stays on so it is near speed on arrival.
                    skipFlower = true;
                    jumpToStep(4);
                }
                break;

            // ---- Move off the wall (both paths) ----
            case 2:
                if (moveToWaypoint(85.0, autoStartXInches, autoStartYInches-1.0, 2000, false, POSITION_TOLERANCE_INCHES, HEADING_TOLERANCE_DEGREES)) {
                    if (skipFlower) jumpToStep(24); else advanceStep(); // 24 = park
                }
                if (elapsedInStep >= 5000.0) {
                    stopAllDriveMotors(false);
                    if (skipFlower) jumpToStep(24); else advanceStep(); // 24 = park
                }
                break;
            // ---- Hive rose: shoot from the shoot position (start pose 1 in. off the wall, 85 deg; step 2) ----
            case 3:
                // Shoot. RPM is usually already OK, since the shooter has been spinning during the hive wait.
                if (runShot(nowMs, elapsedInStep)) {
                    jumpToStep(4);
                }
                break;

            // ---- Move off the wall (both paths) ----
            case 4:
                if (moveToWaypoint(offWallHeadingDegrees, offWallXInches, offWallYInches, 3000, false, POSITION_TOLERANCE_INCHES, HEADING_TOLERANCE_DEGREES)) {
                    if (skipFlower) jumpToStep(17); else advanceStep(); // 17 = hive never rose: shoot from Start 1
                }
                if (elapsedInStep >= 5000.0) {
                    stopAllDriveMotors(false);
                    if (skipFlower) jumpToStep(17); else advanceStep(); // 17 = hive never rose: shoot from Start 1
                }
                break;

            // ---- Flower pollen retrieval (hive rose / shot path only) ----
            case 5:
                // Open both flippers (bar stays STOWED for the approach move)
                rightFlipper.setPosition(flipperRightOpenPosition);
                leftFlipper.setPosition(flipperLeftOpenPosition);
                advanceStep();
                break;

            case 6:
                // Flower approach point: line up just short of the flower. Precise full stop, so the
                // drive into the flower (step 8) is straight in.
                if (moveToWaypoint(flowerHeadingDegrees, flowerApproachXInches, flowerApproachYInches, 5000, true, PRECISE_POSITION_TOLERANCE_INCHES, PRECISE_HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 7000.0) {
                    stopAllDriveMotors(false);
                    advanceStep();
                }
                break;

            case 7:
                // Just before the flower entry move: bar to GATHERING, intake on.
                // Wait for the bar to finish moving before driving into the flower.
                flowerBar.setPosition(flowerBarGatheringPosition);
                intake.setPower(1.0); //bring in speciman
                if (elapsedInStep >= FLOWER_BAR_MOVE_MS) {
                    advanceStep();
                }
                break;

            case 8:
                // Drive into the flower: straight forward at STALL_PUSH_POWER until the robot stalls
                // against the back of the flower, then push FLOWER_PUSH_MS more. No heading correction:
                // the open flippers hit the wall and square the robot up.
                if (driveUntilStall(STALL_PUSH_POWER, FLOWER_DRIVE_IN_TIMEOUT_MS, flowerHeadingDegrees)) {
                    advanceStep();
                }
                break;

            case 9:
                // Back off FLOWER_BACKOFF_INCHES from the stalled position. The brakes hold the
                // robot pressed against the flower, which pins the bar so it can't cycle.
                if (backOffFromStall(FLOWER_BACKOFF_INCHES, FLOWER_BACKOFF_POWER, FLOWER_BACKOFF_TIMEOUT_MS)) {
                    advanceStep();
                }
                break;

            case 10:
                // Pause in the flower (bar GATHERING, intake on), cycling the bar up and down
                // FLOWER_BAR_CYCLE_COUNT times. Half-period 0 = raised, 1 = back at GATHERING, ...
                // After the last cycle the bar holds GATHERING for the rest of the pause.
                {
                    double cycleTotalMs = FLOWER_BAR_CYCLE_COUNT * 2 * FLOWER_BAR_CYCLE_MOVE_MS;
                    int halfPeriod = (int) (elapsedInStep / FLOWER_BAR_CYCLE_MOVE_MS);
                    if (elapsedInStep < cycleTotalMs && halfPeriod % 2 == 0) {
                        flowerBar.setPosition(flowerBarGatheringPosition - FLOWER_BAR_CYCLE_OFFSET);
                    } else {
                        flowerBar.setPosition(flowerBarGatheringPosition);
                    }
                    if (elapsedInStep >= Math.max(FLOWER_GATHER_DWELL_MS, cycleTotalMs)) {
                        flowerBar.setPosition(flowerBarGatheringPosition);
                        advanceStep();
                    }
                }
                break;

            case 11:
                // close flippers
                rightFlipper.setPosition(flipperRightStowedPosition);
                leftFlipper.setPosition(flipperLeftStowedPosition);
                advanceStep();
                break;

            case 12:
                // Back away from the flower (robot faces +Y, so back up toward -Y).
                // Pass-through point: no full stop, robot carries straight into the next move.
                // Once out: intake off, then bar to STOWED right away (before any significant turn).
                // The bar stays STOWED for every step after this one.
                if (moveToWaypoint(flowerHeadingDegrees, flowerBackOutXInches, flowerBackOutYInches, 3000, false, PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES)) {
                    intake.setPower(0.0);
                    flowerBar.setPosition(flowerBarStowedPosition);
                    advanceStep();
                }
                if (elapsedInStep >= 5000.0) {
                    stopAllDriveMotors(false);
                    intake.setPower(0.0);
                    flowerBar.setPosition(flowerBarStowedPosition);
                    advanceStep();
                }
                break;

            // ---- Return to the shoot position and shoot a 2nd time ----
            case 13:
                // Spin the shooter back up during the drive back, so RPM is ready on arrival.
                // Retrace the path in: pass through the off-wall point (no full stop) so the
                // robot doesn't cut diagonally across the flower.
                shooterOn = true;
                if (moveToWaypoint(offWallHeadingDegrees, offWallXInches, offWallYInches, 3000, false, PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 5000.0) {
                    advanceStep();
                }
                break;

            case 14:
                // Back to the 1st shot's position (start pose 1 in. off the wall, turned to 85 deg),
                // same as Match3Start3FlowerAutoV3. Bar already STOWED (step 12).
                if (moveToWaypoint(85.0, autoStartXInches, autoStartYInches-1.0, 2000, true, POSITION_TOLERANCE_INCHES, HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 5000.0) {
                    stopAllDriveMotors(false);
                    advanceStep();
                }
                break;

            case 15:
                // 2nd shot (runShot turns the shooter off when done)
                if (runShot(nowMs, elapsedInStep)) {
                    advanceStep();
                }
                break;

            case 16:
                // Can't drive from the shoot position straight to park - pass through the
                // step 4 off-wall waypoint first (no full stop). Bar stays STOWED.
                if (moveToWaypoint(offWallHeadingDegrees, offWallXInches, offWallYInches, 3000, false, PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES)) {
                    jumpToStep(24); // 24 = park
                }
                if (elapsedInStep >= 5000.0) {
                    jumpToStep(24); // 24 = park
                }
                break;

            // ---- Hive never rose: shoot from the Start 1 shoot point ----
            case 17:
                // Reverse of Start 1: still facing the back wall, back up to the Start 1 turn spot
                // north of the hive. Bar stays STOWED (no intake on this path).
                if (moveToWaypoint(turnHeadingDegrees, turnXInches, turnYInches, 8000, true, POSITION_TOLERANCE_INCHES, HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 10000.0) {
                    stopAllDriveMotors(false);
                    advanceStep();
                }
                break;

            case 18:
                // Turn to face the audience at the Start 1 under-hive stop
                if (moveToWaypoint(underHiveHeadingDegrees, underHiveXInches, underHiveYInches, 8000, true, POSITION_TOLERANCE_INCHES, HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 10000.0) {
                    stopAllDriveMotors(false);
                    advanceStep();
                }
                break;

            case 19:
                // Drive under the hive to the Start 1 shoot point. Precise stop. Bar already STOWED.
                if (moveToWaypoint(start1ShootHeadingDegrees, start1ShootXInches, start1ShootYInches, 8000, true, PRECISE_POSITION_TOLERANCE_INCHES, PRECISE_HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 10000.0) {
                    stopAllDriveMotors(false);
                    advanceStep();
                }
                break;

            case 20:
                // Shoot from the Start 1 shoot point (runShot turns the shooter off when done)
                if (runShot(nowMs, elapsedInStep)) {
                    advanceStep();
                }
                break;

            case 21:
                // Same as Start 1: drive back under the hive, still facing the audience. Bar stays STOWED.
                if (moveToWaypoint(underHiveHeadingDegrees, underHiveXInches, underHiveYInches, 8000, true, POSITION_TOLERANCE_INCHES, HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 10000.0) {
                    stopAllDriveMotors(false);
                    advanceStep();
                }
                break;

            case 22:
                // Same as Start 1: turn to face the back wall
                if (moveToWaypoint(turnHeadingDegrees, turnXInches, turnYInches, 8000, true, POSITION_TOLERANCE_INCHES, HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 10000.0) {
                    stopAllDriveMotors(false);
                    advanceStep();
                }
                break;

            case 23:
                // Pass through the Start 3 flower approach point (no full stop), then park
                if (moveToWaypoint(flowerHeadingDegrees, flowerApproachXInches, flowerApproachYInches, 5000, false, PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES)) {
                    jumpToStep(24); // 24 = park
                }
                if (elapsedInStep >= 7000.0) {
                    jumpToStep(24); // 24 = park
                }
                break;

            // ---- Park (both paths) ----
            case 24:
                // Park in the Start 3 park spot
                if (moveToWaypoint(autoLeaveHeadingDegrees, autoLeaveXInches, autoLeaveYInches, 8000, true, PRECISE_POSITION_TOLERANCE_INCHES, PRECISE_HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 10000.0) {
                    stopAllDriveMotors(false);
                    advanceStep();
                }
                break;

            default:
                stopAllDriveMotors(true);
                break;
        }
    }

    /**
     * Updates targetDistanceInches from the current Pinpoint pose.
     */
    private void updateTargetDistance() {
        Pose2D pose = pinpoint.getPosition();
        calculateHeadingForLauncherAim(pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH), pose.getHeading(AngleUnit.RADIANS));
    }

    /**
     * Recomputes the pollen shooter speed from distance to goal and sends it to the motor
     * while the shooter is on (0 when off).
     */
    private void updateShooterSpeed() {
        updateTargetDistance();
        // Distance used for RPM is capped at SHOOTER_RPM_MAX_DISTANCE_INCHES
        double rpmDistanceInches = Math.min(targetDistanceInches, SHOOTER_RPM_MAX_DISTANCE_INCHES);
        double pollenShooterRPM = pollenShooterRPMGain * pollenShooterRPMSlope * rpmDistanceInches + pollenShooterRPMOffset;
        pollenShooterSpeed = (int) (pollenShooterRPM * 28 / 60); // RPM converted to ticks/sec
        if (shooterOn) {
            pollenShooter.setVelocity(pollenShooterSpeed);
        } else {
            pollenShooter.setVelocity(0);
        }
    }

    /**
     * Calculates heading in radians so the rearward-facing ball launcher exit point
     * aims directly at the center of the nearest hive opening.
     * Also updates targetDistanceInches. (Same as Match3LimeLightTeleopV3.)
     */
    private double calculateHeadingForLauncherAim(double robotX, double robotY, double robotHeading) {
        // Transform launcher exit offset (match2 robot was -9.0 in X, -4.0 in Y) into field coordinates
        double launcherX = robotX + laucherToRobotCenterX * Math.cos(robotHeading) - laucherToRobotCenterY * Math.sin(robotHeading);
        double launcherY = robotY + laucherToRobotCenterX * Math.sin(robotHeading) + laucherToRobotCenterY * Math.cos(robotHeading);

        // Distance to Hive 1 (-12.75, -16.84)
        double hive1X = -12.75;
        double hive1Y = -16.84;
        double dx1 = launcherX - hive1X;
        double dy1 = launcherY - hive1Y;
        double dist1Sq = dx1 * dx1 + dy1 * dy1;

        // Distance to Hive 2 (-12.75, +16.84)
        double hive2X = -12.75;
        double hive2Y = 16.84;
        double dx2 = launcherX - hive2X;
        double dy2 = launcherY - hive2Y;
        double dist2Sq = dx2 * dx2 + dy2 * dy2;

        // Pick whichever hive is closer to launcher
        double bestHiveX = hive1X;
        double bestHiveY = hive1Y;
        double bestDistSq = dist1Sq;
        if (dist2Sq < dist1Sq) {
            bestHiveX = hive2X;
            bestHiveY = hive2Y;
            bestDistSq = dist2Sq;
        }

        // Update global target distance to hive opening (in inches)
        targetDistanceInches = Math.sqrt(bestDistSq);

        // Heading so rearward launcher (-X_robot) points at target:
        return Math.atan2(launcherY - bestHiveY, launcherX - bestHiveX);
    }

    /**
     * Runs one shot - call once per loop while shooting. Opens the gate as soon as RPM is OK
     * (or after SHOOT_MAX_RPM_WAIT_MS regardless), keeps it open for SHOOT_GATE_OPEN_MS,
     * then closes it and turns the shooter off.
     * @return true once the shot is finished
     */
    private boolean runShot(double nowMs, double elapsedInStep) {
        if (gateOpenedAtMs < 0) {
            if (rpmReady || elapsedInStep >= SHOOT_MAX_RPM_WAIT_MS) {
                pollenGate.setPosition(pollenGateOpen);
                gateOpenedAtMs = nowMs;
            }
            return false;
        }
        if (nowMs - gateOpenedAtMs >= SHOOT_GATE_OPEN_MS) {
            pollenGate.setPosition(pollenGateClosed);
            shooterOn = false;
            gateOpenedAtMs = -1; // ready for the next shot
            return true;
        }
        return false;
    }

    private void advanceStep() {
        autoStep++;
        stepStartTimeMs = -1;
    }

    // Jump to any step number (used to branch between the hive rose / hive never rose paths)
    private void jumpToStep(int step) {
        autoStep = step;
        stepStartTimeMs = -1;
    }

    private void initPinpoint(double xPodOffsetInches, double yPodOffsetInches, double startXInches, double startYInches, double startHeadingDegrees) {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(25.4 * xPodOffsetInches, 25.4 * yPodOffsetInches, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.REVERSED);
        pinpoint.resetPosAndIMU();
        sleep(500);
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, startXInches, startYInches, AngleUnit.DEGREES, startHeadingDegrees));
    }
}
