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
 * Match3Start1Flower2AutoV3  (Driver Hub: Start1Flower2AutoV3)
 * -----------------------------------------------------------------------------
 * Match 3 Autonomous OpMode: starts at Start 1, gets pollen at the Start 2 flower (F2).
 * Built from Match3Start2FlowerAutonomousV3 (flower, hive check and park are unchanged).
 *   1. Shoot from the Start 1 start position (same as Match3Start1FlowerAutonomousV3).
 *   2. Get pollen at F2 (flippers open, flower bar GATHERING, intake on, drive hard into the
 *      flower, back off 1/4 in., cycle the bar),
 *      back away with the intake still on.
 *   3. Drive to the Start 2 shoot position and check the hive.
 *      - Hive up:   shoot, then park as Start 2 does (through the flower back-away point).
 *      - Hive down: no shot here. Pass through the flower back-away point (same as hive up)
 *                   and the Start 2 park point (keeps clear of the hive frame), drive to the
 *                   Start 3 approach point, then the Start 3 shoot point (same
 *                   as Match3Start3FlowerAutoV3's 2nd shot), shoot, back out through the Start 3
 *                   approach point, then park.
 *      - Every path ends in the Start 2 park.
 *      - No alliance seen at INIT (hive can't be checked): drive to the Start 2 shoot position,
 *                   skip the hive check, and take the hive-down path (assume the hive went down
 *                   after the 1st volley).
 * Flower bar (servo "flowerBar"): STOWED for the whole auto except GATHERING for the flower.
 * At the conclusion of autonomous, saves the final Pinpoint pose into
 * PoseStorage.currentPose so that TeleOp can carry over exact field position.
 * -----------------------------------------------------------------------------
 */

@Autonomous(name="Start1Flower2AutoV3", group="Linear OpMode", preselectTeleOp="LimeLightTeleopV3")
public class Match3Start1Flower2AutoV3 extends LinearOpMode {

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
    private boolean hiveDown = false;  // true = hive down (or no alliance seen): skip the 2nd shot at Start 2, shoot from Start 3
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
    // Start pose (Start 1, same as Match3Start1FlowerAutonomousV3), 1st shot from here (step 1)
    private double autoStartXInches = -9.5;
    private double autoStartYInches =  -71.0+9.0;
    private double autoStartHeadingDegrees = -90.0;

    // Flower F2 entry point (no step drives here: the approach and back-out points are offsets from it). Flower center Y = -24; robot center 2 in. to the RIGHT of it
    // (facing 180, robot right = +Y) for the new bar
    private double flowerXInches = -60.0-2.0;
    private double flowerYInches = -24.0+1.5;
    private double flowerHeadingDegrees = 180.0; // flower entry is always the nearest of 0, 90, 180, -90

    // Flower approach (step 2) and back-out pass-through (step 8): this far +X of the flower entry
    private static final double FLOWER_APPROACH_OFFSET_INCHES = 14.0;
    private double flowerApproachXInches = flowerXInches + FLOWER_APPROACH_OFFSET_INCHES;
    private double flowerApproachYInches = flowerYInches;
    private double flowerBackOutXInches = flowerXInches + FLOWER_APPROACH_OFFSET_INCHES;
    private double flowerBackOutYInches = flowerYInches;

    // Start 2 shoot position T2 (step 9) + hive check (step 10) + 2nd shot if hive up (step 11).
    // Same as Match3Start2FlowerAutonomousV3: Start 2 start pose moved 1 in. left, 2 in. up, turned 20 deg.
    private double shootXInches = (-18.5-1.0-9.0) - 1.0;   // -29.5
    private double shootYInches = (-71.0+9.0) + 4.0;       // -60.0
    private double shootHeadingDegrees = -90.0 - 20.0;     // -110

    // ---- Hive up: Start 2 park ----
    // Pass-through on the way to park (step 12, both paths), already turned to the park heading
    private double start2ParkPassXInches = flowerXInches + FLOWER_APPROACH_OFFSET_INCHES;
    private double start2ParkPassYInches = flowerYInches;
    private double start2ParkPassHeadingDegrees = -90.0;

    // Start 2 park, facing the audience - EVERY path ends here (step 18).
    // The hive-down path also passes through this point on the way to the Start 3 shot (step 13),
    // already turned to face the back wall (start3ApproachHeadingDegrees).
    private double start2ParkXInches = -71.0+5.0+9.0;
    private double start2ParkYInches =  24.0+4.0-9.0;
    private double start2ParkHeadingDegrees = -90.0;

    // ---- Hive down (or no alliance seen): Start 3 shot, then the Start 2 park above ----
    // Start 3 approach / off-wall point W3 (steps 14 and 17, pass-through) - same as Match3Start3FlowerAutoV3
    private double start3ApproachXInches = -24.0+3.0+9.0;          // -12.0
    private double start3ApproachYInches = (71.0-9.0) - 8.0;       // 54.0
    private double start3ApproachHeadingDegrees = 90.0;

    // Start 3 shoot point (steps 15-16) - same as Match3Start3FlowerAutoV3 2nd shot
    // (Start 3 start pose 1 in. off the wall, turned to 85 deg)
    private double start3ShootXInches = -24.0+3.0+9.0;             // -12.0
    private double start3ShootYInches = (71.0-9.0) - 1.0;          // 61.0
    private double start3ShootHeadingDegrees = 85.0;
    // ===================================== end FIELD POSITIONS ===============================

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
    private boolean rpmReady = false; // RPM_OK() result, checked every loop so the 1 sec dwell is met while driving

    // Shooting tuning (same approach as Match3Start3FlowerAutoV3)
    private static final double SHOOT_GATE_OPEN_MS = 2250;    // gate stays open this long (4 pollen take ~2 sec), then closes
    private static final double SHOOT_MAX_RPM_WAIT_MS = 1000; // open the gate by this mark even if RPM isn't OK
    private static final double FIRST_SHOT_MAX_RPM_WAIT_MS = 4000; // 1st shot: shooter only starts at START (same as Start 1)
    private double gateOpenedAtMs = -1;                       // time the gate opened during the current shot (-1 = not yet)

    // Hive check before the second shot (same tag detection as Match3Start3FlowerAutoV3)
    private static final double HIVE_RISE_WAIT_MS = 1000;       // look for our hive tags this long before deciding the hive is down
    private static final int    HIVE_RISE_MIN_TAGS = 3;       // at least this many of our tags must be seen
    private static final double HIVE_RISE_DWELL_MS = 250;     // tags must be seen this long in a row (Limelight data flickers)
    private double hiveTagsSeenSinceMs = -1;
    private int hiveTagCount = 0;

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

            // Keep the last alliance color seen, so a missed frame doesn't reset it
            String seenAlliance = detectAllianceColor();
            if (!seenAlliance.equals("NONE")) {
                allianceColor = seenAlliance;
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
            rpmReady = RPM_OK();  // check every loop so the RPM dwell is already met when we reach the shoot position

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
                shooterOn = true;
                advanceStep();
                break;

            case 1:
                // First shot, from the Start 1 start position (no move first)
                if (runShot(nowMs, elapsedInStep, FIRST_SHOT_MAX_RPM_WAIT_MS)) {
                    advanceStep();
                }
                break;

            // ---- Flower pollen retrieval ----
            case 2:
                // Flower approach point: FLOWER_APPROACH_OFFSET_INCHES +X of the flower, facing the
                // flower. Precise full stop, so the drive into the flower is straight in. Bar stays STOWED.
                if (moveToWaypoint(flowerHeadingDegrees, flowerApproachXInches, flowerApproachYInches, 5000, true, PRECISE_POSITION_TOLERANCE_INCHES, PRECISE_HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 8000.0) {
                    stopAllDriveMotors(false);
                    advanceStep();
                }
                break;

            case 3:
                // Just before the flower entry move: open both flippers, bar to GATHERING, intake on.
                // Wait for the bar to finish moving before driving into the flower.
                rightFlipper.setPosition(flipperRightOpenPosition);
                leftFlipper.setPosition(flipperLeftOpenPosition);
                flowerBar.setPosition(flowerBarGatheringPosition);
                intake.setPower(1.0); //bring in speciman
                if (elapsedInStep >= FLOWER_BAR_MOVE_MS) {
                    advanceStep();
                }
                break;

            case 4:
                // Drive into the flower: straight forward at STALL_PUSH_POWER until the robot stalls
                // against the back of the flower, then push FLOWER_PUSH_MS more. No heading correction:
                // the open flippers hit the wall and square the robot up.
                if (driveUntilStall(STALL_PUSH_POWER, FLOWER_DRIVE_IN_TIMEOUT_MS, flowerHeadingDegrees)) {
                    advanceStep();
                }
                break;

            case 5:
                // Back off FLOWER_BACKOFF_INCHES from the stalled position. The brakes hold the
                // robot pressed against the flower, which pins the bar so it can't cycle.
                if (backOffFromStall(FLOWER_BACKOFF_INCHES, FLOWER_BACKOFF_POWER, FLOWER_BACKOFF_TIMEOUT_MS)) {
                    advanceStep();
                }
                break;

            case 6:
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

            case 7:
                // Stow both flippers. Intake stays on while driving out of the flower.
                rightFlipper.setPosition(flipperRightStowedPosition);
                leftFlipper.setPosition(flipperLeftStowedPosition);
                advanceStep();
                break;

            case 8:
                // Back away from the flower. Pass-through point: no full stop, robot carries straight
                // into the drive back to the shoot position (step 9). Once out of the flower: intake off,
                // bar to STOWED before the turn toward the shoot position (no more intake this auto).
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

            // ---- Return to the shoot 2 position, shoot again only if the hive is still up ----
            case 9:
                // Spin the shooter up while driving to the Start 2 shoot position. Bar already STOWED (step 8).
                // No alliance detected: the hive can't be checked, so assume it went down after the
                // 1st volley - skip the hive check and take the hive-down path (step 12, then Start 3 shot).
                shooterOn = true;
                if (moveToWaypoint(shootHeadingDegrees, shootXInches, shootYInches, 5000, true, PRECISE_POSITION_TOLERANCE_INCHES, PRECISE_HEADING_TOLERANCE_DEGREES)
                        || elapsedInStep >= 8000.0) {
                    if (elapsedInStep >= 8000.0) stopAllDriveMotors(false);
                    hiveTagsSeenSinceMs = -1;
                    if (allianceColor.equals("NONE")) {
                        hiveDown = true;
                        jumpToStep(12);
                    } else {
                        advanceStep();
                    }
                }
                break;

            case 10:
                // Hive check: our tags seen -> hive still up, shoot here. Not seen in time -> hive down:
                // skip the shot here (step 11), pass through step 12, then shoot from the Start 3
                // shoot point (steps 13-16). Shooter stays on for that shot.
                if (hiveRiseDetected()) {
                    advanceStep();
                } else if (elapsedInStep >= HIVE_RISE_WAIT_MS) {
                    hiveDown = true;
                    jumpToStep(12);
                }
                break;

            case 11:
                // Second shot (hive up), then the Start 2 park
                if (runShot(nowMs, elapsedInStep, SHOOT_MAX_RPM_WAIT_MS)) {
                    jumpToStep(12);
                }
                break;

            // ---- Both paths: pass through the back-away point. Hive up: straight to the Start 2 park ----
            case 12:
                // Pass through the back-away point (no full stop). Bar stays STOWED.
                // Hive up -> Start 2 park (step 18). Hive down -> Start 2 park point, then Start 3 shot (step 13).
                if (moveToWaypoint(start2ParkPassHeadingDegrees, start2ParkPassXInches, start2ParkPassYInches, 5000, false, PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES)) {
                    if (hiveDown) advanceStep(); else jumpToStep(18);
                }
                if (elapsedInStep >= 7000.0) {
                    stopAllDriveMotors(false);
                    if (hiveDown) advanceStep(); else jumpToStep(18);
                }
                break;

            // ---- Hive down: shoot from the Start 3 shoot point ----
            case 13:
                // Pass through the Start 2 park point (no full stop), turning to face the back wall.
                // Going this way keeps the drive up the field clear of the hive frame.
                if (moveToWaypoint(start3ApproachHeadingDegrees, start2ParkXInches, start2ParkYInches, 5000, false, PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 7000.0) {
                    advanceStep();
                }
                break;

            case 14:
                // Start 3 approach point, already facing the back wall (no full stop)
                if (moveToWaypoint(start3ApproachHeadingDegrees, start3ApproachXInches, start3ApproachYInches, 6000, false, PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 8000.0) {
                    advanceStep();
                }
                break;

            case 15:
                // Start 3 shoot point (same as Match3Start3FlowerAutoV3 2nd shot)
                if (moveToWaypoint(start3ShootHeadingDegrees, start3ShootXInches, start3ShootYInches, 2000, true, POSITION_TOLERANCE_INCHES, HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 5000.0) {
                    stopAllDriveMotors(false);
                    advanceStep();
                }
                break;

            case 16:
                // Shoot into the risen back opening (shooter has been on since step 9)
                if (runShot(nowMs, elapsedInStep, SHOOT_MAX_RPM_WAIT_MS)) {
                    advanceStep();
                }
                break;

            case 17:
                // Reverse the path in: back out through the Start 3 approach point (no full stop)
                if (moveToWaypoint(start3ApproachHeadingDegrees, start3ApproachXInches, start3ApproachYInches, 3000, false, PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 5000.0) {
                    advanceStep();
                }
                break;

            // ---- Park (both paths) ----
            case 18:
                // Start 2 park, turning to face the audience on the way
                if (moveToWaypoint(start2ParkHeadingDegrees, start2ParkXInches, start2ParkYInches, 8000, true, PRECISE_POSITION_TOLERANCE_INCHES, PRECISE_HEADING_TOLERANCE_DEGREES)) {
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
     * (or after maxRpmWaitMs regardless), keeps it open for SHOOT_GATE_OPEN_MS,
     * then closes it and turns the shooter off.
     * @return true once the shot is finished
     */
    private boolean runShot(double nowMs, double elapsedInStep, double maxRpmWaitMs) {
        if (gateOpenedAtMs < 0) {
            if (rpmReady || elapsedInStep >= maxRpmWaitMs) {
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

    /**
     * Counts how many of OUR alliance's hive tags the Limelight sees right now.
     * Red tags are IDs 30-37, blue tags are IDs 38-45. Tags of the other color are ignored.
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
     * Non-blocking hive-up check - call once per loop. Returns true once at least
     * HIVE_RISE_MIN_TAGS of our tags have been seen for HIVE_RISE_DWELL_MS in a row.
     * If there is no Limelight or our alliance is unknown, this never returns true (hive treated as down).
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

    // Jump to any step number (used to branch between shoot again / park)
    private void jumpToStep(int step) {
        autoStep = step;
        stepStartTimeMs = -1;
    }

    private void advanceStep() {
        autoStep++;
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
