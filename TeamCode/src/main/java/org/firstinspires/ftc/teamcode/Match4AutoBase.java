package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.Match4Constants.*;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/*
 * Match4AutoBase
 * -----------------------------------------------------------------------------
 * Everything the five Match4 autos share: field positions, auto-only constants, and the functions that
 * drive, gather, aim, shoot and check the hive. Not an OpMode, so it is not on the Driver Hub.
 *
 * "extends Match4AutoBase" gives an auto everything in this file, as if it were typed in the auto.
 * CAREFUL: a change here changes ALL FIVE autos.
 *
 * Each auto file has only: its start point, its match clock limits (if any), and its steps.
 * Numbers shared with TeleOp are in Match4Constants. Functions shared with TeleOp are in Match4Common.
 *
 * protected = the autos can use it.   private = only used inside this file.
 *
 * Changed 2026-12-20: new file. All of this used to be copied in each of the five autos. No values or functions
 *   changed. New: setStartPoint(), where each auto gives its start point.
 * Changed 2026-12-30: INIT watches the Pinpoint heading for drift and recalibrates it (checkInitDrift).
 *   Drifting again right after a recalibration: alert on the Driver Hub and the status LED flashes red. Not robot tested.
 * -----------------------------------------------------------------------------
 */
public abstract class Match4AutoBase extends Match4Common {

    // Declare OpMode members for hardware.
    protected ElapsedTime runtime = new ElapsedTime();
    private DcMotor frontLeftDrive = null;
    private DcMotor backLeftDrive = null;
    private DcMotor frontRightDrive = null;
    private DcMotor backRightDrive = null;
    protected DcMotor intake         = null;
    private DcMotorEx pollenShooter = null;
    protected Servo     rightFlipper = null;
    protected Servo     leftFlipper  = null;
    private Servo pollenGate = null;
    private Servo nectarGate = null;   // nectar is not allowed in auto: held closed
    protected Servo flowerBar  = null;
    private Servo statusLed  = null;   // goBILDA RGB indicator light (null if not in the configuration)

    // Shooter RPM scales with distance to goal (slope, offset and max distance are in Match4Constants):
    //   RPM = RPMGain * RPMSlope * distance(inches) + RPMOffset
    private double pollenShooterRPMGain = 1.0; // fixed in auto (no dpad adjustment)
    private int pollenShooterSpeed = 2366 * 28 / 60; // RPM converted to ticks/sec (recomputed every loop from distance)
    protected boolean shooterOn = false; // when true, the shooter velocity is updated every loop from distance
    protected boolean hiveDown = false;  // true = hive was down at the last hive check (or no alliance seen)
    private double targetDistanceInches = 0.0; // distance from launcher exit to nearest hive opening (inches)

    private double pollenRawRPM = 0;      // unsmoothed, steps of about 43 RPM: first shot
    private double pollenFilteredRPM = 0; // smoothed: later shots and telemetry

    // Bar cycling during the flower pause: raise the bar FLOWER_BAR_CYCLE_OFFSET above GATHERING
    // (lower servo value = higher) and back down, FLOWER_BAR_CYCLE_COUNT times.
    // TUNE offset and move time with Match3FlowerBarTunerV3 (now in TeamCode/archive).
    private static final double FLOWER_BAR_CYCLE_OFFSET = 0.03; // how far the bar raises above GATHERING
    private static final double FLOWER_BAR_CYCLE_MOVE_MS = 200;  // time for each direction (up or down)
    private static final int    FLOWER_BAR_CYCLE_COUNT = 4;      // number of up+down cycles

    private String ledState = "OFF"; // telemetry

    // =========================================================================================
    // FIELD POSITIONS - every point the Match4 autos drive to. A change here changes ALL five autos.
    //   Names match 26-27 Season\Match4_Auto_Positions_Red.pptx.
    //   Pinpoint field inches: (0,0) = field center, +X = right (toward blue), +Y = away from
    //   the audience. Heading 0 = facing +X, + = counter-clockwise. Positions are the ROBOT CENTER.
    // =========================================================================================
    // Start points. S1 = SH1 (1st shot from S1 with no move).
    protected static final double s1XInches = -9.5;
    protected static final double s1YInches = -71.0+9.0;                     // -62
    protected static final double s1HeadingDegrees = -90.0;
    // SH1 for the 2nd shot there: S1 but 1 in. off the wall (like SH3), so the robot can turn for the camera aim
    protected static final double sh1YInches = s1YInches + 1.0;              // -61
    protected static final double s2XInches = -18.5-1.0-9.0;                 // -28.5
    protected static final double s2YInches = -71.0+9.0;                     // -62
    protected static final double s2HeadingDegrees = -90.0;
    protected static final double s3XInches = -24.0+3.0+9.0;                 // -12
    protected static final double s3YInches =  71.0-9.0;                     // 62
    protected static final double s3HeadingDegrees = 90.0;

    // Flower approach points are this far short of the flower entry (the drive-in goes the rest of the way)
    protected static final double FLOWER_APPROACH_OFFSET_INCHES = 14.0;

    // Flower 2 entry (no step drives here: F2A is offset from it). Robot center 2 in. right of the flower center
    // (both flowers; was 1.5 in., then 2.5 in. 12-20: pollen sometimes missed the right end of the flower bar;
    // 2.0 in. 12-26: at 2.5 the Start1 autos hit Flower 1 with the flower bar strut).
    protected static final double flower2XInches = -60.0-2.0;                // -62
    protected static final double flower2YInches = -24.0+2.0;                // -22 (was -21.5 12-20, -22.5 before)
    protected static final double flower2HeadingDegrees = 180.0;
    // F2A: Flower 2 approach and back-out
    protected static final double f2aXInches = flower2XInches + FLOWER_APPROACH_OFFSET_INCHES;   // -48
    protected static final double f2aYInches = flower2YInches;                                   // -22

    // SH2 = HC2: Start 2 shoot position + hive check (same as Match3Start2FlowerAutonomousV3)
    protected static final double sh2XInches = (-18.5-1.0-9.0) - 1.0;        // -29.5
    protected static final double sh2YInches = (-71.0+9.0) + 2.0;            // -60.0
    protected static final double sh2HeadingDegrees = -90.0 - 20.0;          // -110

    // P2P: Park 2 pass-through (1 in. from F2A, did not move with the flowers 12-20), arriving facing -90 (as Match3)
    protected static final double p2pXInches = f2aXInches;                   // -48
    protected static final double p2pYInches = -24.0+1.5;                    // -22.5
    protected static final double p2pHeadingDegrees = -90.0;

    // V1: pass-through point on the way from the Flower 2 side to F1A. Keeps the robot clear of the hive corner
    // (about X -24.5, Y 19.5): the straight line P2P -> F1A hits it with the front right wheel.
    protected static final double v1XInches = -40.0;
    protected static final double v1YInches =  28.0;
    protected static final double v1HeadingDegrees = 90.0;

    // Flower 1 entry (no step drives here: F1A is offset from it)
    protected static final double flower1XInches = -24.0+2.0;                // -22 (was -21.5 12-20, -22.5 before)
    protected static final double flower1YInches = 59.0+2.0;                 // 61
    protected static final double flower1HeadingDegrees = 90.0;
    protected static final double flower1ShootHeadingDegrees = 103.5;        // (was 105.0 for X -22.5, 12-20) aim for the shot from Flower 1 (calculated, tune on the field)
    // SHF1: same spot as the shot after the Flower 1 gather (1 in. back), for driving there with the bar stowed
    protected static final double shf1XInches = flower1XInches;              // -22
    protected static final double shf1YInches = 56.0;                        // (was 55.0, then 53.5 12-27: intake end stopped ~4 in. from the flower; 52.5 12-20) aim for 1-2 in. from the flower
    // F1A: Flower 1 approach and back-out
    protected static final double f1aXInches = flower1XInches;                                   // -22
    protected static final double f1aYInches = flower1YInches - FLOWER_APPROACH_OFFSET_INCHES;   // 47

    // W3: Start 3 off-wall / approach to SH3 (pass-through)
    protected static final double w3XInches = -24.0+3.0+9.0;                 // -12
    protected static final double w3YInches = (71.0-9.0) - 8.0;              // 54
    protected static final double w3HeadingDegrees = 90.0;

    // SH3 = HC3: Start 3 shoot point (Start 3 start pose 1 in. off the wall, turned to 85 deg)
    protected static final double sh3XInches = -24.0+3.0+9.0;                // -12
    protected static final double sh3YInches = (71.0-9.0) - 1.0;             // 61
    protected static final double sh3HeadingDegrees = 85.0;

    // GA: garden approach and back-out (garden wall contact at robot Y = -62; the pickup is a drive-to-stall)
    protected static final double gaXInches = -61.5;
    protected static final double gaYInches = -54.0;
    protected static final double gardenHeadingDegrees = -90.0;

    // UH1 / UH2: under-hive full-stop points. Very little room beside the robot under the hive:
    // no turning while under it. The 180 deg turn happens AT the point (turn in place, full stop).
    // Everywhere else the robot turns during the drive (no turn in place).
    protected static final double uh1XInches = -11.0;
    protected static final double uh1YInches =  30.0;
    protected static final double uh2XInches = -11.0;
    protected static final double uh2YInches = -48.0;

    // Parks (picked in the INIT menu)
    protected static final double p2XInches = -71.0+5.0+9.0;                 // -57
    protected static final double p2YInches =  24.0+4.0-9.0;                 // 19
    protected static final double p2HeadingDegrees = -90.0;
    protected static final double p3XInches = -71.0+4.5+9.0;                 // -57.5
    protected static final double p3YInches =  44.0+9.0-1.5;                 // 51.5 (was 53, 12-20)
    protected static final double p3HeadingDegrees = 90.0;
    // ===================================== end FIELD POSITIONS ===============================

    // This auto's start point (S1, S2 or S3). Each auto sets these in setStartPoint().
    protected double autoStartXInches;
    protected double autoStartYInches;
    protected double autoStartHeadingDegrees;

    // Pinpoint heading drift check during INIT (12-30: one Rabbit run drifted 0.37 deg/s, ~10 deg by the end).
    // Robot still (pods not turning) but the heading moves = gyro drift: recalibrate and set the start point again.
    // Slow drift is normal: during a long INIT it just gets recalibrated away each time it adds up to the limit.
    // Back at the limit within DRIFT_ALERT_WITHIN_MS of a recalibration = it didn't help: alert on the Driver Hub, LED flashes red.
    private static final double INIT_DRIFT_LIMIT_DEG = 0.2;    // more drift than this: recalibrate
    private static final double DRIFT_ALERT_WITHIN_MS = 4000;  // 0.2 deg in 4 s = 0.05 deg/s = 1.5 deg in a 30 s auto (normal: 0.02 deg/s or less)
    private static final double DRIFT_ALERT_BLINK_MS = 250;    // LED flashing red: this long on, this long off
    private static final int    INIT_POD_STILL_TICKS = 5;      // a pod turned more than this (~0.25 mm): the robot was moved, start the check over
    private static final long   PINPOINT_CALIBRATE_MS = 500;   // the Pinpoint needs ~250 ms; the robot must be still
    private boolean driftCheckActive = false;
    private boolean driftAlert = false;      // drifting fast right after a recalibration. Stays on until the next INIT.
    private final ElapsedTime sinceCalibrationTimer = new ElapsedTime();
    private double driftStartHeadingDeg;
    private int driftStartEncoderX;
    private int driftStartEncoderY;
    private double initDriftDeg = 0.0;       // heading change since the check started (telemetry)
    private int initRecalibrations = 0;      // recalibrations during INIT (telemetry)

    // INIT menu: park choice (gamepad1 dpad UP = P3, dpad DOWN = P2)
    protected boolean parkAtP3 = true;

    // Flower pollen retrieval tuning
    protected static final double FLOWER_BAR_MOVE_MS = 500;     // time allowed for the bar to reach GATHERING before driving into the flower
    private static final double FLOWER_GATHER_DWELL_MS = 1600; // pause in the flower with the bar GATHERING and intake on; = bar cycle time (4 x 2 x 200 ms), so no idle time after the last cycle

    // Flower back-off: after stalling against the flower, back straight up this far so the
    // brakes stop pressing the bar into the flower and the bar can cycle.
    protected static final double FLOWER_BACKOFF_INCHES = 0.25;     // distance to back off from the stalled position
    protected static final double FLOWER_BACKOFF_POWER = 0.20;      // just above the 0.17 static-friction floor
    protected static final double FLOWER_BACKOFF_TIMEOUT_MS = 250;  // give up after this long even if not 0.25 in. yet
    // Shooting from Flower 1: stop this far back from the bar-cycling position, then turn in place and shoot
    protected static final double FLOWER_SHOT_BACKOFF_INCHES = 1.0;   // room for the lowered bar to swing to the shot heading (was 2.0, 12-20 auto testing)
    protected static final double FLOWER_SHOT_BACKOFF_TIMEOUT_MS = 1000;
    protected static final double AIM_TURN_TIMEOUT_MS = 2000;
    private boolean aimTurnActive = false;

    // Camera aim and distance for every shot (runCameraShot). First shot: done while the launcher spins up. Same Limelight math and
    // limits as Match4TeleopPI, except the driving speed (3 in/s here, 6 there) and turning speed (10 deg/s here, 20 there). One look and one correction turn per shot; no good look = preset heading and
    // Pinpoint distance.
    private static final int    CAMERA_READINGS_NEEDED = 3;        // pictures in a row that must agree, then averaged
    private static final double CAMERA_AGREE_DEGREES = 2.0;        // a picture farther off than this starts the count over (hive still moving)
    private static final double CAMERA_AGREE_INCHES = 2.0;
    private static final double CAMERA_LOOK_MAX_MS = 400;          // give up on the camera after this long
    private static final double CAMERA_FIRST_LOOK_MAX_MS = 1000;   // same for the first shot: the launcher is still spinning up, and the pipeline was just switched
    private static final double CAMERA_MAX_AGE_MS = 100;           // older pictures are ignored
    private static final double CAMERA_MAX_TURN_RATE_DEG_PER_SEC = 10.0; // same for turning (was 20.0, 12-20)
    private static final double CAMERA_MAX_SPEED_IN_PER_SEC = 3.0; // pictures taken while driving faster than this are ignored (was 6.0, 12-20)
    private static final double CAMERA_MIN_CORRECTION_DEGREES = 2.0;  // closer than this: shoot without turning
    private static final double CAMERA_MAX_CORRECTION_DEGREES = 15.0; // more than this: bad reading, use the preset (was 10.0, 12-27: S1/SH1/SH3 presets start ~5 deg off)
    private static final double CAMERA_MAX_DISTANCE_DIFF_INCHES = 12.0; // camera and Pinpoint distance farther apart than this: bad reading
    private static final double CAMERA_TURN_TIMEOUT_MS = 1500;    // (was 1000, 12-27: room for a 15 deg turn that also backs off the wall)
    private static final double WALL_INCHES = 71.0;                // field center to wall
    private static final double ROBOT_HALF_SIZE_INCHES = 9.0;
    private static final double WALL_TURN_MARGIN_INCHES = 0.5;     // extra room between a turning corner and the wall
    private int cameraShotPhase = 0;          // 0 = start, 1 = looking, 2 = correction turn, 3 = shooting
    private double cameraPhaseStartMs;
    private int cameraReadings = 0;
    private double cameraTurnSumDeg = 0.0;
    private double cameraDistanceSumInches = 0.0;
    private double cameraLastTimestamp = -1;
    private double cameraDistanceInches = Double.NaN; // distance for the RPM during this shot (NaN = use the Pinpoint distance)
    private String cameraShotResult = "-";
    private String cameraLookIssue = "";      // why the last camera picture wasn't used (telemetry)
    private double aimXInches;
    private double aimYInches;
    protected double aimHeadingDegrees;          // heading of the last turnInPlace()
    private double cameraTargetHeadingDegrees;
    private boolean backoffActive = false;

    // Leaving a flower without stopping (leaveFlower): distances from where the robot starts backing out.
    // It must start STRAIGHT back: the strut that holds the flower bar (far left side, angled down from above the
    // chassis front) hits the upper part of the flower if the robot slides sideways with the bar around it.
    private static final double FLOWER_EXIT_BAR_UP_INCHES = 6.0;  // straight back this far, then raise the bar and head for the next point
    private static final double FLOWER_EXIT_TURN_INCHES = 12.0;   // keep the flower heading this far, then turn
    private static final double FLOWER_EXIT_AIM_INCHES = 24.0;    // straight-back part aims this far behind, so it doesn't slow down at 6 in.
    protected boolean flowerExitActive = false;
    private boolean flowerExitBarUp = false;
    private double flowerExitStartXInches;
    private double flowerExitStartYInches;
    private double backoffStartXInches;
    private double backoffStartYInches;
    private double backoffStartTimeMs;

    // Waypoint gains from DriveTunerV3 (forward/strafe 12-20, heading 12-17). Each axis: power = KP x error - KD x speed (D brakes
    // before the target so the high KP / MAX values don't overshoot).
    // Heading correction tuning
    private static final double MIN_TURN_POWER = 0.159; // minimum power to overcome drivetrain static friction (was 0.17)
    private static final double MAX_TURN_POWER = 1.0;  // correction power ceiling (was 0.6)
    private static final double HEADING_KP = 1.794;    // power per radian of error (was 1.43)
    private static final double HEADING_KD = 0.0946;   // power per rad/s of turn speed

    // Axial (forward/back) control tuning for moveToWaypoint full stops (DriveTunerV3, 12-20).
    private static final double AXIAL_KP = 0.1609;         // power per inch of forward/back error (was 0.027)
    private static final double AXIAL_KD = 0.0241;         // power per in/s of forward/back speed (was 0.0032)
    private static final double AXIAL_MIN_POWER = 0.155;   // floor so the last few inches don't crawl (was 0.15)
    private static final double AXIAL_MAX_POWER = 1.0;     // power ceiling (Match4: was 0.6)

    // Drive into the flower (driveUntilStall): straight forward at a fixed power, no heading
    // correction (the open flippers hit the wall and square the robot up), until it stalls.
    // Placed after AXIAL_MIN_POWER because Java won't let a constant use one declared below it.
    protected static final double STALL_PUSH_POWER = AXIAL_MIN_POWER + 0.10; // 0.255 push power (kept low for initial testing; planned 0.30 = +0.15)
    private static final double STALL_ARM_INCHES = 3.0;        // must travel this far before a stall can be detected (a slow start can't trigger it)
    private static final double STALL_CONFIRM_MS = 100;        // speed must stay under STOP_VELOCITY_THRESHOLD this long to count as a stall
    private static final double STALL_HEADING_CHANGE_DEG = 5.0; // once armed, heading this far off the start AND less square to the wall = hit off center and rotating: stop
    protected static final double FLOWER_PUSH_MS = 200;          // keep pushing this long after the stall, to press firmly into the flower
    protected static final double FLOWER_DRIVE_IN_TIMEOUT_MS = 1500; // backup: end the drive-in after this long no matter what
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

    // Strafe (left/right) control tuning for moveToWaypoint full stops (DriveTunerV3, 12-20).
    private static final double STRAFE_KP = 0.0864;        // power per inch of left/right error (was 0.0691)
    private static final double STRAFE_KD = 0.0113;        // power per in/s of left/right speed (was 0.0057)
    private static final double STRAFE_MIN_POWER = 0.309;  // floor so the last few inches don't crawl (was 0.22)
    private static final double STRAFE_MAX_POWER = 1.0;    // power ceiling (Match4: was 0.6)

    // moveToWaypoint has two kinds of move (forward/strafe; the turn control is the same for both):
    //   Full stop (requireFullStop = true): KP and KD, MIN power floors just enough to keep moving, done when
    //     stopped inside the position and heading tolerances.
    //   Pass-through (false): its own KP only (PASS_THROUGH_..._KP), drive power never under PASS_THROUGH_MIN_POWER, done within
    //     PASS_THROUGH_POSITION_TOLERANCE_INCHES of the point OR once past it (so a wide miss never turns back).
    //     Heading is not checked: the robot finishes turning on the next move.
    // Pass-through KPs: OLD = the gains from before the 12-20 tuning. The tuner only tested straight moves with a full stop.
    // The ratio of these two sets how a diagonal move curves: with the 12-20 gains here, a simulation of SH1 -> P2P
    // swung into the hive corner. Check the path clear of the hive before changing them.
    // 12-28 PASS_THROUGH_FAST switch (change, redeploy):
    //   true  = FAST: both KPs x2 (0.054 / 0.1382). Same ratio = same driving direction while power is capped at 1.0.
    //           Full power until ~18.5 in. before the point (OLD: 37 in., earlier than a full-stop move brakes).
    //           Watch for side-to-side weaving near the end of a leg (no D term) and the V1 -> SHF1 corner.
    //   false = OLD: the pass-through gains used through 12-27 (0.027 / 0.0691). Use this if FAST weaves.
    private static final boolean PASS_THROUGH_FAST = true;
    private static final double PASS_THROUGH_AXIAL_KP  = PASS_THROUGH_FAST ? 0.054  : 0.027;
    private static final double PASS_THROUGH_STRAFE_KP = PASS_THROUGH_FAST ? 0.1382 : 0.0691;
    private static final double PASS_THROUGH_MIN_POWER = 0.5;   // ~29 in/s, stops in ~4 in. (DriveTunerV3 12-17)

    // Move tolerances
    protected static final double POSITION_TOLERANCE_INCHES = 1.5;
    protected static final double HEADING_TOLERANCE_DEGREES = 2.0;
    protected static final double PRECISE_POSITION_TOLERANCE_INCHES = 1.0;
    protected static final double PRECISE_HEADING_TOLERANCE_DEGREES = 1.5;
    // F1A / F2A full stops: the drive-in after them is open loop (straight ahead until stalled), so any sideways
    // error here goes straight into the flower. Tighter position only; heading stays PRECISE (1.5 deg is only
    // ~0.37 in. sideways over the 14 in. drive-in). 12-26, TEST: if the stop hunts or is slow, try 0.75.
    protected static final double FLOWER_APPROACH_POSITION_TOLERANCE_INCHES = 0.5;
    protected static final double PASS_THROUGH_POSITION_TOLERANCE_INCHES = 3.0; // radius: how early to go on to the next point
    protected static final double PASS_THROUGH_HEADING_TOLERANCE_DEGREES = 5.0; // only sets the turn's zero-power band (half of this)

    // Zero-power bands
    private static final double ZERO_POWER_BAND_FRACTION = 0.5;

    // "Fully stopped" thresholds
    private static final double STOP_VELOCITY_THRESHOLD_INCHES_PER_SEC = 2.5;
    private static final double STOP_ANGULAR_VELOCITY_THRESHOLD_DEG_PER_SEC = 8.0;
    private static final double SETTLE_DWELL_MS = 150;

    // RPM_OK tuning
    //   All shots: smoothed RPM within RPM_TOLERANCE for RPM_OK_DWELL_MS, both in Match4Constants.
    //   Same rule as the TeleOp solid green LED, so auto shots match the TeleOp RPM tune.
    //   (12-28: the first shot used to open on the first unsmoothed reading at or above the target, while the
    //   launcher was still spinning up. Removed so every shot leaves a settled wheel.)
    private boolean firstShotStarted = false;
    private double rpmInBandSinceMs = -1;
    private boolean rpmReady = false; // RPM_OK() result, checked every loop so the dwell is met while driving

    // Shooting tuning (same approach as Match3Start3FlowerAutoV3)
    private static final double SHOOT_GATE_OPEN_MS = 2000;    // gate stays open this long, then closes (was 2250, 12-27: gate opens in 0.25-0.5 s, 4 pollen clear within 1.5 s by sound)
    protected static final double SHOOT_MAX_RPM_WAIT_MS = 1000; // open the gate by this mark even if RPM isn't OK
    protected static final double FIRST_SHOT_MAX_RPM_WAIT_MS = 4000; // 1st shot: shooter only starts at START (same as Start 1)
    private double gateOpenedAtMs = -1;                       // time the gate opened during the current shot (-1 = not yet)

    // Hive checks (same tag detection as the Match3 V3 autos)
    protected static final double HIVE_CHECK_WAIT_MS = 1000;    // quick check (is the hive up?): look for our tags this long before deciding it's down
    protected static final double HIVE_RISE_WAIT_MS = 10000;    // waiting at the start for the hive to rise (same as Match3Start3FlowerAutoV3)
    private static final int    HIVE_RISE_MIN_TAGS = 2;       // at least this many of our tags must be seen
    private static final double HIVE_RISE_DWELL_MS = 250;     // tags must be seen this long in a row (Limelight data flickers)
    protected double hiveTagsSeenSinceMs = -1;

    // Telemetry (12-27): every line is either live (this loop) or says which step it came from
    private String hiveCheckText = "none yet";
    private int hiveCheckStep = -1;            // step whose hive check is running (-1 = none)
    private double hiveCheckStartMs;
    private int hiveCheckBestTags = 0;
    private int stallDriveStep = -1;
    private int shotStep = -1;                 // step of the shot in progress
    private String shotNowText = "-";          // the shot in progress, live
    private String shotGateText = "";          // how the gate opened in the shot in progress
    private final java.util.ArrayList<String> shotLog = new java.util.ArrayList<>(); // one line per finished shot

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
    private double moveStartXInches;
    private double moveStartYInches;
    private double settleStartTimeMs = -1;

    // Autonomous sequencer state.
    protected int autoStep = 0;
    protected double stepStartTimeMs = -1;

    // Park step number (every path ends here)
    protected static final int STEP_PARK = 40;

    // ---- Every auto must have these two functions ----

    /** Sets autoStartXInches, autoStartYInches and autoStartHeadingDegrees. Runs once, at the start of INIT. */
    protected abstract void setStartPoint();

    /** The steps of this auto. Runs once per loop until the auto ends. */
    protected abstract void runAutonomousSequence();

    @Override
    public void runOpMode() {

        setStartPoint();   // this auto's start point (S1, S2 or S3)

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
        nectarGate = hardwareMap.get(Servo.class, "nectarGate");
        flowerBar = hardwareMap.get(Servo.class, "flowerBar");
        statusLed = hardwareMap.tryGet(Servo.class, "statusLED"); // optional: auto still runs without it

        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);
        intake.setDirection(DcMotor.Direction.FORWARD);
        pollenShooter.setDirection(DcMotorEx.Direction.REVERSE);
        rightFlipper.setDirection(Servo.Direction.FORWARD);
        leftFlipper.setDirection(Servo.Direction.REVERSE);
        pollenGate.setDirection(Servo.Direction.FORWARD);
        nectarGate.setDirection(Servo.Direction.FORWARD);

        pollenGate.setPosition(pollenGateClosed); // blocked
        nectarGate.setPosition(nectarGateClosed); // blocked - no nectar in auto
        flowerBar.setPosition(flowerBarStowedPosition); // stowed is always the starting position

        pollenShooter.setVelocityPIDFCoefficients(POLLEN_SHOOTER_P, POLLEN_SHOOTER_I, POLLEN_SHOOTER_D, POLLEN_SHOOTER_F); // same as Match4TeleopPI (optimized launcher PIDs)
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
            if (pinpointReadOk()) { // also counts dropouts for telemetry
                checkInitDrift();   // recalibrates if the heading drifts (PLAY can't interrupt it), alerts if that doesn't help
            }
            updateTargetDistance(); // keep distance telemetry accurate during INIT

            // Keep the last alliance color seen, so a missed frame doesn't reset it.
            // From S3 (the only start on the +Y side) only the OPPOSING alliance's tags are visible,
            // so our alliance is the opposite of the color seen (same as Match3Start3FlowerAutoV3).
            String seenAlliance = detectAllianceColor();
            if (!seenAlliance.equals("NONE")) {
                allianceColor = (autoStartYInches > 0) ? oppositeAlliance(seenAlliance) : seenAlliance;
            }
            if (driftAlert) {
                flashDriftAlertLed();
            } else {
                showAllianceLed();
            }

            // INIT menu: park choice
            if (gamepad1.dpad_up) {
                parkAtP3 = true;
            } else if (gamepad1.dpad_down) {
                parkAtP3 = false;
            }

            updateTelemetry("Initialized - Waiting for Start");
            sleep(20);
        }

        waitForStart();
        runtime.reset();

        // Alliance color is now final - switch Limelight to only see our alliance's tags
        selectAlliancePipeline();
        showAllianceLed();

        // Run the autonomous sequence until it completes or the match period ends
        while (opModeIsActive()) {
            pinpoint.update();
            if (!pinpointReadOk()) {
                // Position unknown: stop the drive and skip this loop (the step continues on the next good
                // read). The end pose for TeleOp is not saved either, so it stays the last good one.
                stopAllDriveMotors(false);
                stallSlowSinceMs = -1; // being stopped here is not a stall against the flower
                updateTelemetry("PINPOINT LOST - stopped");
                continue;
            }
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
            if (pinpointReadOk()) {
                saveEndPoseToStorage();
            }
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
     * Status LED: solid alliance color (RED, BLUE, or GREEN for NONE). Same as Match4TeleopPI before PLAY.
     */
    private void showAllianceLed() {
        double ledPosition;
        if (allianceColor.equals("RED")) {
            ledPosition = LED_RED;
        } else if (allianceColor.equals("BLUE")) {
            ledPosition = LED_BLUE;
        } else {
            ledPosition = LED_GREEN;   // NONE
        }
        ledState = "ALLIANCE " + allianceColor;
        if (statusLed != null) {
            statusLed.setPosition(ledPosition);
        }
    }

    // INIT only: status LED flashing red = the Pinpoint still drifts after a recalibration (solid red = RED alliance)
    private void flashDriftAlertLed() {
        boolean blinkOn = ((long) (sinceCalibrationTimer.milliseconds() / DRIFT_ALERT_BLINK_MS)) % 2 == 0;
        ledState = "DRIFT ALERT";
        if (statusLed != null) {
            statusLed.setPosition(blinkOn ? LED_RED : 0.0); // 0.0 = off
        }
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

    private void updateTelemetry(String status) {
        Pose2D pose = pinpoint.getPosition();
        if (!isStarted()) {
            // INIT menu first, so the drive team can't miss it (12-20)
            telemetry.addLine("===== INIT MENU (gamepad1) =====");
            telemetry.addData("PARK", parkAtP3 ? ">> P3 <<" : ">> P2 <<");
            telemetry.addLine("dpad UP = P3      dpad DOWN = P2");
            telemetry.addLine("================================");
            if (driftAlert) {
                telemetry.addLine("!!! PINPOINT DRIFT !!! Press STOP, then INIT");
            }
        }
        // Screen budget (12-28): the Driver Hub shows ~18 rows of ~48 characters ("Key : value"); longer lines wrap.
        // Every line below fits one row except Shot NOW (up to 2) and each Shot line (2).
        // Worst case after PLAY: 11 lines + Shot NOW 2nd row + 3 shots x 2 rows = 17 rows.
        if (isStarted()) {
            telemetry.addData("Status", "%s   step %d   %.1f s", status, autoStep, runtime.seconds());
            telemetry.addData("Alliance", "%s   Park %s   LED %s", allianceColor, parkAtP3 ? "P3" : "P2",
                    ledState.equals("OFF") ? "off" : "on");
        } else {
            telemetry.addData("Status", status);
            telemetry.addData("Alliance", "%s   LED %s", allianceColor, ledState.equals("OFF") ? "off" : "on");
        }
        telemetry.addData("Pose", "X %.1f  Y %.1f  H %.1f", pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH),
                pose.getHeading(AngleUnit.DEGREES));
        if (isStarted()) {
            telemetry.addData("Pinpoint", "%s   dropouts %d   recal %d%s", pinpointLost ? "LOST" : "OK", pinpointDropouts,
                    initRecalibrations, driftAlert ? "  DRIFT" : "");
        } else {
            telemetry.addData("Pinpoint", "%s  drop %d  drift %.2f  recal %d", pinpointLost ? "LOST" : "OK",
                    pinpointDropouts, initDriftDeg, initRecalibrations);
        }
        // Distance the RPM uses right now: camera during a shot with a good look, else Pinpoint
        if (Double.isNaN(cameraDistanceInches)) {
            telemetry.addData("RPM dist", "%.1f in (pp)", targetDistanceInches);
        } else {
            telemetry.addData("RPM dist", "%.1f in (cam)   pp %.1f", cameraDistanceInches, targetDistanceInches);
        }
        // Live (this loop)
        telemetry.addData("Tags NOW", liveTagsText());
        telemetry.addData("RPM NOW", "cmd %d  act %.0f  %s", pollenShooterSpeed * 60 / 28, pollenFilteredRPM,
                !shooterOn ? "(off)" : rpmReady ? "READY" : "not ready");
        telemetry.addData("Shot NOW", shotNowText);
        // History: each line says which step it came from
        telemetry.addData("Hive", hiveCheckText);
        telemetry.addData("Flower in", stallDriveStep < 0 ? "none yet" : "s" + stallDriveStep + " " + stallDriveResult);
        if (shotLog.isEmpty()) {
            telemetry.addData("Shots", "none yet");
        }
        for (int i = 0; i < shotLog.size(); i++) {
            telemetry.addData("Shot " + (i + 1), shotLog.get(i));
        }
        telemetry.update();
    }

    /**
     * Telemetry: tags the Limelight sees in this loop's picture (ours, and how many went into the pose the shots use).
     */
    private String liveTagsText() {
        if (limelight == null) {
            return "no camera";
        }
        if (allianceColor.equals("NONE")) {
            return "not counted (no alliance)";
        }
        LLResult llResult = limelight.getLatestResult();
        if (llResult == null || !llResult.isValid()) {
            return "0 (no valid picture)";
        }
        return String.format("%d ours, %d in pose", countAllianceTags(), llResult.getBotposeTagCount());
    }

    protected void stopAllDriveMotors(boolean intakeAlsoStop) {
        frontLeftDrive.setPower(0);
        frontRightDrive.setPower(0);
        backLeftDrive.setPower(0);
        backRightDrive.setPower(0);
        if (intakeAlsoStop) {
            intake.setPower(0);
        }
    }

    private double computeHeadingCorrectionPower(double headingErrorRad, double angularVelRadPerSec,
                                                 double zeroPowerBandDegrees, boolean robotMoving) {
        if (Math.abs(Math.toDegrees(headingErrorRad)) < zeroPowerBandDegrees) {
            return 0.0;
        }
        double rawYaw = headingErrorRad * HEADING_KP - HEADING_KD * angularVelRadPerSec;
        rawYaw = Math.max(-MAX_TURN_POWER, Math.min(MAX_TURN_POWER, rawYaw));
        // The MIN_TURN_POWER floor is only needed to break static friction when the robot is stopped.
        // While the robot is already moving, use plain proportional power so small heading
        // corrections during a strafe don't overshoot and wobble.
        if (!robotMoving && Math.abs(rawYaw) < MIN_TURN_POWER) {
            rawYaw = Math.signum(headingErrorRad) * MIN_TURN_POWER;
        }
        return rawYaw;
    }

    /**
     * PD power on one axis (same as axisPower() in DriveWaypointTunerV3).
     * velInchesPerSec = robot speed along the same axis. The MIN floor applies only while pushing
     * toward the target. Braking (power away from the target) is allowed, but braking power smaller
     * than MIN is dropped to 0 (the motors' BRAKE mode brakes).
     */
    private double computeAxisPower(double errorInches, double velInchesPerSec, double kp, double kd,
                                    double minPower, double zeroPowerBandInches) {
        if (Math.abs(errorInches) < zeroPowerBandInches) {
            return 0.0;
        }
        double power = errorInches * kp - velInchesPerSec * kd;
        if (power == 0 || Math.signum(power) == Math.signum(errorInches)) {
            if (Math.abs(power) < minPower) {
                power = Math.signum(errorInches) * minPower;
            }
        } else if (Math.abs(power) < minPower) {
            power = 0.0;
        }
        return power;
    }

    protected boolean moveToWaypoint(double targetHeadingDegrees, double targetXInches,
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
            moveStartXInches = pinpoint.getPosition().getX(DistanceUnit.INCH);
            moveStartYInches = pinpoint.getPosition().getY(DistanceUnit.INCH);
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
            // Past the point: across the line through it, square to the direction from the start of the move
            double legX = targetXInches - moveStartXInches;
            double legY = targetYInches - moveStartYInches;
            boolean pastPoint = -(errX * legX + errY * legY) >= 0;
            done = positionOk || pastPoint;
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

        // Robot-frame speeds for the D term
        double velAxial = velX * Math.cos(currentHeadingRad) + velY * Math.sin(currentHeadingRad);
        double velStrafeLeft = -velX * Math.sin(currentHeadingRad) + velY * Math.cos(currentHeadingRad);
        double angularVelRadPerSec = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
        double axialPower;
        double strafePower;
        if (requireFullStop) {
            axialPower  = computeAxisPower(robotAxial,      velAxial,      AXIAL_KP,  AXIAL_KD,  AXIAL_MIN_POWER,  translationZeroBand);
            strafePower = computeAxisPower(robotStrafeLeft, velStrafeLeft, STRAFE_KP, STRAFE_KD, STRAFE_MIN_POWER, translationZeroBand);
        } else {
            axialPower  = robotAxial * PASS_THROUGH_AXIAL_KP;
            strafePower = robotStrafeLeft * PASS_THROUGH_STRAFE_KP;
            double drivePower = Math.hypot(axialPower, strafePower);
            if (drivePower > 0 && drivePower < PASS_THROUGH_MIN_POWER) {
                axialPower  *= PASS_THROUGH_MIN_POWER / drivePower;   // same direction, more power
                strafePower *= PASS_THROUGH_MIN_POWER / drivePower;
            }
        }

        double scale = Math.max(Math.abs(axialPower) / AXIAL_MAX_POWER, Math.abs(strafePower) / STRAFE_MAX_POWER);
        if (scale > 1.0) {
            axialPower  /= scale;
            strafePower /= scale;
        }
        double yawPower = computeHeadingCorrectionPower(headingErrorRad, angularVelRadPerSec, headingZeroBand, !robotStopped);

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
    protected boolean driveUntilStall(double power, double timeoutMs, double wallSquareHeadingDeg) {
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
            stallDriveStep = autoStep;
        }

        double elapsedMs = nowMs - stallDriveStartTimeMs;
        if (elapsedMs >= timeoutMs) {
            stopAllDriveMotors(false);
            stallDriveActive = false;
            stallDriveResult = String.format("TIMEOUT %.0f ms (armed %b)", elapsedMs, stallArmed);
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
                    stallDriveResult = String.format("ROTATED %.1f (%.1f off sq) %.0f ms", headingChangeDeg, squareErrorDeg, elapsedMs);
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
    protected boolean backOffFromStall(double distanceInches, double power, double timeoutMs) {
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
        pollenRawRPM = rawRpm;
        pollenFilteredRPM += shooterRpmFilterAlpha() * (rawRpm - pollenFilteredRPM);
    }

    private boolean RPM_OK() {
        double commandedRpm = pollenShooterSpeed * 60.0 / 28.0;
        boolean inBand = shooterOn && Math.abs(pollenFilteredRPM - commandedRpm) <= RPM_TOLERANCE;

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

    /**
     * Leaves the flower toward the next point without stopping. Call every loop until it returns true, then go
     * on with the moveToWaypoint() to that next point (full stop or pass-through): the robot is still moving.
     * Straight back at the flower heading until the bar is clear (FLOWER_EXIT_BAR_UP_INCHES), then bar STOWED and
     * off toward the next point still at the flower heading. Done at FLOWER_EXIT_TURN_INCHES: intake off, and the
     * next move does the turn. Command the flippers in before the first call.
     */
    protected boolean leaveFlower(double flowerHeadingDegrees, double nextXInches, double nextYInches) {
        Pose2D pose = pinpoint.getPosition();
        double xInches = pose.getX(DistanceUnit.INCH);
        double yInches = pose.getY(DistanceUnit.INCH);
        if (!flowerExitActive) {
            flowerExitActive = true;
            flowerExitBarUp = false;
            flowerExitStartXInches = xInches;
            flowerExitStartYInches = yInches;
        }
        double movedInches = Math.hypot(xInches - flowerExitStartXInches, yInches - flowerExitStartYInches);

        if (!flowerExitBarUp && movedInches >= FLOWER_EXIT_BAR_UP_INCHES) {
            flowerExitBarUp = true;
            flowerBar.setPosition(flowerBarStowedPosition);
        }
        if (movedInches >= FLOWER_EXIT_TURN_INCHES) {
            intake.setPower(0.0);
            flowerExitActive = false;
            return true;
        }

        double towardXInches = nextXInches;
        double towardYInches = nextYInches;
        if (!flowerExitBarUp) {
            double headingRad = Math.toRadians(flowerHeadingDegrees);
            towardXInches = flowerExitStartXInches - FLOWER_EXIT_AIM_INCHES * Math.cos(headingRad);
            towardYInches = flowerExitStartYInches - FLOWER_EXIT_AIM_INCHES * Math.sin(headingRad);
        }
        moveToWaypoint(flowerHeadingDegrees, towardXInches, towardYInches, 3000, false,
                PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES);
        return false;
    }

    /**
     * Turns in place to a preset heading. Call every loop until it returns true. Holds the spot where it started.
     */
    protected boolean turnInPlace(double headingDegrees, double timeoutMs) {
        if (!aimTurnActive) {
            aimTurnActive = true;
            Pose2D pose = pinpoint.getPosition();
            // If turning would push a corner into a wall, hold a spot just far enough from it instead
            double headingRad = Math.toRadians(headingDegrees);
            double limit = WALL_INCHES - WALL_TURN_MARGIN_INCHES
                    - ROBOT_HALF_SIZE_INCHES * (Math.abs(Math.cos(headingRad)) + Math.abs(Math.sin(headingRad)));
            aimXInches = Math.max(-limit, Math.min(limit, pose.getX(DistanceUnit.INCH)));
            aimYInches = Math.max(-limit, Math.min(limit, pose.getY(DistanceUnit.INCH)));
            aimHeadingDegrees = headingDegrees;
        }
        if (moveToWaypoint(aimHeadingDegrees, aimXInches, aimYInches, timeoutMs, true,
                PRECISE_POSITION_TOLERANCE_INCHES, PRECISE_HEADING_TOLERANCE_DEGREES)) {
            aimTurnActive = false;
            return true;
        }
        return false;
    }

    /**
     * Shot with camera aim and distance. Call every loop, robot stopped at the preset heading, until it returns true.
     * Looks at our hive tags, turns once if the aim is off, sets the RPM from the camera distance, then runShot().
     * Without a good look (or no alliance) it shoots at the preset heading with the Pinpoint distance.
     */
    protected boolean runCameraShot(double nowMs, double maxRpmWaitMs) {
        if (cameraShotPhase == 0) {
            cameraReadings = 0;
            cameraLastTimestamp = -1;
            cameraDistanceInches = Double.NaN;
            cameraPhaseStartMs = nowMs;
            shotStep = autoStep;
            shotGateText = "";
            cameraLookIssue = "no picture yet";
            if (limelight == null || allianceColor.equals("NONE")) {
                cameraShotResult = "PRESET (no alliance/cam)";
                cameraShotPhase = 3;
            } else {
                cameraShotResult = "";
                cameraShotPhase = 1;
            }
        }

        if (cameraShotPhase == 1) {
            addCameraReading();
            shotNowText = String.format("s%d CAM LOOK %.1f s, %d/%d (%s)", shotStep,
                    (nowMs - cameraPhaseStartMs) / 1000.0, cameraReadings, CAMERA_READINGS_NEEDED, cameraLookIssue);
            if (cameraReadings >= CAMERA_READINGS_NEEDED) {
                double turnDegrees = cameraTurnSumDeg / cameraReadings;
                double distanceInches = cameraDistanceSumInches / cameraReadings;
                if (Math.abs(turnDegrees) > CAMERA_MAX_CORRECTION_DEGREES
                        || Math.abs(distanceInches - targetDistanceInches) > CAMERA_MAX_DISTANCE_DIFF_INCHES) {
                    cameraShotResult = String.format("PRESET (rejected %.1f, %.1f in)", turnDegrees, distanceInches);
                    cameraShotPhase = 3;
                } else {
                    cameraShotResult = String.format("CAM turn %.1f (pp %.1f)", turnDegrees, targetDistanceInches);
                    cameraDistanceInches = distanceInches;
                    if (Math.abs(turnDegrees) >= CAMERA_MIN_CORRECTION_DEGREES) {
                        cameraTargetHeadingDegrees = pinpoint.getPosition().getHeading(AngleUnit.DEGREES) + turnDegrees;
                        cameraShotPhase = 2;
                    } else {
                        cameraShotPhase = 3;
                    }
                }
                cameraPhaseStartMs = nowMs;
                return false; // next loop checks the RPM against the new distance before the gate can open
            } else if (nowMs - cameraPhaseStartMs >= (firstShotStarted ? CAMERA_LOOK_MAX_MS : CAMERA_FIRST_LOOK_MAX_MS)) {
                // (the reason for the last bad reading shows live in Shot NOW during the look; too long for the history line)
                cameraShotResult = String.format("PRESET (cam %d/%d)", cameraReadings, CAMERA_READINGS_NEEDED);
                cameraShotPhase = 3;
                cameraPhaseStartMs = nowMs;
            }
        }

        if (cameraShotPhase == 2) {
            shotNowText = String.format("s%d CAM TURN to %.1f (now %.1f) %.1f s", shotStep, cameraTargetHeadingDegrees,
                    pinpoint.getPosition().getHeading(AngleUnit.DEGREES), (nowMs - cameraPhaseStartMs) / 1000.0);
            if (!turnInPlace(cameraTargetHeadingDegrees, CAMERA_TURN_TIMEOUT_MS)) {
                return false;
            }
            cameraShotPhase = 3;
            cameraPhaseStartMs = nowMs;
        }

        if (cameraShotPhase == 3) {
            shotNowText = String.format(gateOpenedAtMs < 0 ? "s%d WAITING FOR RPM %.1f s" : "s%d GATE OPEN %.1f s",
                    shotStep, (nowMs - cameraPhaseStartMs) / 1000.0);
        }
        if (cameraShotPhase == 3 && runShot(nowMs, nowMs - cameraPhaseStartMs, maxRpmWaitMs)) {
            shotLog.add(String.format("s%d %s | %s", shotStep, cameraShotResult, shotGateText));
            shotNowText = "-";
            cameraShotPhase = 0;
            cameraDistanceInches = Double.NaN;
            return true;
        }
        return false;
    }

    /**
     * Adds this loop's Limelight picture to the average if it is new, recent, has at least 2 tags and the robot is
     * still. Math from Match4TeleopPI readLimelight(): getBotpose() is the launcher exit seen from the hive opening.
     */
    private void addCameraReading() {
        double turnRate = Math.abs(pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
        double speed = Math.hypot(pinpoint.getVelX(DistanceUnit.INCH), pinpoint.getVelY(DistanceUnit.INCH));
        if (turnRate >= CAMERA_MAX_TURN_RATE_DEG_PER_SEC || speed > CAMERA_MAX_SPEED_IN_PER_SEC) {
            cameraLookIssue = String.format("robot moving %.1f in/s %.0f deg/s", speed, turnRate);
            cameraReadings = 0;
            return;
        }
        LLResult llResult = limelight.getLatestResult();
        if (llResult == null || !llResult.isValid()) {
            cameraLookIssue = "no valid picture";
            return;
        }
        if (llResult.getStaleness() > CAMERA_MAX_AGE_MS) {
            cameraLookIssue = String.format("picture old %d ms", llResult.getStaleness());
            return;
        }
        if (llResult.getTimestamp() == cameraLastTimestamp) {
            return; // same picture as last loop: nothing new, keep the last issue text
        }
        cameraLastTimestamp = llResult.getTimestamp();
        Pose3D launcherPose = llResult.getBotpose();
        if (llResult.getBotposeTagCount() < HIVE_RISE_MIN_TAGS || launcherPose == null) {
            cameraLookIssue = String.format("only %d tags in pose", llResult.getBotposeTagCount());
            return;
        }
        cameraLookIssue = "ok";
        double xMeters = launcherPose.getPosition().x;
        double yMeters = launcherPose.getPosition().y;
        double distanceInches = Math.hypot(xMeters, yMeters) * 39.3701;
        double bearingDegrees = Math.toDegrees(Math.atan2(-yMeters, -xMeters));
        double turnDegrees = AngleUnit.normalizeDegrees(bearingDegrees - launcherPose.getOrientation().getYaw(AngleUnit.DEGREES));

        if (cameraReadings > 0
                && (Math.abs(turnDegrees - cameraTurnSumDeg / cameraReadings) > CAMERA_AGREE_DEGREES
                || Math.abs(distanceInches - cameraDistanceSumInches / cameraReadings) > CAMERA_AGREE_INCHES)) {
            cameraLookIssue = String.format("readings disagree (%.1f deg, %.1f in)", turnDegrees, distanceInches);
            cameraReadings = 0;
        }
        if (cameraReadings == 0) {
            cameraTurnSumDeg = 0.0;
            cameraDistanceSumInches = 0.0;
        }
        cameraTurnSumDeg += turnDegrees;
        cameraDistanceSumInches += distanceInches;
        cameraReadings++;
    }

    /**
     * Pause in the flower (bar GATHERING, intake on), cycling the bar up and down
     * FLOWER_BAR_CYCLE_COUNT times. Half-period 0 = raised, 1 = back at GATHERING, ...
     * After the last cycle the bar holds GATHERING for the rest of the pause.
     * Same as the Match3 V3 flower pause step.
     * @return true once the pause is over
     */
    protected boolean cycleFlowerBar(double elapsedInStep) {
        double cycleTotalMs = FLOWER_BAR_CYCLE_COUNT * 2 * FLOWER_BAR_CYCLE_MOVE_MS;
        int halfPeriod = (int) (elapsedInStep / FLOWER_BAR_CYCLE_MOVE_MS);
        if (elapsedInStep < cycleTotalMs && halfPeriod % 2 == 0) {
            flowerBar.setPosition(flowerBarGatheringPosition - FLOWER_BAR_CYCLE_OFFSET);
        } else {
            flowerBar.setPosition(flowerBarGatheringPosition);
        }
        if (elapsedInStep >= Math.max(FLOWER_GATHER_DWELL_MS, cycleTotalMs)) {
            flowerBar.setPosition(flowerBarGatheringPosition);
            return true;
        }
        return false;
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
        double shotDistanceInches = Double.isNaN(cameraDistanceInches) ? targetDistanceInches : cameraDistanceInches;
        double rpmDistanceInches = Math.min(shotDistanceInches, SHOOTER_RPM_MAX_DISTANCE_INCHES);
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

        // Distance to Hive 1 (positions are in Match4Constants)
        double hive1X = HIVE1_X_INCHES;
        double hive1Y = HIVE1_Y_INCHES;
        double dx1 = launcherX - hive1X;
        double dy1 = launcherY - hive1Y;
        double dist1Sq = dx1 * dx1 + dy1 * dy1;

        // Distance to Hive 2
        double hive2X = HIVE2_X_INCHES;
        double hive2Y = HIVE2_Y_INCHES;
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
            boolean ready = rpmReady;
            if (ready || elapsedInStep >= maxRpmWaitMs) {
                double shotDistanceInches = Double.isNaN(cameraDistanceInches) ? targetDistanceInches : cameraDistanceInches;
                // Gate time is the match clock. avg = smoothed RPM (what the gate checks), raw = this loop's reading.
                shotGateText = String.format("%s %.1f s %.1f in%s cmd %d avg %.0f raw %.0f",
                        ready ? "OK" : "TIMEOUT", runtime.seconds(), shotDistanceInches,
                        Double.isNaN(cameraDistanceInches) ? "" : " cam", pollenShooterSpeed * 60 / 28, pollenFilteredRPM, pollenRawRPM);
                firstShotStarted = true;
                intake.setPower(0.0); // still on after the Flower 1 gather (last pollen over the wall); off for the shot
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
    protected boolean hiveRiseDetected() {
        int hiveTagCount = countAllianceTags();
        double nowMs = runtime.milliseconds();
        if (hiveCheckStep != autoStep) {   // first call in this step: a new check (telemetry)
            hiveCheckStep = autoStep;
            hiveCheckStartMs = nowMs;
            hiveCheckBestTags = 0;
        }
        hiveCheckBestTags = Math.max(hiveCheckBestTags, hiveTagCount);
        hiveCheckText = String.format("s%d LOOKING %.1f s, %d now, best %d", hiveCheckStep,
                (nowMs - hiveCheckStartMs) / 1000.0, hiveTagCount, hiveCheckBestTags);
        if (hiveTagCount < HIVE_RISE_MIN_TAGS) {
            hiveTagsSeenSinceMs = -1;
            return false;
        }
        if (hiveTagsSeenSinceMs < 0) {
            hiveTagsSeenSinceMs = nowMs;
        }
        if ((nowMs - hiveTagsSeenSinceMs) >= HIVE_RISE_DWELL_MS) {
            hiveCheckText = String.format("s%d UP (%d tags after %.1f s)", hiveCheckStep, hiveTagCount,
                    (nowMs - hiveCheckStartMs) / 1000.0);
            hiveCheckStep = -1;
            return true;
        }
        return false;
    }

    // Jump to any step number (used to branch between the hive-up / hive-down paths and park)
    protected void jumpToStep(int step) {
        endHiveCheckForTelemetry();
        autoStep = step;
        stepStartTimeMs = -1;
    }

    protected void advanceStep() {
        endHiveCheckForTelemetry();
        autoStep++;
        stepStartTimeMs = -1;
    }

    // Leaving a step whose hive check never saw the hive: record it as DOWN for telemetry
    private void endHiveCheckForTelemetry() {
        if (hiveCheckStep == autoStep) {
            hiveCheckText = String.format("s%d DOWN (best %d tags in %.1f s)", hiveCheckStep, hiveCheckBestTags,
                    (runtime.milliseconds() - hiveCheckStartMs) / 1000.0);
            hiveCheckStep = -1;
        }
    }

    private void initPinpoint(double xPodOffsetInches, double yPodOffsetInches, double startXInches, double startYInches, double startHeadingDegrees) {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(25.4 * xPodOffsetInches, 25.4 * yPodOffsetInches, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.REVERSED);
        calibratePinpoint(startXInches, startYInches, startHeadingDegrees);
    }

    /**
     * Recalibrates the Pinpoint gyro and sets the start point. The robot must be still. Takes ~0.55 s.
     * Always runs to the end, even if PLAY is pressed (only STOP ends it early): the robot can't start driving
     * with a half-finished calibration or without its start point.
     */
    private void calibratePinpoint(double startXInches, double startYInches, double startHeadingDegrees) {
        pinpoint.resetPosAndIMU();
        sleep(PINPOINT_CALIBRATE_MS); // PLAY doesn't cut this short
        // Set the start point and read it back. Try again if the I2C bus dropped it.
        for (int attempt = 0; attempt < 5 && !isStopRequested(); attempt++) {
            pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, startXInches, startYInches, AngleUnit.DEGREES, startHeadingDegrees));
            sleep(50);
            pinpoint.update();
            if (pinpointReadOk()) {
                Pose2D pose = pinpoint.getPosition();
                double missInches = Math.hypot(pose.getX(DistanceUnit.INCH) - startXInches, pose.getY(DistanceUnit.INCH) - startYInches);
                double missDegrees = Math.abs(AngleUnit.normalizeDegrees(pose.getHeading(AngleUnit.DEGREES) - startHeadingDegrees));
                if (missInches < 1.0 && missDegrees < 1.0) {
                    break;
                }
            }
        }
        driftCheckActive = false; // start the drift check over from the new heading
        sinceCalibrationTimer.reset();
    }

    /**
     * INIT only, call once per loop after a good Pinpoint read. The gyro gives the heading, the pods don't. So if the
     * heading moves while both pods are still, it is gyro drift: recalibrate and go back to the start point.
     * If the pods turned, somebody moved the robot: no recalibration, the check starts over.
     * If it is back at the limit within DRIFT_ALERT_WITHIN_MS of a recalibration, driftAlert goes on until the next INIT.
     */
    private void checkInitDrift() {
        if (driftAlert) {
            return;
        }
        double headingDeg = pinpoint.getPosition().getHeading(AngleUnit.DEGREES);
        int encoderX = pinpoint.getEncoderX();
        int encoderY = pinpoint.getEncoderY();
        boolean robotMoved = Math.abs(encoderX - driftStartEncoderX) > INIT_POD_STILL_TICKS
                || Math.abs(encoderY - driftStartEncoderY) > INIT_POD_STILL_TICKS;
        if (!driftCheckActive || robotMoved) {
            driftCheckActive = true;
            driftStartHeadingDeg = headingDeg;
            driftStartEncoderX = encoderX;
            driftStartEncoderY = encoderY;
        }
        initDriftDeg = AngleUnit.normalizeDegrees(headingDeg - driftStartHeadingDeg);
        if (Math.abs(initDriftDeg) > INIT_DRIFT_LIMIT_DEG && !isStarted()) {
            if (initRecalibrations >= 1 && sinceCalibrationTimer.milliseconds() < DRIFT_ALERT_WITHIN_MS) {
                driftAlert = true; // the recalibration didn't fix it
                return;
            }
            initRecalibrations++;
            updateTelemetry("RECALIBRATING PINPOINT - KEEP STILL");
            calibratePinpoint(autoStartXInches, autoStartYInches, autoStartHeadingDegrees);
        }
    }
}
