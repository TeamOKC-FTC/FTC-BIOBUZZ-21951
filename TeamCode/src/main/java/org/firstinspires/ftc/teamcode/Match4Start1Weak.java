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
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/*
 * Match4Start1Weak  (Driver Hub: Match4Start1Weak)
 * -----------------------------------------------------------------------------
 * Match 4 Autonomous OpMode: starts at S1. Built from Match3Start1Flower2AutoV3 (same shot,
 * Flower 2 pickup, SH2 hive check, shot and park techniques). Point names match
 * 26-27 Season\Match4_Auto_Positions_Red.pptx.
 *   1. Shoot at SH1 (= S1, no move first).
 *   2. F2A -> Flower 2 pickup, then straight toward SH2.
 *   3. SH2 = HC2: check the hive.
 *      - Hive up:   shoot at SH2, then
 *          4. P2P (pass-through) -> V1 (pass-through, clears the hive corner)
 *          5. F1A -> Flower 1 pickup, then 2 in. back, aim, hive check, shoot (no shot if the hive is down)
 *             Gather done after LAST_SHOT_LATEST_SEC (match clock): no shot, park with the pollen.
 *          6. Park at the spot picked in the INIT menu (P2 or P3).
 *      - Hive down (or no alliance seen at INIT): no shot at SH2, then
 *          10. P2P (pass-through) -> V1 (pass-through, clears the hive corner)
 *          11. SHF1 (bar and flippers stowed, intake off): hive check, shoot, then 5 and 6.
 *              Hive not up there either: no shot, F1A (pass-through) -> park.
 * Changed 2026-12-19 (not robot tested yet):
 *   - Hive-down path: W3 and SH3 removed, they cost time. It now shoots at SHF1, then also gathers from Flower 1.
 *   - After the Flower 1 gather, the match clock decides the last shot: LAST_SHOT_LATEST_SEC (23 s, an estimate)
 *     leaves about 6.5 s to back out, check the hive, shoot and park. Later than that: park with the pollen.
 * INIT menu (gamepad1): dpad UP = park P3, dpad DOWN = park P2. Default P3. Shown in telemetry.
 * Status LED ("statusLED", optional): solid alliance color (RED, BLUE, or GREEN for NONE),
 *   same as Match4Teleop before PLAY. Stays on that color for the whole auto.
 * Nectar: not allowed in auto. The nectar gate is held closed and the nectar shooter stays off.
 * Flower bar (servo "flowerBar"): STOWED for the whole auto except GATHERING for the flowers.
 * At the conclusion of autonomous, saves the final Pinpoint pose into
 * PoseStorage.currentPose so that TeleOp can carry over exact field position.
 * -----------------------------------------------------------------------------
 */

@Autonomous(name="Match4Start1Weak", group="Linear OpMode", preselectTeleOp="Match4Teleop")
public class Match4Start1Weak extends LinearOpMode {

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
    private Servo nectarGate = null;   // nectar is not allowed in auto: held closed
    private Servo flowerBar  = null;
    private Servo statusLed  = null;   // goBILDA RGB indicator light (null if not in the configuration)

    // goBILDA Pinpoint Odometry Computer
    private GoBildaPinpointDriver pinpoint = null;

    // Limelight 3A, used during INIT to detect alliance color
    private Limelight3A limelight = null;
    private String allianceColor = "NONE"; // "RED", "BLUE", or "NONE"

    // Shooter RPM scales with distance to goal (same as Match4Teleop):
    //   RPM = RPMGain * RPMSlope * distance(inches) + RPMOffset
    private double pollenShooterRPMSlope = 3.3;
    private double pollenShooterRPMOffset = 2511.3-15.0;  // ~2615 RPM at 36 in (was 2400, match 2 data was 2366)
    private double pollenShooterRPMGain = 1.0; // fixed in auto (no dpad adjustment)
    private static final double SHOOTER_RPM_MAX_DISTANCE_INCHES = 65.0; // distance used in RPM calculation is limited to this
    private int pollenShooterSpeed = 2366 * 28 / 60; // RPM converted to ticks/sec (recomputed every loop from distance)
    private boolean shooterOn = false; // when true, the shooter velocity is updated every loop from distance
    private boolean hiveDown = false;  // true = hive down (or no alliance seen): skip the SH2 shot, shoot from SHF1
    private double targetDistanceInches = 0.0; // distance from launcher exit to nearest hive opening (inches)

    // Launcher exit offset from robot center (same as Match4Teleop)
    private double laucherToRobotCenterX=-9.0;
    private double laucherToRobotCenterY=0.0;  //was -4.0 on match2 robot

    private double pollenRawRPM = 0;      // unsmoothed, steps of about 43 RPM: first shot
    private double pollenFilteredRPM = 0; // smoothed: later shots and telemetry
    // Smoothing time constant in seconds: higher = smoother/slower to settle. Uses the measured loop time, so it
    // smooths the same in the autos (~30-35 ms loops) and TeleOp (40 ms). Was 0.15 per loop (about the same).
    private static final double SHOOTER_RPM_FILTER_SEC = 0.20;
    private long lastRpmFilterNs = 0;

    // Pinpoint Pod Offsets (in Inches)
    private double xPodOffsetInches = -3.123; // X pod offset + is left sideways from robot center (DriveTunerV3 Mode 0, 12-17; was -3.600)
    private double yPodOffsetInches = -6.429; // Y pod offset + is forward from robot center (DriveTunerV3 Mode 0, 12-17; was -6.500)

    // =========================================================================================
    // SERVO POSITIONS - every servo position this OpMode uses. Edit these here.
    //   Values shared with other files must match (Match4Teleop is the reference).
    //   Flower bar: TUNE with Match3FlowerBarTunerV3. Lower servo value = bar higher.
    // =========================================================================================
    // Gates and flippers
    private final double pollenGateClosed=1.0;
    private final double pollenGateOpen=0.6;
    private final double nectarGateClosed=0.35;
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

    // Status LED (goBILDA 3118-0808-0002, same values as Match4Teleop): the servo position picks the color
    private static final double LED_RED = 0.279;
    private static final double LED_GREEN = 0.500;
    private static final double LED_BLUE = 0.611;
    private String ledState = "OFF"; // telemetry
    // ===================================== end SERVO POSITIONS ===============================

    // =========================================================================================
    // FIELD POSITIONS - every point this auto drives to. Edit these on the field.
    //   Names match 26-27 Season\Match4_Auto_Positions_Red.pptx.
    //   Pinpoint field inches: (0,0) = field center, +X = right (toward blue), +Y = away from
    //   the audience. Heading 0 = facing +X, + = counter-clockwise. Positions are the ROBOT CENTER.
    // =========================================================================================
    // Every Match4 point is listed here (same block in every Match4 auto), even if this auto doesn't use it.
    // Start points. S1 = SH1 (1st shot from S1 with no move).
    private double s1XInches = -9.5;
    private double s1YInches = -71.0+9.0;                     // -62
    private double s1HeadingDegrees = -90.0;
    // SH1 for the 2nd shot there: S1 but 1 in. off the wall (like SH3), so the robot can turn for the camera aim
    private double sh1YInches = s1YInches + 1.0;              // -61
    private double s2XInches = -18.5-1.0-9.0;                 // -28.5
    private double s2YInches = -71.0+9.0;                     // -62
    private double s2HeadingDegrees = -90.0;
    private double s3XInches = -24.0+3.0+9.0;                 // -12
    private double s3YInches =  71.0-9.0;                     // 62
    private double s3HeadingDegrees = 90.0;

    // Flower approach points are this far short of the flower entry (the drive-in goes the rest of the way)
    private static final double FLOWER_APPROACH_OFFSET_INCHES = 14.0;

    // Flower 2 entry (no step drives here: F2A is offset from it). Robot center 2 in. right of the flower center.
    private double flower2XInches = -60.0-2.0;                // -62
    private double flower2YInches = -24.0+1.5;                // -22.5
    private double flower2HeadingDegrees = 180.0;
    // F2A: Flower 2 approach and back-out
    private double f2aXInches = flower2XInches + FLOWER_APPROACH_OFFSET_INCHES;   // -48
    private double f2aYInches = flower2YInches;                                   // -22.5

    // SH2 = HC2: Start 2 shoot position + hive check (same as Match3Start2FlowerAutonomousV3)
    private double sh2XInches = (-18.5-1.0-9.0) - 1.0;        // -29.5
    private double sh2YInches = (-71.0+9.0) + 2.0;            // -60.0
    private double sh2HeadingDegrees = -90.0 - 20.0;          // -110

    // P2P: Park 2 pass-through (same spot as F2A), arriving facing -90 (as Match3)
    private double p2pXInches = f2aXInches;                   // -48
    private double p2pYInches = f2aYInches;                   // -22.5
    private double p2pHeadingDegrees = -90.0;

    // V1: pass-through point on the way from the Flower 2 side to F1A. Keeps the robot clear of the hive corner
    // (about X -24.5, Y 19.5): the straight line P2P -> F1A hits it with the front right wheel.
    private double v1XInches = -40.0;
    private double v1YInches =  28.0;
    private double v1HeadingDegrees = 90.0;

    // Flower 1 entry (no step drives here: F1A is offset from it)
    private double flower1XInches = -24.0+1.5;                // -22.5
    private double flower1YInches = 59.0+2.0;                 // 61
    private double flower1HeadingDegrees = 90.0;
    private double flower1ShootHeadingDegrees = 105.0;        // aim for the shot from Flower 1 (calculated, tune on the field)
    // SHF1: same spot as the shot after the Flower 1 gather (2 in. back), for driving there with the bar stowed
    private double shf1XInches = flower1XInches;              // -22.5
    private double shf1YInches = 52.5;                        // robot center is ~54.75 in the flower, minus the back-outs
    // F1A: Flower 1 approach and back-out
    private double f1aXInches = flower1XInches;                                   // -22.5
    private double f1aYInches = flower1YInches - FLOWER_APPROACH_OFFSET_INCHES;   // 47

    // W3: Start 3 off-wall / approach to SH3 (pass-through)
    private double w3XInches = -24.0+3.0+9.0;                 // -12
    private double w3YInches = (71.0-9.0) - 8.0;              // 54
    private double w3HeadingDegrees = 90.0;

    // SH3 = HC3: Start 3 shoot point (Start 3 start pose 1 in. off the wall, turned to 85 deg)
    private double sh3XInches = -24.0+3.0+9.0;                // -12
    private double sh3YInches = (71.0-9.0) - 1.0;             // 61
    private double sh3HeadingDegrees = 85.0;

    // GA: garden approach and back-out (garden wall contact at robot Y = -62; the pickup is a drive-to-stall)
    private double gaXInches = -61.5;
    private double gaYInches = -54.0;
    private double gardenHeadingDegrees = -90.0;

    // UH1 / UH2: under-hive full-stop points. Very little room beside the robot under the hive:
    // no turning while under it. The 180 deg turn happens AT the point (turn in place, full stop).
    // Everywhere else the robot turns during the drive (no turn in place).
    private double uh1XInches = -11.0;
    private double uh1YInches =  30.0;
    private double uh2XInches = -11.0;
    private double uh2YInches = -48.0;

    // Parks (picked in the INIT menu)
    private double p2XInches = -71.0+5.0+9.0;                 // -57
    private double p2YInches =  24.0+4.0-9.0;                 // 19
    private double p2HeadingDegrees = -90.0;
    private double p3XInches = -71.0+4.5+9.0;                 // -57.5
    private double p3YInches =  44.0+9.0;                     // 53
    private double p3HeadingDegrees = 90.0;
    // ===================================== end FIELD POSITIONS ===============================

    // =========================================================================================
    // THIS AUTO'S START POINT (S1, S2 or S3) - the only per-auto line outside the steps and menu
    // =========================================================================================
    private double autoStartXInches = s1XInches;
    private double autoStartYInches = s1YInches;
    private double autoStartHeadingDegrees = s1HeadingDegrees;

    // INIT menu: park choice (gamepad1 dpad UP = P3, dpad DOWN = P2)
    private boolean parkAtP3 = true;

    // Flower pollen retrieval tuning
    private static final double FLOWER_BAR_MOVE_MS = 500;     // time allowed for the bar to reach GATHERING before driving into the flower
    private static final double FLOWER_GATHER_DWELL_MS = 1600; // pause in the flower with the bar GATHERING and intake on; = bar cycle time (4 x 2 x 200 ms), so no idle time after the last cycle

    // Flower back-off: after stalling against the flower, back straight up this far so the
    // brakes stop pressing the bar into the flower and the bar can cycle.
    private static final double FLOWER_BACKOFF_INCHES = 0.25;     // distance to back off from the stalled position
    private static final double FLOWER_BACKOFF_POWER = 0.20;      // just above the 0.17 static-friction floor
    private static final double FLOWER_BACKOFF_TIMEOUT_MS = 250;  // give up after this long even if not 0.25 in. yet
    // Shooting from Flower 1: stop this far back from the bar-cycling position, then turn in place and shoot
    private static final double FLOWER_SHOT_BACKOFF_INCHES = 2.0;   // room for the lowered bar to swing to the shot heading
    private static final double FLOWER_SHOT_BACKOFF_TIMEOUT_MS = 1000;
    private static final double AIM_TURN_TIMEOUT_MS = 2000;
    private boolean aimTurnActive = false;

    // Camera aim and distance for every shot (runCameraShot). First shot: done while the launcher spins up. Same Limelight math and
    // limits as Match4TeleopPI. One look and one correction turn per shot; no good look = preset heading and
    // Pinpoint distance.
    private static final int    CAMERA_READINGS_NEEDED = 3;        // pictures in a row that must agree, then averaged
    private static final double CAMERA_AGREE_DEGREES = 2.0;        // a picture farther off than this starts the count over (hive still moving)
    private static final double CAMERA_AGREE_INCHES = 2.0;
    private static final double CAMERA_LOOK_MAX_MS = 400;          // give up on the camera after this long
    private static final double CAMERA_FIRST_LOOK_MAX_MS = 1000;   // same for the first shot: the launcher is still spinning up, and the pipeline was just switched
    private static final double CAMERA_MAX_AGE_MS = 100;           // older pictures are ignored
    private static final double CAMERA_MAX_TURN_RATE_DEG_PER_SEC = 20.0;
    private static final double CAMERA_MAX_SPEED_IN_PER_SEC = 6.0;
    private static final double CAMERA_MIN_CORRECTION_DEGREES = 2.0;  // closer than this: shoot without turning
    private static final double CAMERA_MAX_CORRECTION_DEGREES = 10.0; // more than this: bad reading, use the preset
    private static final double CAMERA_MAX_DISTANCE_DIFF_INCHES = 12.0; // camera and Pinpoint distance farther apart than this: bad reading
    private static final double CAMERA_TURN_TIMEOUT_MS = 1000;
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
    private double aimXInches;
    private double aimYInches;
    private double aimHeadingDegrees;          // heading of the last turnInPlace()
    private double cameraTargetHeadingDegrees;
    private boolean backoffActive = false;

    // Leaving a flower without stopping (leaveFlower): distances from where the robot starts backing out.
    // It must start STRAIGHT back: the strut that holds the flower bar (far left side, angled down from above the
    // chassis front) hits the upper part of the flower if the robot slides sideways with the bar around it.
    private static final double FLOWER_EXIT_BAR_UP_INCHES = 6.0;  // straight back this far, then raise the bar and head for the next point
    private static final double FLOWER_EXIT_TURN_INCHES = 12.0;   // keep the flower heading this far, then turn
    private static final double FLOWER_EXIT_AIM_INCHES = 24.0;    // straight-back part aims this far behind, so it doesn't slow down at 6 in.
    private boolean flowerExitActive = false;
    private boolean flowerExitBarUp = false;
    private double flowerExitStartXInches;
    private double flowerExitStartYInches;
    private double backoffStartXInches;
    private double backoffStartYInches;
    private double backoffStartTimeMs;

    // Waypoint gains from DriveTunerV3, 12-17. Each axis: power = KP x error - KD x speed (D brakes
    // before the target so the high KP / MAX values don't overshoot).
    // Heading correction tuning
    private static final double MIN_TURN_POWER = 0.159; // minimum power to overcome drivetrain static friction (was 0.17)
    private static final double MAX_TURN_POWER = 1.0;  // correction power ceiling (was 0.6)
    private static final double HEADING_KP = 1.794;    // power per radian of error (was 1.43)
    private static final double HEADING_KD = 0.0946;   // power per rad/s of turn speed

    // Axial (forward/back) control tuning for moveToWaypoint (DriveTunerV3, 12-17).
    private static final double AXIAL_KP = 0.027;          // power per inch of forward/back error
    private static final double AXIAL_KD = 0.0032;         // power per in/s of forward/back speed
    private static final double AXIAL_MIN_POWER = 0.155;   // floor so the last few inches don't crawl (was 0.15)
    private static final double AXIAL_MAX_POWER = 1.0;     // power ceiling (Match4: was 0.6)

    // Drive into the flower (driveUntilStall): straight forward at a fixed power, no heading
    // correction (the open flippers hit the wall and square the robot up), until it stalls.
    // Placed after AXIAL_MIN_POWER because Java won't let a constant use one declared below it.
    private static final double STALL_PUSH_POWER = AXIAL_MIN_POWER + 0.10; // 0.255 push power (kept low for initial testing; planned 0.30 = +0.15)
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

    // Strafe (left/right) control tuning for moveToWaypoint (DriveTunerV3, 12-17).
    private static final double STRAFE_KP = 0.0691;        // power per inch of left/right error (was 0.035)
    private static final double STRAFE_KD = 0.0057;        // power per in/s of left/right speed
    private static final double STRAFE_MIN_POWER = 0.309;  // floor so the last few inches don't crawl (was 0.22)
    private static final double STRAFE_MAX_POWER = 1.0;    // power ceiling (Match4: was 0.6)

    // moveToWaypoint has two kinds of move (forward/strafe; the turn control is the same for both):
    //   Full stop (requireFullStop = true): KP and KD, MIN power floors just enough to keep moving, done when
    //     stopped inside the position and heading tolerances.
    //   Pass-through (false): KP only, drive power never under PASS_THROUGH_MIN_POWER, done within
    //     PASS_THROUGH_POSITION_TOLERANCE_INCHES of the point OR once past it (so a wide miss never turns back).
    //     Heading is not checked: the robot finishes turning on the next move.
    private static final double PASS_THROUGH_MIN_POWER = 0.5;   // ~29 in/s, stops in ~4 in. (DriveTunerV3 12-17)

    // Move tolerances
    private static final double POSITION_TOLERANCE_INCHES = 1.5;
    private static final double HEADING_TOLERANCE_DEGREES = 2.0;
    private static final double PRECISE_POSITION_TOLERANCE_INCHES = 1.0;
    private static final double PRECISE_HEADING_TOLERANCE_DEGREES = 1.5;
    private static final double PASS_THROUGH_POSITION_TOLERANCE_INCHES = 3.0; // radius: how early to go on to the next point
    private static final double PASS_THROUGH_HEADING_TOLERANCE_DEGREES = 5.0; // only sets the turn's zero-power band (half of this)

    // Zero-power bands
    private static final double ZERO_POWER_BAND_FRACTION = 0.5;

    // "Fully stopped" thresholds
    private static final double STOP_VELOCITY_THRESHOLD_INCHES_PER_SEC = 2.5;
    private static final double STOP_ANGULAR_VELOCITY_THRESHOLD_DEG_PER_SEC = 8.0;
    private static final double SETTLE_DWELL_MS = 150;

    // RPM_OK tuning
    //   First shot: the gate opens on the first unsmoothed reading at or above the target (the launcher is
    //   climbing from a stop; smoothing would only add delay).
    //   Later shots: smoothed RPM within RPM_TOLERANCE for RPM_OK_DWELL_MS (the launcher has been on a while).
    //   The later-shot rule also opens the first shot, in case the wheel holds just under a 43 RPM step and
    //   never reads at or above the target.
    private static final double RPM_TOLERANCE = 20;
    private static final double RPM_OK_DWELL_MS = 300;
    private static final double FIRST_SHOT_RPM_SLACK = 5;  // counts as "at target" (a 1 RPM target change must not cost a 43 RPM step)
    private boolean rpmAtTarget = false;                   // this loop's unsmoothed reading is at or above the target
    private boolean firstShotStarted = false;
    private double rpmInBandSinceMs = -1;
    private boolean rpmReady = false; // RPM_OK() result, checked every loop so the dwell is met while driving

    // Shooting tuning (same approach as Match3Start3FlowerAutoV3)
    private static final double SHOOT_GATE_OPEN_MS = 2250;    // gate stays open this long (4 pollen take ~2 sec), then closes
    private static final double SHOOT_MAX_RPM_WAIT_MS = 1000; // open the gate by this mark even if RPM isn't OK
    private static final double FIRST_SHOT_MAX_RPM_WAIT_MS = 4000; // 1st shot: shooter only starts at START (same as Start 1)
    private double gateOpenedAtMs = -1;                       // time the gate opened during the current shot (-1 = not yet)

    // Hive checks (same tag detection as the Match3 V3 autos)
    private static final double HIVE_CHECK_WAIT_MS = 1000;    // quick check (is the hive up?): look for our tags this long before deciding it's down
    private static final double HIVE_RISE_WAIT_MS = 10000;    // waiting at the start for the hive to rise (same as Match3Start3FlowerAutoV3)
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
    private double moveStartXInches;
    private double moveStartYInches;
    private double settleStartTimeMs = -1;

    // Pinpoint dropout guard
    private boolean pinpointLost = false;    // the last Pinpoint read failed (see pinpointReadOk)
    private int pinpointDropouts = 0;        // dropouts since INIT (telemetry)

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

        pollenShooter.setVelocityPIDFCoefficients(350, 0, 0, 12.8); // same as Match4Teleop (optimized launcher PIDs)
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
            pinpointReadOk(); // counts dropouts for telemetry
            updateTargetDistance(); // keep distance telemetry accurate during INIT

            // Keep the last alliance color seen, so a missed frame doesn't reset it.
            // From S3 (the only start on the +Y side) only the OPPOSING alliance's tags are visible,
            // so our alliance is the opposite of the color seen (same as Match3Start3FlowerAutoV3).
            String seenAlliance = detectAllianceColor();
            if (!seenAlliance.equals("NONE")) {
                allianceColor = (autoStartYInches > 0) ? oppositeAlliance(seenAlliance) : seenAlliance;
            }
            showAllianceLed();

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
                updateTelemetry("PINPOINT DROPOUT - drive stopped");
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
     * Call right after pinpoint.update(). False = that read failed (I2C dropout, about 0.1-0.2 s at a time):
     * the Pinpoint's X, Y, heading and speeds then all read 0 and must not be used.
     * A good read always has the Pinpoint's own loop time in it (500-1100 us); a failed read has 0.
     * This still works when the robot really is at 0, 0, 0.
     */
    private boolean pinpointReadOk() {
        boolean ok = pinpoint.getLoopTime() > 0;
        if (!ok && !pinpointLost) pinpointDropouts++;
        pinpointLost = !ok;
        return ok;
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
     * Status LED: solid alliance color (RED, BLUE, or GREEN for NONE). Same as Match4Teleop before PLAY.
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
        telemetry.addData("Park", parkAtP3 ? "P3   (dpad DOWN = P2)" : "P2   (dpad UP = P3)");
        telemetry.addData("LED", ledState);
        telemetry.addData("X (in)", pose.getX(DistanceUnit.INCH));
        telemetry.addData("Y (in)", pose.getY(DistanceUnit.INCH));
        telemetry.addData("Heading (deg)", pose.getHeading(AngleUnit.DEGREES));
        telemetry.addData("Target Distance (in)", "%.1f", targetDistanceInches);
        telemetry.addData("Pinpoint", "%s   dropouts %d", pinpointLost ? "LOST" : "OK", pinpointDropouts);
        telemetry.addData("Auto Step", autoStep);
        telemetry.addData("Match time (s)", "%.1f", runtime.seconds());
        telemetry.addData("Flower drive-in", stallDriveResult);
        telemetry.addData("Hive Tags Seen", hiveTagCount);
        telemetry.addData("Last shot aim", cameraShotResult);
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
            axialPower  = robotAxial * AXIAL_KP;
            strafePower = robotStrafeLeft * STRAFE_KP;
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

    /** Share of the new RPM reading to use this loop, from the time since the last loop. Call once per loop. */
    private double shooterRpmFilterAlpha() {
        long nowNs = System.nanoTime();
        double dtSec = lastRpmFilterNs == 0 ? 0.035 : (nowNs - lastRpmFilterNs) / 1e9;
        lastRpmFilterNs = nowNs;
        return 1.0 - Math.exp(-dtSec / SHOOTER_RPM_FILTER_SEC);
    }

    private void updateShooterRpmFilter() {
        double rawRpm = pollenShooter.getVelocity() * 60.0 / 28.0;
        pollenRawRPM = rawRpm;
        pollenFilteredRPM += shooterRpmFilterAlpha() * (rawRpm - pollenFilteredRPM);
    }

    private boolean RPM_OK() {
        double commandedRpm = pollenShooterSpeed * 60.0 / 28.0;
        rpmAtTarget = shooterOn && pollenRawRPM >= commandedRpm - FIRST_SHOT_RPM_SLACK;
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
    private boolean leaveFlower(double flowerHeadingDegrees, double nextXInches, double nextYInches) {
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
    private boolean turnInPlace(double headingDegrees, double timeoutMs) {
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
    private boolean runCameraShot(double nowMs, double maxRpmWaitMs) {
        if (cameraShotPhase == 0) {
            cameraReadings = 0;
            cameraLastTimestamp = -1;
            cameraDistanceInches = Double.NaN;
            cameraPhaseStartMs = nowMs;
            if (limelight == null || allianceColor.equals("NONE")) {
                cameraShotResult = "PRESET (no alliance or camera)";
                cameraShotPhase = 3;
            } else {
                cameraShotPhase = 1;
            }
        }

        if (cameraShotPhase == 1) {
            addCameraReading();
            if (cameraReadings >= CAMERA_READINGS_NEEDED) {
                double turnDegrees = cameraTurnSumDeg / cameraReadings;
                double distanceInches = cameraDistanceSumInches / cameraReadings;
                if (Math.abs(turnDegrees) > CAMERA_MAX_CORRECTION_DEGREES
                        || Math.abs(distanceInches - targetDistanceInches) > CAMERA_MAX_DISTANCE_DIFF_INCHES) {
                    cameraShotResult = String.format("PRESET (rejected: turn %.1f, %.1f in)", turnDegrees, distanceInches);
                    cameraShotPhase = 3;
                } else {
                    cameraShotResult = String.format("CAMERA turn %.1f, %.1f in (Pinpoint %.1f)", turnDegrees, distanceInches, targetDistanceInches);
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
                cameraShotResult = "PRESET (no good camera reading)";
                cameraShotPhase = 3;
                cameraPhaseStartMs = nowMs;
            }
        }

        if (cameraShotPhase == 2) {
            if (!turnInPlace(cameraTargetHeadingDegrees, CAMERA_TURN_TIMEOUT_MS)) {
                return false;
            }
            cameraShotPhase = 3;
            cameraPhaseStartMs = nowMs;
        }

        if (cameraShotPhase == 3 && runShot(nowMs, nowMs - cameraPhaseStartMs, maxRpmWaitMs)) {
            cameraShotPhase = 0;
            cameraDistanceInches = Double.NaN;
            return true;
        }
        return false;
    }

    /**
     * Adds this loop's Limelight picture to the average if it is new, recent, has at least 3 tags and the robot is
     * still. Math from Match4TeleopPI readLimelight(): getBotpose() is the launcher exit seen from the hive opening.
     */
    private void addCameraReading() {
        if (Math.abs(pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES)) >= CAMERA_MAX_TURN_RATE_DEG_PER_SEC
                || Math.hypot(pinpoint.getVelX(DistanceUnit.INCH), pinpoint.getVelY(DistanceUnit.INCH)) > CAMERA_MAX_SPEED_IN_PER_SEC) {
            cameraReadings = 0;
            return;
        }
        LLResult llResult = limelight.getLatestResult();
        if (llResult == null || !llResult.isValid() || llResult.getStaleness() > CAMERA_MAX_AGE_MS
                || llResult.getTimestamp() == cameraLastTimestamp) {
            return;
        }
        cameraLastTimestamp = llResult.getTimestamp();
        Pose3D launcherPose = llResult.getBotpose();
        if (llResult.getBotposeTagCount() < HIVE_RISE_MIN_TAGS || launcherPose == null) {
            return;
        }
        double xMeters = launcherPose.getPosition().x;
        double yMeters = launcherPose.getPosition().y;
        double distanceInches = Math.hypot(xMeters, yMeters) * 39.3701;
        double bearingDegrees = Math.toDegrees(Math.atan2(-yMeters, -xMeters));
        double turnDegrees = AngleUnit.normalizeDegrees(bearingDegrees - launcherPose.getOrientation().getYaw(AngleUnit.DEGREES));

        if (cameraReadings > 0
                && (Math.abs(turnDegrees - cameraTurnSumDeg / cameraReadings) > CAMERA_AGREE_DEGREES
                || Math.abs(distanceInches - cameraDistanceSumInches / cameraReadings) > CAMERA_AGREE_INCHES)) {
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

    // Match clock limit, this auto only (seconds since PLAY, same as "Match time" in telemetry). Estimate: set from measured runs.
    private static final double LAST_SHOT_LATEST_SEC = 23.0; // Flower 1 gather done by this: back-out, hive check, shot and park (~6.5 s) still fit, otherwise park with the pollen

    // Park step number (every path ends here)
    private static final int STEP_PARK = 40;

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
                // 1. First shot at SH1 (= S1, no move first)
                if (runCameraShot(nowMs, FIRST_SHOT_MAX_RPM_WAIT_MS)) {
                    advanceStep();
                }
                break;

            // ---- 2. Flower 2 pickup ----
            case 2:
                // F2A: precise full stop, so the drive into the flower is straight in. Bar stays STOWED.
                if (moveToWaypoint(flower2HeadingDegrees, f2aXInches, f2aYInches, 5000, true, PRECISE_POSITION_TOLERANCE_INCHES, PRECISE_HEADING_TOLERANCE_DEGREES)) {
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
                // Drive into the flower until stalled, then push FLOWER_PUSH_MS more
                if (driveUntilStall(STALL_PUSH_POWER, FLOWER_DRIVE_IN_TIMEOUT_MS, flower2HeadingDegrees)) {
                    advanceStep();
                }
                break;

            case 5:
                // Back off FLOWER_BACKOFF_INCHES so the bar can cycle
                if (backOffFromStall(FLOWER_BACKOFF_INCHES, FLOWER_BACKOFF_POWER, FLOWER_BACKOFF_TIMEOUT_MS)) {
                    advanceStep();
                }
                break;

            case 6:
                // Pause in the flower, cycling the bar
                if (cycleFlowerBar(elapsedInStep)) {
                    advanceStep();
                }
                break;

            case 7:
                // Stow both flippers. Intake stays on while driving out of the flower.
                rightFlipper.setPosition(flipperRightStowedPosition);
                leftFlipper.setPosition(flipperLeftStowedPosition);
                advanceStep();
                break;

            case 8:
                // Out of Flower 2 toward SH2, no stop at F2A: straight back 6 in. (bar strut), bar up, then
                // diagonal. At 12 in. out the next step takes over and turns the robot during the drive.
                shooterOn = true; // ready for the next shot
                if (leaveFlower(flower2HeadingDegrees, sh2XInches, sh2YInches)) {
                    advanceStep();
                } else if (elapsedInStep >= 5000.0) {
                    stopAllDriveMotors(false);
                    intake.setPower(0.0);
                    flowerBar.setPosition(flowerBarStowedPosition);
                    flowerExitActive = false;
                    advanceStep();
                }
                break;

            // ---- 3. SH2 = HC2: hive check, shoot if up ----
            case 9:
                // Spin the shooter up while driving to SH2.
                // No alliance detected: the hive can't be checked - assume down (hive-down path).
                shooterOn = true;
                if (moveToWaypoint(sh2HeadingDegrees, sh2XInches, sh2YInches, 5000, true, PRECISE_POSITION_TOLERANCE_INCHES, PRECISE_HEADING_TOLERANCE_DEGREES)
                        || elapsedInStep >= 8000.0) {
                    if (elapsedInStep >= 8000.0) stopAllDriveMotors(false);
                    hiveTagsSeenSinceMs = -1;
                    if (allianceColor.equals("NONE")) {
                        hiveDown = true;
                        jumpToStep(30);
                    } else {
                        advanceStep();
                    }
                }
                break;

            case 10:
                // Hive check: our tags seen -> hive up, shoot here. Not seen in time -> hive down.
                if (hiveRiseDetected()) {
                    advanceStep();
                } else if (elapsedInStep >= HIVE_CHECK_WAIT_MS) {
                    hiveDown = true;
                    jumpToStep(30);
                }
                break;

            case 11:
                // Hive up: shoot at SH2
                if (runCameraShot(nowMs, SHOOT_MAX_RPM_WAIT_MS)) {
                    advanceStep();
                }
                break;

            // ---- Hive up: 4. P2P, 5. Flower 1 pickup and shot, 6. park ----
            case 12:
                // P2P pass-through, arriving facing -90 (same as Match3)
                if (moveToWaypoint(p2pHeadingDegrees, p2pXInches, p2pYInches, 5000, false, PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 7000.0) {
                    stopAllDriveMotors(false);
                    advanceStep();
                }
                break;

            case 13:
                // V1 pass-through: keeps clear of the hive corner. Turns to face the back wall on the way.
                if (moveToWaypoint(v1HeadingDegrees, v1XInches, v1YInches, 5000, false, PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES)
                        || elapsedInStep >= 7000.0) {
                    advanceStep();
                }
                break;

            case 14:
                // F1A: precise full stop, so the drive into the flower is straight in. Bar stays STOWED.
                if (moveToWaypoint(flower1HeadingDegrees, f1aXInches, f1aYInches, 5000, true, PRECISE_POSITION_TOLERANCE_INCHES, PRECISE_HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 8000.0) {
                    stopAllDriveMotors(false);
                    advanceStep();
                }
                break;

            case 15:
                // Open both flippers, bar to GATHERING, intake on, wait for the bar
                rightFlipper.setPosition(flipperRightOpenPosition);
                leftFlipper.setPosition(flipperLeftOpenPosition);
                flowerBar.setPosition(flowerBarGatheringPosition);
                intake.setPower(1.0);
                if (elapsedInStep >= FLOWER_BAR_MOVE_MS) {
                    advanceStep();
                }
                break;

            case 16:
                if (driveUntilStall(STALL_PUSH_POWER, FLOWER_DRIVE_IN_TIMEOUT_MS, flower1HeadingDegrees)) {
                    advanceStep();
                }
                break;

            case 17:
                if (backOffFromStall(FLOWER_BACKOFF_INCHES, FLOWER_BACKOFF_POWER, FLOWER_BACKOFF_TIMEOUT_MS)) {
                    advanceStep();
                }
                break;

            case 18:
                shooterOn = true; // ready for the shot from Flower 1
                if (cycleFlowerBar(elapsedInStep)) {
                    // Time left for the last shot and the park? Otherwise straight to the park with the pollen.
                    if (runtime.seconds() <= LAST_SHOT_LATEST_SEC) {
                        advanceStep();
                    } else {
                        shooterOn = false;
                        rightFlipper.setPosition(flipperRightStowedPosition);
                        leftFlipper.setPosition(flipperLeftStowedPosition);
                        aimHeadingDegrees = flower1HeadingDegrees; // not turned to the shot heading: back straight out at 90
                        jumpToStep(23);
                    }
                }
                break;

            case 19:
                // Stow both flippers and stop 2 in. back from the flower. Bar stays down (it can't be raised until
                // ~6 in. out). Intake stays on.
                rightFlipper.setPosition(flipperRightStowedPosition);
                leftFlipper.setPosition(flipperLeftStowedPosition);
                if (backOffFromStall(FLOWER_SHOT_BACKOFF_INCHES, FLOWER_BACKOFF_POWER, FLOWER_SHOT_BACKOFF_TIMEOUT_MS)) {
                    advanceStep();
                }
                break;

            case 20:
                // Turn in place to the preset Flower 1 shot heading. No alliance detected: the hive can't be checked - assume up and shoot.
                if (turnInPlace(flower1ShootHeadingDegrees, AIM_TURN_TIMEOUT_MS)) {
                    intake.setPower(0.0);
                    hiveTagsSeenSinceMs = -1;
                    if (allianceColor.equals("NONE")) {
                        jumpToStep(22);
                    } else {
                        advanceStep();
                    }
                }
                break;

            case 21:
                // Hive check: our tags seen -> hive up, shoot. Not seen in time -> hive down: no shot, leave and park.
                if (hiveRiseDetected()) {
                    advanceStep();
                } else if (elapsedInStep >= HIVE_CHECK_WAIT_MS) {
                    hiveDown = true;
                    shooterOn = false;
                    jumpToStep(23);
                }
                break;

            case 22:
                // Shoot from Flower 1 (shooter has been on since the bar cycling)
                if (runCameraShot(nowMs, SHOOT_MAX_RPM_WAIT_MS)) {
                    advanceStep();
                }
                break;

            case 23:
                // Out of Flower 1 toward the park spot: straight back 6 in. at the aim heading (bar strut), bar up,
                // then diagonal. At 12 in. out the park step takes over.
                if (leaveFlower(aimHeadingDegrees, parkAtP3 ? p3XInches : p2XInches, parkAtP3 ? p3YInches : p2YInches)) {
                    jumpToStep(STEP_PARK);
                } else if (elapsedInStep >= 5000.0) {
                    stopAllDriveMotors(false);
                    intake.setPower(0.0);
                    flowerBar.setPosition(flowerBarStowedPosition);
                    flowerExitActive = false;
                    jumpToStep(STEP_PARK);
                }
                break;

            // ---- Hive down at SH2 (or no alliance): 10. P2P -> V1, 11. SHF1 check and shot, then 5 (F1A, gather, shoot, park) ----
            case 30:
                // P2P pass-through, arriving facing -90 (same as Match3). Shooter stays on for the SHF1 shot.
                if (moveToWaypoint(p2pHeadingDegrees, p2pXInches, p2pYInches, 5000, false, PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 7000.0) {
                    stopAllDriveMotors(false);
                    advanceStep();
                }
                break;

            case 31:
                // V1 pass-through: keeps clear of the hive corner. Turns to face the back wall on the way.
                if (moveToWaypoint(v1HeadingDegrees, v1XInches, v1YInches, 5000, false, PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES)
                        || elapsedInStep >= 7000.0) {
                    advanceStep();
                }
                break;

            case 32:
                // SHF1, full stop. Bar and flippers stay STOWED, intake off: this stop is only for the shot.
                if (moveToWaypoint(flower1ShootHeadingDegrees, shf1XInches, shf1YInches, 5000, true, PRECISE_POSITION_TOLERANCE_INCHES, PRECISE_HEADING_TOLERANCE_DEGREES)
                        || elapsedInStep >= 8000.0) {
                    if (elapsedInStep >= 8000.0) stopAllDriveMotors(false);
                    hiveTagsSeenSinceMs = -1;
                    if (allianceColor.equals("NONE")) {
                        jumpToStep(34);   // the hive can't be checked - assume up and shoot
                    } else {
                        advanceStep();
                    }
                }
                break;

            case 33:
                // Hive check: our tags seen -> shoot. Not seen in time -> no shot, and the robot is still full: park.
                if (hiveRiseDetected()) {
                    advanceStep();
                } else if (elapsedInStep >= HIVE_CHECK_WAIT_MS) {
                    shooterOn = false;
                    jumpToStep(35);
                }
                break;

            case 34:
                // Shoot the Flower 2 pollen (shooter has been on since step 8), then back up to F1A for the normal gather
                if (runCameraShot(nowMs, SHOOT_MAX_RPM_WAIT_MS)) {
                    jumpToStep(14);
                }
                break;

            case 35:
                // Hive not up at SHF1 either: F1A pass-through (clear of the flower), then park
                if (moveToWaypoint(flower1HeadingDegrees, f1aXInches, f1aYInches, 3000, false, PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES)
                        || elapsedInStep >= 5000.0) {
                    jumpToStep(STEP_PARK);
                }
                break;

            // ---- Park (every path): P2 or P3, picked in the INIT menu ----
            case STEP_PARK:
                shooterOn = false; // shooter off for the park (it is already off after any shot)
                {
                    double parkX = parkAtP3 ? p3XInches : p2XInches;
                    double parkY = parkAtP3 ? p3YInches : p2YInches;
                    double parkHeading = parkAtP3 ? p3HeadingDegrees : p2HeadingDegrees;
                    if (moveToWaypoint(parkHeading, parkX, parkY, 8000, true, PRECISE_POSITION_TOLERANCE_INCHES, PRECISE_HEADING_TOLERANCE_DEGREES)) {
                        advanceStep();
                    }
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
     * Pause in the flower (bar GATHERING, intake on), cycling the bar up and down
     * FLOWER_BAR_CYCLE_COUNT times. Half-period 0 = raised, 1 = back at GATHERING, ...
     * After the last cycle the bar holds GATHERING for the rest of the pause.
     * Same as the Match3 V3 flower pause step.
     * @return true once the pause is over
     */
    private boolean cycleFlowerBar(double elapsedInStep) {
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
            boolean ready = rpmReady || (!firstShotStarted && rpmAtTarget);
            if (ready || elapsedInStep >= maxRpmWaitMs) {
                firstShotStarted = true;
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

    // Jump to any step number (used to branch between the hive-up / hive-down paths and park)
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
