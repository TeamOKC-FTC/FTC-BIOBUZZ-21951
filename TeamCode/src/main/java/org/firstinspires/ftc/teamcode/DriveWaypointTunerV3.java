package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/*
 * DriveWaypointTunerV3  (Driver Hub: DriveTunerV3)
 * -----------------------------------------------------------------------------
 * Tunes the moveToWaypoint() drive settings of the Match3 V3 autos from Pinpoint data.
 * The move code is a copy of moveToWaypoint() from the V3 autos with the settings read from
 * the tuner, so tuned values copy straight back into the autos.
 *
 * TEST AREA: a 24 in x 72 in strip (e.g. 1 x 3 field tiles). Place the robot at one END of the
 * strip, centered side to side, facing down the strip, with its back ROBOT_END_MARGIN_IN from the
 * end line. Every move is planned to keep the robot inside the strip; it aborts if the robot
 * gets more than FENCE_GRACE_IN outside it. (An 18 x 18 robot's corners stick out ~0.7 in past a
 * 24 in width while it turns; that is geometry, not an error.)
 *
 * Pick MODE in INIT with gamepad1 dpad up/down and TUNE_GROUP with dpad left/right
 * (or FTC Dashboard Config tab), then press START.
 *
 *   MODE 0  POD OFFSET FLIP - pod offsets measured from the robot's GEOMETRIC CENTER by hand
 *           flips in a corner jig (two straight rails at 90 deg on the floor). Nothing drives;
 *           the drive motors FLOAT so the robot slides easily.
 *             1. Seat the robot in the jig at 0 deg, press A (Pinpoint zeroed, offsets 0).
 *             2. FLIP_COUNT times: turn it 180 deg (alternating CW / CCW), seat it in the jig,
 *                press A. Slide it ON THE FLOOR - never lift it, the pods must keep tracking.
 *                A seat is accepted only if the heading reads within FLIP_HEADING_TOL_DEG of 0/180.
 *             3. A rectangle flipped 180 deg in a corner keeps its center on the same spot, so the
 *                reported pod point moves by exactly twice the pod offset: offset = change / 2.
 *                One estimate per flip; the average is the new offsets.
 *             4. VERIFY: with the new offsets, one more flip must read within FLIP_VERIFY_OK_IN of
 *                (0, 0). Only then are the offsets saved.
 *           Run this FIRST.
 *   MODE 1  AUTO TUNE - for each axis in TUNE_GROUP (1 translation, 2 strafe, 3 yaw, 0 = all
 *           three then a combined check):
 *        a) MEASURE the robot (skipped if saved): start-moving power, speed per power, braking.
 *           The speed per power is used to guess KD for each new KP.
 *        b) REFINE for the LEAST TIME, start to stop: average short move (SHORT_IN) + average long
 *           move (LONG_IN). Starts at the Match4 auto values and
 *           only tests KP values above them:
 *             1. Time the start values.
 *             2. Raise KP x KP_STEP. At each KP, search for the KD that fits it: too much overshoot
 *                -> more KD; stops well short of the overshoot limit -> less KD (it braked too early).
 *                Every KP gets its own KD search, so nothing found at one KP blocks the next.
 *             3. Stop after KP_LEVELS_WITHOUT_GAIN KP levels in a row that are not faster.
 *             4. Try a higher MIN power; keep it only if faster.
 *             5. CONFIRM: time the start values and the winner again, back to back. If the winner is
 *                not clean or not faster, the next best is tried, else the start values are kept.
 *           A run is OK if overshoot is within the limit (moves over LONG_MOVE_OVER_IN:
 *           MAX_LONG_OVERSHOOT_IN, shorter: MAX_OVERSHOOT_IN) and it is stopped in tolerance within RECOVERY_LIMIT_MS of
 *           passing the target. The time includes the recovery.
 *           Control law per axis: power = KP x error - KD x speed (speed toward the target brakes),
 *           MIN floor only while pushing toward the target, capped at MAX.
 *           DRIVING BUDGET: all powered driving for one axis (measuring, setup moves, tests) stays
 *           within DRIVE_BUDGET_S. The search stops early enough to leave room for the confirm runs.
 *           Use a fresh battery for each axis (groups 1, 2, 3 one at a time).
 *        c) D CHECK (only if D_COMPARE): the long move with the tuned values, then with KD = 0.
 *   MODE 2  BENCHMARK - every test course once with the current settings; time, overshoot,
 *           sideways slide and heading wobble per move.
 *
 * Motor heat: rests after every run (REST_RATIO x the time it just drove, at least MIN_REST_MS)
 * and a LONG_REST_MS rest after every LONG_REST_EVERY_DRIVE_S of driving. gamepad1 A skips a rest.
 * gamepad1 B = ABORT. Use a fully charged battery; voltage is logged.
 *
 * Drift control: before every measuring run the robot re-centers itself (closed loop). Before each
 * long rest it drives to START; the gamepad rumbles and the screen shows ">>> X IS AVAILABLE NOW <<<":
 * push the robot onto the start marks if needed and press X to reset the Pinpoint to (0,0,0).
 * After any rest where
 * hands may be on the robot, it waits for A, then counts down "HANDS OFF" 3 s before moving.
 *
 * Logs: /sdcard/FIRST/DriveTuner_<date>_<time>.csv  (every loop) and ..._best.txt (results),
 *       a new pair for every START.
 * Progress: /sdcard/FIRST/DriveTuner_progress.txt is rewritten after every step (pod offsets,
 *       each measurement, each refine run, each benchmark). At INIT it is loaded (gamepad1 Y =
 *       ignore it and start fresh) and the screen shows what is done and which MODE/group is next.
 *       After a crash just pick that MODE/group and START: saved measurements are reused and
 *       refining continues from the last saved values.
 * -----------------------------------------------------------------------------
 */
@Config
@TeleOp(name = "DriveTunerV3", group = "Tuning") // TeleOp: no 30 s auto timer (Mode 0 and Mode 1 run longer)
public class DriveWaypointTunerV3 extends LinearOpMode {

    // ---------------- Mode ----------------
    public static int MODE = 0;          // 0 pod offset flip, 1 auto tune, 2 benchmark
    public static int TUNE_GROUP = 1;    // 0 all, 1 translation, 2 strafe, 3 yaw
    public static boolean SKIP_MEASURE = false; // true = refine from the current values, never measure
    // Progress is saved to /sdcard/FIRST/DriveTuner_progress.txt after every step (values, pod
    // offsets, measurements, what is done). USE_SAVED_PROGRESS loads it at INIT (gamepad1 Y toggles).
    public static boolean USE_SAVED_PROGRESS = true;
    public static boolean REUSE_SAVED_MEASUREMENT = true; // skip measuring an axis that already has one saved

    // ---------------- Test area and robot size ----------------
    public static double LANE_LENGTH_IN = 72.0;
    public static double LANE_WIDTH_IN = 24.0;
    public static double ROBOT_LENGTH_IN = 18.0;
    public static double ROBOT_WIDTH_IN = 18.0;
    public static double ROBOT_END_MARGIN_IN = 1.5;  // start gap behind the robot, and the planning margin
    public static double FENCE_GRACE_IN = 2.0;       // abort if the robot is this far outside the strip

    // ---------------- Pinpoint pod offsets (same as the autos) ----------------
    public static double X_POD_OFFSET_IN = -3.123;   // + is left of robot center (mode 0 flip, 12-17)
    public static double Y_POD_OFFSET_IN = -6.429;   // + is forward of robot center (mode 0 flip, 12-17)

    // ---------------- Pod offset flip (MODE 0) ----------------
    public static int FLIP_COUNT = 3;                 // 180 deg flips (0->180, 180->0, 0->180, ...); one estimate per flip
    public static double FLIP_HEADING_TOL_DEG = 2.0;  // a seat is accepted only if the heading reads within this of 0 / 180
    public static double FLIP_SETTLE_MS = 250;        // wait after A before reading the Pinpoint
    public static double FLIP_SPREAD_OK_IN = 0.10;    // the per-flip estimates should agree within this
    public static double FLIP_VERIFY_OK_IN = 0.15;    // verify flip must read within this of (0, 0) or nothing is saved

    // ---------------- Drive settings: start values (copied from the Match4 autos, 12-18) ----------------
    public static double AXIAL_KP = 0.027;
    public static double AXIAL_MIN_POWER = 0.155;
    public static double AXIAL_MAX_POWER = 1.0;
    public static double STRAFE_KP = 0.0691;
    public static double STRAFE_MIN_POWER = 0.309;
    public static double STRAFE_MAX_POWER = 1.0;
    public static double HEADING_KP = 1.794;
    public static double MIN_TURN_POWER = 0.159;
    public static double MAX_TURN_POWER = 1.0;
    public static double AXIAL_KD = 0.0032;    // power per in/s of speed toward the target
    public static double STRAFE_KD = 0.0057;   // power per in/s
    public static double HEADING_KD = 0.0946;  // power per rad/s
    public static double ZERO_POWER_BAND_FRACTION = 0.5;   // not tuned
    public static double MAX_POWER_LIMIT = 1.0;            // the tuner never sets a MAX above this

    // "Done" definition (not tuned): same as the autos' precise moves
    public static boolean PRECISE = true;  // true = 1.0 in / 1.5 deg, false = 1.5 in / 2.0 deg
    public static double STOP_VEL_IN_PER_SEC = 2.5;
    public static double STOP_ANG_VEL_DEG_PER_SEC = 8.0;
    public static double SETTLE_DWELL_MS = 150;
    public static double MOVE_TIMEOUT_MS = 6000;
    public static double DRIVE_LOOP_MS = 35;   // move loop held to this: same as the autos (~30-35 ms), so the gains fit them

    // ---------------- Measuring (system ID) ----------------
    public static double RAMP_POWER_PER_SEC = 0.15;  // slow ramp to find the power that starts motion
    public static double RAMP_MOVE_IN_PER_SEC = 1.0; // "moving" for the ramp
    public static double RAMP_MOVE_DEG_PER_SEC = 10.0;
    public static String ID_POWERS = "0.3,0.5,0.7,0.9"; // speed runs (MAX_POWER_LIMIT is added)
    public static double ID_MAX_RUN_S = 2.5;
    public static double BRAKE_DECEL_GUESS = 120.0;    // in/s^2, used to plan the first cut-off only
    public static double TARGET_DAMPING = 0.9;         // 1.0 = no overshoot in theory, lower = faster/riskier
    public static double LOOP_DELAY_S = 0.03;          // control loop + sensor delay
    public static double MIN_POWER_MARGIN = 0.02;      // MIN power = start-moving power + this

    // ---------------- Refining ----------------
    public static double DRIVE_BUDGET_S = 165;       // most powered driving per axis (a battery lasts about 180 s); the confirm runs are reserved inside it
    public static int MAX_ITERATIONS = 20;           // most course runs per axis before the confirm runs
    public static double KP_STEP = 1.25;             // each KP level = the last one x this
    public static int KD_TRIES_PER_KP = 4;           // runs per KP level to find its KD
    public static double KD_UP = 1.35;               // too much overshoot: KD x this (until a good KD is known, then halfway)
    public static double KD_DOWN = 0.8;              // braked too early: KD x this (until a bad KD is known, then halfway)
    public static double EARLY_BRAKE_FRACTION = 0.5; // overshoot under this part of the limit = braked too early, try less KD
    public static int KP_LEVELS_WITHOUT_GAIN = 2;    // stop after this many KP levels in a row that are not faster
    public static double MIN_GAIN = 0.01;            // faster by less than this fraction is timing noise
    public static double MIN_POWER_STEP = 0.02;
    public static int MIN_POWER_TRIES = 2;
    public static int CONFIRM_TRIES = 2;             // winners to check against the start values
    public static double KP_CUT = 0.85;              // D check only: P-only KP x this after an overshoot
    public static double CREEP_ZONE_IN = 3.0;      // "creep" = time from this close to done
    public static double CREEP_ZONE_DEG = 6.0;
    public static boolean D_COMPARE = false;      // after refining: long move with D vs P only
    public static int D_COMPARE_TRIES = 3;        // P-only tries (KP x KP_CUT each) to find a clean stop

    // ---------------- Test courses ----------------
    public static double SHORT_IN = 14.0;
    public static double LONG_IN = 30.0;          // the move that is tuned for speed (trimmed to fit the strip)
    public static double STRAFE_SHORT_IN = 8.0;
    public static double STRAFE_LONG_IN = 30.0;   // trimmed to fit the strip
    public static double TURN_SHORT_DEG = 45.0;
    public static double TURN_LONG_DEG = 135.0;
    public static double PAUSE_BETWEEN_MOVES_MS = 250;

    // ---------------- Stability limits ----------------
    public static double LONG_MOVE_OVER_IN = 20.0;      // moves longer than this get the long overshoot limit
    public static double MAX_OVERSHOOT_IN = 0.5;        // short moves
    public static double MAX_LONG_OVERSHOOT_IN = 1.0;   // long moves
    public static double RECOVERY_LIMIT_MS = 600;       // passing the target -> stopped in tolerance (includes the 150 ms dwell)
    public static double MAX_TURN_OVERSHOOT_DEG = 3.0;
    public static double MAX_CROSS_TRACK_IN = 2.0;
    public static double MAX_HEADING_WOBBLE_DEG = 5.0;

    // ---------------- Motor cool-down rests ----------------
    public static double REST_RATIO = 1.0;
    public static double MIN_REST_MS = 3000;
    public static double LONG_REST_EVERY_DRIVE_S = 90;
    public static double LONG_REST_MS = 60000;

    // ---------------- Parameter table ----------------
    private static final int P_AXIAL_KP = 0, P_AXIAL_MIN = 1, P_AXIAL_MAX = 2,
            P_STRAFE_KP = 3, P_STRAFE_MIN = 4, P_STRAFE_MAX = 5,
            P_HEADING_KP = 6, P_TURN_MIN = 7, P_TURN_MAX = 8, P_ZERO_BAND = 9,
            P_AXIAL_KD = 10, P_STRAFE_KD = 11, P_HEADING_KD = 12, N_PARAMS = 13;
    private static final String[] PARAM_NAMES = {
            "AXIAL_KP", "AXIAL_MIN_POWER", "AXIAL_MAX_POWER",
            "STRAFE_KP", "STRAFE_MIN_POWER", "STRAFE_MAX_POWER",
            "HEADING_KP", "MIN_TURN_POWER", "MAX_TURN_POWER", "ZERO_POWER_BAND_FRACTION",
            "AXIAL_KD", "STRAFE_KD", "HEADING_KD"};
    private static final double[] PARAM_MIN = {0.010, 0.04, 0.30, 0.010, 0.04, 0.30, 0.30, 0.04, 0.30, 0.10, 0, 0, 0};
    private static final double[] PARAM_MAX = {0.200, 0.40, 1.00, 0.250, 0.45, 1.00, 8.00, 0.35, 1.00, 0.90, 0.05, 0.05, 0.60};
    // Speed per power (in/s, in/s, rad/s) when there is no measurement; only used to guess KD
    private static final double[] KV_DEFAULT = {100, 60, 4.5};

    // Axis = 0 forward, 1 strafe, 2 yaw. Index of KP / KD / MIN / MAX for each axis.
    private static final String[] AXIS_NAMES = {"translation", "strafe", "yaw"};
    private static final int[] AXIS_KP = {P_AXIAL_KP, P_STRAFE_KP, P_HEADING_KP};
    private static final int[] AXIS_KD = {P_AXIAL_KD, P_STRAFE_KD, P_HEADING_KD};
    private static final int[] AXIS_MIN = {P_AXIAL_MIN, P_STRAFE_MIN, P_TURN_MIN};
    private static final int[] AXIS_MAX = {P_AXIAL_MAX, P_STRAFE_MAX, P_TURN_MAX};

    private final double[] p = new double[N_PARAMS];      // values the move code uses right now
    private final double[] start = new double[N_PARAMS];  // values at START

    // ---------------- Hardware ----------------
    private DcMotor frontLeftDrive, backLeftDrive, frontRightDrive, backRightDrive;
    private GoBildaPinpointDriver pinpoint;
    private VoltageSensor battery;
    private final ElapsedTime runtime = new ElapsedTime();
    private MultipleTelemetry tm;

    // ---------------- State ----------------
    private BufferedWriter log = null;
    private String stamp;
    private String phase = "";
    private int moveIndex = 0;
    private boolean aborted = false;
    private boolean fenceOn = true;
    private double brakeDecelEst;
    private boolean brakeMeasured = false;
    private final double[] calcKp = {Double.NaN, Double.NaN, Double.NaN};
    private final double[] measuredKs = {Double.NaN, Double.NaN, Double.NaN};
    private final double[] measuredKv = {Double.NaN, Double.NaN, Double.NaN}; // in/s (or rad/s) per power
    private final StringBuilder report = new StringBuilder();
    private String lastChangeText = "";

    private static final String[] MODE_NAMES = {"POD OFFSET FLIP", "AUTO TUNE", "BENCHMARK"};
    private static final String[] GROUP_NAMES = {"all", "translation", "strafe", "yaw"};

    /** What one move did. "Primary" = the axis the move is mostly about (in or deg). */
    private static class MoveResult {
        int axis;                 // 0 forward, 1 strafe, 2 yaw
        double timeMs, overshoot, crossTrackIn, turnOvershootDeg, headingWobbleDeg, voltage;
        double creepMs, floorFractionInCreep, stallMs, capFraction;
        double length;            // primary distance, in or deg
        double recoveryMs;        // from passing the target to done (0 = never passed it)
        double dHeldFractionInCreep;  // creep time where D braking held power at 0 or backward
        int crossings;            // primary error changed sign (hunting)
        boolean timedOut;
    }

    // =====================================================================================
    // Lane geometry (field x = down the strip, y = left; (0,0,0) = start pose)
    // =====================================================================================
    private double halfL() { return ROBOT_LENGTH_IN / 2; }
    private double halfW() { return ROBOT_WIDTH_IN / 2; }
    private double startU() { return halfL() + ROBOT_END_MARGIN_IN; }  // robot center from the start line
    private double turnRadius() { return Math.hypot(halfL(), halfW()); }
    private double extX(double hDeg) {
        double h = Math.toRadians(hDeg);
        return halfL() * Math.abs(Math.cos(h)) + halfW() * Math.abs(Math.sin(h));
    }
    private double extY(double hDeg) {
        double h = Math.toRadians(hDeg);
        return halfL() * Math.abs(Math.sin(h)) + halfW() * Math.abs(Math.cos(h));
    }
    /** Lowest / highest robot-center x at this heading, with the planning margin. */
    private double xLow(double hDeg) { return -startU() + extX(hDeg) + ROBOT_END_MARGIN_IN; }
    private double xHigh(double hDeg) { return LANE_LENGTH_IN - startU() - extX(hDeg) - ROBOT_END_MARGIN_IN; }
    /** Range of x where the robot can turn in place. */
    private double turnXLow() { return -startU() + turnRadius() + ROBOT_END_MARGIN_IN; }
    private double turnXHigh() { return LANE_LENGTH_IN - startU() - turnRadius() - ROBOT_END_MARGIN_IN; }
    private double centerX() { return LANE_LENGTH_IN / 2 - startU(); }

    private boolean insideLane(double x, double y, double hRad) {
        double hDeg = Math.toDegrees(hRad);
        double ex = extX(hDeg), ey = extY(hDeg);
        return x - ex >= -startU() - FENCE_GRACE_IN
                && x + ex <= LANE_LENGTH_IN - startU() + FENCE_GRACE_IN
                && Math.abs(y) + ey <= LANE_WIDTH_IN / 2 + FENCE_GRACE_IN;
    }

    // =====================================================================================
    // Main
    // =====================================================================================
    @Override
    public void runOpMode() {
        tm = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        frontRightDrive = hardwareMap.get(DcMotor.class, "rightFront");
        frontLeftDrive = hardwareMap.get(DcMotor.class, "leftFront");
        backRightDrive = hardwareMap.get(DcMotor.class, "rightRear");
        backLeftDrive = hardwareMap.get(DcMotor.class, "leftRear");
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);
        for (DcMotor m : new DcMotor[]{frontLeftDrive, backLeftDrive, frontRightDrive, backRightDrive}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        battery = hardwareMap.voltageSensor.iterator().next();
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        // Values before any saved progress is loaded (Y in INIT switches between the two)
        double[] beforeLoad = currentStaticValues();
        if (USE_SAVED_PROGRESS) loadProgress();

        boolean lastUp = false, lastDown = false, lastL = false, lastR = false, lastY = false;
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.y && !lastY) {
                USE_SAVED_PROGRESS = !USE_SAVED_PROGRESS;
                if (USE_SAVED_PROGRESS) {
                    loadProgress();
                } else {
                    setStaticValues(beforeLoad);
                    clearProgressState();
                }
            }
            lastY = gamepad1.y;
            if (gamepad1.dpad_up && !lastUp) MODE = (MODE + 2) % 3;
            if (gamepad1.dpad_down && !lastDown) MODE = (MODE + 1) % 3;
            if (gamepad1.dpad_left && !lastL) TUNE_GROUP = (TUNE_GROUP + 3) % 4;
            if (gamepad1.dpad_right && !lastR) TUNE_GROUP = (TUNE_GROUP + 1) % 4;
            lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;
            lastL = gamepad1.dpad_left; lastR = gamepad1.dpad_right;
            MODE = Math.max(0, Math.min(2, MODE));
            TUNE_GROUP = Math.max(0, Math.min(3, TUNE_GROUP));
            tm.addData("MODE (dpad up/down)", MODE + " " + MODE_NAMES[MODE]);
            tm.addData("TUNE_GROUP (dpad left/right)", TUNE_GROUP + " " + GROUP_NAMES[TUNE_GROUP]);
            if (MODE == 0) {
                tm.addLine("MODE 0: robot in the corner jig at 0 deg. Nothing drives - you flip it by hand.");
            } else {
                tm.addLine(String.format(Locale.US,
                        "Robot at one END of the %.0f x %.0f in strip, centered, facing down it, back %.1f in from the end line.",
                        LANE_WIDTH_IN, LANE_LENGTH_IN, ROBOT_END_MARGIN_IN));
            }
            if (MODE == 1 && TUNE_GROUP == 0) {
                tm.addLine(">>> Group 0 needs 3 batteries of driving. Run groups 1, 2, 3 one at a time, fresh battery each. <<<");
            }
            tm.addLine("B = abort while running, A = skip a rest.");
            tm.addData("Saved progress (Y toggles)", USE_SAVED_PROGRESS ? progressStatus() : "OFF - using dashboard/code values, fresh start");
            tm.addData("Battery", "%.2f V", battery.getVoltage());
            tm.update();
            sleep(50);
        }
        if (isStopRequested()) return;

        loadStartValues();
        brakeDecelEst = BRAKE_DECEL_GUESS;
        openLog();
        runtime.reset();
        initPinpoint(X_POD_OFFSET_IN, Y_POD_OFFSET_IN, 0, 0, 0);

        if (MODE == 0) {
            runPodOffsetFlip();
        } else if (MODE == 1) {
            runAutoTune();
        } else {
            runBenchmark();
        }

        stopDrive();
        if (MODE != 0) report.append(valuesText());
        closeLog();
        writeResultFile();
        while (opModeIsActive()) {
            tm.addLine(aborted ? "ABORTED - results so far:" : "DONE");
            tm.addLine(report.toString());
            tm.update();
            sleep(200);
        }
    }

    // =====================================================================================
    // MODE 0: Pinpoint pod offsets from the geometric center, by hand 180 deg flips in a jig
    // =====================================================================================
    private void runPodOffsetFlip() {
        setDriveZeroPower(DcMotor.ZeroPowerBehavior.FLOAT); // slides easily by hand
        stopDrive();
        fenceOn = false; // nothing drives in MODE 0
        report.append("POD OFFSETS from manual 180 deg flips in a corner jig (geometric center)\n");

        // Seat at 0 deg, then zero the Pinpoint with offsets 0 (it now reports the pod point, not the center)
        phase = "seat at 0 deg";
        if (waitForSeat("Seat the robot in the corner jig at 0 deg.", 0, false) == null) { endPodOffsetFlip(); return; }
        initPinpoint(0.0, 0.0, 0, 0, 0);
        pinpoint.update();
        Pose2D prev = pinpoint.getPosition();

        List<double[]> estimates = new ArrayList<>();
        List<Pose2D> seats0 = new ArrayList<>(), seats180 = new ArrayList<>();
        seats0.add(prev);
        double target = 0;
        for (int i = 1; i <= FLIP_COUNT; i++) {
            target = (target == 0) ? 180 : 0;
            String dir = (i % 2 == 1) ? "CLOCKWISE" : "COUNTER-CLOCKWISE";
            phase = "flip " + i + " of " + FLIP_COUNT;
            Pose2D cur = waitForSeat(String.format(Locale.US,
                    "Flip %d of %d: turn the robot 180 deg %s (to %.0f deg) and seat it in the jig.",
                    i, FLIP_COUNT, dir, target), target, true);
            if (cur == null) { endPodOffsetFlip(); return; }
            (target == 0 ? seats0 : seats180).add(cur);
            double[] o = offsetFromSeats(prev, cur);
            estimates.add(o);
            report.append(String.format(Locale.US, "Flip %d (%s to %.0f): pods at forward %.3f in, left %.3f in\n",
                    i, dir, target, o[0], o[1]));
            prev = cur;
        }

        // Average and spread of the per-flip estimates
        double sumF = 0, sumL = 0, minF = 1e9, maxF = -1e9, minL = 1e9, maxL = -1e9;
        for (double[] o : estimates) {
            sumF += o[0]; sumL += o[1];
            minF = Math.min(minF, o[0]); maxF = Math.max(maxF, o[0]);
            minL = Math.min(minL, o[1]); maxL = Math.max(maxL, o[1]);
        }
        double newY = sumF / estimates.size();   // Y pod offset = forward position of the sideways pod (+ forward)
        double newX = sumL / estimates.size();   // X pod offset = sideways position of the forward pod (+ left)
        double spread = Math.max(maxF - minF, maxL - minL);
        report.append(String.format(Locale.US, "Estimates agree within %.3f in (good < %.2f)%s\n",
                spread, FLIP_SPREAD_OK_IN, spread <= FLIP_SPREAD_OK_IN ? "" : "  <-- seating not repeatable"));
        report.append(String.format(Locale.US, "Seat repeat: 0 deg seats within %.3f in, 180 deg seats within %.3f in\n",
                maxSpread(seats0), maxSpread(seats180)));
        report.append(String.format(Locale.US, "NEW  xPodOffsetInches = %.3f;  yPodOffsetInches = %.3f;\n", newX, newY));
        report.append(String.format(Locale.US, "OLD  xPodOffsetInches = %.3f;  yPodOffsetInches = %.3f;\n", X_POD_OFFSET_IN, Y_POD_OFFSET_IN));

        // VERIFY: with the new offsets the Pinpoint reports the geometric center, which stays on the
        // same spot through a flip, so it must still read (0, 0)
        phase = "verify";
        initPinpoint(newX, newY, 0, 0, target);
        double verifyTarget = (target == 0) ? 180 : 0;
        Pose2D v = waitForSeat(String.format(Locale.US,
                "VERIFY: turn the robot 180 deg (to %.0f deg) and seat it in the jig. The center should read (0, 0).",
                verifyTarget), verifyTarget, true);
        if (v == null) { endPodOffsetFlip(); return; }
        double vx = v.getX(DistanceUnit.INCH), vy = v.getY(DistanceUnit.INCH);
        double verifyErr = Math.hypot(vx, vy);
        report.append(String.format(Locale.US, "VERIFY with new offsets: center read x %.3f, y %.3f in -> %.3f in from (0,0) (good < %.2f)\n",
                vx, vy, verifyErr, FLIP_VERIFY_OK_IN));

        if (verifyErr <= FLIP_VERIFY_OK_IN) {
            X_POD_OFFSET_IN = newX;
            Y_POD_OFFSET_IN = newY;
            podsDone = true;
            saveProgress("pod offsets");
            report.append("PASS - Dashboard X/Y_POD_OFFSET_IN updated and saved. Copy NEW values into every auto and TeleOp.\n");
        } else {
            report.append("FAIL - offsets NOT saved. Check the jig and the seating (pods on the floor, robot pressed\n");
            report.append("into both rails) and run MODE 0 again.\n");
        }
        endPodOffsetFlip();
    }

    private void endPodOffsetFlip() {
        stopDrive();
        setDriveZeroPower(DcMotor.ZeroPowerBehavior.BRAKE);
        fenceOn = true;
    }

    private void setDriveZeroPower(DcMotor.ZeroPowerBehavior behavior) {
        for (DcMotor m : new DcMotor[]{frontLeftDrive, backLeftDrive, frontRightDrive, backRightDrive}) {
            m.setZeroPowerBehavior(behavior);
        }
    }

    /**
     * Shows the instruction and the live Pinpoint reading until A is pressed. After FLIP_SETTLE_MS
     * it reads the Pinpoint again; with checkHeading, the seat is accepted only if the heading is
     * within FLIP_HEADING_TOL_DEG of targetDeg (otherwise it asks for a reseat).
     * Returns the pose at the accepted seat, or null if aborted (B) or stopped.
     */
    private Pose2D waitForSeat(String instruction, double targetDeg, boolean checkHeading) {
        String problem = "";
        gamepad1.rumble(300);
        while (opModeIsActive() && gamepad1.a) sleep(20); // A from the last step must be released first
        boolean lastA = false;
        while (opModeIsActive() && !checkAbort()) {
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();
            boolean a = gamepad1.a;
            if (a && !lastA) {
                sleep((long) FLIP_SETTLE_MS);
                pinpoint.update();
                pose = pinpoint.getPosition();
                double headingErr = AngleUnit.normalizeDegrees(pose.getHeading(AngleUnit.DEGREES) - targetDeg);
                if (!checkHeading || Math.abs(headingErr) <= FLIP_HEADING_TOL_DEG) {
                    writeLogLine(String.format(Locale.US, "# seat %s: x %.3f y %.3f heading %.2f",
                            phase, pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH), pose.getHeading(AngleUnit.DEGREES)));
                    return pose;
                }
                problem = String.format(Locale.US,
                        "NOT ACCEPTED: heading reads %.1f deg (%.1f off %.0f). Reseat it square in the jig, press A again.",
                        pose.getHeading(AngleUnit.DEGREES), headingErr, targetDeg);
                gamepad1.rumble(800);
            }
            lastA = a;
            tm.addLine(">>> " + phase.toUpperCase(Locale.US) + " <<<");
            tm.addLine(instruction);
            tm.addLine("Slide / turn it ON THE FLOOR - never lift it (the pods must keep tracking).");
            tm.addLine("Hold it pressed into BOTH jig rails, then press A.   B = abort");
            if (!problem.isEmpty()) tm.addLine(problem);
            tm.addData("Pinpoint reads", "x %.2f  y %.2f in   heading %.1f deg",
                    pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH), pose.getHeading(AngleUnit.DEGREES));
            tm.update();
            sleep(50);
        }
        return null;
    }

    /**
     * Pod point offset in the robot frame {forward, left} from two seats with the robot center on the
     * same spot. Reported point = center + R(heading) * offset, so (a - b) = (R(ha) - R(hb)) * offset.
     * Solved with the measured headings (exactly 180 apart gives offset = R(ha)^-1 * (a - b) / 2).
     */
    private static double[] offsetFromSeats(Pose2D a, Pose2D b) {
        double ha = a.getHeading(AngleUnit.RADIANS), hb = b.getHeading(AngleUnit.RADIANS);
        double c = Math.cos(ha) - Math.cos(hb), sn = Math.sin(ha) - Math.sin(hb);
        double dx = a.getX(DistanceUnit.INCH) - b.getX(DistanceUnit.INCH);
        double dy = a.getY(DistanceUnit.INCH) - b.getY(DistanceUnit.INCH);
        double den = c * c + sn * sn;   // 4 for an exact 180 deg flip
        return new double[]{(c * dx + sn * dy) / den, (-sn * dx + c * dy) / den};
    }

    /** Largest distance between any two of the seats (how repeatable the seating is). */
    private static double maxSpread(List<Pose2D> seats) {
        double max = 0;
        for (int i = 0; i < seats.size(); i++) {
            for (int j = i + 1; j < seats.size(); j++) {
                max = Math.max(max, Math.hypot(
                        seats.get(i).getX(DistanceUnit.INCH) - seats.get(j).getX(DistanceUnit.INCH),
                        seats.get(i).getY(DistanceUnit.INCH) - seats.get(j).getY(DistanceUnit.INCH)));
            }
        }
        return max;
    }

    // =====================================================================================
    // MODE 1: measure, calculate, refine
    // =====================================================================================
    private void runAutoTune() {
        int[] axes = TUNE_GROUP == 0 ? new int[]{0, 1, 2} : new int[]{TUNE_GROUP - 1};
        for (int axis : axes) {
            if (aborted || !opModeIsActive()) break;
            report.append("=== ").append(AXIS_NAMES[axis].toUpperCase(Locale.US)).append(" ===\n");
            axisStartDrivenMs = totalDrivenMs;
            boolean haveSaved = !Double.isNaN(calcKp[axis]);
            if (SKIP_MEASURE) {
                report.append("Measuring skipped (SKIP_MEASURE).\n");
            } else if (haveSaved && REUSE_SAVED_MEASUREMENT) {
                report.append(String.format(Locale.US, "Using the saved measurement: start-moving power %.3f, calculated KP %.4f\n",
                        measuredKs[axis], calcKp[axis]));
            } else {
                measureAxis(axis);
            }
            if (aborted || !opModeIsActive()) break;
            refineAxis(axis);
            publishToDashboard();
            if (!aborted && opModeIsActive()) {
                refinedDone[axis] = true;
                saveProgress("refined " + AXIS_NAMES[axis]);
                compareD(axis);
            }
        }
        if (TUNE_GROUP == 0 && !aborted && opModeIsActive()) {
            report.append("=== COMBINED CHECK (move + turn together) ===\n");
            List<MoveResult> rs = runCourse(3, "combined check");
            reportCourse(rs);
        }
        gotoPose(0, 0, 0); // home
    }

    // ---------- a) measure ----------
    private void measureAxis(int axis) {
        double heading = (axis == 1) ? 90 : 0;
        // Setup position: translation/strafe start at the low end of the strip, yaw in the middle
        phase = "measure " + AXIS_NAMES[axis] + ": setup";
        if (axis == 2) {
            if (!gotoPose(centerX(), 0, 0)) return;
        } else {
            if (!gotoPose(xLow(heading), 0, heading)) return;
        }
        rest("before measuring", MIN_REST_MS);

        // 1. Power that starts motion (both directions)
        double kS = 0;
        int nS = 0;
        for (int dir : new int[]{+1, -1}) {
            if (aborted || !recenter(axis, heading)) return;
            double ks = rampToMove(axis, dir, heading);
            if (ks > 0) { kS += ks; nS++; }
            pauseMs(500);
        }
        if (nS == 0) {
            report.append("Could not find the start-moving power (ramp hit 0.5). Measuring stopped.\n");
            return;
        }
        kS /= nS;
        report.append(String.format(Locale.US, "Start-moving power: %.3f\n", kS));

        // 2. Speed runs at several powers, braking measured after each
        List<Double> powers = new ArrayList<>();
        for (String s : ID_POWERS.split(",")) {
            try {
                double v = Double.parseDouble(s.trim());
                if (v > kS + 0.05 && v < MAX_POWER_LIMIT) powers.add(v);
            } catch (NumberFormatException ignored) {
            }
        }
        powers.add(MAX_POWER_LIMIT);
        double sumPV = 0, sumP = 0, sumV = 0, sumPP = 0;
        int nPlateau = 0;
        double tauASum = 0; int tauAN = 0;
        double tauBSum = 0; int tauBN = 0;
        double bestV = 0, bestP = 0;
        for (double pw : powers) {
            if (aborted || !opModeIsActive()) return;
            if (!recenter(axis, heading)) return;
            double[] r = speedRun(axis, pw, heading);
            if (r == null) return;
            // r = {plateau 0/1, vPlateau, tauAccel, vCut, stopDist, stopTime}
            String line = String.format(Locale.US, "  power %.2f: %s %.1f %s, speed-up %s, stop in %.2f %s (%.0f ms)",
                    pw, r[0] > 0 ? "top speed" : "reached (strip end)", r[3], axis == 2 ? "deg/s" : "in/s",
                    r[2] > 0 ? String.format(Locale.US, "%.0f ms", r[2] * 1000) : "n/a", r[4], axis == 2 ? "deg" : "in", r[5] * 1000);
            report.append(line).append("\n");
            writeLogLine("# " + line);
            if (r[0] > 0) {
                sumPV += pw * r[1]; sumP += pw; sumV += r[1]; sumPP += pw * pw; nPlateau++;
                if (r[2] > 0) { tauASum += r[2]; tauAN++; }
            }
            if (r[3] > bestV) { bestV = r[3]; bestP = pw; }
            if (r[3] > 0.3 * bestV && r[3] > 3 && r[4] > 0.05) {
                tauBSum += r[4] / r[3];  // first-order stop: distance = speed x time constant
                tauBN++;
                if (axis != 2) {
                    // Plan later cut-offs from the weakest braking measured so far (x0.8 margin)
                    double a = 0.8 * r[3] * r[3] / (2 * r[4]);
                    brakeDecelEst = brakeMeasured ? Math.min(brakeDecelEst, a) : a;
                    brakeMeasured = true;
                }
            }
            restAfterDriving(0);
        }

        // 3. Fit speed = kV x (power - kSd)
        double kV;
        if (nPlateau >= 2) {
            double den = nPlateau * sumPP - sumP * sumP;
            kV = Math.abs(den) > 1e-9 ? (nPlateau * sumPV - sumP * sumV) / den : 0;
        } else {
            kV = bestP > kS ? bestV / (bestP - kS) : 0;
        }
        if (kV <= 0 || tauBN == 0) {
            report.append("Measuring gave no usable speed/braking data; KP not calculated.\n");
            return;
        }
        double tauB = tauBSum / tauBN;
        double tauA = tauAN > 0 ? tauASum / tauAN : 0;
        double tEff = tauB + LOOP_DELAY_S;
        // Closed loop: tEff*e'' + e' + K e = 0 with K = kV*KP. Damping = 1/(2*sqrt(K*tEff)).
        double kVunit = axis == 2 ? Math.toRadians(kV) : kV;   // heading KP is power per radian
        double kp = 1.0 / (4 * TARGET_DAMPING * TARGET_DAMPING * tEff * kVunit);

        calcKp[axis] = clamp(AXIS_KP[axis], kp);
        measuredKs[axis] = kS;
        measuredKv[axis] = kVunit;
        report.append(String.format(Locale.US,
                "Measured: %.1f %s per power, speed-up %.0f ms, braking time constant %.0f ms\n",
                kV, axis == 2 ? "deg/s" : "in/s", tauA * 1000, tauB * 1000));
        report.append(String.format(Locale.US,
                "For reference: KP without D %.4f, lowest useful MIN power %.3f (drive values not changed)\n",
                calcKp[axis], kS + MIN_POWER_MARGIN));
        publishToDashboard();
        saveProgress("measured " + AXIS_NAMES[axis]);
    }

    /** Ramps power slowly until the robot moves. Returns that power, or -1. */
    private double rampToMove(int axis, int dir, double headingDeg) {
        phase = "measure " + AXIS_NAMES[axis] + ": start-moving ramp " + (dir > 0 ? "+" : "-");
        double t0 = runtime.milliseconds();
        double found = -1;
        while (opModeIsActive() && !checkAbort()) {
            double pw = (runtime.milliseconds() - t0) / 1000 * RAMP_POWER_PER_SEC;
            if (pw > 0.5) break;
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();
            double x = pose.getX(DistanceUnit.INCH), y = pose.getY(DistanceUnit.INCH), h = pose.getHeading(AngleUnit.RADIANS);
            if (!fenceOk(x, y, h)) break;
            double sp = axisSpeed(axis, h);
            boolean moving = axis == 2 ? Math.abs(Math.toDegrees(sp)) > RAMP_MOVE_DEG_PER_SEC
                    : Math.abs(sp) > RAMP_MOVE_IN_PER_SEC;
            if (moving) { found = pw; break; }
            double sign = (axis == 2) ? dir : dir * fieldXSign(axis, h);
            driveAxis(axis, sign * pw, x, y, h, headingDeg, false);
            tm.addData("Phase", phase);
            tm.addData("Power", "%.3f", pw);
            tm.update();
        }
        stopDrive();
        countDriving(runtime.milliseconds() - t0);
        return found;
    }

    /**
     * Drives one axis at power pw until top speed (or the strip end / time limit), then cuts power
     * and measures the stop. Returns {plateau, vPlateau, tauAccel s, vCut, stopDist, stopTime s}.
     * Translation and strafe runs go toward the far end of the strip.
     */
    private double[] speedRun(int axis, double pw, double headingDeg) {
        pinpoint.update();
        Pose2D p0 = pinpoint.getPosition();
        double xStart = p0.getX(DistanceUnit.INCH);
        int dir = 1; // field direction along x (translation/strafe) or turn direction (yaw)
        if (axis != 2) dir = (xStart < (xLow(headingDeg) + xHigh(headingDeg)) / 2) ? 1 : -1;
        phase = String.format(Locale.US, "measure %s: speed run %.2f", AXIS_NAMES[axis], pw);

        double t0 = runtime.milliseconds();
        double vMax = 0, tau63 = -1;
        boolean plateau = false;
        double[] hist = new double[200];
        double[] histT = new double[200];
        int hn = 0;
        double vCut = 0, posCut = 0;
        double lastHCut = 0;
        while (opModeIsActive() && !checkAbort()) {
            double now = runtime.milliseconds(), t = (now - t0) / 1000;
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();
            double x = pose.getX(DistanceUnit.INCH), y = pose.getY(DistanceUnit.INCH), h = pose.getHeading(AngleUnit.RADIANS);
            if (!fenceOk(x, y, h)) return null;
            double v = Math.abs(axisSpeed(axis, h));  // in/s or rad/s
            double vUnits = axis == 2 ? Math.toDegrees(v) : v;
            vMax = Math.max(vMax, vUnits);
            if (hn < hist.length) { hist[hn] = vUnits; histT[hn] = t; hn++; }

            // Plateau: speed changed < 3% over the last 150 ms, after 0.25 s
            if (t > 0.25 && hn > 2) {
                int j = hn - 1;
                while (j > 0 && t - histT[j] < 0.15) j--;
                if (Math.abs(vUnits - hist[j]) < 0.03 * Math.max(vUnits, 1)) plateau = true;
            }
            boolean cut = plateau || t > ID_MAX_RUN_S;
            if (axis != 2) {
                double remaining = dir > 0 ? xHigh(headingDeg) - x : x - xLow(headingDeg);
                double stopNeed = v * v / (2 * brakeDecelEst) + v * (LOOP_DELAY_S + 0.03) + 1.0;
                if (remaining <= stopNeed) cut = true;
                posCut = x;
            } else {
                posCut = h;
            }
            if (cut) {
                vCut = vUnits;
                lastHCut = h;
                break;
            }
            double sign = (axis == 2) ? dir : dir * fieldXSign(axis, h);
            driveAxis(axis, sign * pw, x, y, h, headingDeg, axis == 2);
            logLoop(0, 0, headingDeg, x, y, h, axis == 0 ? sign * pw : 0, axis == 1 ? sign * pw : 0, axis == 2 ? sign * pw : 0);
            tm.addData("Phase", phase);
            tm.addData("Speed", "%.1f %s", vUnits, axis == 2 ? "deg/s" : "in/s");
            tm.update();
        }
        if (aborted || !opModeIsActive()) { stopDrive(); return null; }
        double vTop = vCut;
        if (plateau) {
            for (int i = 0; i < hn; i++) {
                if (hist[i] >= 0.632 * vTop) { tau63 = histT[i]; break; }
            }
        }

        // Brake: power 0 (BRAKE mode), measure the stop
        stopDrive();
        double tCut = runtime.milliseconds();
        double stopDist = 0;
        double lastH = lastHCut;
        double turnedAfter = 0;
        while (opModeIsActive() && !checkAbort()) {
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();
            double x = pose.getX(DistanceUnit.INCH), y = pose.getY(DistanceUnit.INCH), h = pose.getHeading(AngleUnit.RADIANS);
            if (!fenceOk(x, y, h)) return null;
            if (axis == 2) {
                turnedAfter += Math.abs(AngleUnit.normalizeRadians(h - lastH));
                lastH = h;
                stopDist = Math.toDegrees(turnedAfter);
            } else {
                stopDist = Math.abs(x - posCut);
            }
            double v = Math.abs(axisSpeed(axis, h));
            boolean stopped = axis == 2 ? Math.toDegrees(v) < 3 : v < 0.5;
            if (stopped || runtime.milliseconds() - tCut > 1500) break;
            logLoop(0, 0, headingDeg, x, y, h, 0, 0, 0);
        }
        double stopTime = (runtime.milliseconds() - tCut) / 1000;
        countDriving(runtime.milliseconds() - t0);
        pauseMs(300);
        return new double[]{plateau ? 1 : 0, vTop, tau63, vCut, stopDist, stopTime};
    }

    /** Signed speed along the axis: in/s for forward/strafe (robot frame), rad/s for yaw. */
    private double axisSpeed(int axis, double h) {
        if (axis == 2) return pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
        double vx = pinpoint.getVelX(DistanceUnit.INCH), vy = pinpoint.getVelY(DistanceUnit.INCH);
        return axis == 0 ? vx * Math.cos(h) + vy * Math.sin(h) : -vx * Math.sin(h) + vy * Math.cos(h);
    }

    /** +1 if positive power on this axis moves the robot toward +x, else -1. */
    private double fieldXSign(int axis, double h) {
        double ax = axis == 0 ? Math.cos(h) : -Math.sin(h);
        return ax >= 0 ? 1 : -1;
    }

    /**
     * Applies a test power on one axis and holds the others (y = 0, heading, and x for yaw runs)
     * with small corrections, so the robot stays in the strip.
     */
    private void driveAxis(int axis, double power, double x, double y, double h, double headingDeg, boolean holdX) {
        double exField = holdX ? (centerX() - x) : 0;
        double eyField = -y;
        double eAx = exField * Math.cos(h) + eyField * Math.sin(h);
        double eSt = -exField * Math.sin(h) + eyField * Math.cos(h);
        double pa = clampAbs(eAx * p[P_AXIAL_KP], 0.2);
        double ps = clampAbs(eSt * p[P_STRAFE_KP], 0.2);
        double pw = clampAbs(AngleUnit.normalizeRadians(Math.toRadians(headingDeg) - h) * p[P_HEADING_KP], 0.2);
        if (axis == 0) pa = power;
        if (axis == 1) ps = power;
        if (axis == 2) pw = power;
        setDrive(pa, ps, pw);
    }

    private static double clampAbs(double v, double lim) {
        return Math.max(-lim, Math.min(lim, v));
    }

    // ---------- b) refine: fastest short + long move ----------
    /** One course run, judged. */
    private static class Score {
        double[] values;          // the settings that were run
        double timeMs;            // average short move + average long move, start to stop (what is being minimized)
        double shortMs, longMs;   // the two averages
        double overshootUse;      // worst overshoot / its limit (1.0 = at the limit)
        boolean ok, stalled;
    }

    private int refineRuns = 0;
    private static final int SEARCH_MOVES = 4;
    private double axisStartDrivenMs = 0;   // totalDrivenMs when this axis started (measuring included)
    private double searchRunCostMs = 0;     // most driving one search run has taken on this axis

    private double axisDrivenMs() { return totalDrivenMs - axisStartDrivenMs; }

    /** Driving to keep for one confirm run (at most 2 x a search run). */
    private double confirmRunCostMs() { return 2 * searchRunCostMs; }

    /** True if one more search run still leaves room for the two confirm runs and the trip home. */
    private boolean roomToSearch() {
        return refineRuns < MAX_ITERATIONS
                && axisDrivenMs() + searchRunCostMs + 2 * confirmRunCostMs() + 3000 <= DRIVE_BUDGET_S * 1000;
    }

    /** Runs the course with the current p and judges it. Null if aborted. */
    private Score scoreRun(int axis, String what, boolean confirm) {
        refineRuns++;
        String label = String.format(Locale.US, "%s run #%d", AXIS_NAMES[axis], refineRuns);
        lastChangeText = what;
        double before = totalDrivenMs;
        List<MoveResult> rs = runCourse(axis, label, confirm ? Integer.MAX_VALUE : SEARCH_MOVES);
        if (aborted || rs == null || rs.isEmpty()) return null;
        if (!confirm) searchRunCostMs = Math.max(searchRunCostMs, totalDrivenMs - before);

        double longest = 0;
        for (MoveResult r : rs) longest = Math.max(longest, r.length);
        Score sc = new Score();
        sc.values = p.clone();
        double longSum = 0, shortSum = 0, worstLong = 0, worstShort = 0, recovery = 0, stall = 0, wobble = 0, side = 0, dHeld = 0;
        int longN = 0, shortN = 0, crossings = 0;
        boolean timeout = false;
        for (MoveResult r : rs) {
            boolean isLong = r.length > 0.8 * longest;
            double limit = axis == 2 ? MAX_TURN_OVERSHOOT_DEG : (r.length > LONG_MOVE_OVER_IN ? MAX_LONG_OVERSHOOT_IN : MAX_OVERSHOOT_IN);
            if (isLong) { longSum += r.timeMs; longN++; worstLong = Math.max(worstLong, r.overshoot); }
            else { shortSum += r.timeMs; shortN++; worstShort = Math.max(worstShort, r.overshoot); }
            sc.overshootUse = Math.max(sc.overshootUse, r.overshoot / limit);
            recovery = Math.max(recovery, r.recoveryMs);
            crossings = Math.max(crossings, r.crossings);
            stall = Math.max(stall, r.stallMs);
            dHeld = Math.max(dHeld, r.dHeldFractionInCreep);
            timeout |= r.timedOut;
            if (axis != 2) {
                wobble = Math.max(wobble, r.headingWobbleDeg);
                side = Math.max(side, r.crossTrackIn);
            }
        }
        sc.longMs = longSum / longN;
        sc.shortMs = shortN > 0 ? shortSum / shortN : 0;
        sc.timeMs = sc.shortMs + sc.longMs;
        boolean overshot = sc.overshootUse > 1.0 || crossings > 2 || recovery > RECOVERY_LIMIT_MS;
        sc.stalled = !overshot && (timeout || stall > 300);
        sc.ok = !overshot && !sc.stalled && !timeout;

        String unit = axis == 2 ? "deg" : "in";
        String line = String.format(Locale.US,
                "#%d %s | %s: time %.0f ms (short %.0f + long %.0f), overshoot long %.2f short %.2f %s, recovery %.0f ms, crossings %d, stall %.0f ms, D braking %.0f%% of the approach, %.1fV, %.0f s driven -> %s",
                refineRuns, what, valuesShort(axis), sc.timeMs, sc.shortMs, sc.longMs, worstLong, worstShort, unit, recovery, crossings, stall, dHeld * 100,
                rs.get(0).voltage, axisDrivenMs() / 1000, sc.ok ? "OK" : (sc.stalled ? "STALLED" : "TOO MUCH OVERSHOOT"));
        if (wobble > MAX_HEADING_WOBBLE_DEG || side > MAX_CROSS_TRACK_IN) {
            line += String.format(Locale.US, " (note: heading wobble %.1f deg, side slide %.1f in)", wobble, side);
        }
        report.append(line).append("\n");
        writeLogLine("# " + line);
        RobotLog.ii("DriveTuner", line);
        return sc;
    }

    private static boolean faster(Score a, Score b) {
        return b == null || a.timeMs < b.timeMs * (1 - MIN_GAIN);
    }

    /** Puts the best values so far (never a trial value) on the dashboard and in the progress file. */
    private void saveBest(double[] best, String step) {
        double[] trial = p.clone();
        System.arraycopy(best, 0, p, 0, N_PARAMS);
        publishToDashboard();
        saveProgress(step);
        System.arraycopy(trial, 0, p, 0, N_PARAMS);
    }

    /**
     * KD guess for a new KP: keeps the damping of the reference values. Linear model (speed =
     * kV x power, braking lag tEff): damping = (1 + kV KD) / (2 sqrt(kV KP tEff)).
     */
    private double guessKd(int axis, double newKp, double refKp, double refKd) {
        double kV = measuredKv[axis] > 0 ? measuredKv[axis] : KV_DEFAULT[axis];   // NaN > 0 is false
        return clamp(AXIS_KD[axis], ((1 + kV * refKd) * Math.sqrt(newKp / refKp) - 1) / kV);
    }

    private void refineAxis(int axis) {
        int ik = AXIS_KP[axis], ikd = AXIS_KD[axis], imn = AXIS_MIN[axis], imx = AXIS_MAX[axis];
        double[] begin = p.clone();
        double[] result = begin;
        List<Score> good = new ArrayList<>();   // OK runs that beat everything before them, fastest last
        refineRuns = 0;
        searchRunCostMs = 0;

        Score startScore = scoreRun(axis, "start values", false);
        if (startScore != null) {
            Score best = startScore.ok ? startScore : null;
            if (!startScore.ok) report.append("  (the start values are not OK by these limits)\n");
            p[imx] = MAX_POWER_LIMIT;
            double kp = begin[ik];
            int noGain = 0;
            boolean stop = false;

            // KP levels, each with its own KD search
            while (!stop && noGain < KP_LEVELS_WITHOUT_GAIN && kp < PARAM_MAX[ik] - 1e-9 && roomToSearch()) {
                double[] ref = best != null ? best.values : begin;
                kp = clamp(ik, kp * KP_STEP);
                double kd = guessKd(axis, kp, ref[ik], ref[ikd]);
                double kdBad = -1, kdGood = -1;   // highest KD that overshot, lowest KD that was OK at this KP
                boolean gained = false;
                for (int t = 0; t < KD_TRIES_PER_KP && roomToSearch(); t++) {
                    p[ik] = kp;
                    p[ikd] = kd;
                    Score sc = scoreRun(axis, String.format(Locale.US, "KP level %.4f, KD try %d", kp, t + 1), false);
                    if (sc == null) { stop = true; break; }
                    if (sc.stalled) {
                        if (p[imn] >= PARAM_MAX[imn] - 1e-9) break;
                        p[imn] = clamp(imn, p[imn] + MIN_POWER_STEP);
                        continue;   // same KP and KD with more MIN power
                    }
                    double next;
                    if (sc.ok) {
                        if (faster(sc, best)) {
                            best = sc;
                            good.add(sc);
                            gained = true;
                            saveBest(sc.values, AXIS_NAMES[axis] + " run #" + refineRuns);
                        }
                        kdGood = kd;
                        if (sc.overshootUse >= EARLY_BRAKE_FRACTION) break;   // uses the allowed overshoot: this is the KD
                        next = kdBad >= 0 ? (kdBad + kdGood) / 2 : kd * KD_DOWN;
                    } else {
                        kdBad = kd;
                        next = kdGood >= 0 ? (kdBad + kdGood) / 2 : Math.max(kd, 0.1 / KV_DEFAULT[axis]) * KD_UP;
                    }
                    next = clamp(ikd, next);
                    if (Math.abs(next - kd) < 0.05 * Math.max(kd, 1e-6)) break;   // no useful change left
                    kd = next;
                }
                noGain = gained ? 0 : noGain + 1;
            }

            // More MIN power, only if it is faster
            for (int t = 0; !stop && best != null && t < MIN_POWER_TRIES && roomToSearch(); t++) {
                System.arraycopy(best.values, 0, p, 0, N_PARAMS);
                if (p[imn] >= PARAM_MAX[imn] - 1e-9) break;
                p[imn] = clamp(imn, p[imn] + MIN_POWER_STEP);
                Score sc = scoreRun(axis, "more MIN power", false);
                if (sc == null) { stop = true; break; }
                if (!sc.ok || !faster(sc, best)) break;
                best = sc;
                good.add(sc);
                saveBest(sc.values, AXIS_NAMES[axis] + " run #" + refineRuns);
            }

            if (!stop && !roomToSearch()) report.append("Search ended by the driving budget / run limit.\n");

            // Confirm against the start values, back to back (same battery and motor heat)
            if (stop) {
                if (best != null) result = best.values;
                report.append("Stopped early: best values so far are NOT CONFIRMED.\n");
            } else if (good.isEmpty()) {
                report.append("Nothing OK was faster than the start values.\n");
            } else {
                System.arraycopy(begin, 0, p, 0, N_PARAMS);
                Score again = scoreRun(axis, "CONFIRM start values", true);
                boolean confirmed = false;
                for (int t = 0; again != null && !confirmed && t < CONFIRM_TRIES && !good.isEmpty(); t++) {
                    // The first winner's run is reserved; a second one only if the budget has room
                    if (t > 0 && axisDrivenMs() + confirmRunCostMs() + 3000 > DRIVE_BUDGET_S * 1000) break;
                    Score w = good.remove(good.size() - 1);
                    System.arraycopy(w.values, 0, p, 0, N_PARAMS);
                    Score c = scoreRun(axis, "CONFIRM winner", true);
                    if (c == null) { again = null; break; }
                    // If the start values are not OK by the limits, a clean winner is enough
                    if (c.ok && (!again.ok || faster(c, again))) {
                        confirmed = true;
                        result = w.values;
                        report.append(String.format(Locale.US, "CONFIRMED: short + long move %.0f ms -> %.0f ms (%.0f%% less time); short %.0f -> %.0f, long %.0f -> %.0f\n",
                                again.timeMs, c.timeMs, 100 * (1 - c.timeMs / again.timeMs),
                                again.shortMs, c.shortMs, again.longMs, c.longMs));
                    }
                }
                if (again == null) {
                    if (best != null) result = best.values;
                    report.append("Stopped early: best values so far are NOT CONFIRMED.\n");
                } else if (!confirmed) {
                    report.append("No winner passed the confirm run: keeping the start values.\n");
                }
            }
        }
        System.arraycopy(result, 0, p, 0, N_PARAMS);
        lastChangeText = "result: " + valuesShort(axis);
        report.append("Result ").append(AXIS_NAMES[axis]).append(": ").append(valuesShort(axis)).append("\n");
        publishToDashboard();
        saveProgress(AXIS_NAMES[axis] + " result");
    }

    // ---------- c) D check: long move with D vs P only ----------
    private void compareD(int axis) {
        if (!D_COMPARE || aborted || !opModeIsActive()) return;
        int ik = AXIS_KP[axis], ikd = AXIS_KD[axis];
        String unit = axis == 2 ? "deg" : "in";
        double overLimit = axis == 2 ? MAX_TURN_OVERSHOOT_DEG : MAX_LONG_OVERSHOOT_IN;
        if (p[ikd] <= 0) {
            report.append("D check ").append(AXIS_NAMES[axis]).append(": KD is 0, nothing to compare.\n");
            return;
        }
        double[][] c = courseFor(axis);
        double[] from = c[2], to = c[3];   // the long move of the course
        double length = axis == 2 ? Math.abs(AngleUnit.normalizeDegrees(to[2] - from[2])) : Math.hypot(to[0] - from[0], to[1] - from[1]);
        double[] tuned = p.clone();
        report.append(String.format(Locale.US, "=== D CHECK %s (long move, %.0f %s) ===\n", AXIS_NAMES[axis].toUpperCase(Locale.US), length, unit));

        MoveResult withD = timedMove(from, to, AXIS_NAMES[axis] + " D check: with D");
        if (withD == null) { System.arraycopy(tuned, 0, p, 0, N_PARAMS); return; }
        String dLine = String.format(Locale.US, "  with D  (KP %.4f KD %.4f MAX %.2f): %.0f ms, overshoot %.2f %s, hunting %d",
                p[ik], p[ikd], p[AXIS_MAX[axis]], withD.timeMs, withD.overshoot, unit, withD.crossings);
        report.append(dLine).append("\n");
        writeLogLine("#" + dLine);

        // P only: KD = 0, KP no higher than the calculated (KD = 0) KP, lowered until it stops cleanly
        p[ikd] = 0;
        double kp = p[ik];
        if (!Double.isNaN(calcKp[axis])) kp = Math.min(kp, calcKp[axis]);
        MoveResult pOnly = null;
        double pOnlyKp = kp;
        for (int t = 0; t < D_COMPARE_TRIES && !aborted && opModeIsActive(); t++) {
            p[ik] = kp;
            MoveResult r = timedMove(from, to, String.format(Locale.US, "%s D check: P only KP %.4f", AXIS_NAMES[axis], kp));
            if (r == null) break;
            String line = String.format(Locale.US, "  P only  (KP %.4f KD 0      MAX %.2f): %.0f ms, overshoot %.2f %s, hunting %d",
                    kp, p[AXIS_MAX[axis]], r.timeMs, r.overshoot, unit, r.crossings);
            report.append(line).append("\n");
            writeLogLine("#" + line);
            pOnly = r;
            pOnlyKp = kp;
            if (r.overshoot <= overLimit && r.crossings < 2 && !r.timedOut) break;
            kp = clamp(ik, kp * KP_CUT);
        }
        System.arraycopy(tuned, 0, p, 0, N_PARAMS);
        if (pOnly == null) return;

        boolean pClean = pOnly.overshoot <= overLimit && pOnly.crossings < 2 && !pOnly.timedOut;
        double saved = pOnly.timeMs - withD.timeMs;
        String verdict = String.format(Locale.US,
                "  -> D term: %s%.0f ms on this full speed move (%.0f%% %s than P only at KP %.4f)%s\n",
                saved >= 0 ? "saves " : "costs ", Math.abs(saved), 100 * Math.abs(saved) / Math.max(1, pOnly.timeMs),
                saved >= 0 ? "faster" : "slower", pOnlyKp,
                pClean ? "" : String.format(Locale.US, "; P only still overshot %.2f %s, so the real gain is larger", pOnly.overshoot, unit));
        report.append(verdict);
        writeLogLine("#" + verdict.trim());
        gotoPose(from[0], from[1], from[2]);
    }

    /** Untimed setup to 'from', a rest, then one timed move to 'to'. Null if aborted. */
    private MoveResult timedMove(double[] from, double[] to, String label) {
        phase = label + ": setup";
        if (!gotoPose(from[0], from[1], from[2])) return null;
        rest("before " + label, MIN_REST_MS);
        if (aborted) return null;
        phase = label;
        MoveResult r = runMove(to[0], to[1], to[2]);
        if (r != null) restAfterDriving(0);
        return r;
    }

    // =====================================================================================
    // Test courses (all inside the strip)
    // =====================================================================================
    /** {x, y, headingDeg} targets. Course 0 translation, 1 strafe, 2 yaw, 3 combined. The first entry is the untimed start pose. */
    private double[][] courseFor(int course) {
        switch (course) {
            // The long move is centered in the strip, so an overshoot has room at both ends. Search runs
            // use the first SEARCH_MOVES moves (short pair + one long pair); confirm runs and the
            // benchmark use all of them (two long pairs, for a steadier average time).
            case 0: {
                double room = xHigh(0) - xLow(0);
                double longIn = Math.min(LONG_IN, room - 2);
                double shortIn = Math.min(SHORT_IN, longIn);
                double x0 = xLow(0) + (room - longIn) / 2;
                return new double[][]{{x0, 0, 0}, {x0 + shortIn, 0, 0}, {x0, 0, 0},
                        {x0 + longIn, 0, 0}, {x0, 0, 0}, {x0 + longIn, 0, 0}, {x0, 0, 0}};
            }
            case 1: {
                double room = xHigh(90) - xLow(90);
                double longIn = Math.min(STRAFE_LONG_IN, room - 2);
                double shortIn = Math.min(STRAFE_SHORT_IN, longIn);
                double x0 = xLow(90) + (room - longIn) / 2;
                return new double[][]{{x0, 0, 90}, {x0 + shortIn, 0, 90}, {x0, 0, 90},
                        {x0 + longIn, 0, 90}, {x0, 0, 90}, {x0 + longIn, 0, 90}, {x0, 0, 90}};
            }
            case 2: {
                double c = centerX();
                return new double[][]{{c, 0, 0}, {c, 0, TURN_SHORT_DEG}, {c, 0, 0},
                        {c, 0, TURN_LONG_DEG}, {c, 0, 0}, {c, 0, TURN_LONG_DEG}, {c, 0, 0}};
            }
            default: {
                double x0 = turnXLow();
                double dx = Math.min(24.0, turnXHigh() - x0);
                return new double[][]{{x0, 0, 0}, {x0 + dx, 0, 90}, {x0, 0, 0}};
            }
        }
    }

    /** Drives to the course start (untimed), then runs and analyzes each move. Null if aborted. */
    private List<MoveResult> runCourse(int course, String label) {
        return runCourse(course, label, Integer.MAX_VALUE);
    }

    /** Same, but only the first maxMoves moves of the course. */
    private List<MoveResult> runCourse(int course, String label, int maxMoves) {
        double[][] c = courseFor(course);
        phase = label + ": setup";
        if (!gotoPose(c[0][0], c[0][1], c[0][2])) return null;
        rest("before " + label, MIN_REST_MS);
        if (aborted) return null;
        phase = label;
        List<MoveResult> out = new ArrayList<>();
        for (int i = 1; i < c.length && i <= maxMoves; i++) {
            if (aborted || !opModeIsActive()) return null;
            MoveResult r = runMove(c[i][0], c[i][1], c[i][2]);
            if (r == null) return null;
            out.add(r);
            if (r.timedOut) break;
            pauseMs(PAUSE_BETWEEN_MOVES_MS);
        }
        restAfterDriving(0);   // runMove() already counted the driving
        return out;
    }

    /**
     * Before every measuring run: closed-loop move back onto the center line (y = 0) at the test
     * heading, keeping the current position along the strip (yaw runs: back to the strip center).
     * Stops side drift and heading error from adding up run after run.
     */
    private boolean recenter(int axis, double headingDeg) {
        String saved = phase;
        phase = "recenter (" + AXIS_NAMES[axis] + ")";
        boolean ok;
        if (axis == 2) {
            ok = gotoPose(centerX(), 0, 0);
        } else {
            pinpoint.update();
            double x = pinpoint.getPosition().getX(DistanceUnit.INCH);
            x = Math.max(xLow(headingDeg), Math.min(xHigh(headingDeg), x));
            ok = gotoPose(x, 0, headingDeg);
        }
        phase = saved;
        return ok;
    }

    /**
     * Moves to (x, y, heading) using only moves that keep the robot in the strip: turns only where
     * it has room to turn, and slides sideways back to the center line first. Untimed.
     */
    private boolean gotoPose(double x, double y, double hDeg) {
        if (aborted) return false;
        double[] saved = p.clone();
        System.arraycopy(start, 0, p, 0, N_PARAMS);   // setup moves use the START values, never a trial value
        pinpoint.update();
        Pose2D pose = pinpoint.getPosition();
        double cx = pose.getX(DistanceUnit.INCH);
        double ch = pose.getHeading(AngleUnit.DEGREES);
        boolean ok = true;
        if (Math.abs(AngleUnit.normalizeDegrees(hDeg - ch)) > 3) {
            double tx = Math.max(turnXLow(), Math.min(turnXHigh(), cx));
            ok = runMove(tx, 0, ch) != null && !aborted;
            if (ok) ok = runMove(tx, 0, hDeg) != null && !aborted;
        }
        if (ok) ok = runMove(x, y, hDeg) != null && !aborted;
        System.arraycopy(saved, 0, p, 0, N_PARAMS);
        return ok;
    }

    // =====================================================================================
    // MODE 2: benchmark
    // =====================================================================================
    private void runBenchmark() {
        for (int course = 0; course <= 3 && !aborted && opModeIsActive(); course++) {
            report.append("=== ").append(course == 3 ? "COMBINED" : AXIS_NAMES[course].toUpperCase(Locale.US)).append(" ===\n");
            List<MoveResult> rs = runCourse(course, "benchmark " + course);
            if (rs == null) break;
            reportCourse(rs);
            if (course == 3) {
                benchmarkCount++;
                saveProgress("benchmark");
            }
        }
        gotoPose(0, 0, 0);
    }

    private void reportCourse(List<MoveResult> rs) {
        if (rs == null) return;
        double total = 0;
        for (MoveResult r : rs) {
            total += r.timeMs;
            String line = String.format(Locale.US,
                    "  %s move: %4.0f ms, overshoot %.2f %s, hunting %d, side %.2f in, turn over %.1f deg, wobble %.1f deg, creep %.0f ms, %.1fV%s",
                    AXIS_NAMES[r.axis], r.timeMs, r.overshoot, r.axis == 2 ? "deg" : "in", r.crossings, r.crossTrackIn,
                    r.turnOvershootDeg, r.headingWobbleDeg, r.creepMs, r.voltage, r.timedOut ? " TIMEOUT" : "");
            report.append(line).append("\n");
            writeLogLine("#" + line);
        }
        report.append(String.format(Locale.US, "  total %.0f ms\n", total));
    }

    // =====================================================================================
    // One move: same control law as moveToWaypoint() in the V3 autos (full stop required),
    // plus measurements. Returns null if aborted.
    // =====================================================================================
    private MoveResult runMove(double tx, double ty, double thDeg) {
        MoveResult res = new MoveResult();
        res.voltage = battery.getVoltage();
        moveIndex++;
        double posTol = PRECISE ? 1.0 : 1.5;
        double headTol = PRECISE ? 1.5 : 2.0;

        pinpoint.update();
        Pose2D s = pinpoint.getPosition();
        double sx = s.getX(DistanceUnit.INCH), sy = s.getY(DistanceUnit.INCH);
        double sh = s.getHeading(AngleUnit.RADIANS);
        double th = Math.toRadians(thDeg);
        double dist = Math.hypot(tx - sx, ty - sy);
        double ux = dist > 0.5 ? (tx - sx) / dist : 0, uy = dist > 0.5 ? (ty - sy) / dist : 0;
        double turn = AngleUnit.normalizeRadians(th - sh);
        boolean isTurn = Math.abs(Math.toDegrees(turn)) > 3.0;

        // Primary axis: yaw for turns in place; otherwise whichever robot axis the move is mostly along
        if (dist < 0.5 || (isTurn && Math.toDegrees(Math.abs(turn)) / 10 > dist)) {
            res.axis = 2;
        } else {
            double a = Math.abs(ux * Math.cos(sh) + uy * Math.sin(sh));
            double st = Math.abs(-ux * Math.sin(sh) + uy * Math.cos(sh));
            res.axis = a >= st ? 0 : 1;
        }
        res.length = res.axis == 2 ? Math.abs(Math.toDegrees(turn)) : dist;
        double passedAt = -1;
        double creepZone = res.axis == 2 ? CREEP_ZONE_DEG : CREEP_ZONE_IN;

        double t0 = runtime.milliseconds();
        double last = t0;
        double settleStart = -1, creepStart = -1, floorMsInCreep = 0, dHeldMsInCreep = 0, capMs = 0;
        int lastSign = 0;
        while (opModeIsActive() && !checkAbort()) {
            double now = runtime.milliseconds();
            double dt = now - last;
            last = now;
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();
            double x = pose.getX(DistanceUnit.INCH), y = pose.getY(DistanceUnit.INCH);
            double h = pose.getHeading(AngleUnit.RADIANS);
            if (!fenceOk(x, y, h)) return null;

            double headErr = AngleUnit.normalizeRadians(th - h);
            double headErrDeg = Math.toDegrees(headErr);

            // Primary error (signed, toward the target positive) for overshoot / hunting / creep
            double primErr;
            if (res.axis == 2) {
                primErr = Math.signum(turn) * headErrDeg;
            } else {
                double along = (x - sx) * ux + (y - sy) * uy;
                primErr = dist - along;
                double side = Math.abs(-(x - sx) * uy + (y - sy) * ux);
                res.crossTrackIn = Math.max(res.crossTrackIn, side);
            }
            res.overshoot = Math.max(res.overshoot, -primErr);
            double noise = res.axis == 2 ? 0.5 : 0.3;
            int sign = primErr > noise ? 1 : (primErr < -noise ? -1 : 0);
            if (sign < 0 && passedAt < 0) passedAt = now;
            if (sign != 0) {
                if (lastSign != 0 && sign != lastSign) res.crossings++;
                lastSign = sign;
            }
            if (isTurn) {
                if (Math.signum(headErr) != Math.signum(turn)) {
                    res.turnOvershootDeg = Math.max(res.turnOvershootDeg, Math.abs(headErrDeg));
                }
            } else {
                res.headingWobbleDeg = Math.max(res.headingWobbleDeg, Math.abs(headErrDeg));
            }

            double ex = tx - x, ey = ty - y;
            double d = Math.hypot(ex, ey);
            double velX = pinpoint.getVelX(DistanceUnit.INCH), velY = pinpoint.getVelY(DistanceUnit.INCH);
            double angVel = Math.abs(pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
            boolean stopped = Math.hypot(velX, velY) < STOP_VEL_IN_PER_SEC && angVel < STOP_ANG_VEL_DEG_PER_SEC;
            boolean posOk = d < posTol, headOk = Math.abs(headErrDeg) < headTol;

            if (now - t0 >= MOVE_TIMEOUT_MS) {
                res.timedOut = true;
                break;
            }
            if (posOk && headOk && stopped) {
                if (settleStart < 0) settleStart = now;
                if (now - settleStart >= SETTLE_DWELL_MS) break;
            } else {
                settleStart = -1;
            }

            double axial = ex * Math.cos(h) + ey * Math.sin(h);
            double strafeLeft = -ex * Math.sin(h) + ey * Math.cos(h);
            // Robot-frame speeds (the error shrinks at these rates when moving toward the target)
            double vAxial = velX * Math.cos(h) + velY * Math.sin(h);
            double vLeft = -velX * Math.sin(h) + velY * Math.cos(h);
            double omega = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
            double zb = posTol * p[P_ZERO_BAND];
            double hzb = headTol * p[P_ZERO_BAND];
            double pa = axisPower(axial, vAxial, p[P_AXIAL_KP], p[P_AXIAL_KD], p[P_AXIAL_MIN], zb);
            double ps = axisPower(strafeLeft, vLeft, p[P_STRAFE_KP], p[P_STRAFE_KD], p[P_STRAFE_MIN], zb);
            double scale = Math.max(Math.abs(pa) / p[P_AXIAL_MAX], Math.abs(ps) / p[P_STRAFE_MAX]);
            if (scale > 1.0) { pa /= scale; ps /= scale; }
            double pw = headingPower(headErr, omega, hzb, !stopped);
            setDrive(pa, ps, pw);

            // Measurements on the primary axis power
            double prim = res.axis == 0 ? pa : (res.axis == 1 ? ps : pw);
            double primAxisErr = res.axis == 0 ? axial : (res.axis == 1 ? strafeLeft : headErr);
            double primZb = res.axis == 2 ? Math.toRadians(hzb) : zb;
            double floor = p[AXIS_MIN[res.axis]], cap = p[AXIS_MAX[res.axis]];
            boolean atFloor = prim != 0 && Math.abs(Math.abs(prim) - floor) < 1e-6;
            // D braking holds the power at 0 or backward although the target is still ahead
            boolean dHeld = p[AXIS_KD[res.axis]] > 0 && Math.abs(primAxisErr) >= primZb
                    && (prim == 0 || Math.signum(prim) != Math.signum(primAxisErr));
            if (Math.abs(prim) >= cap - 1e-6) capMs += dt;
            if (creepStart < 0 && Math.abs(primErr) < creepZone) creepStart = now;
            if (creepStart >= 0 && atFloor) floorMsInCreep += dt;
            if (creepStart >= 0 && dHeld) dHeldMsInCreep += dt;
            boolean primOk = res.axis == 2 ? headOk : posOk;
            if (stopped && !primOk && atFloor) res.stallMs += dt;

            logLoop(tx, ty, thDeg, x, y, h, pa, ps, pw);
            tm.addData("Phase", phase);
            tm.addData("Move", "#%d to (%.1f, %.1f, %.0f deg)", moveIndex, tx, ty, thDeg);
            tm.addData("Pose", "%.1f, %.1f, %.1f deg", x, y, Math.toDegrees(h));
            tm.addData("Powers", "axial %.2f  strafe %.2f  yaw %.2f", pa, ps, pw);
            tm.addData("Last change", lastChangeText);
            tm.addLine(valuesShort(-1));
            tm.update();
            double spareMs = now + DRIVE_LOOP_MS - runtime.milliseconds();
            if (spareMs > 1) sleep((long) spareMs);
        }
        stopDrive();
        double end = runtime.milliseconds();
        res.timeMs = end - t0;
        countDriving(res.timeMs);
        if (passedAt >= 0) res.recoveryMs = end - passedAt;
        if (creepStart >= 0) {
            res.creepMs = end - creepStart;
            res.floorFractionInCreep = res.creepMs > 0 ? floorMsInCreep / res.creepMs : 0;
            res.dHeldFractionInCreep = res.creepMs > 0 ? dHeldMsInCreep / res.creepMs : 0;
        }
        res.capFraction = res.timeMs > 0 ? capMs / res.timeMs : 0;
        return (aborted || !opModeIsActive()) ? null : res;
    }

    /**
     * PD power on one axis. err = distance to go (robot frame), vel = speed along the same axis.
     * MIN floor only while pushing toward the target; D braking (power 0 or backward) is allowed,
     * but braking power smaller than MIN is dropped to 0 (the BRAKE zero-power mode brakes).
     */
    private double axisPower(double err, double vel, double kp, double kd, double minPower, double zeroBand) {
        if (Math.abs(err) < zeroBand) return 0.0;
        double power = err * kp - kd * vel;
        if (Math.signum(power) == Math.signum(err) || power == 0) {
            if (Math.abs(power) < minPower) power = Math.signum(err) * minPower;
        } else if (Math.abs(power) < minPower) {
            power = 0.0;
        }
        return power;
    }

    private double headingPower(double errRad, double omegaRad, double zeroBandDeg, boolean moving) {
        if (Math.abs(Math.toDegrees(errRad)) < zeroBandDeg) return 0.0;
        double raw = errRad * p[P_HEADING_KP] - p[P_HEADING_KD] * omegaRad;
        raw = Math.max(-p[P_TURN_MAX], Math.min(p[P_TURN_MAX], raw));
        if (!moving && Math.abs(raw) < p[P_TURN_MIN]) raw = Math.signum(errRad) * p[P_TURN_MIN];
        return raw;
    }

    private void setDrive(double axial, double strafe, double yaw) {
        double fl = axial - strafe - yaw, fr = axial + strafe + yaw;
        double bl = axial + strafe - yaw, br = axial - strafe + yaw;
        double max = Math.max(Math.max(Math.abs(fl), Math.abs(fr)), Math.max(Math.abs(bl), Math.abs(br)));
        if (max > 1.0) { fl /= max; fr /= max; bl /= max; br /= max; }
        frontLeftDrive.setPower(fl);
        frontRightDrive.setPower(fr);
        backLeftDrive.setPower(bl);
        backRightDrive.setPower(br);
    }

    private void stopDrive() {
        setDrive(0, 0, 0);
    }

    private boolean fenceOk(double x, double y, double h) {
        if (!fenceOn || insideLane(x, y, h)) return true;
        aborted = true;
        stopDrive();
        report.append(String.format(Locale.US, "ABORT: robot left the strip at x %.1f, y %.1f, heading %.0f (phase: %s)\n",
                x, y, Math.toDegrees(h), phase));
        return false;
    }

    private boolean checkAbort() {
        if (gamepad1.b && !aborted) {
            aborted = true;
            report.append("ABORT: B pressed\n");
        }
        if (aborted) stopDrive();
        return aborted;
    }

    private void pauseMs(double ms) {
        double end = runtime.milliseconds() + ms;
        while (opModeIsActive() && runtime.milliseconds() < end && !checkAbort()) {
            pinpoint.update();
            sleep(10);
        }
    }

    private void initPinpoint(double xOffsetIn, double yOffsetIn, double x, double y, double hDeg) {
        pinpoint.setOffsets(25.4 * xOffsetIn, 25.4 * yOffsetIn, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.REVERSED);
        pinpoint.resetPosAndIMU();
        sleep(500);
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, x, y, AngleUnit.DEGREES, hDeg));
        pinpoint.update();
    }

    // =====================================================================================
    // Motor cool-down rests
    // =====================================================================================
    private double drivenSinceLongRestMs = 0;
    private double totalDrivenMs = 0;
    private double drivenSinceRestMs = 0;

    private void countDriving(double ms) {
        drivenSinceLongRestMs += ms;
        totalDrivenMs += ms;
        drivenSinceRestMs += ms;
    }

    /** Rest after driving (extraMs is driving not already counted). */
    private void restAfterDriving(double extraMs) {
        countDriving(extraMs);
        if (aborted || !opModeIsActive()) return;
        if (drivenSinceLongRestMs >= LONG_REST_EVERY_DRIVE_S * 1000) {
            drivenSinceLongRestMs = 0;
            // Go to the start pose so the operator can check it against the strip marks and
            // reset the position (X) if the Pinpoint has drifted
            phase = "home for the long rest";
            boolean home = gotoPose(0, 0, 0);
            rest(home ? "long cool-down at START - check position" : "long cool-down", LONG_REST_MS,
                    home ? REST_HOME : REST_PLAIN);
        } else {
            rest("cool-down", Math.max(MIN_REST_MS, REST_RATIO * drivenSinceRestMs));
        }
    }

    // Rest kinds
    private static final int REST_PLAIN = 0;   // countdown only
    private static final int REST_HOME = 1;    // robot at START: operator may push it onto the marks and press X to reset

    /** Motors off for ms, with a countdown. gamepad1 A skips it, B aborts. */
    private void rest(String why, double ms) {
        rest(why, ms, REST_PLAIN);
    }

    /**
     * Motors off for ms, with a countdown. gamepad1 A skips it, B aborts.
     * REST_HOME: the robot is at the start pose. The operator can push it onto the start marks and
     *   press X, which sets the Pinpoint position back to (0, 0, 0) and logs the drift.
     * REST_HOME: hands may be on the robot, so it never drives off on its own: after
     *   the countdown it waits for A, then gives a HANDS OFF countdown (and a rumble) before moving.
     */
    private void rest(String why, double ms, int kind) {
        boolean handsOn = kind != REST_PLAIN;
        boolean lastX = gamepad1.x;
        boolean wasReset = false;
        String resetText = "";
        stopDrive();
        drivenSinceRestMs = 0;
        writeLogLine(String.format(Locale.US, "# rest %s %.0f ms (driven %.0f s total)", why, ms, totalDrivenMs / 1000));
        if (handsOn) gamepad1.rumble(800);   // get the operator's attention
        // Wait for A to be released first, so an A held from earlier doesn't skip this rest
        while (opModeIsActive() && gamepad1.a) sleep(20);
        double end = runtime.milliseconds() + ms;
        while (opModeIsActive() && !checkAbort()) {
            double left = end - runtime.milliseconds();
            if (gamepad1.a) break;
            if (left <= 0 && !handsOn) break;
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();
            double x = pose.getX(DistanceUnit.INCH), y = pose.getY(DistanceUnit.INCH);
            double h = pose.getHeading(AngleUnit.DEGREES);

            if (kind == REST_HOME) {
                if (gamepad1.x && !lastX) {
                    resetText = String.format(Locale.US, "Position reset at START. Pinpoint had read x %.2f in, y %.2f in, heading %.2f deg", x, y, h);
                    pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0));
                    report.append(resetText).append("\n");
                    writeLogLine("# " + resetText);
                    wasReset = true;
                    gamepad1.rumble(250);
                }
                lastX = gamepad1.x;
                if (!wasReset) {
                    tm.addLine(">>> X IS AVAILABLE NOW <<<");
                    tm.addLine("Robot is at START. If it is off the start marks, push it onto them");
                    tm.addLine("(centered, square to the strip), THEN press X to reset the position.");
                    tm.addLine("If it is already on the marks, no X needed.");
                } else {
                    tm.addLine(">>> POSITION RESET DONE <<<  (X again = redo)");
                    tm.addLine(resetText);
                }
                tm.addData("Pinpoint reads", "x %.2f  y %.2f  heading %.2f", x, y, h);
            }
            if (left > 0) {
                tm.addData("RESTING", "%s  %.0f s left  (A = %s, B = abort)", why, left / 1000,
                        handsOn ? "continue now" : "skip");
            } else {
                tm.addLine(">>> REST DONE - HANDS OFF THE ROBOT, then press A to continue <<<");
            }
            tm.addData("Driven so far", "%.0f s", totalDrivenMs / 1000);
            tm.addData("Battery", "%.2f V", battery.getVoltage());
            tm.addData("Last change", lastChangeText);
            tm.addLine(valuesShort(-1));
            tm.update();
            sleep(100);
        }
        while (opModeIsActive() && gamepad1.a) sleep(20);
        if (handsOn && opModeIsActive() && !aborted) {
            // Last warning before the robot moves
            gamepad1.rumble(500);
            double go = runtime.milliseconds() + 3000;
            while (opModeIsActive() && !checkAbort() && runtime.milliseconds() < go) {
                pinpoint.update();
                tm.addLine(">>> HANDS OFF - ROBOT MOVES IN " + (int) Math.ceil((go - runtime.milliseconds()) / 1000) + " s <<<");
                tm.addLine("B = abort");
                tm.update();
                sleep(100);
            }
        }
    }

    // =====================================================================================
    // Values in/out
    // =====================================================================================
    private double clamp(int k, double v) {
        return Math.max(PARAM_MIN[k], Math.min(PARAM_MAX[k], v));
    }

    private void loadStartValues() {
        start[P_AXIAL_KP] = AXIAL_KP;
        start[P_AXIAL_MIN] = AXIAL_MIN_POWER;
        start[P_AXIAL_MAX] = AXIAL_MAX_POWER;
        start[P_STRAFE_KP] = STRAFE_KP;
        start[P_STRAFE_MIN] = STRAFE_MIN_POWER;
        start[P_STRAFE_MAX] = STRAFE_MAX_POWER;
        start[P_HEADING_KP] = HEADING_KP;
        start[P_TURN_MIN] = MIN_TURN_POWER;
        start[P_TURN_MAX] = MAX_TURN_POWER;
        start[P_ZERO_BAND] = ZERO_POWER_BAND_FRACTION;
        start[P_AXIAL_KD] = AXIAL_KD;
        start[P_STRAFE_KD] = STRAFE_KD;
        start[P_HEADING_KD] = HEADING_KD;
        System.arraycopy(start, 0, p, 0, N_PARAMS);
    }

    /** Puts the current values into the dashboard fields, so the next run starts from them. */
    private void publishToDashboard() {
        AXIAL_KP = p[P_AXIAL_KP];
        AXIAL_MIN_POWER = p[P_AXIAL_MIN];
        AXIAL_MAX_POWER = p[P_AXIAL_MAX];
        STRAFE_KP = p[P_STRAFE_KP];
        STRAFE_MIN_POWER = p[P_STRAFE_MIN];
        STRAFE_MAX_POWER = p[P_STRAFE_MAX];
        HEADING_KP = p[P_HEADING_KP];
        MIN_TURN_POWER = p[P_TURN_MIN];
        MAX_TURN_POWER = p[P_TURN_MAX];
        ZERO_POWER_BAND_FRACTION = p[P_ZERO_BAND];
        AXIAL_KD = p[P_AXIAL_KD];
        STRAFE_KD = p[P_STRAFE_KD];
        HEADING_KD = p[P_HEADING_KD];
    }

    private String valuesShort(int axis) {
        if (axis >= 0) {
            return String.format(Locale.US, "KP %.4f KD %.4f MIN %.3f MAX %.2f",
                    p[AXIS_KP[axis]], p[AXIS_KD[axis]], p[AXIS_MIN[axis]], p[AXIS_MAX[axis]]);
        }
        return String.format(Locale.US,
                "aKP %.4f aKD %.4f aMin %.3f aMax %.2f | sKP %.4f sKD %.4f sMin %.3f sMax %.2f | hKP %.2f hKD %.3f tMin %.3f tMax %.2f",
                p[P_AXIAL_KP], p[P_AXIAL_KD], p[P_AXIAL_MIN], p[P_AXIAL_MAX],
                p[P_STRAFE_KP], p[P_STRAFE_KD], p[P_STRAFE_MIN], p[P_STRAFE_MAX],
                p[P_HEADING_KP], p[P_HEADING_KD], p[P_TURN_MIN], p[P_TURN_MAX]);
    }

    private String valuesText() {
        StringBuilder sb = new StringBuilder("Paste into the autos (changed values marked *):\n");
        for (int k = 0; k < N_PARAMS; k++) {
            boolean changed = Math.abs(p[k] - start[k]) > 1e-9;
            sb.append(String.format(Locale.US, "%s %s = %.4f;%s\n", changed ? "*" : " ", PARAM_NAMES[k], p[k],
                    changed ? String.format(Locale.US, "  // was %.4f", start[k]) : ""));
        }
        return sb.toString();
    }

    // =====================================================================================
    // Logging
    // =====================================================================================
    private void openLog() {
        stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        File file = new File(AppUtil.FIRST_FOLDER, "DriveTuner_" + stamp + ".csv");
        try {
            log = new BufferedWriter(new FileWriter(file));
            log.write(String.format(Locale.US, "# mode %d %s, group %s, precise %b, strip %.0fx%.0f, robot %.1fx%.1f, start: %s\n",
                    MODE, MODE_NAMES[MODE], GROUP_NAMES[TUNE_GROUP], PRECISE, LANE_WIDTH_IN, LANE_LENGTH_IN,
                    ROBOT_LENGTH_IN, ROBOT_WIDTH_IN, valuesShort(-1)));
            log.write("t_ms,phase,move,tx,ty,th_deg,x,y,h_deg,axial,strafe,yaw,volt\n");
        } catch (IOException e) {
            log = null;
            RobotLog.ee("DriveTuner", "log open failed: " + e.getMessage());
        }
    }

    private double lastVolt = 0;
    private int loopCount = 0;

    private void logLoop(double tx, double ty, double thDeg, double x, double y, double h,
                         double pa, double ps, double pw) {
        if (log == null) return;
        if (loopCount++ % 25 == 0) lastVolt = battery.getVoltage();
        writeLogLine(String.format(Locale.US, "%.0f,%s,%d,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.2f",
                runtime.milliseconds(), phase.replace(',', ' '), moveIndex, tx, ty, thDeg,
                x, y, Math.toDegrees(h), pa, ps, pw, lastVolt));
    }

    private void writeLogLine(String line) {
        if (log == null) return;
        try {
            log.write(line);
            log.write("\n");
            // Results, changes and rests go to disk right away, so a crash loses at most the
            // per-loop lines of the move in progress
            if (line.startsWith("#") || ++unflushedLines >= 200) {
                log.flush();
                unflushedLines = 0;
            }
        } catch (IOException e) {
            log = null;
        }
    }

    private int unflushedLines = 0;

    // =====================================================================================
    // Saved progress: /sdcard/FIRST/DriveTuner_progress.txt
    // =====================================================================================
    private static final String PROGRESS_FILE = "DriveTuner_progress.txt";
    private static final String TUNER_VERSION = "fastest-30in-v1";
    private boolean podsDone = false;
    private final boolean[] refinedDone = new boolean[3];
    private int benchmarkCount = 0;
    private String savedAt = "";
    private String lastSavedStep = "";
    private boolean progressLoaded = false;

    // Same order as PARAM_NAMES, then the two pod offsets
    private static final int V_POD_X = N_PARAMS, V_POD_Y = N_PARAMS + 1;

    private double[] currentStaticValues() {
        return new double[]{AXIAL_KP, AXIAL_MIN_POWER, AXIAL_MAX_POWER, STRAFE_KP, STRAFE_MIN_POWER, STRAFE_MAX_POWER,
                HEADING_KP, MIN_TURN_POWER, MAX_TURN_POWER, ZERO_POWER_BAND_FRACTION,
                AXIAL_KD, STRAFE_KD, HEADING_KD, X_POD_OFFSET_IN, Y_POD_OFFSET_IN};
    }

    private void setStaticValues(double[] v) {
        AXIAL_KP = v[0]; AXIAL_MIN_POWER = v[1]; AXIAL_MAX_POWER = v[2];
        STRAFE_KP = v[3]; STRAFE_MIN_POWER = v[4]; STRAFE_MAX_POWER = v[5];
        HEADING_KP = v[6]; MIN_TURN_POWER = v[7]; MAX_TURN_POWER = v[8];
        ZERO_POWER_BAND_FRACTION = v[9];
        AXIAL_KD = v[10]; STRAFE_KD = v[11]; HEADING_KD = v[12];
        X_POD_OFFSET_IN = v[V_POD_X]; Y_POD_OFFSET_IN = v[V_POD_Y];
    }

    private void clearProgressState() {
        podsDone = false;
        benchmarkCount = 0;
        for (int i = 0; i < 3; i++) {
            refinedDone[i] = false;
            calcKp[i] = Double.NaN;
            measuredKs[i] = Double.NaN;
            measuredKv[i] = Double.NaN;
        }
        savedAt = "";
        lastSavedStep = "";
        progressLoaded = false;
    }

    /** Writes every value and what is done, so a crash or restart can continue from here. */
    private void saveProgress(String step) {
        java.util.Properties pr = new java.util.Properties();
        for (int k = 0; k < N_PARAMS; k++) pr.setProperty(PARAM_NAMES[k], Double.toString(p[k]));
        pr.setProperty("X_POD_OFFSET_IN", Double.toString(X_POD_OFFSET_IN));
        pr.setProperty("Y_POD_OFFSET_IN", Double.toString(Y_POD_OFFSET_IN));
        pr.setProperty("pods_done", Boolean.toString(podsDone));
        pr.setProperty("benchmarks", Integer.toString(benchmarkCount));
        for (int i = 0; i < 3; i++) {
            pr.setProperty("calc_kp_" + i, Double.toString(calcKp[i]));
            pr.setProperty("start_power_" + i, Double.toString(measuredKs[i]));
            pr.setProperty("speed_per_power_" + i, Double.toString(measuredKv[i]));
            pr.setProperty("refined_" + i, Boolean.toString(refinedDone[i]));
        }
        pr.setProperty("tuner_version", TUNER_VERSION);
        pr.setProperty("last_step", step);
        pr.setProperty("saved_at", new SimpleDateFormat("MM-dd HH:mm:ss", Locale.US).format(new Date()));
        File file = new File(AppUtil.FIRST_FOLDER, PROGRESS_FILE);
        try (FileWriter w = new FileWriter(file)) {
            pr.store(w, "DriveWaypointTunerV3 progress");
            lastSavedStep = step;
            writeLogLine("# progress saved: " + step);
        } catch (IOException e) {
            RobotLog.ee("DriveTuner", "progress save failed: " + e.getMessage());
        }
    }

    /** Loads saved progress into the dashboard values and the saved measurements. */
    private void loadProgress() {
        File file = new File(AppUtil.FIRST_FOLDER, PROGRESS_FILE);
        if (!file.exists()) {
            progressLoaded = false;
            return;
        }
        java.util.Properties pr = new java.util.Properties();
        try (java.io.FileReader r = new java.io.FileReader(file)) {
            pr.load(r);
        } catch (IOException e) {
            progressLoaded = false;
            return;
        }
        double[] v = currentStaticValues();
        // Drive values from the older refine logic are ignored (start from the Match4 values in the
        // code instead); its measurements and pod offsets are still good
        boolean sameTuner = TUNER_VERSION.equals(pr.getProperty("tuner_version", ""));
        if (sameTuner) {
            for (int k = 0; k < N_PARAMS; k++) v[k] = readDouble(pr, PARAM_NAMES[k], v[k]);
        }
        v[V_POD_X] = readDouble(pr, "X_POD_OFFSET_IN", v[V_POD_X]);
        v[V_POD_Y] = readDouble(pr, "Y_POD_OFFSET_IN", v[V_POD_Y]);
        setStaticValues(v);
        podsDone = Boolean.parseBoolean(pr.getProperty("pods_done", "false"));
        benchmarkCount = sameTuner ? (int) readDouble(pr, "benchmarks", 0) : 0;
        for (int i = 0; i < 3; i++) {
            calcKp[i] = readDouble(pr, "calc_kp_" + i, Double.NaN);
            measuredKs[i] = readDouble(pr, "start_power_" + i, Double.NaN);
            measuredKv[i] = readDouble(pr, "speed_per_power_" + i, Double.NaN);
            refinedDone[i] = sameTuner && Boolean.parseBoolean(pr.getProperty("refined_" + i, "false"));
        }
        savedAt = pr.getProperty("saved_at", "");
        lastSavedStep = pr.getProperty("last_step", "");
        progressLoaded = true;
    }

    private static double readDouble(java.util.Properties pr, String key, double dflt) {
        try {
            return Double.parseDouble(pr.getProperty(key, ""));
        } catch (NumberFormatException e) {
            return dflt;
        }
    }

    /** One line for INIT: what is done and what to run next. */
    private String progressStatus() {
        if (!progressLoaded) return "none saved yet - fresh start";
        StringBuilder sb = new StringBuilder();
        sb.append("saved ").append(savedAt).append(" after '").append(lastSavedStep).append("'. ");
        sb.append("pods ").append(podsDone ? "done" : "-");
        sb.append(", benchmarks ").append(benchmarkCount);
        for (int i = 0; i < 3; i++) {
            sb.append(", ").append(AXIS_NAMES[i]).append(" ")
                    .append(refinedDone[i] ? "done" : (!Double.isNaN(calcKp[i]) ? "measured" : "-"));
        }
        String next;
        if (!podsDone) next = "MODE 0";
        else if (benchmarkCount == 0) next = "MODE 2";
        else if (!refinedDone[0]) next = "MODE 1 group 1";
        else if (!refinedDone[1]) next = "MODE 1 group 2";
        else if (!refinedDone[2]) next = "MODE 1 group 3";
        else next = "MODE 2 (compare)";
        sb.append(". Next: ").append(next);
        return sb.toString();
    }

    private void closeLog() {
        if (log == null) return;
        try {
            log.close();
        } catch (IOException ignored) {
        }
        log = null;
    }

    private void writeResultFile() {
        File file = new File(AppUtil.FIRST_FOLDER, "DriveTuner_" + stamp + "_best.txt");
        try (BufferedWriter w = new BufferedWriter(new FileWriter(file))) {
            w.write(report.toString());
        } catch (IOException e) {
            RobotLog.ee("DriveTuner", "result file failed: " + e.getMessage());
        }
    }
}
