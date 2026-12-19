package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/*
 * TeleopAimTuner - tunes and checks the turning of Match4TeleopPI: B aim, heading hold and right stick
 * turns. No camera: only the Pinpoint heading. Same heading controller and 40 ms loop as Match4TeleopPI.
 *
 * Press A ONCE. It runs every step by itself; the only thing you do is twist the robot when told.
 * The top line of the screen always says what is happening or what to do next. The steps are:
 *   1-3  B aim test, three times (10, 30, 90, 135 deg, left and back right)
 *   4    Right stick test, simulated stick (half way and all the way: left, up, right, up)
 *   5    Heading hold test: YOU twist the robot left, right, left, right and let go each time
 *   6    Auto tune (about 5 minutes)
 *   7    Right stick test again with the new values
 *   8    Heading hold test again: YOU twist the robot   (7 and 8 are skipped if no value changed)
 *   9    Results: before and now, and which values to copy into Match4TeleopPI
 * A 3 second HANDS OFF countdown comes before the robot moves by itself after A or after a twist test.
 *
 * Set the robot on field tiles with about 2 ft clear all around.
 *
 * Gamepad 1:
 *   A                run from the step on the screen to the end
 *   B                STOP (motors off). A then starts again from the step that was stopped
 *   Bumpers          previous / next step            X                back to the Match4TeleopPI values
 *   Dpad left/right  pick a value                    Dpad up/down     change it
 *
 * Time: until the controller is settled AND turning slower than 20 deg/s (slow enough for a Limelight
 *   reading), and it then stays that way. It starts at the start of the turn; for a twist, when the robot
 *   starts coming back.
 * Aim score (lower is better): average time + 0.05 s per degree of average final error.
 * The auto tune only uses the B aim score. KP and KD also change the heading hold and the stick turns,
 * which is why those are tested again afterwards.
 *
 * Pinpoint dropouts: if a Pinpoint read fails, the motors stop until the next good one, and that turn is
 * left out of the results (dropout = 1 in the log). Lost for more than 1 s = the test stops.
 *
 * Logs in /sdcard/FIRST: TeleopAimTuner_<date>_turns.csv (one line per turn) and _loops.csv (every loop).
 */
@TeleOp(name = "TeleopAimTuner", group = "Tuning")
public class TeleopAimTuner extends LinearOpMode {

    // ---------------- Values being tuned (start = Match4TeleopPI) ----------------
    private static final int KP = 0, KD = 1, MAX = 2, KI = 3, MIN = 4, MAX_TURN = 5;
    private static final String[] NAMES = {"HEADING_KP", "HEADING_KD", "B_AIM_MAX_TURN_POWER", "HEADING_KI", "MIN_TURN_POWER",
            "MAX_TURN_POWER"}; // MAX_TURN_POWER: heading hold and right stick only
    private static final double[] TELEOP_VALUES = {1.0, 0.12, 0.90, 13.0, 0.15, 0.40};
    private static final double[] STEP =  {0.10, 0.010, 0.05,  1.0, 0.01, 0.05}; // dpad step
    private static final double[] LOW =   {0.40, 0.000, 0.40,  0.0, 0.05, 0.20};
    private static final double[] HIGH =  {2.50, 0.200, 1.00, 30.0, 0.25, 0.65};

    // ---------------- Auto tune ----------------
    private static final int[] AUTO_ORDER = {KD, KP, MAX};               // the others are only changed by hand
    private static final double[] AUTO_STEP = {0.30, 0.025, 0.10, 0, 0, 0}; // first pass; the second pass uses half
    private static final int AUTO_MAX_MOVES = 3;                         // most steps one way, per value and pass
    private static final double MIN_IMPROVEMENT = 0.03;                  // score must drop this much to count as better

    // ---------------- Test set ----------------
    private static final double[] TURNS_DEG = {10, 30, 90, 135};
    private static final double TURN_TIMEOUT_SEC = 3.0;        // not aimed by now = failed, counts as this many seconds
    private static final double HOLD_SEC = 0.5;                // must stay aimed this long
    private static final double AIMED_TURN_RATE_DEG = 20.0;    // Match4TeleopPI LIMELIGHT_MAX_TURN_RATE_DEG_PER_SEC
    private static final double FINAL_ERROR_WEIGHT = 0.05;     // score seconds per degree

    // ---------------- Heading hold test ----------------
    private static final boolean[] TWIST_LEFT = {true, false, true, false};
    private static final double TWIST_MIN_DEG = 8.0;           // twist at least this far
    private static final double HOLD_WATCH_SEC = 1.0;          // after it comes back, watch this long for re-correcting

    // ---------------- Right stick test, simulated (heading: UP = 0, LEFT = 90, RIGHT = -90) ----------------
    private static final double[] STICK_PUSH = {0.5, 1.0};     // half way, all the way
    private static final String[] STICK_NAMES = {"LEFT", "UP", "RIGHT", "UP"};
    private static final double[] STICK_HEADING_DEG = {90, 0, -90, 0};

    // ---------------- Steps on the screen ----------------
    private static final int AIM = 0, HOLD = 1, STICK = 2, AUTO = 3, DONE = 4;
    private static final int[] GUIDE = {AIM, AIM, AIM, STICK, HOLD, AUTO, STICK, HOLD, DONE};
    private static final String[] TEST_NAMES = {"AIM", "HOLD", "STICK"};
    private static final String[][] ROW_NAMES = {
            {"B aim 10", "B aim 30", "B aim 90", "B aim 135"},
            {"Twist left", "Twist right"},
            {"Stick half", "Stick full"}};

    // ---------------- Fixed, same as Match4TeleopPI ----------------
    private static final double LOOP_MS = 40;
    private static final double B_AIM_KP_SCALE = 1.0 + (0.75 - 0.2) / 0.8 * (1.5 - 1.0); // 1.34 while B is held
    private static final double MAX_TURN_AGGRESSION = 1.5;
    private static final double HEADING_I_MAX = 0.10;
    private static final double HEADING_I_ZONE_DEGREES = 4.0;
    private static final double HEADING_SETTLE_DEGREES = 1.0;
    private static final double HEADING_TOLERANCE_DEGREES = 2.0;
    private static final double HEADING_MAX_DT_SEC = 0.1;
    private static final double X_POD_OFFSET_INCHES = -3.123;
    private static final double Y_POD_OFFSET_INCHES = -6.429;

    private DcMotor frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive;
    private GoBildaPinpointDriver pinpoint;
    private VoltageSensor battery;
    private final ElapsedTime runtime = new ElapsedTime();

    private final double[] values = TELEOP_VALUES.clone();
    private int selected = 0;
    private int setNumber = 0;
    private boolean stopped = false;      // B was pressed during a test
    private String message = "";
    private int step = 0;                 // index in GUIDE
    private final List<Result> results = new ArrayList<>(); // oldest first

    // Heading controller state (same meaning as in Match4TeleopPI), and what it saw on the last loop
    private boolean headingSettled;
    private double headingI, lastHeadingErrorSign, lastHeadingTimeSec;
    private double robotHeading, headingError, turnRateRadPerSec; // radians, + = left
    private boolean aimed;                // settled and turning slowly
    private boolean rewoke;               // was settled, and started correcting again on this loop
    private boolean pinpointLost = false;    // the last Pinpoint read failed (see pinpointReadOk)
    private int pinpointDropouts = 0;        // dropouts since INIT (telemetry and log)
    private double pinpointLostSinceMs = 0;  // when the current dropout started
    private boolean stoppedByPinpoint = false;
    private BufferedWriter turnLog, loopLog;

    /** Result of one test (all its turns). A row is e.g. "B aim 90" or "Stick half". */
    private static class Result {
        final int test;
        final double[] values;
        final double[] timeSum, maxOvershoot;
        final int[] count;
        double finalErrorSum = 0;
        int failed = 0;      // turns not settled before the timeout
        int rewakes = 0;     // times it settled and then had to start correcting again

        Result(int test, double[] values) {
            this.test = test;
            this.values = values.clone();
            int rows = ROW_NAMES[test].length;
            timeSum = new double[rows];
            maxOvershoot = new double[rows];
            count = new int[rows];
        }

        void add(int row, Turn t) {
            if (t.dropout) return; // bad sensor data: not a fair result
            timeSum[row] += t.time;
            count[row]++;
            maxOvershoot[row] = Math.max(maxOvershoot[row], t.overshoot);
            finalErrorSum += Math.abs(t.finalError);
            rewakes += t.rewakes;
            if (t.failed) failed++;
        }

        double time(int row) { return count[row] == 0 ? 0 : timeSum[row] / count[row]; }

        double score() {
            double sum = 0;
            int n = 0;
            for (int c : count) if (c == 0) return 99; // a whole row was lost to dropouts: never the best
            for (int i = 0; i < count.length; i++) { sum += timeSum[i]; n += count[i]; }
            return n == 0 ? 0 : (sum + FINAL_ERROR_WEIGHT * finalErrorSum) / n;
        }
    }

    /** One measured turn. */
    private static class Turn {
        double size, time, overshoot, finalError; // degrees, seconds, degrees, degrees
        double stick = 0;                         // simulated stick push (stick test only)
        int rewakes = 0;
        boolean failed = false;
        boolean dropout = false;                  // the Pinpoint dropped out during this turn
    }

    @Override
    public void runOpMode() {
        frontRightDrive = hardwareMap.get(DcMotor.class, "rightFront");
        frontLeftDrive = hardwareMap.get(DcMotor.class, "leftFront");
        backRightDrive = hardwareMap.get(DcMotor.class, "rightRear");
        backLeftDrive = hardwareMap.get(DcMotor.class, "leftRear");
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);
        for (DcMotor m : new DcMotor[]{frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        battery = hardwareMap.voltageSensor.iterator().next();

        telemetry.addLine("Keep the robot still...");
        telemetry.update();
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(25.4 * X_POD_OFFSET_INCHES, 25.4 * Y_POD_OFFSET_INCHES, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.REVERSED);
        pinpoint.resetPosAndIMU();
        sleep(500);

        telemetry.addLine("TeleopAimTuner ready (no camera used)");
        telemetry.addLine("Clear 2 ft all around.");
        telemetry.addLine("NEXT: press PLAY, then A. Follow the top line");
        telemetry.update();
        waitForStart();
        if (!opModeIsActive()) return;

        openLogs();
        try {
            while (opModeIsActive()) {
                if (gamepad1.dpadRightWasPressed()) selected = (selected + 1) % values.length;
                if (gamepad1.dpadLeftWasPressed()) selected = (selected + values.length - 1) % values.length;
                if (gamepad1.dpadUpWasPressed()) values[selected] = limit(selected, values[selected] + STEP[selected]);
                if (gamepad1.dpadDownWasPressed()) values[selected] = limit(selected, values[selected] - STEP[selected]);
                if (gamepad1.xWasPressed()) {
                    System.arraycopy(TELEOP_VALUES, 0, values, 0, values.length);
                    message = "Back to the Match4TeleopPI values";
                }
                if (gamepad1.rightBumperWasPressed()) {
                    // Skipping the auto tune with unchanged values: nothing to test again, go to the results
                    boolean toResults = GUIDE[step] == AUTO && Arrays.equals(values, TELEOP_VALUES);
                    step = toResults ? GUIDE.length - 1 : Math.min(step + 1, GUIDE.length - 1);
                    message = "";
                }
                if (gamepad1.leftBumperWasPressed()) {
                    step = Math.max(step - 1, 0);
                    message = "";
                }
                if (gamepad1.aWasPressed()) {
                    runSteps();
                    clearPresses();
                }
                showMenu();
                sleep(20);
            }
        } finally {
            setTurnPower(0);
            closeLogs();
        }
    }

    // ---------------------------------------------------------------------------------------------
    // Guide: A runs from the step on the screen to the end. A stopped step stays, to do it again.
    // ---------------------------------------------------------------------------------------------
    private void runSteps() {
        stopped = false;
        stoppedByPinpoint = false;
        message = "";
        if (GUIDE[step] == DONE) step = 0; // start over
        boolean handsNear = true;          // just pressed A, or just twisted the robot
        while (GUIDE[step] != DONE && !stopped) {
            int now = GUIDE[step];
            if (now != HOLD && handsNear && !countdown()) break;
            String label = String.format(Locale.US, "Step %d of %d", step + 1, GUIDE.length);
            if (now == AIM) runAimTest(label + ": B aim test");
            else if (now == STICK) runStickTest(label + ": right stick test (simulated)");
            else if (now == HOLD) runHoldTest(label + ": heading hold test");
            else autoTune();
            if (stopped) break;
            handsNear = now == HOLD;
            // Auto tune kept the TeleOp values: nothing to test again, go to the results
            step = now == AUTO && Arrays.equals(values, TELEOP_VALUES) ? GUIDE.length - 1 : step + 1;
        }
        if (stoppedByPinpoint) message = "PINPOINT LOST - check its cable. " + message;
        if (stopped) message = "STOPPED. " + message;
    }

    private boolean countdown() {
        for (int i = 3; i > 0; i--) {
            show("HANDS OFF! Robot moves by itself in " + i, "", "");
            if (!rest(1.0)) return false;
        }
        return true;
    }

    private String nextInstruction() {
        switch (GUIDE[step]) {
            case AIM:   return "press A. Robot turns BY ITSELF. Only twist it when told";
            case STICK: return "press A. Stick test, robot turns BY ITSELF";
            case HOLD:  return "press A, then twist the robot by hand when told";
            case AUTO:  return "press A for AUTO TUNE (about 5 min, BY ITSELF), or right bumper to skip";
            default:    return doneInstruction();
        }
    }

    private String doneInstruction() {
        for (int test = AIM; test <= STICK; test++) {
            if (find(test, values) == null) {
                return "NOT FINISHED: " + TEST_NAMES[test] + " not tested with these values. Use the bumpers to go to it";
            }
        }
        if (Arrays.equals(values, TELEOP_VALUES)) return "FINISHED. Keep the Match4TeleopPI values, nothing to copy";
        for (int test = AIM; test <= STICK; test++) {
            if (find(test, TELEOP_VALUES) == null) {
                return "NOT FINISHED: " + TEST_NAMES[test] + " not tested with the TeleOp values, so nothing to compare";
            }
            if (isWorse(test)) return "FINISHED, but " + TEST_NAMES[test] + " got WORSE (see below). Do not copy yet";
        }
        return "FINISHED. Copy the values marked * into Match4TeleopPI";
    }

    // Newest result of this test with exactly these values, or null
    private Result find(int test, double[] v) {
        for (int i = results.size() - 1; i >= 0; i--) {
            Result r = results.get(i);
            if (r.test == test && Arrays.equals(r.values, v)) return r;
        }
        return null;
    }

    private boolean isRowWorse(Result before, Result now, int row) {
        return now.time(row) > before.time(row) + 0.15 || now.maxOvershoot[row] > before.maxOvershoot[row] + 1.0;
    }

    private boolean isWorse(int test) {
        Result before = find(test, TELEOP_VALUES), now = find(test, values);
        if (before == null || now == null) return false;
        if (now.failed > before.failed || now.rewakes > before.rewakes + 1) return true;
        for (int row = 0; row < ROW_NAMES[test].length; row++) if (isRowWorse(before, now, row)) return true;
        return false;
    }

    // ---------------------------------------------------------------------------------------------
    // Auto tune: move one value at a time, keep a move only if the whole test set got better
    // ---------------------------------------------------------------------------------------------
    private void autoTune() {
        double[] start = values.clone();
        Result best = runAimTest("Auto: starting values");
        if (best == null) return;

        for (int pass = 1; pass <= 2; pass++) {
            for (int v : AUTO_ORDER) {
                double step = AUTO_STEP[v] / pass;
                for (int direction = 1; direction >= -1; direction -= 2) {
                    boolean improved = false;
                    for (int move = 0; move < AUTO_MAX_MOVES; move++) {
                        double next = limit(v, best.values[v] + direction * step);
                        if (next == best.values[v]) break; // at the limit
                        System.arraycopy(best.values, 0, values, 0, values.length);
                        values[v] = next;
                        Result r = runAimTest(String.format(Locale.US, "Auto pass %d: %s %.4f", pass, NAMES[v], next));
                        if (r == null) {
                            System.arraycopy(best.values, 0, values, 0, values.length);
                            message = "Showing the best so far (not double checked)";
                            return;
                        }
                        if (!isBetter(r, best)) break;
                        best = r;
                        improved = true;
                    }
                    if (improved) break; // this way helped, no need to try the other way
                }
            }
        }

        // One set can be lucky and the battery drops during the run, so test start and best again
        double[] bestValues = best.values.clone();
        if (Arrays.equals(bestValues, start)) {
            System.arraycopy(start, 0, values, 0, values.length);
            message = "Auto tune done: the starting values were already the best";
            return;
        }
        System.arraycopy(start, 0, values, 0, values.length);
        Result startAgain = runAimTest("Auto check: starting values");
        System.arraycopy(bestValues, 0, values, 0, values.length);
        Result bestAgain = startAgain == null ? null : runAimTest("Auto check: best values");
        if (bestAgain == null) {
            message = "Showing the best so far (not double checked)";
        } else if (isBetter(bestAgain, startAgain)) {
            message = String.format(Locale.US, "Auto tune done: score %.2f -> %.2f", startAgain.score(), bestAgain.score());
        } else {
            System.arraycopy(start, 0, values, 0, values.length);
            message = String.format(Locale.US, "Auto tune done: no real gain (%.2f vs %.2f), kept the starting values",
                    startAgain.score(), bestAgain.score());
        }
    }

    private boolean isBetter(Result a, Result b) {
        if (a.failed != b.failed) return a.failed < b.failed;
        return a.score() < b.score() - MIN_IMPROVEMENT;
    }

    // ---------------------------------------------------------------------------------------------
    // B aim test: each angle out (left) and back (right). Returns null if stopped (all tests do).
    // ---------------------------------------------------------------------------------------------
    private Result runAimTest(String label) {
        setNumber++;
        Result result = new Result(AIM, values);
        double startHeading = readHeading();
        int turnCount = TURNS_DEG.length * 2;

        for (int i = 0; i < turnCount; i++) {
            boolean out = i % 2 == 0;
            show("HANDS OFF - robot turns by itself", label, String.format(Locale.US, "Turn %d of %d: %.0f deg %s",
                    i + 1, turnCount, TURNS_DEG[i / 2], out ? "left" : "right"));
            Turn t = runTurn(AIM, i + 1, startHeading + (out ? Math.toRadians(TURNS_DEG[i / 2]) : 0),
                    B_AIM_KP_SCALE, values[MAX]);
            if (t == null || !rest(0.3)) return null;
            result.add(i / 2, t);
            logTurn(AIM, i + 1, t);
        }
        return finish(result);
    }

    // One turn by itself
    private Turn runTurn(int test, int turnNumber, double targetHeading, double kpScale, double maxPower) {
        resetController();
        Turn turn = new Turn();
        double startSign = 0, aimedSince = -1, startSec = runtime.seconds();
        while (true) {
            double loopStart = runtime.milliseconds();
            if (checkStop()) return null;
            double yaw = turnToward(targetHeading, kpScale, maxPower);
            if (pinpointLost) { // motors are off: wait for the next good read
                turn.dropout = true;
                waitForLoop(loopStart);
                continue;
            }
            double t = runtime.seconds() - startSec;
            double errorDeg = Math.toDegrees(headingError);
            if (startSign == 0) {
                startSign = Math.signum(headingError);
                turn.size = errorDeg;
            }
            turn.overshoot = Math.max(turn.overshoot, -startSign * errorDeg);
            if (rewoke) turn.rewakes++;
            if (!aimed) aimedSince = -1;
            else if (aimedSince < 0) aimedSince = t;
            logLoop(test, turnNumber, t, targetHeading, yaw);
            if (isFinished(turn, t, aimedSince, 0, HOLD_SEC)) return turn;
            waitForLoop(loopStart);
        }
    }

    // Fills in the turn and stops the motors when it stayed aimed long enough, or took too long.
    // After the timeout, a turn that is already aimed still gets to finish its hold time.
    private boolean isFinished(Turn turn, double t, double aimedSince, double startTime, double holdSec) {
        boolean done = aimedSince >= 0 && t - aimedSince >= holdSec;
        turn.failed = !done && aimedSince < 0 && t - startTime >= TURN_TIMEOUT_SEC;
        if (!done && !turn.failed) return false;
        turn.time = turn.failed ? TURN_TIMEOUT_SEC : Math.min(aimedSince - startTime, TURN_TIMEOUT_SEC);
        turn.finalError = Math.toDegrees(headingError);
        setTurnPower(0);
        return true;
    }

    // ---------------------------------------------------------------------------------------------
    // Heading hold test: the robot holds its heading, you twist it and let go
    // ---------------------------------------------------------------------------------------------
    private Result runHoldTest(String label) {
        setNumber++;
        Result result = new Result(HOLD, values);
        double holdHeading = readHeading();
        for (int i = 0; i < TWIST_LEFT.length; i++) {
            Turn t = runTwist(label, i + 1, holdHeading, TWIST_LEFT[i]);
            if (t == null) return null;
            result.add(TWIST_LEFT[i] ? 0 : 1, t);
            logTurn(HOLD, i + 1, t);
        }
        return finish(result);
    }

    private Turn runTwist(String label, int number, double holdHeading, boolean left) {
        String side = left ? "LEFT" : "RIGHT";
        resetController();
        Turn turn = new Turn();
        double peak = 0, peakTime = 0, aimedSince = -1, startSec = runtime.seconds();
        while (true) {
            double loopStart = runtime.milliseconds();
            if (checkStop()) return null;
            double yaw = turnToward(holdHeading, 1.0, values[MAX_TURN]);
            if (pinpointLost) { // motors are off: wait for the next good read
                turn.dropout = true;
                waitForLoop(loopStart);
                continue;
            }
            double t = runtime.seconds() - startSec;
            double twist = -Math.toDegrees(headingError) * (left ? 1 : -1); // how far it is twisted the asked way

            if (twist > peak) {           // still being twisted: start measuring over
                peak = twist;
                turn.overshoot = 0;
                turn.rewakes = 0;
                aimedSince = -1;
            }
            if (twist > peak - 1.0) peakTime = t; // time starts when it begins to come back
            boolean counts = peak >= TWIST_MIN_DEG;
            logLoop(HOLD, number, t, holdHeading, yaw);

            if (counts) {
                turn.size = peak;
                turn.overshoot = Math.max(turn.overshoot, -twist);
                if (rewoke) turn.rewakes++;
                if (!aimed) aimedSince = -1;
                else if (aimedSince < 0) aimedSince = t;
                if (isFinished(turn, t, aimedSince, peakTime, HOLD_WATCH_SEC)) return turn;
            } else if (aimed) {
                peak = 0;                 // too small a twist, or not twisted yet
            }

            show(counts ? "LET GO, hands off" : "TWIST the robot " + side + " about 15 deg (it pushes back)",
                    String.format(Locale.US, "%s, twist %d of %d", label, number, TWIST_LEFT.length),
                    String.format(Locale.US, "Twisted %.0f deg %s.  Keep fingers away from the wheels", Math.max(0, twist), side));
            waitForLoop(loopStart);
        }
    }

    // ---------------------------------------------------------------------------------------------
    // Right stick test: the robot turns by itself as if the stick were pushed that way and held.
    // Stick UP is the way the robot faced when the test started.
    // ---------------------------------------------------------------------------------------------
    private Result runStickTest(String label) {
        setNumber++;
        Result result = new Result(STICK, values);
        double upHeading = readHeading();
        int number = 0;
        for (int p = 0; p < STICK_PUSH.length; p++) {
            // Same as Match4TeleopPI: pushing the stick further raises Kp and the power limit
            double aggression = 1.0 + (STICK_PUSH[p] - 0.2) / 0.8 * (MAX_TURN_AGGRESSION - 1.0);
            for (int i = 0; i < STICK_NAMES.length; i++) {
                number++;
                show("HANDS OFF - robot turns by itself", label, String.format(Locale.US, "Turn %d of %d: stick %.0f%% %s",
                        number, STICK_PUSH.length * STICK_NAMES.length, STICK_PUSH[p] * 100, STICK_NAMES[i]));
                Turn t = runTurn(STICK, number, upHeading + Math.toRadians(STICK_HEADING_DEG[i]),
                        aggression, values[MAX_TURN] * aggression);
                if (t == null || !rest(0.3)) return null;
                t.stick = STICK_PUSH[p];
                result.add(p, t);
                logTurn(STICK, number, t);
            }
        }
        return finish(result);
    }

    // ---------------------------------------------------------------------------------------------
    // Heading controller: a copy of Match4TeleopPI driveFieldOriented(), without the driving
    // ---------------------------------------------------------------------------------------------
    private void resetController() {
        headingSettled = false;
        headingI = 0;
        lastHeadingErrorSign = 0;
        lastHeadingTimeSec = -1;
    }

    // Reads the Pinpoint, sends the turn power and returns it
    private double turnToward(double targetHeading, double kpScale, double maxPower) {
        pinpoint.update();
        if (!pinpointReadOk()) {
            setTurnPower(0);
            return 0;
        }
        robotHeading = pinpoint.getHeading(AngleUnit.RADIANS);
        turnRateRadPerSec = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
        headingError = AngleUnit.normalizeRadians(targetHeading - robotHeading);

        double nowSec = runtime.seconds();
        double dt = (lastHeadingTimeSec < 0) ? 0 : Math.max(0, Math.min(nowSec - lastHeadingTimeSec, HEADING_MAX_DT_SEC));
        lastHeadingTimeSec = nowSec;

        double absErrorDeg = Math.abs(Math.toDegrees(headingError));
        double errorSign = Math.signum(headingError);
        boolean wasSettled = headingSettled;

        // Hysteresis, and crossed = settled
        boolean crossedTarget = lastHeadingErrorSign != 0 && errorSign != 0 && errorSign != lastHeadingErrorSign;
        if (absErrorDeg < HEADING_SETTLE_DEGREES) {
            headingSettled = true;
        } else if (absErrorDeg > HEADING_TOLERANCE_DEGREES) {
            headingSettled = false;
        } else if (!headingSettled && crossedTarget) {
            headingSettled = true;
        }
        if (headingSettled || errorSign != lastHeadingErrorSign) headingI = 0;
        lastHeadingErrorSign = errorSign;

        double yaw;
        if (headingSettled) {
            yaw = 0; // exactly 0 so the BRAKE mode holds the robot
        } else {
            if (absErrorDeg < HEADING_I_ZONE_DEGREES) {
                headingI += values[KI] * headingError * dt;
                headingI = Math.max(-HEADING_I_MAX, Math.min(HEADING_I_MAX, headingI));
            }
            yaw = errorSign * values[MIN] + values[KP] * kpScale * headingError + headingI
                    - values[KD] * turnRateRadPerSec;
            yaw = Math.max(-maxPower, Math.min(maxPower, yaw));
        }
        setTurnPower(yaw);

        rewoke = wasSettled && !headingSettled;
        aimed = headingSettled && Math.abs(Math.toDegrees(turnRateRadPerSec)) < AIMED_TURN_RATE_DEG;
        return yaw;
    }

    /**
     * Call right after pinpoint.update(). False = that read failed (I2C dropout, about 0.1-0.2 s at a time):
     * the Pinpoint's X, Y, heading and speeds then all read 0 and must not be used.
     * A good read always has the Pinpoint's own loop time in it (500-1100 us); a failed read has 0.
     * This still works when the robot really is at 0, 0, 0.
     */
    private boolean pinpointReadOk() {
        boolean ok = pinpoint.getLoopTime() > 0;
        double nowMs = runtime.milliseconds();
        if (!ok && !pinpointLost) {
            pinpointDropouts++;
            pinpointLostSinceMs = nowMs;
        }
        pinpointLost = !ok;
        if (!ok && nowMs - pinpointLostSinceMs > 1000) { // not coming back: checkStop() ends the test
            stopped = true;
            stoppedByPinpoint = true;
        }
        return ok;
    }

    // Heading at the start of a test. Waits for a good read; if none comes, the test is stopped.
    private double readHeading() {
        pinpoint.update();
        while (!pinpointReadOk() && !checkStop()) {
            sleep(20);
            pinpoint.update();
        }
        return pinpoint.getHeading(AngleUnit.RADIANS);
    }

    private void waitForLoop(double loopStart) {
        double remaining = loopStart + LOOP_MS - runtime.milliseconds();
        if (remaining > 1) sleep((long) remaining);
    }

    // Motors are already off. Returns false if stopped.
    private boolean rest(double seconds) {
        double end = runtime.seconds() + seconds;
        while (runtime.seconds() < end) {
            if (checkStop()) return false;
            sleep(10);
        }
        return true;
    }

    private Result finish(Result result) {
        results.add(result);
        flushLogs();
        return result;
    }

    private boolean checkStop() {
        if (gamepad1.b || !opModeIsActive()) stopped = true;
        if (stopped) setTurnPower(0);
        return stopped;
    }

    private void setTurnPower(double yaw) { // + = turn left
        frontLeftDrive.setPower(-yaw);
        backLeftDrive.setPower(-yaw);
        frontRightDrive.setPower(yaw);
        backRightDrive.setPower(yaw);
    }

    private double limit(int v, double x) {
        x = Math.round(x * 10000.0) / 10000.0; // no 0.30000000000000004
        return Math.max(LOW[v], Math.min(HIGH[v], x));
    }

    // Forget buttons pressed while a test was running, so they don't start another one
    private void clearPresses() {
        gamepad1.aWasPressed();
        gamepad1.leftBumperWasPressed();
        gamepad1.rightBumperWasPressed();
        gamepad1.xWasPressed();
        gamepad1.dpadUpWasPressed();
        gamepad1.dpadDownWasPressed();
        gamepad1.dpadLeftWasPressed();
        gamepad1.dpadRightWasPressed();
    }

    // ---------------------------------------------------------------------------------------------
    // Telemetry
    // ---------------------------------------------------------------------------------------------
    // Screen while a test runs
    private void show(String now, String title, String detail) {
        telemetry.addLine(">>> NOW: " + now);
        telemetry.addLine("");
        if (!title.isEmpty()) telemetry.addLine(title);
        if (!detail.isEmpty()) telemetry.addLine(detail);
        telemetry.addLine("B = STOP");
        telemetry.update();
    }

    // Screen between tests
    private void showMenu() {
        telemetry.addLine(">>> NEXT: " + nextInstruction());
        if (!message.isEmpty()) telemetry.addLine(message);
        telemetry.addLine(String.format(Locale.US, "Step %d of %d   (bumpers = other step, X = TeleOp values)", step + 1, GUIDE.length));
        telemetry.addLine("");

        boolean changed = !Arrays.equals(values, TELEOP_VALUES);
        telemetry.addLine(changed ? "RESULTS: TeleOp values -> values below" : "RESULTS with the TeleOp values");
        for (int test = AIM; test <= STICK; test++) showResult(test, changed);
        telemetry.addLine("");

        telemetry.addData("Pinpoint dropouts", pinpointDropouts);
        telemetry.addLine("VALUES (dpad changes them, * = not the TeleOp value)");
        for (int i = 0; i < values.length; i++) {
            telemetry.addLine(String.format(Locale.US, "%s %s = %.4f%s", i == selected ? ">" : "  ", NAMES[i], values[i],
                    values[i] == TELEOP_VALUES[i] ? "" : String.format(Locale.US, " *  (was %.4f)", TELEOP_VALUES[i])));
        }
        telemetry.update();
    }

    private void showResult(int test, boolean changed) {
        Result before = find(test, TELEOP_VALUES);
        Result now = changed ? find(test, values) : null;
        if (before == null && now == null) return;
        for (int row = 0; row < ROW_NAMES[test].length; row++) {
            String line = ROW_NAMES[test][row] + ":  " + (before == null ? "not tested" : rowText(before, row));
            if (changed) line += "  ->  " + (now == null ? "not tested" : rowText(now, row));
            if (before != null && now != null && isRowWorse(before, now, row)) line += "  WORSE";
            telemetry.addLine(line);
        }
        String problems = problemText(before, "TeleOp values") + problemText(now, "new values");
        if (!problems.isEmpty()) telemetry.addLine("  " + problems);
        if (test == AIM) telemetry.addLine("  Aim scores with these values: " + aimScores());
    }

    private String rowText(Result r, int row) {
        if (r.count[row] == 0) return "no data (Pinpoint dropout)";
        return String.format(Locale.US, "%.2f s, over %.1f deg", r.time(row), r.maxOvershoot[row]);
    }

    private String problemText(Result r, String name) {
        if (r == null || (r.failed == 0 && r.rewakes == 0)) return "";
        return String.format(Locale.US, "%s: %d never settled, %d re-corrected.  ", name, r.failed, r.rewakes);
    }

    // All aim scores with the values on the screen, to see how much they vary from run to run
    private String aimScores() {
        StringBuilder sb = new StringBuilder();
        for (Result r : results) {
            if (r.test == AIM && Arrays.equals(r.values, values)) sb.append(String.format(Locale.US, "%.2f  ", r.score()));
        }
        return sb.length() == 0 ? "none yet" : sb.toString();
    }

    // ---------------------------------------------------------------------------------------------
    // Logs (the tuner still works if they can't be written)
    // ---------------------------------------------------------------------------------------------
    private void openLogs() {
        String base = "/sdcard/FIRST/TeleopAimTuner_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        try {
            turnLog = new BufferedWriter(new FileWriter(new File(base + "_turns.csv")));
            loopLog = new BufferedWriter(new FileWriter(new File(base + "_loops.csv")));
            turnLog.write("test,set,turn,turnDeg,seconds,overshootDeg,finalErrorDeg,rewakes,failed,dropout,stick,kp,kd,bMax,ki,min,maxTurn,volts\n");
            loopLog.write("test,set,turn,t,targetDeg,headingDeg,errorDeg,rateDegPerSec,power,I,settled\n");
        } catch (IOException e) {
            message = "Log files could not be opened: " + e.getMessage();
            closeLogs();
        }
    }

    private void logTurn(int test, int number, Turn t) {
        if (turnLog == null) return;
        try {
            turnLog.write(String.format(Locale.US, "%s,%d,%d,%.1f,%.3f,%.2f,%.2f,%d,%d,%d,%.2f,%.4f,%.4f,%.3f,%.2f,%.3f,%.3f,%.2f\n",
                    TEST_NAMES[test], setNumber, number, t.size, t.time, t.overshoot, t.finalError, t.rewakes, t.failed ? 1 : 0, t.dropout ? 1 : 0, t.stick,
                    values[KP], values[KD], values[MAX], values[KI], values[MIN], values[MAX_TURN], battery.getVoltage()));
        } catch (IOException ignored) { }
    }

    private void logLoop(int test, int number, double t, double target, double power) {
        if (loopLog == null) return;
        try {
            loopLog.write(String.format(Locale.US, "%s,%d,%d,%.3f,%.2f,%.2f,%.2f,%.1f,%.3f,%.3f,%d\n",
                    TEST_NAMES[test], setNumber, number, t, Math.toDegrees(target), Math.toDegrees(robotHeading),
                    Math.toDegrees(headingError), Math.toDegrees(turnRateRadPerSec), power, headingI, headingSettled ? 1 : 0));
        } catch (IOException ignored) { }
    }

    private void flushLogs() {
        try {
            if (turnLog != null) turnLog.flush();
            if (loopLog != null) loopLog.flush();
        } catch (IOException ignored) { }
    }

    private void closeLogs() {
        try { if (turnLog != null) turnLog.close(); } catch (IOException ignored) { }
        try { if (loopLog != null) loopLog.close(); } catch (IOException ignored) { }
        turnLog = null;
        loopLog = null;
    }
}
