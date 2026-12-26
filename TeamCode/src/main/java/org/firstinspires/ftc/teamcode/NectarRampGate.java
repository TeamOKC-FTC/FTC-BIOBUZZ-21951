package org.firstinspires.ftc.teamcode;


import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.broadcom.BroadcomColorSensor;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.ArrayList;
import java.util.LinkedList;
import java.util.Locale;

/*
 * NectarRampGate
 * --------------------------------------------------------------------------------
 * Keeps pollen that gets past the ball-size sorter out of the nectar hopper.
 * Not an OpMode: a TeleOp creates one and calls update() once per loop.
 *
 *   wallColorSensor         at the top of the intake wall
 *   (15 deg, 6" ramp)
 *   nectarHopperGateServo   gate at the end of the ramp, normally CLOSED
 *   gateColorSensor         0.8" past the closed gate
 *
 * How it works:
 * Opening and closing work the same way: a TRIGGER (a ball event at a sensor) starts a timer,
 * and the gate moves a DELAY later.
 *   open:  OPEN_TRIGGER  at the wall sensor  + OPEN_DELAY_MS  ("Y")
 *   close: CLOSE_TRIGGER at the gate sensor  + CLOSE_DELAY_MS ("X")
 * Tested 12-10: both delays ~0 work. The ball's roll down the ramp and the servo swing time
 * (~0.1-0.2 s) already give the needed delay.
 *
 * How it works:
 *   1. WALL SENSOR: each nectar needs NECTAR_MIN_VOTES blue/red readings. OPEN_TRIGGER picks the
 *      moment it is queued:
 *        1 = CONFIRMED: as soon as NECTAR_MIN_VOTES is reached (ball still at the top of the ramp).
 *        0 = BACK EDGE: when its back edge leaves the wall sensor (~350 ms later; a stall at the
 *            top of the wall does not shorten the delay).
 *      Two touching nectar are split by the dip in distance between them (see SPLIT_*): the ball
 *      reads close, then far for SPLIT_FAR_READINGS readings, then close again, at least
 *      SPLIT_MIN_MS after the first closest point. Each part needs its own NECTAR_MIN_VOTES.
 *      RED NECTAR BY ELIMINATION (wall sensor only): red nectar reads gray at the wall sensor (dim red
 *      on the cyan wall background, tested 12-25: hue 60-170, sat 0.1-0.3, never a vote). So a ball
 *      present for RED_MIN_READINGS readings with NO pollen and NO blue votes counts as red nectar.
 *      Any pollen vote vetoes it (every pollen tested voted POLLEN from its first reading).
 *   2. OPEN_DELAY_MS ("Y") after the open trigger, the gate opens. A long delay (~1000 ms from the
 *      back edge) lets a pollen ahead of the nectar fall through the ramp center first (pollen < 1 s);
 *      with a short delay, check that POLLEN LEAKS stays 0.
 *   3. GATE SENSOR (0.8" past the gate): CLOSE_TRIGGER picks the ball event that starts the close:
 *        0 = FRONT EDGE: the ball first comes into view.
 *        1 = CENTER: distance risen CENTER_RISE_MM above its closest reading on
 *            CENTER_CONFIRM_READINGS readings in a row.
 *        2 = BACK EDGE: BACK_EDGE_EMPTY_READINGS empty readings in a row (~0.8" late).
 *      CLOSE_DELAY_MS ("X") later, the gate closes. Any ball triggers the close (no waiting for
 *      color). If the back edge is seen before a center was found, that counts as the center.
 *   4. The gate ALWAYS closes behind each nectar and stays closed at least MIN_CLOSED_MS, even when
 *      the next nectar is already due (that one goes through a little late). A pollen following a
 *      nectar hits the closed gate and falls out through the ramp center.
 *   5. Nothing reaches the gate sensor within OPEN_TIMEOUT_MS: the gate closes anyway.
 *   A pollen seen at gateColorSensor got into the hopper: "POLLEN LEAKS" in telemetry.
 *
 * Wiffle holes: a hole in front of a sensor reads farther away (less light comes back).
 *   - Color votes: a hole reading just does not vote; HOLD_MS keeps one ball from splitting in two.
 *   - Touching-nectar split: a hole is ~1 reading; the dip must last SPLIT_FAR_READINGS readings
 *     and the next ball can not be closer than SPLIT_MIN_MS (about a ball diameter).
 *   - Gate center: the rise must hold for CENTER_CONFIRM_READINGS readings (a hole jumps up and
 *     straight back down) and can not come sooner than CENTER_MIN_MS after the front edge.
 *   The numbers are set so a mistake costs time, not pollen: a missed split or a late open only
 *   makes a nectar wait at the closed gate (gamepad toggle clears it).
 *
 * Manual toggle (button given to update()): opens/closes the gate and clears the queue.
 * A manually opened gate stays open until toggled, or until the next nectar passes the gate.
 *
 * All numbers below can be changed live in FTC Dashboard (Config tab, NectarRampGate).
 * Tune with NectarRampGateTest. Sensor reads: ONE_READ = one I2C read per sensor (~3 ms each on the
 * Control Hub); the SDK calls take 3 reads per sensor (measured 12-10: 20 ms for both sensors).
 * --------------------------------------------------------------------------------
 */
@Config
public class NectarRampGate {

    // ---------------- Gate (FTC Dashboard Config tab) ----------------
    public static double GATE_CLOSED = 0.2;       // SET ME: servo position that blocks the ramp
    public static double GATE_OPEN = 0.0 ;         // SET ME: servo position that lets the nectar through
    public static double MIN_CLOSED_MS = 300;     // after closing, stay closed at least this long, even if the
                                                  // next nectar is already due (blocks a following pollen)
    public static double OPEN_TIMEOUT_MS = 1500;  // gate open this long with nothing at the gate sensor -> close

    // ---------------- Wall sensor: when to open ----------------
    public static int    OPEN_TRIGGER = 1;        // 0 = nectar BACK edge leaves the wall sensor,
                                                  // 1 = nectar CONFIRMED (NECTAR_MIN_VOTES reached, ~350 ms sooner)
    public static double OPEN_DELAY_MS = 1;       // "Y": open trigger -> open the gate. Tested 12-10: ~0 works.
                                                  // Long delays (~1000 from the back edge) let a pollen ahead drop out

    // ---------------- Gate sensor: when to close ----------------
    public static int    CLOSE_TRIGGER = 1;       // 0 = FRONT edge, 1 = CENTER, 2 = BACK edge. FRONT edge closed too
                                                  // fast with nectar (12-10); CENTER keeps the gate off the ball
    public static double CLOSE_DELAY_MS = 1;      // "X": close trigger -> close the gate (~0 with CENTER: the confirm
                                                  // readings already add ~80 ms)
    public static double CENTER_RISE_MM = 6;      // center = distance this much above the closest reading...
    public static int    CENTER_CONFIRM_READINGS = 2; // ...on this many readings in a row (a hole comes back down)
    public static double CENTER_MIN_MS = 60;      // ...and not sooner than this after the front edge
    public static int    BACK_EDGE_EMPTY_READINGS = 2; // empty readings in a row = back edge has passed

    // ---------------- Wall sensor: splitting two touching nectar ----------------
    public static boolean SPLIT_TOUCHING = true;
    public static double SPLIT_CLOSE_MM = 35;     // a ball counts as "close" under this distance
    public static double SPLIT_FAR_MM = 45;       // the gap between two balls reads farther than this...
    public static int    SPLIT_FAR_READINGS = 2;  // ...on this many readings in a row (a hole is ~1 reading)
    public static double SPLIT_MIN_MS = 200;      // next ball close again at least this long after the previous
                                                  // ball's closest point (centers are a diameter apart, ~300 ms)

    // ---------------- Detection (same numbers for both sensors) ----------------
    public static double COLOR_GAIN = 10;
    public static boolean ONE_READ = true;        // true: one I2C read per sensor per loop (~3 ms). false: the SDK's
                                                  // getNormalizedColors() + getDistance() (3 reads, ~10 ms). Same numbers.
    public static double PRESENT_MM = 50;         // ball in view when distance is less than this
    public static double PRESENT_DIST_DROP = 8;   // ...and at least this much closer than the empty background
    public static double PRESENT_RISE = 0.04;     // ...or when intensity is this much above the empty background
    public static double BG_TIME_MS = 500;        // how fast the empty background is learned
    public static double STUCK_MS = 1500;         // in view longer than this = parked: make it the background
    public static double HOLD_MS = 90;            // nothing in view this long = ball has left
    public static double MIN_SAT = 0.35;          // a reading needs this much color to vote
    public static double POLLEN_HUE_MIN = 75;
    public static double POLLEN_HUE_MAX = 150;
    public static double BLUE_HUE_MIN = 190;      // empty air reads hue 150-180
    public static double BLUE_HUE_MAX = 260;
    public static double RED_HUE_MIN = 330;       // red wraps through 0: 330..360 and 0..30
    public static double RED_HUE_MAX = 30;
    public static int    NECTAR_MIN_VOTES = 3;    // nectar needs this many blue/red readings (real nectar: 5-9)
    public static int    POLLEN_MIN_VOTES = 2;    // (gate sensor) pollen readings to report a leak
    public static boolean RED_BY_ELIMINATION = true; // wall sensor: present, no pollen + no blue votes = red nectar
    public static int    RED_MIN_READINGS = 3;    // ...after this many no-vote readings (red 12-25: 6-7 per pass)
    // ---------------------------------------------------------------------

    private static final int NONE = 0, POLLEN = 1, NECTAR = 2;
    private static final String[] TYPE_NAMES = {"-", "POLLEN", "NECTAR"};

    private static final int FRONT_EDGE = 0, CENTER = 1, BACK_EDGE = 2;
    private static final String[] TRIGGER_NAMES = {"front edge", "center", "back edge"};

    private static final int CLOSED = 0, OPEN = 1, CLOSING = 2, MANUAL_OPEN = 3;
    private static final String[] STATE_NAMES = {"CLOSED", "OPEN", "CLOSING", "MANUAL OPEN"};

    private final Servo gate;
    private final BallSensor wall;
    private final BallSensor gateSensor;

    private int state = CLOSED;
    private double openedMs = 0;
    private double closeAtMs = 0;
    private double closedMs = -1e9;               // when the gate last closed
    private final LinkedList<Double> nectarQueue = new LinkedList<>(); // wall back-edge times, oldest first
    private boolean lastButton = false;

    // Counts for telemetry
    private int wallBalls = 0;                    // every ball seen at the wall sensor (pollen and nectar)
    private int wallNectar = 0;
    private int wallSplits = 0;
    private int gateBalls = 0;
    private int gateNectar = 0;
    private int pollenLeaks = 0;
    private int timeouts = 0;
    private String lastEvent = "";
    private double lastEventMs = -1;

    public NectarRampGate(HardwareMap hardwareMap) {
        gate = hardwareMap.get(Servo.class, "nectarHopperGateServo");
        wall = new BallSensor(hardwareMap.get(RevColorSensorV3.class, "wallColorSensor"), true, true);
        gateSensor = new BallSensor(hardwareMap.get(RevColorSensorV3.class, "gateColorSensor"), false, false);
        gate.setPosition(GATE_CLOSED);
    }

    /** Call once per loop. nowMs = the OpMode's runtime in ms. toggleButton = manual gate toggle. */
    public void update(double nowMs, boolean toggleButton) {
        wall.update(nowMs);
        gateSensor.update(nowMs);

        // Wall sensor: each finished nectar is queued with the time its back edge left the sensor
        for (double backEdgeMs : wall.nectarDone) {
            wallNectar++;
            nectarQueue.add(backEdgeMs);
            event(nowMs, wall.lastWasRed ? "wall: RED NECTAR (no pollen/blue)" : "wall: NECTAR");
        }
        if (wall.ballEntered) wallBalls++;
        if (wall.splitNow) wallSplits++;

        // Gate sensor: report what came through
        if (gateSensor.ballEntered) gateBalls++;
        if (gateSensor.ballLeft) {
            if (gateSensor.leftNectar) gateNectar++;
            if (gateSensor.leftPollen) {
                pollenLeaks++;
                event(nowMs, "gate: POLLEN LEAK");
            }
        }

        // Manual toggle (one action per press)
        if (toggleButton && !lastButton) {
            nectarQueue.clear();
            if (state == CLOSED) {
                state = MANUAL_OPEN;
                event(nowMs, "manual open");
            } else {
                state = CLOSED;
                closedMs = nowMs;
                event(nowMs, "manual close");
            }
        }
        lastButton = toggleButton;

        // Gate state machine
        switch (state) {
            case CLOSED:
                // Open for the next nectar once its delay is up AND the gate has been closed long enough
                if (!nectarQueue.isEmpty() && nowMs >= nectarQueue.peekFirst() + OPEN_DELAY_MS
                        && nowMs - closedMs >= MIN_CLOSED_MS) {
                    state = OPEN;
                    openedMs = nowMs;
                    event(nowMs, "open");
                }
                break;
            case MANUAL_OPEN:
                // A nectar seen while manually open: go automatic, so it closes behind that nectar
                if (!nectarQueue.isEmpty()) {
                    state = OPEN;
                    openedMs = nowMs;
                }
                break;
            case OPEN:
                boolean trigger = CLOSE_TRIGGER == FRONT_EDGE ? gateSensor.ballEntered
                        : CLOSE_TRIGGER == BACK_EDGE ? gateSensor.backEdgePassed
                        : gateSensor.centerPassed;
                if (trigger) {
                    if (!nectarQueue.isEmpty()) nectarQueue.removeFirst();
                    state = CLOSING;
                    closeAtMs = nowMs + CLOSE_DELAY_MS;
                    event(nowMs, "gate sensor: " + triggerName());
                } else if (!gateSensor.inView && nowMs - openedMs >= OPEN_TIMEOUT_MS) {
                    if (!nectarQueue.isEmpty()) nectarQueue.removeFirst();
                    timeouts++;
                    state = CLOSED;
                    closedMs = nowMs;
                    event(nowMs, "TIMEOUT close");
                }
                break;
            case CLOSING:
                // Always close behind a nectar, even if the next one is already due
                if (nowMs >= closeAtMs) {
                    state = CLOSED;
                    closedMs = nowMs;
                    event(nowMs, "close");
                }
                break;
        }

        gate.setPosition(state == CLOSED ? GATE_CLOSED : GATE_OPEN);
    }

    /** Running total of balls seen at the wall sensor (two touching balls that were split count as 2). */
    public int getWallBallCount() {
        return wallBalls + wallSplits;
    }

    /** Running total of nectar confirmed at the wall sensor. */
    public int getWallNectarCount() {
        return wallNectar;
    }

    /** One short line for the driver. */
    public void addDriverTelemetry(Telemetry telemetry) {
        telemetry.addData("Nectar gate", "%s   waiting %d   POLLEN LEAKS %d", STATE_NAMES[state],
                nectarQueue.size(), pollenLeaks);
    }

    /** Full detail, for testing and tuning. */
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Nectar gate", "%s  waiting %d  last: %s  (closes %.0f ms after %s)", STATE_NAMES[state],
                nectarQueue.size(), lastEvent, CLOSE_DELAY_MS, triggerName());
        telemetry.addData("Nectar gate servo", "sent %.3f   (GATE_CLOSED %.3f  GATE_OPEN %.3f)",
                gate.getPosition(), GATE_CLOSED, GATE_OPEN);
        telemetry.addData("Nectar gate counts", "wall nectar %d (split %d)  gate balls %d (nectar %d)  POLLEN LEAKS %d  timeouts %d",
                wallNectar, wallSplits, gateBalls, gateNectar, pollenLeaks, timeouts);
    }

    private String triggerName() {
        return TRIGGER_NAMES[Math.max(0, Math.min(2, CLOSE_TRIGGER))];
    }

    /** Header and one line of numbers per loop, for a CSV log (used by NectarRampGateTest). */
    public static final String LOG_HEADER =
            "t_ms,wall_dist,wall_alpha,wall_hue,wall_sat,wall_present,wall_vote,wall_bg,wall_marks,"
                    + "gate_dist,gate_alpha,gate_hue,gate_sat,gate_present,gate_vote,gate_bg,gate_marks,"
                    + "gate_state,queue,event";

    public String logLine(double nowMs) {
        return String.format(Locale.US, "%.1f,%s,%s,%s,%d,%s",
                nowMs, wall.logFields(), gateSensor.logFields(), STATE_NAMES[state], nectarQueue.size(),
                lastEventMs == nowMs ? lastEvent : "");
    }

    private void event(double nowMs, String text) {
        lastEvent = text;
        lastEventMs = nowMs;
    }

    // =============================================================================================
    // One color sensor: finds balls against the learned empty background, votes on their color,
    // and marks the front edge, center and back edge of each ball. The wall sensor also splits two
    // touching balls by the dip in distance between them.
    // =============================================================================================
    private static class BallSensor {
        private final RevColorSensorV3 sensor;
        private final boolean splitBalls;
        private final boolean redByElimination;

        // Results of the last update()
        boolean ballEntered = false;      // first reading of a new ball (front edge)
        boolean centerPassed = false;     // the center has passed (once per ball)
        boolean backEdgePassed = false;   // BACK_EDGE_EMPTY_READINGS empty readings in a row (once per ball)
        boolean ballLeft = false;         // the ball has left the view (HOLD_MS with nothing in view)
        boolean leftNectar = false;       // the ball that left had NECTAR_MIN_VOTES nectar readings
        boolean leftPollen = false;       // ...had POLLEN_MIN_VOTES pollen readings (pollen never reads blue)
        boolean splitNow = false;         // two touching balls were just split
        final ArrayList<Double> nectarDone = new ArrayList<>(); // back-edge times of nectar finished now
        boolean lastWasRed = false;       // the last nectar queued was red by elimination

        boolean inView = false;
        private boolean bgReady = false;
        private double bgAlpha = 0, bgDist = 0;
        private double lastMs = -1;

        // Current ball
        private double startMs = 0, lastPresentMs = 0;
        private int pollenVotes = 0, nectarVotes = 0;
        private double minDist = 999;
        private int emptyCount = 0, riseCount = 0;
        private boolean centerReported = false, backReported = false;

        // Current part of the ball (for splitting touching balls)
        private int segNectarVotes = 0;
        private int segPollenVotes = 0, segNoVoteReadings = 0; // for red by elimination
        private boolean segQueued = false; // this part was already queued when confirmed (OPEN_TRIGGER = 1)
        private int splitPhase = 0;       // 0 = not close yet, 1 = close, 2 = in the gap after a ball
        private double segMinDist = 999, segMinMs = 0;
        private int farCount = 0;
        private double gapPeakDist = 0, gapPeakMs = 0;

        private final NormalizedRGBA rgba = new NormalizedRGBA();
        private final float colorSaturation;

        // Last reading (for the log)
        private double dist, alpha, hue, sat;
        private boolean present;
        private int vote;

        BallSensor(RevColorSensorV3 sensor, boolean splitBalls, boolean redByElimination) {
            this.sensor = sensor;
            this.splitBalls = splitBalls;
            this.redByElimination = redByElimination;
            // New color reading every 25 ms and distance every 12.5 ms (default is 100 ms)
            BroadcomColorSensor.Parameters params = sensor.getParameters().clone();
            params.lightSensorMeasRate = BroadcomColorSensor.LSMeasurementRate.R25ms;
            params.proximityMeasRate = BroadcomColorSensor.PSMeasurementRate.R12_5ms;
            sensor.initialize(params);
            sensor.setGain((float) COLOR_GAIN);
            sensor.enableLed(true);
            colorSaturation = sensor.getParameters().colorSaturation;
        }

        /**
         * Reads status, proximity and all colors (registers 0x07-0x15) in ONE I2C read. The SDK's
         * getNormalizedColors() + getDistance() make 3 reads (status, colors, proximity), ~3 ms each.
         * The math is copied from the SDK (BroadcomColorSensorImpl.updateColors, RevColorSensorV3.getDistance),
         * so the numbers are the same.
         */
        private NormalizedRGBA readOnce() {
            byte[] b = sensor.read(BroadcomColorSensor.Register.MAIN_STATUS, 15);
            // b[0] status, b[1..2] proximity, b[3..5] IR, b[6..8] green, b[9..11] blue, b[12..14] red
            int ps = u16(b, 1) & 2047;
            double inches = ps <= 26.98 ? 6.0 : Math.min(6.0, Math.pow((ps - 26.98) / 325.961, -0.75934));
            dist = inches * 25.4;
            int green = u16(b, 6);
            int blue = Math.min(65535, (int) (1.55 * u16(b, 9)));
            int red = Math.min(65535, (int) (1.07 * u16(b, 12)));
            float gain = sensor.getGain();
            rgba.red = clip01(red * gain / colorSaturation);
            rgba.green = clip01(green * gain / colorSaturation);
            rgba.blue = clip01(blue * gain / colorSaturation);
            float avg = (red + green + blue) / 3.0f;
            rgba.alpha = (float) (1.0 - 65535.0 / (Math.pow(avg, 2.0) + 65535.0));
            return rgba;
        }

        private static int u16(byte[] b, int i) {
            return (b[i] & 0xFF) | ((b[i + 1] & 0xFF) << 8);
        }

        private static float clip01(float v) {
            return Math.max(0f, Math.min(1f, v));
        }

        /** Hue (0-360) and saturation (0-1) from the 0-1 color values, same math as
         *  Color.colorToHSV but without rounding to 0-255 first (the wall sensor reads
         *  dim, so that rounding destroyed red nectar's color). */
        private void setHueSat(double r, double g, double b) {
            double max = Math.max(r, Math.max(g, b));
            double min = Math.min(r, Math.min(g, b));
            double range = max - min;
            sat = max > 0 ? range / max : 0;
            if (range <= 0) { hue = 0; return; }
            double h;
            if (max == r)      h = (g - b) / range;
            else if (max == g) h = 2 + (b - r) / range;
            else               h = 4 + (r - g) / range;
            h *= 60;
            if (h < 0) h += 360;
            hue = h;
        }

        void update(double t) {
            ballEntered = false;
            centerPassed = false;
            backEdgePassed = false;
            ballLeft = false;
            splitNow = false;
            nectarDone.clear();

            NormalizedRGBA c;
            if (ONE_READ) {
                c = readOnce();               // also sets dist
            } else {
                c = sensor.getNormalizedColors();
                dist = sensor.getDistance(DistanceUnit.MM);
            }
            alpha = c.alpha;
            setHueSat(c.red, c.green, c.blue);  // full precision (no 0-255 rounding)

            if (!bgReady) {
                bgAlpha = alpha;
                bgDist = dist;
                bgReady = true;
            }
            present = (dist < PRESENT_MM && dist < bgDist - PRESENT_DIST_DROP) || alpha > bgAlpha + PRESENT_RISE;
            vote = (present && sat >= MIN_SAT) ? hueVote(hue) : NONE;

            if (!inView) {
                if (present) {
                    startBall(t);
                } else {
                    // Learn the empty background slowly while nothing is in view
                    double dt = lastMs < 0 ? 0 : t - lastMs;
                    double k = Math.min(1.0, dt / Math.max(1, BG_TIME_MS));
                    bgAlpha += (alpha - bgAlpha) * k;
                    bgDist += (dist - bgDist) * k;
                }
            }
            lastMs = t;
            if (!inView) return;

            // ---- Touching balls: close -> far (gap) -> close again = the next ball ----
            if (splitBalls && SPLIT_TOUCHING) trackSplit(t);

            // ---- Center: distance risen CENTER_RISE_MM above the closest reading, confirmed ----
            if (!centerReported && t - startMs >= CENTER_MIN_MS && dist >= minDist + CENTER_RISE_MM) {
                if (++riseCount >= CENTER_CONFIRM_READINGS) {
                    centerReported = true;
                    centerPassed = true;
                }
            } else {
                riseCount = 0;
            }

            // ---- Back edge: empty readings in a row ----
            if (present) {
                minDist = Math.min(minDist, dist);
                emptyCount = 0;
            } else if (++emptyCount >= BACK_EDGE_EMPTY_READINGS) {
                markBackEdge();
            }

            if (present) {
                lastPresentMs = t;
                if (vote == POLLEN) {
                    pollenVotes++;
                    segPollenVotes++;
                }
                if (vote == NONE) segNoVoteReadings++;
                if (vote == NECTAR) {
                    nectarVotes++;
                    segNectarVotes++;
                }
                // OPEN_TRIGGER = 1: queue the nectar as soon as it is confirmed (not at its back edge)
                if (OPEN_TRIGGER == 1 && !segQueued && segIsNectar()) {
                    segQueued = true;
                    lastWasRed = segNectarVotes < NECTAR_MIN_VOTES;
                    nectarDone.add(t);
                }
                if (t - startMs >= STUCK_MS) {
                    // Something parked in view: it becomes the background
                    endBall(t);
                    bgAlpha = alpha;
                    bgDist = dist;
                }
            } else if (t - lastPresentMs >= HOLD_MS) {
                endBall(lastPresentMs);
            }
        }

        private void startBall(double t) {
            inView = true;
            ballEntered = true;
            startMs = t;
            lastPresentMs = t;
            pollenVotes = 0;
            nectarVotes = 0;
            minDist = dist;
            emptyCount = 0;
            riseCount = 0;
            centerReported = false;
            backReported = false;
            segNectarVotes = 0;
            segPollenVotes = 0;
            segNoVoteReadings = 0;
            segQueued = false;
            splitPhase = 0;
            farCount = 0;
        }

        private void trackSplit(double t) {
            switch (splitPhase) {
                case 0: // waiting for the ball to come close
                    if (dist < SPLIT_CLOSE_MM) {
                        splitPhase = 1;
                        segMinDist = dist;
                        segMinMs = t;
                    }
                    break;
                case 1: // close: track the closest point, watch for a gap
                    if (dist < segMinDist) {
                        segMinDist = dist;
                        segMinMs = t;
                    }
                    if (dist > SPLIT_FAR_MM) {
                        if (farCount == 0 || dist > gapPeakDist) {
                            gapPeakDist = dist;
                            gapPeakMs = t;
                        }
                        if (++farCount >= SPLIT_FAR_READINGS) splitPhase = 2;
                    } else {
                        farCount = 0;
                    }
                    break;
                case 2: // in the gap: a second ball if it comes close again, not too soon
                    if (dist > gapPeakDist) {
                        gapPeakDist = dist;
                        gapPeakMs = t;
                    }
                    if (dist < SPLIT_CLOSE_MM) {
                        if (t - segMinMs >= SPLIT_MIN_MS) {
                            // The first ball's back edge passed the sensor at the deepest point of the gap
                            finishSegment(gapPeakMs);
                            splitNow = true;
                            segNectarVotes = 0;
                            segPollenVotes = 0;
                            segNoVoteReadings = 0;
                        }
                        splitPhase = 1;
                        segMinDist = dist;
                        segMinMs = t;
                        farCount = 0;
                    }
                    break;
            }
        }

        // A nectar part of a ball has finished: report it with its back-edge time
        private void finishSegment(double backEdgeMs) {
            if (!segQueued && segIsNectar()) {
                lastWasRed = segNectarVotes < NECTAR_MIN_VOTES;
                nectarDone.add(backEdgeMs);
            }
            segQueued = false;
        }

        // This part of the ball is nectar: enough blue/red votes, or (wall sensor) red by elimination:
        // RED_MIN_READINGS no-vote readings and not a single pollen or blue/red vote
        private boolean segIsNectar() {
            if (segNectarVotes >= NECTAR_MIN_VOTES) return true;
            return redByElimination && RED_BY_ELIMINATION && segPollenVotes == 0 && segNectarVotes == 0
                    && segNoVoteReadings >= RED_MIN_READINGS;
        }

        // The back edge has passed: if no center was found, report that too (backup)
        private void markBackEdge() {
            if (!backReported) {
                backReported = true;
                backEdgePassed = true;
            }
            if (!centerReported) {
                centerReported = true;
                centerPassed = true;
            }
        }

        private void endBall(double backEdgeMs) {
            markBackEdge();
            finishSegment(backEdgeMs);
            inView = false;
            ballLeft = true;
            leftNectar = nectarVotes >= NECTAR_MIN_VOTES;
            leftPollen = pollenVotes >= POLLEN_MIN_VOTES;
        }

        private int hueVote(double h) {
            if (h >= POLLEN_HUE_MIN && h <= POLLEN_HUE_MAX) return POLLEN;
            if (h >= BLUE_HUE_MIN && h <= BLUE_HUE_MAX) return NECTAR;
            boolean red = RED_HUE_MIN <= RED_HUE_MAX
                    ? (h >= RED_HUE_MIN && h <= RED_HUE_MAX)
                    : (h >= RED_HUE_MIN || h <= RED_HUE_MAX);
            return red ? NECTAR : NONE;
        }

        String logFields() {
            // marks: F = front edge, S = split, C = center, B = back edge, L = left, Q = nectar queued
            String marks = (ballEntered ? "F" : "") + (splitNow ? "S" : "") + (centerPassed ? "C" : "")
                    + (backEdgePassed ? "B" : "") + (ballLeft ? "L" : "") + (nectarDone.isEmpty() ? "" : "Q");
            return String.format(Locale.US, "%.1f,%.4f,%.1f,%.3f,%d,%s,%.4f,%s",
                    dist, alpha, hue, sat, present ? 1 : 0, TYPE_NAMES[vote], bgAlpha, marks);
        }
    }
}
