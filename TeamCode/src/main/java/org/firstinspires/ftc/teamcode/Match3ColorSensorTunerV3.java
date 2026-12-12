package org.firstinspires.ftc.teamcode;

import android.graphics.Color;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.SwitchableLight;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;

/*
 * Match3ColorSensorTunerV3
 * --------------------------------------------------------------------------------
 * Tuning OpMode for the two REV Color Sensor V3s used as pollen / nectar detectors. No driving.
 * Use it to find the color (hue / saturation) and intensity (value / alpha) of each element
 * at different distances from each sensor, so we can pick detection thresholds.
 *
 * Robot configuration: both sensors on I2C ports as "REV Color Sensor V3", named
 *   wallColorSensor   at the top of the intake wall
 *   gateColorSensor   0.8" past the nectar hopper gate
 * Both sensors are read live all the time. Recording / clearing uses the SELECTED sensor.
 *
 * How to use:
 *   1. Pick the sensor you are testing (left stick button = WALL, right stick button = GATE).
 *   2. Pick the element you are holding in front of it (Y / X / A).
 *   3. Hold it at a distance, press right bumper to record a sample (average of 10 reads).
 *   4. Move it closer / farther and record again. Repeat for each element and for EMPTY
 *      (nothing in front of the sensor, as it will look inside the robot). Then do the other sensor.
 *   5. The ranges for each element (selected sensor) are shown in telemetry. Every sample is also
 *      written to /sdcard/FIRST/ColorSensorTuner2.csv (with a sensor column).
 *   6. Live graphs on a PC: open FTC Dashboard in a browser (see below) and use the Graph
 *      view to plot wall_* and gate_* hue, saturation, value, alpha, red/green/blue and distance.
 *   7. "Live guess" shows which recorded element each sensor's current reading is closest to
 *      (by hue, using that sensor's own samples).
 *
 * gamepad1:
 *   left stick button   select WALL sensor
 *   right stick button  select GATE sensor
 *   Y            select POLLEN
 *   X            select NECTAR
 *   A            select EMPTY (nothing in front of the sensor)
 *   right bumper record a sample for the selected sensor + element
 *   left bumper  clear the samples of the selected sensor + element
 *   B            light on / off (both sensors)
 *   dpad up/down     gain fine   (+-1)   (both sensors)
 *   dpad right/left  gain coarse (+-10)  (both sensors)
 *
 * FTC Dashboard:
 *   Over the robot Wi-Fi:  http://192.168.43.1:8080/dash
 *   Over USB (Control Hub): run once per connection
 *       adb forward tcp:8080 tcp:8080
 *       adb forward tcp:8000 tcp:8000
 *     then open http://localhost:8080/dash
 *   Recorded samples are also sent as <sensor>_sample_* values (they hold until the next sample).
 *
 * Notes:
 *   - Hue (0-360) is the "color" and barely changes with distance; it is the best value
 *     to tell elements apart. Value / alpha are the "intensity" and drop as the element moves
 *     away; use them (or the distance reading) to tell whether anything is there at all.
 *   - Changing the gain changes the R/G/B/alpha/value numbers (not hue), so tune with the
 *     same gain the real program will use (NectarRampGate.COLOR_GAIN, same for both sensors).
 *   - The V3 distance reading is only useful up to about 100 mm.
 *   - Reading two sensors makes each loop slower (~5-8 ms more, I2C).
 * --------------------------------------------------------------------------------
 */

@TeleOp(name="ColorSensorTunerV3", group="Linear OpMode")
public class Match3ColorSensorTunerV3 extends LinearOpMode {

    // Sensors
    private static final int WALL = 0;
    private static final int GATE = 1;
    private final String[] sensorNames  = {"WALL", "GATE"};
    private final String[] sensorKeys   = {"wall", "gate"};          // FTC Dashboard prefixes
    private final String[] hardwareNames = {"wallColorSensor", "gateColorSensor"};
    private final NormalizedColorSensor[] colorSensor = new NormalizedColorSensor[2];
    private final DistanceSensor[] distanceSensor = new DistanceSensor[2]; // same devices, distance part
    private int sensor = WALL; // selected sensor for recording / clearing

    private ElapsedTime runtime = new ElapsedTime();

    private float gain = 10;
    private boolean lightOn = true;

    private static final int SAMPLE_READS = 10; // reads averaged for each recorded sample

    // Elements being tuned
    private static final int POLLEN = 0;
    private static final int NECTAR = 1;
    private static final int EMPTY  = 2;
    private final String[] names = {"POLLEN", "NECTAR", "EMPTY"};
    private int selected = POLLEN;

    // Recorded stats per [sensor][element]: count, sum of hue (as x/y to average around the circle),
    // and min/max of hue, saturation, value, alpha and distance
    private final int[][]    count    = new int[2][3];
    private final double[][] hueX     = new double[2][3];
    private final double[][] hueY     = new double[2][3];
    private final double[][] hueMin   = new double[2][3];
    private final double[][] hueMax   = new double[2][3];
    private final double[][] satMin   = new double[2][3];
    private final double[][] satMax   = new double[2][3];
    private final double[][] valMin   = new double[2][3];
    private final double[][] valMax   = new double[2][3];
    private final double[][] alphaMin = new double[2][3];
    private final double[][] alphaMax = new double[2][3];
    private final double[][] distMin  = new double[2][3];
    private final double[][] distMax  = new double[2][3];

    // Last recorded sample (shown in telemetry)
    private String lastSample = "none";

    private File csvFile = null;

    // FTC Dashboard (live graphs on a PC); last recorded sample per sensor
    private FtcDashboard dashboard = null;
    private final double[] sampleHue = new double[2], sampleSat = new double[2], sampleVal = new double[2],
            sampleAlpha = new double[2], sampleDist = new double[2];

    // Button Indices
    private final int BTN_Y = 0;
    private final int BTN_X = 1;
    private final int BTN_A = 2;
    private final int BTN_B = 3;
    private final int BTN_DPAD_UP = 4;
    private final int BTN_DPAD_DOWN = 5;
    private final int BTN_DPAD_RIGHT = 6;
    private final int BTN_DPAD_LEFT = 7;
    private final int BTN_RIGHT_BUMPER = 8;
    private final int BTN_LEFT_BUMPER = 9;
    private final int BTN_LEFT_STICK = 10;
    private final int BTN_RIGHT_STICK = 11;
    private final double[] buttonLastPressTime = new double[12];
    private final boolean[] buttonLastState = new boolean[12];

    @Override
    public void runOpMode() {
        for (int s = 0; s < 2; s++) {
            colorSensor[s] = hardwareMap.get(NormalizedColorSensor.class, hardwareNames[s]);
            distanceSensor[s] = (DistanceSensor) colorSensor[s];
        }
        setGain(gain);
        setLight(lightOn);
        dashboard = FtcDashboard.getInstance();

        for (int s = 0; s < 2; s++) {
            for (int e = 0; e < 3; e++) clearElement(s, e);
        }
        lastSample = "none";

        // CSV log of every recorded sample
        csvFile = new File(AppUtil.FIRST_FOLDER, "ColorSensorTuner2.csv");
        if (!csvFile.exists()) {
            writeCsvLine("sensor,element,gain,light,distance_mm,red,green,blue,alpha,hue,saturation,value");
        }

        telemetry.addData("Status", "Initialized - press START");
        telemetry.addData("Log file", csvFile.getAbsolutePath());
        telemetry.update();

        waitForStart();
        runtime.reset();

        while (opModeIsActive()) {
            // Select sensor
            if (isPressed(gamepad1.left_stick_button, BTN_LEFT_STICK))   sensor = WALL;
            if (isPressed(gamepad1.right_stick_button, BTN_RIGHT_STICK)) sensor = GATE;

            // Select element
            if (isPressed(gamepad1.y, BTN_Y)) selected = POLLEN;
            if (isPressed(gamepad1.x, BTN_X)) selected = NECTAR;
            if (isPressed(gamepad1.a, BTN_A)) selected = EMPTY;

            // Light
            if (isPressed(gamepad1.b, BTN_B)) {
                lightOn = !lightOn;
                setLight(lightOn);
            }

            // Gain
            float gainChange = 0;
            if (isPressed(gamepad1.dpad_up, BTN_DPAD_UP))       gainChange += 1;
            if (isPressed(gamepad1.dpad_down, BTN_DPAD_DOWN))   gainChange -= 1;
            if (isPressed(gamepad1.dpad_right, BTN_DPAD_RIGHT)) gainChange += 10;
            if (isPressed(gamepad1.dpad_left, BTN_DPAD_LEFT))   gainChange -= 10;
            if (gainChange != 0) {
                gain = Math.max(1, Math.min(100, gain + gainChange));
                setGain(gain);
            }

            // Record / clear (selected sensor)
            if (isPressed(gamepad1.right_bumper, BTN_RIGHT_BUMPER)) recordSample();
            if (isPressed(gamepad1.left_bumper, BTN_LEFT_BUMPER)) clearElement(sensor, selected);

            // Live reading, both sensors
            TelemetryPacket packet = new TelemetryPacket();
            telemetry.addData("Selected", "%s sensor  %s   gain %.0f   light %s",
                    sensorNames[sensor], names[selected], gain, lightOn ? "ON" : "OFF");
            telemetry.addLine();
            for (int s = 0; s < 2; s++) {
                NormalizedRGBA colors = colorSensor[s].getNormalizedColors();
                float[] hsv = new float[3];
                Color.colorToHSV(colors.toColor(), hsv);
                double distanceMm = distanceSensor[s].getDistance(DistanceUnit.MM);
                String guess = liveGuess(s, hsv[0]);

                // Numbers for the FTC Dashboard graphs
                String k = sensorKeys[s] + "_";
                packet.put(k + "hue", hsv[0]);
                packet.put(k + "saturation", hsv[1]);
                packet.put(k + "value", hsv[2]);
                packet.put(k + "alpha", colors.alpha);
                packet.put(k + "red", colors.red);
                packet.put(k + "green", colors.green);
                packet.put(k + "blue", colors.blue);
                packet.put(k + "distance_mm", distanceMm);
                packet.put(k + "sample_hue", sampleHue[s]);
                packet.put(k + "sample_saturation", sampleSat[s]);
                packet.put(k + "sample_value", sampleVal[s]);
                packet.put(k + "sample_alpha", sampleAlpha[s]);
                packet.put(k + "sample_distance_mm", sampleDist[s]);
                packet.put(k + "live_guess", guess);

                telemetry.addLine(String.format("--- %s live%s ---", sensorNames[s], s == sensor ? " (selected)" : ""));
                telemetry.addData("  Guess", guess);
                telemetry.addData("  Distance", "%.1f mm", distanceMm);
                telemetry.addData("  Hue / Sat / Val", "%.0f / %.3f / %.3f", hsv[0], hsv[1], hsv[2]);
                telemetry.addData("  R / G / B / A", "%.3f / %.3f / %.3f / %.3f",
                        colors.red, colors.green, colors.blue, colors.alpha);
            }
            packet.put("gain", gain);
            packet.put("selected_sensor", sensorNames[sensor]);
            packet.put("selected", names[selected]);
            dashboard.sendTelemetryPacket(packet);

            telemetry.addLine();
            telemetry.addData("Last sample", lastSample);
            telemetry.addLine();
            telemetry.addLine("=== " + sensorNames[sensor] + " sensor samples ===");
            int s = sensor;
            for (int i = 0; i < 3; i++) {
                if (count[s][i] == 0) {
                    telemetry.addLine("--- " + names[i] + ": no samples ---");
                    continue;
                }
                telemetry.addLine(String.format("--- %s: %d samples ---", names[i], count[s][i]));
                telemetry.addLine(String.format("  hue  %.0f - %.0f  (avg %.0f)", hueMin[s][i], hueMax[s][i], averageHue(s, i)));
                telemetry.addLine(String.format("  sat  %.3f - %.3f   val %.3f - %.3f", satMin[s][i], satMax[s][i], valMin[s][i], valMax[s][i]));
                telemetry.addLine(String.format("  alpha %.3f - %.3f   dist %.0f - %.0f mm", alphaMin[s][i], alphaMax[s][i], distMin[s][i], distMax[s][i]));
            }
            telemetry.addLine();
            telemetry.addLine("L stick=WALL  R stick=GATE");
            telemetry.addLine("Y=pollen X=nectar A=empty  B=light");
            telemetry.addLine("right bumper=record  left bumper=clear selected");
            telemetry.addLine("dpad up/down gain +-1   right/left +-10");
            telemetry.update();
        }
    }

    // Averages SAMPLE_READS readings of the selected sensor and adds them to the
    // selected element's stats and the CSV
    private void recordSample() {
        int s = sensor;
        double r = 0, g = 0, b = 0, a = 0, d = 0;
        for (int i = 0; i < SAMPLE_READS && opModeIsActive(); i++) {
            NormalizedRGBA c = colorSensor[s].getNormalizedColors();
            r += c.red; g += c.green; b += c.blue; a += c.alpha;
            d += distanceSensor[s].getDistance(DistanceUnit.MM);
            sleep(20);
        }
        r /= SAMPLE_READS; g /= SAMPLE_READS; b /= SAMPLE_READS; a /= SAMPLE_READS; d /= SAMPLE_READS;

        NormalizedRGBA avg = new NormalizedRGBA();
        avg.red = (float) r; avg.green = (float) g; avg.blue = (float) b; avg.alpha = (float) a;
        float[] hsv = new float[3];
        Color.colorToHSV(avg.toColor(), hsv);

        int e = selected;
        count[s][e]++;
        hueX[s][e] += Math.cos(Math.toRadians(hsv[0]));
        hueY[s][e] += Math.sin(Math.toRadians(hsv[0]));
        hueMin[s][e]   = Math.min(hueMin[s][e], hsv[0]);   hueMax[s][e]   = Math.max(hueMax[s][e], hsv[0]);
        satMin[s][e]   = Math.min(satMin[s][e], hsv[1]);   satMax[s][e]   = Math.max(satMax[s][e], hsv[1]);
        valMin[s][e]   = Math.min(valMin[s][e], hsv[2]);   valMax[s][e]   = Math.max(valMax[s][e], hsv[2]);
        alphaMin[s][e] = Math.min(alphaMin[s][e], a);      alphaMax[s][e] = Math.max(alphaMax[s][e], a);
        distMin[s][e]  = Math.min(distMin[s][e], d);       distMax[s][e]  = Math.max(distMax[s][e], d);

        sampleHue[s] = hsv[0]; sampleSat[s] = hsv[1]; sampleVal[s] = hsv[2]; sampleAlpha[s] = a; sampleDist[s] = d;
        lastSample = String.format("%s %s @ %.0f mm: hue %.0f sat %.3f val %.3f a %.3f",
                sensorNames[s], names[e], d, hsv[0], hsv[1], hsv[2], a);
        String line = String.format("%s,%s,%.0f,%s,%.1f,%.4f,%.4f,%.4f,%.4f,%.1f,%.4f,%.4f",
                sensorNames[s], names[e], gain, lightOn ? "on" : "off", d, r, g, b, a, hsv[0], hsv[1], hsv[2]);
        writeCsvLine(line);
        RobotLog.ii("ColorSensorTuner", line);
    }

    private void clearElement(int s, int e) {
        count[s][e] = 0;
        hueX[s][e] = 0; hueY[s][e] = 0;
        hueMin[s][e] = 360;  hueMax[s][e] = 0;
        satMin[s][e] = 1;    satMax[s][e] = 0;
        valMin[s][e] = 1;    valMax[s][e] = 0;
        alphaMin[s][e] = 1;  alphaMax[s][e] = 0;
        distMin[s][e] = 9999; distMax[s][e] = 0;
        lastSample = "cleared " + sensorNames[s] + " " + names[e];
    }

    // Average hue around the color circle (so 350 and 10 average to 0, not 180)
    private double averageHue(int s, int e) {
        double h = Math.toDegrees(Math.atan2(hueY[s][e], hueX[s][e]));
        return h < 0 ? h + 360 : h;
    }

    // Which recorded element (for this sensor) has the average hue closest to the live hue
    private String liveGuess(int s, double hue) {
        String best = "record samples first";
        double bestDiff = 999;
        for (int i = 0; i < 3; i++) {
            if (count[s][i] == 0) continue;
            double diff = Math.abs(hue - averageHue(s, i)) % 360;
            if (diff > 180) diff = 360 - diff;
            if (diff < bestDiff) {
                bestDiff = diff;
                best = String.format("%s (hue off by %.0f)", names[i], diff);
            }
        }
        return best;
    }

    private void setGain(float g) {
        for (NormalizedColorSensor c : colorSensor) c.setGain(g);
    }

    private void setLight(boolean on) {
        for (NormalizedColorSensor c : colorSensor) {
            if (c instanceof SwitchableLight) {
                ((SwitchableLight) c).enableLight(on);
            }
        }
    }

    private void writeCsvLine(String line) {
        try (FileWriter w = new FileWriter(csvFile, true)) {
            w.write(line + "\n");
        } catch (IOException ex) {
            RobotLog.ee("ColorSensorTuner", "CSV write failed: " + ex.getMessage());
        }
    }

    // Debounce function for button presses - fires once per press
    private boolean isPressed(boolean currentState, int buttonIndex) {
        double now = runtime.milliseconds();
        boolean pressed = false;
        if (currentState && !buttonLastState[buttonIndex]
                && (now - buttonLastPressTime[buttonIndex]) > 100) {
            pressed = true;
            buttonLastPressTime[buttonIndex] = now;
        }
        buttonLastState[buttonIndex] = currentState;
        return pressed;
    }
}
