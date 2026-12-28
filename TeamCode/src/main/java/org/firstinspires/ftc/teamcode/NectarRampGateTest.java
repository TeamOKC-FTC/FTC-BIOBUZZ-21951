package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/*
 * NectarRampGateTest
 * --------------------------------------------------------------------------------
 * Test and tune NectarRampGate (wall sensor -> ramp -> nectarHopperGateServo -> gate sensor)
 * with only the intake running. No driving.
 *
 * gamepad1:
 *   right trigger  run the intake       left trigger  reverse the intake
 *   X              toggle the ramp gate by hand (same as gamepad2 X in Match4TeleopPI)
 *   A              write a MARK line into the log (label each test)
 *
 * 1. Gate positions: set NectarRampGate GATE_CLOSED / GATE_OPEN in FTC Dashboard (Config tab).
 *    Press X to see each position. Copy the good values into NectarRampGate.java.
 * 2. Feed nectar one at a time. Adjust OPEN_DELAY_MS ("Y") until the gate is open just before
 *    the nectar reaches it, and CLOSE_DELAY_MS ("X") so it closes right behind the nectar.
 * 3. Feed pollen and pollen/nectar mixes: "POLLEN LEAKS" should stay 0.
 *
 * The loop is held to LOOP_MS (like the real TeleOp). Every loop is logged to
 * /sdcard/FIRST/NectarRampGate_<date>_<time>.csv
 * --------------------------------------------------------------------------------
 * test
 * */
@Config
@TeleOp(name="NectarRampGateTest", group="Linear OpMode")
public class NectarRampGateTest extends LinearOpMode {

    public static double LOOP_MS = 40;

    private BufferedWriter log = null;

    @Override
    public void runOpMode() {
        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(DcMotor.Direction.FORWARD);
        NectarRampGate rampGate = new NectarRampGate(hardwareMap);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        ElapsedTime runtime = new ElapsedTime();

        openLog();
        telemetry.addData("Status", "Initialized - press START, then leave the intake empty for 2 s");
        telemetry.update();

        waitForStart();
        runtime.reset();
        boolean lastA = false;
        int mark = 0;
        double avgLoopMs = 0, lastStart = 0;

        while (opModeIsActive()) {
            double loopStart = runtime.milliseconds();
            avgLoopMs = avgLoopMs == 0 ? loopStart - lastStart : avgLoopMs * 0.95 + (loopStart - lastStart) * 0.05;
            lastStart = loopStart;

            if (gamepad1.right_trigger > .2) {
                intake.setPower(gamepad1.right_trigger);
            } else {
                intake.setPower(-gamepad1.left_trigger);
            }

            rampGate.update(loopStart, gamepad1.x);

            String line = rampGate.logLine(loopStart);
            if (gamepad1.a && !lastA) {
                mark++;
                line += " MARK " + mark;
            }
            lastA = gamepad1.a;
            writeLog(line);

            rampGate.addTelemetry(telemetry);
            telemetry.addData("Loop", "%.1f ms (target %.0f)   marks %d", avgLoopMs, LOOP_MS, mark);
            telemetry.addLine("RT intake  LT reverse  X toggle gate  A mark");
            telemetry.update();

            double remaining = loopStart + LOOP_MS - runtime.milliseconds();
            if (remaining > 1) sleep((long) remaining);
        }

        intake.setPower(0);
        closeLog();
    }

    private void openLog() {
        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        File file = new File(AppUtil.FIRST_FOLDER, "NectarRampGate_" + stamp + ".csv");
        try {
            log = new BufferedWriter(new FileWriter(file));
            log.write(String.format(Locale.US,
                    "# GATE_CLOSED=%.3f GATE_OPEN=%.3f OPEN_TRIGGER=%d OPEN_DELAY_MS=%.0f CLOSE_DELAY_MS=%.0f OPEN_TIMEOUT_MS=%.0f "
                            + "PRESENT_MM=%.0f PRESENT_RISE=%.3f NECTAR_MIN_VOTES=%d RED_BY_ELIMINATION=%b RED_MIN_READINGS=%d LOOP_MS=%.0f\n",
                    NectarRampGate.GATE_CLOSED, NectarRampGate.GATE_OPEN, NectarRampGate.OPEN_TRIGGER,
                    NectarRampGate.OPEN_DELAY_MS,
                    NectarRampGate.CLOSE_DELAY_MS, NectarRampGate.OPEN_TIMEOUT_MS, NectarRampGate.PRESENT_MM,
                    NectarRampGate.PRESENT_RISE, NectarRampGate.NECTAR_MIN_VOTES, NectarRampGate.RED_BY_ELIMINATION,
                    NectarRampGate.RED_MIN_READINGS, LOOP_MS));
            log.write(NectarRampGate.LOG_HEADER + "\n");
        } catch (IOException e) {
            log = null;
            RobotLog.ee("NectarRampGate", "log open failed: " + e.getMessage());
        }
    }

    private void writeLog(String line) {
        if (log == null) return;
        try {
            log.write(line);
            log.write("\n");
        } catch (IOException e) {
            log = null;
        }
    }

    private void closeLog() {
        if (log == null) return;
        try {
            log.close();
        } catch (IOException ignored) {
        }
        log = null;
    }
}
