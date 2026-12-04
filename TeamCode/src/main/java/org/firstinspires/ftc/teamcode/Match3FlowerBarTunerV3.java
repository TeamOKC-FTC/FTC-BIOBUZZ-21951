package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * Match3FlowerBarTunerV3
 * --------------------------------------------------------------------------------
 * Tuning OpMode for the V3 robot flower bar (servo "flowerBar"). No driving.
 * Use it to find the STOWED and GATHERING servo positions, then copy the
 * values shown in telemetry into the flowerBar...Position constants of the Match3 V3 files.
 * Also tunes the bar cycling used during the flower pause in the V3 autos: the bar raises
 * CYCLE OFFSET above GATHERING (lower servo value = higher) and back down, CYCLE_COUNT times,
 * taking CYCLE MOVE MS for each direction. Copy into FLOWER_BAR_CYCLE_OFFSET and
 * FLOWER_BAR_CYCLE_MOVE_MS of the V3 autos.
 *
 * gamepad1:
 *   Y            select STOWED and move there
 *   A            select GATHERING and move there
 *   X            select CYCLE OFFSET  (bar runs the 4-cycle test, then holds GATHERING)
 *   B            select CYCLE MOVE MS (bar runs the 4-cycle test, then holds GATHERING)
 *   left bumper  run the 4-cycle test again (any selection; bar returns to the selection after)
 *   dpad up/down     selected value fine   (+-0.01 position/offset, +-10 ms move time)
 *   dpad right/left  selected value coarse (+-0.05 position/offset, +-50 ms move time)
 *   right trigger    run the intake (check the bar clears it in STOWED and GATHERING)
 *
 * Both positions start at 0.5, so the servo moves to center when START is pressed.
 * --------------------------------------------------------------------------------
 */

@TeleOp(name="FlowerBarTunerV3", group="Linear OpMode")
public class Match3FlowerBarTunerV3 extends LinearOpMode {

    private Servo   flowerBar = null;
    private DcMotor intake    = null;
    private ElapsedTime runtime = new ElapsedTime();

    // Positions being tuned (index 0 = STOWED, 1 = GATHERING)
    private final double[] positions = {0.5, 0.5};
    private final String[] names = {"STOWED", "GATHERING", "CYCLE OFFSET", "CYCLE MOVE MS"};
    private int selected = 0; // 0 = STOWED, 1 = GATHERING, 2 = CYCLE OFFSET, 3 = CYCLE MOVE MS

    // Flower pause bar cycling being tuned (same meaning as FLOWER_BAR_CYCLE_... in the V3 autos)
    private double cycleOffset = 0.03;  // how far the bar raises above GATHERING
    private double cycleMoveMs = 200;   // time for each direction (up or down)
    private static final int CYCLE_COUNT = 4; // number of up+down cycles (same as the autos)
    private static final double MOVE_MS_FINE_STEP = 10;
    private static final double MOVE_MS_COARSE_STEP = 50;
    private boolean cycleTestRunning = false;
    private double cycleTestStartMs = 0;

    private static final double FINE_STEP = 0.01;
    private static final double COARSE_STEP = 0.05;

    // Button Indices
    private final int BTN_Y = 0;
    private final int BTN_X = 1;
    private final int BTN_A = 2;
    private final int BTN_DPAD_UP = 3;
    private final int BTN_DPAD_DOWN = 4;
    private final int BTN_DPAD_RIGHT = 5;
    private final int BTN_DPAD_LEFT = 6;
    private final int BTN_B = 7;
    private final int BTN_LEFT_BUMPER = 8;
    private final double[] buttonLastPressTime = new double[9];
    private final boolean[] buttonLastState = new boolean[9];

    @Override
    public void runOpMode() {
        flowerBar = hardwareMap.get(Servo.class, "flowerBar");
        intake = hardwareMap.get(DcMotor.class, "intake");
        flowerBar.setDirection(Servo.Direction.FORWARD);
        intake.setDirection(DcMotor.Direction.FORWARD);

        telemetry.addData("Status", "Initialized - bar moves to 0.5 (center) on START");
        telemetry.update();

        waitForStart();
        runtime.reset();

        while (opModeIsActive()) {
            // Select which position to tune
            if (isPressed(gamepad1.y, BTN_Y)) selected = 0;
            if (isPressed(gamepad1.a, BTN_A)) selected = 1;
            if (isPressed(gamepad1.x, BTN_X)) { selected = 2; startCycleTest(); }
            if (isPressed(gamepad1.b, BTN_B)) { selected = 3; startCycleTest(); }
            if (isPressed(gamepad1.left_bumper, BTN_LEFT_BUMPER)) startCycleTest();

            // Adjust the selected value
            double fine = 0, coarse = 0;
            if (isPressed(gamepad1.dpad_up, BTN_DPAD_UP))       fine += 1;
            if (isPressed(gamepad1.dpad_down, BTN_DPAD_DOWN))   fine -= 1;
            if (isPressed(gamepad1.dpad_right, BTN_DPAD_RIGHT)) coarse += 1;
            if (isPressed(gamepad1.dpad_left, BTN_DPAD_LEFT))   coarse -= 1;
            if (selected <= 1) {
                positions[selected] += fine * FINE_STEP + coarse * COARSE_STEP;
                positions[selected] = Math.max(0.0, Math.min(1.0, positions[selected]));
            } else if (selected == 2) {
                cycleOffset += fine * FINE_STEP + coarse * COARSE_STEP;
                cycleOffset = Math.max(0.0, Math.min(positions[1], cycleOffset));
            } else {
                cycleMoveMs += fine * MOVE_MS_FINE_STEP + coarse * MOVE_MS_COARSE_STEP;
                cycleMoveMs = Math.max(MOVE_MS_FINE_STEP, Math.min(2000, cycleMoveMs));
            }

            // Bar position: the cycle test (same logic as the autos' flower pause) when running,
            // otherwise hold the selected position (GATHERING when a cycle value is selected)
            double cycleTotalMs = CYCLE_COUNT * 2 * cycleMoveMs;
            double cycleElapsedMs = runtime.milliseconds() - cycleTestStartMs;
            if (cycleTestRunning && cycleElapsedMs >= cycleTotalMs) cycleTestRunning = false;
            if (cycleTestRunning && ((int) (cycleElapsedMs / cycleMoveMs)) % 2 == 0) {
                flowerBar.setPosition(positions[1] - cycleOffset);
            } else if (cycleTestRunning || selected >= 2) {
                flowerBar.setPosition(positions[1]);
            } else {
                flowerBar.setPosition(positions[selected]);
            }

            // Intake test
            intake.setPower(gamepad1.right_trigger > 0.2 ? gamepad1.right_trigger : 0.0);

            telemetry.addData("Selected", names[selected]);
            telemetry.addData("Cycle test", cycleTestRunning ? "RUNNING" : "idle");
            telemetry.addLine();
            telemetry.addData("flowerBarStowedPosition",    "%.2f", positions[0]);
            telemetry.addData("flowerBarGatheringPosition", "%.2f", positions[1]);
            telemetry.addData("FLOWER_BAR_CYCLE_OFFSET",    "%.2f  (raised = %.2f)", cycleOffset, positions[1] - cycleOffset);
            telemetry.addData("FLOWER_BAR_CYCLE_MOVE_MS",   "%.0f  (%d cycles = %.0f ms)", cycleMoveMs, CYCLE_COUNT, cycleTotalMs);
            telemetry.addLine();
            telemetry.addLine("Y=stowed  A=gathering  X=cycle offset  B=cycle move ms");
            telemetry.addLine("left bumper = run cycle test again");
            telemetry.addLine("dpad up/down fine   right/left coarse");
            telemetry.addLine("right trigger = intake");
            telemetry.update();
        }
    }

    // Starts the flower pause bar cycling test (CYCLE_COUNT up+down cycles from GATHERING)
    private void startCycleTest() {
        cycleTestRunning = true;
        cycleTestStartMs = runtime.milliseconds();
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
