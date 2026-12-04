package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * Match3DemoTeleopV3
 * --------------------------------------------------------------------------------
 * Demo version of Match3LimeLightTeleopV3 for use OFF the BioBuzz arena.
 *
 *   - Robot-oriented driving: left stick forward/back and strafe relative to the robot.
 *   - Right stick X just yaws (turns) the robot. No heading hold, no commanded heading.
 *   - No Pinpoint, no Limelight, no alliance, no PoseStorage.
 *   - Shooter RPMs are fixed at the 36 inch shot. gamepad2 dpad still tweaks them
 *     (up/down = pollen, right/left = nectar) exactly as in the match TeleOp.
 *
 * FLOWER BAR (V3 robot, servo "flowerBar"):
 *   - gamepad2 right bumper: toggle STOWED <-> GATHERING
 *   - Starts STOWED. The driver manages it. The intake can run with the bar STOWED.
 * --------------------------------------------------------------------------------
 */

@TeleOp(name="DemoTeleopV3", group="Linear OpMode")
public class Match3DemoTeleopV3 extends LinearOpMode {

    // Declare OpMode members for hardware.
    private ElapsedTime runtime = new ElapsedTime();
    private DcMotor frontLeftDrive = null;
    private DcMotor backLeftDrive = null;
    private DcMotor frontRightDrive = null;
    private DcMotor backRightDrive = null;
    private DcMotor intake         = null;
    private DcMotorEx pollenShooter      = null;
    private DcMotorEx nectarShooter      = null;
    private Servo     rightFlipper = null;
    private Servo     leftFlipper  = null;
    private Servo     pollenGate         = null;
    private Servo     nectarGate         = null;
    private Servo     flowerBar          = null;

    // Shooter RPM uses the same formula as the match TeleOp, but the distance is fixed
    // at the 36 inch shot:
    //   RPM = RPMGain * RPMSlope * 36 + RPMOffset
    // The gamepad2 dpad adjusts the gain (1.0 = the normal 36 inch shot).
    private static final double DEMO_SHOT_DISTANCE_INCHES = 36.0;
    private double pollenShooterRPMSlope = 3.3;
    private double pollenShooterRPMOffset = 2511.3-15.0;  // ~2615 RPM at 36 in
    private double pollenShooterRPMGain = 1.0;
    private double nectarShooterRPMSlope = 3.6;
    private double nectarShooterRPMOffset = 2570;  // ~2700 RPM at 36 in
    private double nectarShooterRPMGain = 1.0;
    private static final double SHOOTER_RPM_GAIN_STEP = 0.1; // about 12 rpm per dpad press at 36 in

    private int pollenShooterSpeed = 2366 * 28 / 60; // RPM converted to ticks/sec (recomputed every loop)
    private int nectarShooterSpeed = 2366 * 28 / 60; // RPM converted to ticks/sec (recomputed every loop)
    private boolean shooteron = false;
    private double nectarFilteredShooterRpm = 0;
    private double pollenFilteredShooterRpm = 0;
    private static final double SHOOTER_RPM_FILTER_ALPHA = 0.15; // lower = smoother/slower to settle
    private boolean flipperleftstowed = true;
    private boolean flipperrightstowed = true;
    private boolean pollenGateBlocked = true;
    private boolean nectarGateBlocked = true;

    // Button Indices
    private final int BTN_DPAD_UP = 0;
    private final int BTN_DPAD_DOWN = 1;
    private final int BTN_DPAD_RIGHT = 2;
    private final int BTN_DPAD_LEFT = 3;
    private final int BTN_Y = 4;
    private final int BTN_RIGHT_BUMPER = 5;
    private final int BTN_LEFT_BUMPER = 6;
    private final int BTN_X = 7;
    private final int BTN_B = 8;
    private final int BTN_G2_RIGHT_BUMPER = 10;

    // =========================================================================================
    // SERVO POSITIONS - every servo position this OpMode uses. Edit these here.
    //   Values shared with other V3 files must match (Match3LimeLightTeleopV3 is the reference).
    //   Flower bar: TUNE with Match3FlowerBarTunerV3. Lower servo value = bar higher.
    // =========================================================================================
    // Gates and flippers
    private final double pollenGateClosed=1.0;
    private final double pollenGateOpen=0.6;
    private final double nectarGateClosed=0.35;
    private final double nectarGateOpen=0.5;
    private final double flipperRightStowedPosition=0.75;
    private final double flipperRightOpenPosition=0.0;
    private final double flipperLeftStowedPosition=0.8;
    private final double flipperLeftOpenPosition=0.05;

    // Flower bar
    //   STOWED:    uppermost. Start, shooting, and driving. The intake can run with the bar STOWED.
    //   GATHERING: lowest. Used for retrieving pollen from a flower.
    private final double flowerBarStowedPosition=0.14;
    private final double flowerBarGatheringPosition=0.60;
    // ===================================== end SERVO POSITIONS ===============================

    private static final int FLOWER_BAR_STOWED = 0;
    private static final int FLOWER_BAR_GATHERING = 1;
    private int flowerBarState = FLOWER_BAR_STOWED;

    // Demo: all drive motor powers are multiplied by this, so full stick = half power (move and turn)
    private static final double DEMO_DRIVE_POWER_SCALE = 0.5;

    private final double[] buttonLastPressTime = new double[11];
    private final boolean[] buttonLastState = new boolean[11];

    @Override
    public void runOpMode() {

        // Initialize the hardware variables.
        frontRightDrive = hardwareMap.get(DcMotor.class, "rightFront"); //port 0
        frontLeftDrive = hardwareMap.get(DcMotor.class, "leftFront"); //port 1
        backRightDrive = hardwareMap.get(DcMotor.class, "rightRear"); //port 2
        backLeftDrive = hardwareMap.get(DcMotor.class, "leftRear");  //port 3
        intake = hardwareMap.get(DcMotor.class, "intake");   //exp hub port 0
        pollenShooter = hardwareMap.get(DcMotorEx.class, "pollenShooter");  //exp hub port 1
        nectarShooter = hardwareMap.get(DcMotorEx.class, "nectarShooter");
        rightFlipper = hardwareMap.get(Servo.class, "rightFlipper");  //exp hub port 0
        leftFlipper = hardwareMap.get(Servo.class, "leftFlipper");  //exp hub port 1
        pollenGate = hardwareMap.get(Servo.class, "pollenGate");  //exp hub port 2
        nectarGate = hardwareMap.get(Servo.class, "nectarGate");
        flowerBar = hardwareMap.get(Servo.class, "flowerBar");

        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);
        intake.setDirection(DcMotor.Direction.FORWARD);
        pollenShooter.setDirection(DcMotorEx.Direction.REVERSE);
        nectarShooter.setDirection(DcMotorEx.Direction.FORWARD);
        rightFlipper.setDirection(Servo.Direction.FORWARD);
        leftFlipper.setDirection(Servo.Direction.REVERSE);
        pollenGate.setDirection(Servo.Direction.FORWARD);
        nectarGate.setDirection(Servo.Direction.FORWARD);

        pollenGate.setPosition(pollenGateClosed);          // blocked
        nectarGate.setPosition(nectarGateClosed);          // blocked
        flowerBar.setPosition(flowerBarStowedPosition);    // stowed is always the starting position
        flowerBarState = FLOWER_BAR_STOWED;

        pollenShooter.setVelocityPIDFCoefficients(350, 0, 0, 12.6);
        pollenShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pollenShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        nectarShooter.setVelocityPIDFCoefficients(350, 0, 0, 12.6);
        nectarShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        nectarShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        updateTelemetry("Initialized - Demo (robot-oriented drive)");

        waitForStart();
        runtime.reset();

        // Run until the driver presses STOP
        while (opModeIsActive()) {
            // Drive the chassis using robot-oriented controls
            driveRobotOriented();

            // Intake control
            if (gamepad1.right_trigger > .2) {
                intake.setPower(gamepad1.right_trigger);
            } else {
                intake.setPower(-gamepad1.left_trigger);
            }

            //If intake then on gate off.
            if (Math.abs(intake.getPower())>.2){
                pollenGate.setPosition(pollenGateClosed);
                nectarGate.setPosition(nectarGateClosed);
                pollenGateBlocked = true;  // keep gate toggles in sync with the closed gates
                nectarGateBlocked = true;
            }

            // Shooter RPM gain adjustments
            if (isPressed(gamepad2.dpad_up, BTN_DPAD_UP)) {
                pollenShooterRPMGain = pollenShooterRPMGain + SHOOTER_RPM_GAIN_STEP;
            }

            if (isPressed(gamepad2.dpad_down, BTN_DPAD_DOWN)) {
                pollenShooterRPMGain = pollenShooterRPMGain - SHOOTER_RPM_GAIN_STEP;
            }

            if (isPressed(gamepad2.dpad_right, BTN_DPAD_RIGHT)) {
                nectarShooterRPMGain = nectarShooterRPMGain + SHOOTER_RPM_GAIN_STEP;
            }

            if (isPressed(gamepad2.dpad_left, BTN_DPAD_LEFT)) {
                nectarShooterRPMGain = nectarShooterRPMGain - SHOOTER_RPM_GAIN_STEP;
            }

            // Shooter toggle
            if (isPressed(gamepad2.y, BTN_Y)) {
                shooteron = !shooteron;
            }

            // Shooter speeds for the fixed 36 inch shot
            double pollenShooterRPM = pollenShooterRPMGain * pollenShooterRPMSlope * DEMO_SHOT_DISTANCE_INCHES + pollenShooterRPMOffset;
            double nectarShooterRPM = nectarShooterRPMGain * nectarShooterRPMSlope * DEMO_SHOT_DISTANCE_INCHES + nectarShooterRPMOffset;
            pollenShooterSpeed = (int) (pollenShooterRPM * 28 / 60); // RPM converted to ticks/sec
            nectarShooterSpeed = (int) (nectarShooterRPM * 28 / 60); // RPM converted to ticks/sec
            if (shooteron) {
                pollenShooter.setVelocity(pollenShooterSpeed);
                nectarShooter.setVelocity(nectarShooterSpeed);
            } else {
                pollenShooter.setVelocity(0);
                nectarShooter.setVelocity(0);
            }

            // Flippers toggle
            if (isPressed(gamepad1.right_bumper, BTN_RIGHT_BUMPER)) {
                if (flipperrightstowed) {
                    rightFlipper.setPosition(flipperRightOpenPosition);
                    flipperrightstowed = false;
                } else {
                    rightFlipper.setPosition(flipperRightStowedPosition);
                    flipperrightstowed = true;
                }
            }

            if (isPressed(gamepad1.left_bumper, BTN_LEFT_BUMPER)) {
                if (flipperleftstowed) {
                    leftFlipper.setPosition(flipperLeftOpenPosition);
                    flipperleftstowed = false;
                } else {
                    leftFlipper.setPosition(flipperLeftStowedPosition);
                    flipperleftstowed = true;
                }
            }

            // Flower bar toggle (driver manages the bar - the intake does not move it)
            // gamepad2 right bumper: stowed <-> gathering
            if (isPressed(gamepad2.right_bumper, BTN_G2_RIGHT_BUMPER)) {
                if (flowerBarState == FLOWER_BAR_GATHERING) {
                    setFlowerBar(FLOWER_BAR_STOWED);
                } else {
                    setFlowerBar(FLOWER_BAR_GATHERING);
                }
            }
            // Gate toggle
            if (isPressed(gamepad2.right_trigger_pressed, BTN_X)) {
                if (pollenGateBlocked) {
                    pollenGate.setPosition(pollenGateOpen);
                    pollenGateBlocked = false;
                } else {
                    pollenGate.setPosition(pollenGateClosed);
                    pollenGateBlocked = true;
                }
            }
            // Gate toggle
            if (isPressed(gamepad2.left_trigger_pressed, BTN_B)) {
                if (nectarGateBlocked) {
                    nectarGate.setPosition(nectarGateOpen);
                    nectarGateBlocked = false;
                } else {
                    nectarGate.setPosition(nectarGateClosed);
                    nectarGateBlocked = true;
                }
            }

            // Telemetry feedback
            updateTelemetry("Running");
        }
    }

    /**
     * Updates telemetry data for shooter speed and status.
     * @param status Current status message
     */
    private void updateTelemetry(String status) {
        telemetry.addData("Status", status);
        telemetry.addData("Flower Bar", "%s (servo pos %.3f)", flowerBarStateName(), flowerBar.getPosition());

        if (shooteron) {
            telemetry.addData("pollenRPMcommand=", pollenShooterSpeed * 60 / 28);
            telemetry.addData("nectarRPMcommand=", nectarShooterSpeed * 60 / 28);
        } else {
            telemetry.addData("pollenRPMcommand=", 0);
            telemetry.addData("nectarRPMcommand=", 0);
        }
        telemetry.addData("pollenRPMGain=", "%.2f", pollenShooterRPMGain);
        telemetry.addData("nectarRPMGain=", "%.2f", nectarShooterRPMGain);
        double rawRpm = pollenShooter.getVelocity() * 60 / 28;
        pollenFilteredShooterRpm += SHOOTER_RPM_FILTER_ALPHA * (rawRpm - pollenFilteredShooterRpm);
        telemetry.addData("pollenRPMActual=", pollenFilteredShooterRpm);
        rawRpm = nectarShooter.getVelocity() * 60 / 28;
        nectarFilteredShooterRpm += SHOOTER_RPM_FILTER_ALPHA * (rawRpm - nectarFilteredShooterRpm);
        telemetry.addData("nectarRPMActual=", nectarFilteredShooterRpm);
        telemetry.addData("Right Front Pwr=",frontRightDrive.getPower());
        telemetry.addData("Left Front Pwr=",frontLeftDrive.getPower());
        telemetry.addData("Right Rear Pwr=",backRightDrive.getPower());
        telemetry.addData("Left Rear Pwr=",backLeftDrive.getPower());

        telemetry.update();
    }

    /**
     * Robot-oriented driving: the left stick moves the robot relative to where it is
     * pointing, and the right stick X turns the robot.
     */
    private void driveRobotOriented() {
        double robotAxial = -gamepad1.left_stick_y;      // +1 = drive forward
        double robotStrafeLeft = -gamepad1.left_stick_x; // +1 = strafe left
        double yaw = -gamepad1.right_stick_x;            // +1 = turn left (stick right turns right)

        // Combine joystick requests for Mecanum wheel powers
        double frontLeftPower = robotAxial - robotStrafeLeft - yaw;
        double frontRightPower = robotAxial + robotStrafeLeft + yaw;
        double backLeftPower = robotAxial + robotStrafeLeft - yaw;
        double backRightPower = robotAxial - robotStrafeLeft + yaw;

        // Normalize powers so no motor exceeds 100%
        double max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
        max = Math.max(max, Math.abs(backLeftPower));
        max = Math.max(max, Math.abs(backRightPower));

        if (max > 1.0) {
            frontLeftPower /= max;
            frontRightPower /= max;
            backLeftPower /= max;
            backRightPower /= max;
        }

        // Demo: cut max drive and turn power in half
        frontLeftPower *= DEMO_DRIVE_POWER_SCALE;
        frontRightPower *= DEMO_DRIVE_POWER_SCALE;
        backLeftPower *= DEMO_DRIVE_POWER_SCALE;
        backRightPower *= DEMO_DRIVE_POWER_SCALE;

        // Send power to drive motors
        frontLeftDrive.setPower(frontLeftPower);
        frontRightDrive.setPower(frontRightPower);
        backLeftDrive.setPower(backLeftPower);
        backRightDrive.setPower(backRightPower);
    }

    // Moves the flower bar to STOWED or GATHERING and remembers the state
    private void setFlowerBar(int state) {
        flowerBarState = state;
        if (state == FLOWER_BAR_STOWED) {
            flowerBar.setPosition(flowerBarStowedPosition);
        } else {
            flowerBar.setPosition(flowerBarGatheringPosition);
        }
    }

    private String flowerBarStateName() {
        if (flowerBarState == FLOWER_BAR_STOWED) return "STOWED";
        return "GATHERING";
    }

    // Debounce function for button toggles
    private boolean isPressed(boolean currentState, int buttonIndex) {
        double now = runtime.milliseconds();
        if (currentState && !buttonLastState[buttonIndex] && (now - buttonLastPressTime[buttonIndex] > 100)) {
            buttonLastState[buttonIndex] = true;
            buttonLastPressTime[buttonIndex] = now;
            return true;
        }
        if (!currentState) {
            buttonLastState[buttonIndex] = false;
        }
        return false;
    }
}
