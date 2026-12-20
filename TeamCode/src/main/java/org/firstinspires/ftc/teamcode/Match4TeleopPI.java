package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/*
 * Match4TeleopPI
 * --------------------------------------------------------------------------------
 * Copy of Match4Teleop with a PI heading hold (floor + P + I, with
 * 1 deg / 2 deg hysteresis) in place of the fixed 0.17 minimum turn power.
 * See "Heading correction tuning (PI version)" below.
 *
 * Single unified TeleOp OpMode for Match 3 with Limelight 3D Auto-Aiming.
 *
 * B-BUTTON AUTO-AIM:
 *   - Primary: Uses Limelight 3D pose (llResult.getBotpose()) to align heading
 *   - Fallback: If no valid Limelight target is seen, seamlessly falls back to
 *               Pinpoint field odometry calculation.
 *
 * NECTAR RAMP GATE (NectarRampGate): opens the nectar hopper gate only for nectar seen by the
 *   wall color sensor; gamepad2 X toggles the gate by hand.
 *
 * PINPOINT RESEED: gamepad1 BACK. First put the intake flat against the alliance wall (X = -72 side)
 *   with the left front wheel touching the Flower 2 base, and stop. One long rumble = reseeded;
 *   three short = not reseeded (robot moving, Pinpoint lost, or it didn't take). See RESEED_X_INCHES.
 *
 * FLOWER BAR (V3 robot, servo "flowerBar"):
 *   - gamepad2 right bumper: toggle STOWED <-> GATHERING
 *   - Starts STOWED. The driver manages it. The intake can run with the bar STOWED.
 *
 * STATUS LED (goBILDA 3118-0808-0002 RGB indicator light, configured as a Servo named "statusLED"):
 *   Ball counts come from the wall color sensor (every ball crosses it): nectar = confirmed nectar,
 *   pollen = every other ball. Opening a launcher gate sets that launcher's count to 0.
 *   - RED:   intake on and 4 or more balls counted (hoppers full)
 *   - SOLID GREEN: ready to shoot (open the gates) - intake off (any ball count, even 0), target distance
 *            between 29" and 50", aimed (below), and both launchers at their RPM
 *   - BLINKING GREEN (0.25 s on / 0.25 s off): aim and distance good, but something else is not
 *            ready yet (B can be released)
 *   Aimed comes only from the heading controller: B held = SETTLED on the B aim; after B is released =
 *   it was settled at release and is still settled holding that heading (right stick clears it).
 *   - OFF:   otherwise
 *   Before PLAY (INIT loop): solid alliance color - RED, BLUE, or GREEN for NONE. The rules above
 *   start when PLAY is pressed.
 * --------------------------------------------------------------------------------
 */

@TeleOp(name="Match4TeleopPI", group="Linear OpMode")
public class Match4TeleopPI extends LinearOpMode {

    // Declare OpMode members for hardware.
    private ElapsedTime runtime = new ElapsedTime();
    private static final boolean DEBUG_TELEMETRY = false; // true = all engineering lines; false = short driver view
    private static final double LOOP_MS = 40;  // loop held to this (NectarRampGate was tuned at 40 ms loops)
    private double avgLoopMs = 0, lastLoopStart = 0;
    private double avgWorkMs = 0, maxWorkMs = 0; // loop time before the LOOP_MS wait (the real work)
    private int loopCount = 0, slowLoops = 0;      // loops counted after the first 2 s, and how many had work over LOOP_MS
    // Time of each part of the loop (ms, averaged), to find what is slow
    private double avgDriveMs = 0, avgMechMs = 0, avgGateMs = 0, avgTelemMs = 0;
    // Last commands sent, kept here so telemetry does not read them back from the hubs (each read ~1-3 ms)
    private double frontLeftCmd = 0, frontRightCmd = 0, backLeftCmd = 0, backRightCmd = 0;
    private int pollenVelocitySent = Integer.MIN_VALUE, nectarVelocitySent = Integer.MIN_VALUE;
    private static final double SHOOTER_RESEND_RPM = 5;  // resend shooter velocity only if the command changed this much
                                                        // (distance noise makes tiny changes every loop)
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
    private NectarRampGate nectarRampGate = null; // wall + gate color sensors and nectarHopperGateServo
    private Servo     statusLed          = null;  // goBILDA RGB indicator light (null if not in the configuration)

    // Status LED (goBILDA 3118-0808-0002): the servo position picks the color
    private static final double LED_OFF = 0.0;
    private static final double LED_RED = 0.279;
    private static final double LED_GREEN = 0.500;
    private static final double LED_BLUE = 0.611;
    private static final int    LED_FULL_BALL_COUNT = 4;        // red at this many balls with the intake on
    private static final double LED_READY_MIN_DIST_INCHES = 29.0; // green only when target distance is between these
    private static final double LED_READY_MAX_DIST_INCHES = 50.0;
    private static final double LED_READY_RPM_TOLERANCE = 20.0;   // green only when each launcher's smoothed RPM is this close to its command
    private static final double LED_READY_RPM_HOLD_MS = 300;      // ... for this long in a row
    private double ledRpmInRangeSinceMs = -1;                     // -1 = not in range now
    private static final double LED_BLINK_HALF_PERIOD_SEC = 0.25; // blinking green: 0.25 s on, 0.25 s off
    private int pollenCount = 0, nectarCount = 0;   // balls in each hopper (from the wall sensor)
    private int lastWallBallCount = 0, lastWallNectarCount = 0;
    // LED aim check uses only the heading controller (never the goal heading - it can disagree with the Limelight aim):
    //   B held:     aimed = heading controller SETTLED on the B aim (TAGS, PINPOINT or TAGS HELD)
    //   B released: aimed = B was settled at the moment of release AND the controller is still settled
    //               holding that heading. Using the right stick clears it until the next B press.
    private boolean ledAimReady = false;
    private boolean bAimSettled = false;            // settled on the B aim on the last loop B was held
    private String ledState = "OFF";                // telemetry
    private double lastLedPosition = LED_OFF;


    // goBILDA Pinpoint Odometry Computer & Limelight 3A
    private GoBildaPinpointDriver pinpoint = null;
    private Limelight3A limelight = null;
    private String allianceColor = "NONE"; // "RED", "BLUE", or "NONE"
    private boolean allianceFromAuto = false; // true if the alliance color was loaded from Autonomous (even if "NONE")

    // Shooter RPM scales with distance to goal:
    //   RPM = RPMGain * RPMSlope * distance(inches) + RPMOffset
    // The gamepad2 dpad adjusts the gain (1.0 = use the slope as-is).
    private double pollenShooterRPMSlope = 3.3;
    private double pollenShooterRPMOffset = 2511.3-15.0;  // ~2615 RPM at 36 in (was 2400, match 2 data was 2366)
    private double pollenShooterRPMGain = 1.0;
    private double nectarShooterRPMSlope = 3.6;
    private double nectarShooterRPMOffset = 2570;  // ~2700 RPM at 36 in (nectar needs higher RPM than pollen; was 2441.3 with slope 3.3)
    private double nectarShooterRPMGain = 1.0;
    private static final double SHOOTER_RPM_GAIN_STEP = 0.1; // rpm slope gain change per dpad press about 10rpm per press
    private static final double SHOOTER_RPM_MAX_DISTANCE_INCHES = 65.0; // distance used in RPM calculation is limited to this

    private int pollenShooterSpeed = 2366 * 28 / 60; // RPM converted to ticks/sec (recomputed every loop from distance)
    private int nectarShooterSpeed = 2366 * 28 / 60; // RPM converted to ticks/sec (recomputed every loop from distance)
    private boolean shooteron = false;
    private double nectarFilteredShooterRpm = 0;
    private double pollenFilteredShooterRpm = 0;
    // Smoothing time constant in seconds: higher = smoother/slower to settle. Uses the measured loop time, so it
    // smooths the same in the autos (~30-35 ms loops) and TeleOp (40 ms). Was 0.15 per loop (about the same).
    private static final double SHOOTER_RPM_FILTER_SEC = 0.20;
    private long lastRpmFilterNs = 0;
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
    private final int BTN_G1_BACK = 9;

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

    private final double[] buttonLastPressTime = new double[11];
    private final boolean[] buttonLastState = new boolean[11];

    // Pinpoint Pod Offsets (in Inches)
    private double xPodOffsetInches = -3.123; // X pod offset + is left sideways from robot center (DriveTunerV3 Mode 0, 12-17; was -3.600)
    private double yPodOffsetInches = -6.429; // Y pod offset + is forward from robot center (DriveTunerV3 Mode 0, 12-17; was -6.500)

    private double laucherToRobotCenterX=-9.0;
    private double laucherToRobotCenterY=0.0;  //was -4.0 on match2 robot

    private double targetHeading = 0.0;
    private double targetDistanceInches = 0.0; // Global target distance to hive opening (in inches)
    private double goalHeading = 0.0; // Pinpoint-calculated heading to aim the launcher at the goal (radians), updated every loop

    // Limelight correction of the Pinpoint position (used for the goal heading and the shooter distance).
    //   Every loop with a good Limelight reading (B held or not), the difference between where the Limelight
    //   and the Pinpoint put the launcher exit is stored as an X/Y offset, smoothed. Pinpoint position + offset
    //   is used for the goal heading and distance every loop. The offset is the Pinpoint's drift, so it is never
    //   reset to 0 during TeleOp - each good reading only moves it. Bad readings are ignored.
    //   The shooter distance always uses the corrected Pinpoint (never the Limelight directly).
    //   The Limelight steers directly only while B is held with a good reading.
    private static final double LL_OFFSET_SMOOTHING = 0.10;           // each good reading moves the offset this fraction toward the new value
    private static final double LL_OFFSET_MAX_INCHES = 12.0;          // a reading farther than this from the Pinpoint is ignored (bad frame or wrong hive)
    private static final double LL_OFFSET_MAX_SPEED_IN_PER_SEC = 6.0; // no offset update while driving faster than this (camera delay)
    // Pinpoint reseed (gamepad1 BACK): robot center with the intake flat on the Flower 2 wall and the left
    //   front wheel touching the Flower 2 base. Same contact as Start 3 at Flower 1 (Match3Start3FlowerAutoV3).
    //   The same numbers work for both alliances, like the autos.
    private static final double RESEED_X_INCHES = -71.0 + 9.0;         // -62: wall + half the robot length
    private static final double RESEED_Y_INCHES = -24.0 + 3.0 + 9.0;   // -12: flower center + half the 6 in. base + half the robot width
    private static final double RESEED_HEADING_DEGREES = 180.0;        // facing the wall
    private static final double RESEED_MAX_SPEED_IN_PER_SEC = 3.0;     // moving faster than this = press ignored
    private static final long   RESEED_WAIT_MS = 250;                   // drive stopped this long so the Pinpoint takes the new position
    private String reseedStatus = "not used";                          // telemetry

    private double llOffsetX = 0.0;          // inches, added to the Pinpoint launcher exit position
    private double llOffsetY = 0.0;
    private int llOffsetUpdates = 0;         // good readings used for the offset (telemetry)
    private boolean llReadingGood = false;   // the Limelight gave a good reading this loop
    private double llHeading = Double.NaN;   // robot heading that aims the launcher at the hive, from this loop's reading
    private double llDistanceInches = 0.0;   // launcher exit to hive opening center, from this loop's reading
    private boolean rightStickWasActive = false; // tracks deadzone state last loop, to detect the release edge
    private boolean limelightAimLocked = false; // true once a steady Limelight aim was taken during the current B press
    private String aimMethod = "OFF"; // which data the B-aim used this loop: OFF, PINPOINT, TAGS, or TAGS HELD (shown in telemetry)
    private static final double LIMELIGHT_MAX_TURN_RATE_DEG_PER_SEC = 20.0; // only trust Limelight when turning slower than this (motion blur)
    // Heading correction tuning (PI version).
    //   Turn power while correcting = sign(error) * MIN_TURN_POWER + Kp * error + I - Kd * turn speed,
    //   capped at the max turn power. D brakes as the robot nears the target so it doesn't coast past it.
    //   Settles (power exactly 0, so BRAKE holds) once error < HEADING_SETTLE_DEGREES, and stays settled
    //   until error > HEADING_TOLERANCE_DEGREES (hysteresis - stops the jitter at the 2 deg edge).
    //   I only builds inside HEADING_I_ZONE_DEGREES; outside it I is frozen (kept, not reset) so a robot
    //   pushing us further off target does not knock out the extra holding power.
    //   I resets to 0 when settled and when the error changes sign.
    //   Crossed = settled: passing the target and landing within the outer band also settles.
    private static final double MIN_TURN_POWER = 0.15; // floor added to every correction (0.17 measured static friction)
    private static final double MAX_TURN_POWER = 0.4;  // base correction power ceiling, reached by ~14 deg error
    private static final double HEADING_KP = 1.0;      // power per radian of error (10 deg -> 0.15 + 0.17 = 0.32)
    private static final double HEADING_KI = 13.0;     // I build rate, power per (radian * second): ~+0.1 after 0.3 s stuck at 1.5 deg
    private static final double HEADING_KD = 0.12;   // power per rad/s of turn speed (TeleopAimTuner auto tune, 12-18; was 0.0946); not scaled by stick/B
    private static final double HEADING_I_MAX = 0.10;  // the stored I is clipped to +/- this
    private static final double HEADING_I_ZONE_DEGREES = 4.0;    // I only builds when error is inside this
    private static final double HEADING_SETTLE_DEGREES = 1.0;    // inner band: settle here, power 0, I reset
    private static final double HEADING_TOLERANCE_DEGREES = 2.0; // outer band: once settled, start correcting again past this
    private static final double HEADING_MAX_DT_SEC = 0.1;        // limits the I time step after a long pause (e.g. first loop)
    private boolean headingSettled = false; // true while inside the hysteresis band and holding still
    private double headingI = 0.0;          // integrator, stored as turn power
    private double lastHeadingErrorSign = 0.0;
    private double lastHeadingTimeSec = -1.0;
    private double lastYaw = 0.0;           // last turn power sent (for telemetry)
    private boolean pinpointLost = false;    // the last Pinpoint read failed (see pinpointReadOk)
    private int pinpointDropouts = 0;        // dropouts since INIT (telemetry)
    private double lastGoodHeading = 0.0;    // radians, used for field-oriented driving during a dropout
    private static final double MAX_TURN_AGGRESSION = 1.5; // pushing the stick to full deflection scales gain/ceiling up to this factor (reaches full motor power)
    private static final double B_AIM_STICK_EQUIVALENT = 0.75; // while B is held, Kp is scaled as if the right stick were pushed this far
    private static final double B_AIM_MAX_TURN_POWER = 0.90;   // turn power ceiling while B is held (TeleopAimTuner auto tune, 12-18; was 0.80). Needs HEADING_KD: without D this much power overshoots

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
        nectarRampGate = new NectarRampGate(hardwareMap);   // starts with the gate closed
        statusLed = hardwareMap.tryGet(Servo.class, "statusLED"); // optional: TeleOp still runs without it
        if (statusLed != null) statusLed.setPosition(LED_OFF);

        // Bulk caching: motor velocity reads on a hub share one bulk read instead of one read each
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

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

        //pollenShooter.setVelocityPIDFCoefficients(350, 0, 0, 12.6);
        pollenShooter.setVelocityPIDFCoefficients(350, 0, 0, 12.8);
        pollenShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pollenShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        nectarShooter.setVelocityPIDFCoefficients(350, 0, 0, 12.8);
        nectarShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        nectarShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Initialize Limelight 3A (Pipeline 0 sees all tags, used to detect alliance color)
        try {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            limelight.pipelineSwitch(0);
            limelight.start();
        } catch (Exception e) {
            telemetry.addData("Limelight Warning", "Limelight hardware not found: " + e.getMessage());
        }

        // Retrieve saved end-of-autonomous pose from PoseStorage or default to Start 1 position
        Pose2D startPose;
        String initStatus;
        if (PoseStorage.hasValidPose) {
            startPose = PoseStorage.currentPose;
            // Use Autonomous' alliance color. If it is "NONE" the camera will not be used.
            allianceColor = PoseStorage.allianceColor;
            allianceFromAuto = true;
            selectAlliancePipeline();
            PoseStorage.hasValidPose = false; // Reset so next un-linked run defaults
            initStatus = "Initialized - Loaded Pose from Autonomous";
        } else {
            // Default Start 1 Position (-9.5 in, -62.0 in, -90.0 deg)
            startPose = new Pose2D(DistanceUnit.INCH, -9.5, -62.0, AngleUnit.DEGREES, -90.0);
            initStatus = "Initialized - Using Default Start 1 Position";
        }

        targetHeading = startPose.getHeading(AngleUnit.RADIANS);
        lastGoodHeading = targetHeading;

        // Initialize goBILDA Pinpoint with starting pose
        initPinpoint(xPodOffsetInches, yPodOffsetInches,
                     startPose.getX(DistanceUnit.INCH),
                     startPose.getY(DistanceUnit.INCH),
                     startPose.getHeading(AngleUnit.DEGREES));

        // Display repeating position telemetry during INIT phase until driver presses START
        while (!isStarted() && !isStopRequested()) {
            pinpoint.update();
            pinpointReadOk(); // counts dropouts for telemetry

            // Keep goal heading and distance telemetry accurate during INIT
            Pose2D initPose = pinpoint.getPosition();
            goalHeading = calculateHeadingForLauncherAim(initPose.getX(DistanceUnit.INCH), initPose.getY(DistanceUnit.INCH), initPose.getHeading(AngleUnit.RADIANS));

            // No alliance color from Autonomous - detect it here. Limelight data comes and goes
            // during INIT, so keep the last color seen instead of resetting to "NONE" on a missed frame.
            if (!allianceFromAuto) {
                String seenAlliance = detectAllianceColor();
                if (!seenAlliance.equals("NONE")) {
                    allianceColor = seenAlliance;
                }
            }

            showAllianceLed();
            updateTelemetry(initStatus);
            sleep(20);
        }

        waitForStart();
        runtime.reset();

        // Alliance color is now final
        if (allianceColor.equals("NONE")) {
            // No good camera data - don't use the Limelight at all; B-aim uses Pinpoint only
            if (limelight != null) {
                limelight.stop();
                limelight = null;
            }
        } else if (!allianceFromAuto) {
            // Switch Limelight to only see our alliance's tags
            selectAlliancePipeline();
        }

        // Run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {
            // Loop timing: NectarRampGate counts sensor readings, tuned at LOOP_MS loops (NectarRampGateTest)
            double loopStart = runtime.milliseconds();
            double loopMs = loopStart - lastLoopStart;
            avgLoopMs = avgLoopMs == 0 ? loopMs : avgLoopMs * 0.95 + loopMs * 0.05;
            lastLoopStart = loopStart;

            // Drive the chassis using field-oriented controls
            driveFieldOriented();
            double tDrive = runtime.milliseconds();

            // Intake control
            double intakePower;
            if (gamepad1.right_trigger > .2) {
                intakePower = gamepad1.right_trigger;
            } else {
                intakePower = -gamepad1.left_trigger;
            }
            intake.setPower(intakePower);

            //If intake then on gate off. (uses the commanded power: intake.getPower() is a hub read)
            if (Math.abs(intakePower)>.2){
                pollenGate.setPosition(pollenGateClosed);
                nectarGate.setPosition(nectarGateClosed);
                pollenGateBlocked = true;  // keep gate toggles in sync with the closed gates
                nectarGateBlocked = true;
            }

            // Shooter RPM gain adjustments (gain multiplies the RPM-vs-distance slope)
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

            // Recompute shooter speeds from distance to goal every loop
            // Distance used for RPM is capped at SHOOTER_RPM_MAX_DISTANCE_INCHES
            double rpmDistanceInches = Math.min(targetDistanceInches, SHOOTER_RPM_MAX_DISTANCE_INCHES);
            double pollenShooterRPM = pollenShooterRPMGain * pollenShooterRPMSlope * rpmDistanceInches + pollenShooterRPMOffset;
            double nectarShooterRPM = nectarShooterRPMGain * nectarShooterRPMSlope * rpmDistanceInches + nectarShooterRPMOffset;
            pollenShooterSpeed = (int) (pollenShooterRPM * 28 / 60); // RPM converted to ticks/sec
            nectarShooterSpeed = (int) (nectarShooterRPM * 28 / 60); // RPM converted to ticks/sec
            // setVelocity() is sent to the hub every call, so only send it when the speed has changed
            int pollenTarget = shooteron ? pollenShooterSpeed : 0;
            int nectarTarget = shooteron ? nectarShooterSpeed : 0;
            if (Math.abs((double) pollenTarget - pollenVelocitySent) * 60.0 / 28 >= SHOOTER_RESEND_RPM
                    || (pollenTarget == 0 && pollenVelocitySent != 0)) {
                pollenShooter.setVelocity(pollenTarget);
                pollenVelocitySent = pollenTarget;
            }
            if (Math.abs((double) nectarTarget - nectarVelocitySent) * 60.0 / 28 >= SHOOTER_RESEND_RPM
                    || (nectarTarget == 0 && nectarVelocitySent != 0)) {
                nectarShooter.setVelocity(nectarTarget);
                nectarVelocitySent = nectarTarget;
            }

            // Pinpoint reseed against the wall and Flower 2 base
            if (isPressed(gamepad1.back, BTN_G1_BACK)) {
                reseedPinpoint();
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

            double tMech = runtime.milliseconds();

            // Nectar hopper gate: automatic, gamepad2 X toggles it by hand
            nectarRampGate.update(runtime.milliseconds(), gamepad2.x);
            updateBallCounts();
            updateStatusLed(intakePower);
            double tGate = runtime.milliseconds();

            // Telemetry feedback
            updateTelemetry("Running");
            double tTelem = runtime.milliseconds();
            avgDriveMs += 0.05 * ((tDrive - loopStart) - avgDriveMs);
            avgMechMs  += 0.05 * ((tMech - tDrive) - avgMechMs);
            avgGateMs  += 0.05 * ((tGate - tMech) - avgGateMs);
            avgTelemMs += 0.05 * ((tTelem - tGate) - avgTelemMs);

            // Hold the loop to LOOP_MS (same as NectarRampGateTest) so the gate's reading counts match the tuning
            double workMs = runtime.milliseconds() - loopStart;
            avgWorkMs = avgWorkMs == 0 ? workMs : avgWorkMs * 0.95 + workMs * 0.05;
            if (loopStart > 2000) {                       // skip the first slow loops
                maxWorkMs = Math.max(maxWorkMs, workMs);
                loopCount++;
                if (workMs > LOOP_MS) slowLoops++;
            }
            double remaining = loopStart + LOOP_MS - runtime.milliseconds();
            if (remaining > 1) sleep((long) remaining);
        }
    }

    /**
     * Ball counts from the wall color sensor (every ball crosses it on the way onto the ramp).
     * Nectar = nectar confirmed at the wall; pollen = every other ball. A nectar is first counted as
     * pollen when it comes into view and moves to nectar when confirmed (~100 ms later).
     * An open launcher gate holds that launcher's count at 0.
     */
    private void updateBallCounts() {
        int wallBalls = nectarRampGate.getWallBallCount();
        int wallNectar = nectarRampGate.getWallNectarCount();
        int newBalls = wallBalls - lastWallBallCount;
        int newNectar = wallNectar - lastWallNectarCount;
        lastWallBallCount = wallBalls;
        lastWallNectarCount = wallNectar;

        nectarCount += newNectar;
        pollenCount = Math.max(0, pollenCount + newBalls - newNectar);

        if (!pollenGateBlocked) pollenCount = 0;   // pollen launcher gate open: pollen hopper is being emptied
        if (!nectarGateBlocked) nectarCount = 0;   // nectar launcher gate open: nectar hopper is being emptied
    }

    /**
     * Status LED before PLAY: solid alliance color (RED, BLUE, or GREEN for NONE).
     * Sent every INIT loop. lastLedPosition is kept in step so the PLAY rules send only changes.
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
            lastLedPosition = ledPosition;
        }
    }

    /** Share of the new RPM reading to use this loop, from the time since the last loop. Call once per loop. */
    private double shooterRpmFilterAlpha() {
        long nowNs = System.nanoTime();
        double dtSec = lastRpmFilterNs == 0 ? 0.035 : (nowNs - lastRpmFilterNs) / 1e9;
        lastRpmFilterNs = nowNs;
        return 1.0 - Math.exp(-dtSec / SHOOTER_RPM_FILTER_SEC);
    }

    /**
     * Status LED: RED = intake on with 4+ balls; SOLID GREEN = ready to shoot (open the gates);
     * BLINKING GREEN = aim and distance good but something else not ready (B can be released); otherwise OFF.
     * The shooter RPMs are the filtered values from the last telemetry update (one loop old).
     */
    private void updateStatusLed(double intakePower) {
        boolean intakeOn = Math.abs(intakePower) > .2;   // same test that closes the launcher gates
        int totalBalls = pollenCount + nectarCount;

        double pollenCmdRpm = pollenShooterSpeed * 60.0 / 28;
        double nectarCmdRpm = nectarShooterSpeed * 60.0 / 28;
        boolean rpmInRange = shooteron
                && Math.abs(pollenFilteredShooterRpm - pollenCmdRpm) <= LED_READY_RPM_TOLERANCE
                && Math.abs(nectarFilteredShooterRpm - nectarCmdRpm) <= LED_READY_RPM_TOLERANCE;
        if (!rpmInRange) {
            ledRpmInRangeSinceMs = -1;
        } else if (ledRpmInRangeSinceMs < 0) {
            ledRpmInRangeSinceMs = runtime.milliseconds();
        }
        boolean rpmReady = rpmInRange && runtime.milliseconds() - ledRpmInRangeSinceMs >= LED_READY_RPM_HOLD_MS;
        boolean distanceReady = targetDistanceInches > LED_READY_MIN_DIST_INCHES
                && targetDistanceInches < LED_READY_MAX_DIST_INCHES;
        boolean aimReady = ledAimReady;   // from the heading controller (see driveFieldOriented)

        double ledPosition;
        if (intakeOn && totalBalls >= LED_FULL_BALL_COUNT) {
            ledPosition = LED_RED;
            ledState = "RED (full)";
        } else if (!intakeOn && distanceReady && aimReady && rpmReady) {   // no ball count required
            ledPosition = LED_GREEN;
            ledState = "GREEN (ready - open gates)";
        } else if (distanceReady && aimReady) {
            // Aim and distance good, something else not ready yet: blink (B can be released)
            boolean blinkOn = ((long) (runtime.seconds() / LED_BLINK_HALF_PERIOD_SEC)) % 2 == 0;
            ledPosition = blinkOn ? LED_GREEN : LED_OFF;
            ledState = "BLINK GREEN (aimed)";
        } else {
            ledPosition = LED_OFF;
            ledState = "OFF";
        }
        // Only send a change (each setPosition goes to the hub)
        if (statusLed != null && ledPosition != lastLedPosition) {
            statusLed.setPosition(ledPosition);
            lastLedPosition = ledPosition;
        }
    }

    /**
     * Updates telemetry data for Pinpoint pose, target heading, shooter speed, and status.
     * @param status Current status message
     */
    private void updateTelemetry(String status) {
        // Shooter speeds (actual is read from the hub, filtered)
        int pollenCmdRpm = shooteron ? pollenShooterSpeed * 60 / 28 : 0;
        int nectarCmdRpm = shooteron ? nectarShooterSpeed * 60 / 28 : 0;
        double rpmAlpha = shooterRpmFilterAlpha();
        double rawRpm = pollenShooter.getVelocity() * 60 / 28;
        pollenFilteredShooterRpm += rpmAlpha * (rawRpm - pollenFilteredShooterRpm);
        double pollenRawRpm = rawRpm;
        rawRpm = nectarShooter.getVelocity() * 60 / 28;
        nectarFilteredShooterRpm += rpmAlpha * (rawRpm - nectarFilteredShooterRpm);

        // FTC Dashboard graph (Graph tab): launcher RPM every loop. Raw (unfiltered) actual RPM shows the
        // dip when a ball goes through and the recovery. Over USB: adb forward tcp:8080 tcp:8080 and
        // tcp:8000 tcp:8000, then http://localhost:8080/dash. Nothing happens if no laptop is connected.
        FtcDashboard dashboard = FtcDashboard.getInstance();
        if (dashboard != null) {
            TelemetryPacket packet = new TelemetryPacket();
            packet.put("pollen cmd rpm", pollenCmdRpm);
            packet.put("pollen actual rpm", pollenRawRpm);
            packet.put("nectar cmd rpm", nectarCmdRpm);
            packet.put("nectar actual rpm", rawRpm);
            packet.put("target dist in", targetDistanceInches);
            dashboard.sendTelemetryPacket(packet);
        }

        String limelightStatus = "OFF";
        if (limelight != null) {
            LLResult llResult = limelight.getLatestResult();
            limelightStatus = (llResult != null && llResult.isValid())
                    ? "LOCKED (" + llResult.getBotposeTagCount() + " tags)" : "Searching...";
        }

        // ---- Driver view ----
        telemetry.addData("Status", status);
        telemetry.addData("Alliance / Aim", "%s%s   aim %s   tags %s", allianceColor,
                allianceFromAuto ? " (Auto)" : "", aimMethod, limelightStatus);
        telemetry.addData("Target dist", "%.1f in", targetDistanceInches);
        telemetry.addData("Pollen RPM", "cmd %d  actual %.0f  gain %.2f", pollenCmdRpm, pollenFilteredShooterRpm, pollenShooterRPMGain);
        telemetry.addData("Nectar RPM", "cmd %d  actual %.0f  gain %.2f", nectarCmdRpm, nectarFilteredShooterRpm, nectarShooterRPMGain);
        Pose2D pose = pinpoint.getPosition();
        telemetry.addData("Pose", "X %.1f  Y %.1f in   heading %.1f deg",
                pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH), pose.getHeading(AngleUnit.DEGREES));
        telemetry.addData("Pinpoint", "%s   dropouts %d", pinpointLost ? "LOST" : "OK", pinpointDropouts);
        telemetry.addData("Reseed", reseedStatus);
        telemetry.addData("Heading target / goal", "%.1f / %.1f deg",
                Math.toDegrees(targetHeading), Math.toDegrees(goalHeading));
        telemetry.addData("Status LED", "%s   balls %d (pollen %d  nectar %d)   aim %s",
                statusLed == null ? "NOT CONFIGURED" : ledState, pollenCount + nectarCount, pollenCount, nectarCount,
                ledAimReady ? "OK" : "--");
        telemetry.addData("Turn hold","%s   pwr %.3f   I %.3f", headingSettled ? "SETTLED" : "CORRECTING", lastYaw, headingI);
        telemetry.addData("LL offset", "X %.1f  Y %.1f in   (%d updates)", llOffsetX, llOffsetY, llOffsetUpdates);
        telemetry.addData("Loop", "work avg %.1f  max %.1f ms   slow %d of %d", avgWorkMs, maxWorkMs, slowLoops, loopCount);

        // ---- Engineering lines ----
        if (DEBUG_TELEMETRY) {
            telemetry.addLine();
            telemetry.addData("Loop period", "%.1f ms (target %.0f)", avgLoopMs, LOOP_MS);
            telemetry.addData("Work split", "drive %.1f  mech %.1f  gate %.1f  telem %.1f ms",
                    avgDriveMs, avgMechMs, avgGateMs, avgTelemMs);
            telemetry.addData("Flower Bar", flowerBarStateName());
            // Last commanded powers (getPower() would read each one back from the hub)
            telemetry.addData("Drive pwr", "FL %.2f  FR %.2f  BL %.2f  BR %.2f",
                    frontLeftCmd, frontRightCmd, backLeftCmd, backRightCmd);
            nectarRampGate.addTelemetry(telemetry);
        }

        telemetry.update();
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
     * Sets the Pinpoint to the known Flower 2 wall position (RESEED_...), waits RESEED_WAIT_MS with the drive
     * stopped for it to take effect, then reads it back to check. Ignored if the robot is moving or the
     * last Pinpoint read failed. Also clears the Limelight X/Y offset (it was correcting the old position; the
     * next good tag reading starts it again) and holds the new heading so the robot doesn't turn.
     */
    private void reseedPinpoint() {
        double speedInPerSec = Math.hypot(pinpoint.getVelX(DistanceUnit.INCH), pinpoint.getVelY(DistanceUnit.INCH));
        if (pinpointLost || speedInPerSec > RESEED_MAX_SPEED_IN_PER_SEC) {
            reseedStatus = pinpointLost ? "IGNORED - Pinpoint lost" : "IGNORED - robot moving";
            gamepad1.rumbleBlips(3);
            return;
        }
        Pose2D old = pinpoint.getPosition();
        frontLeftDrive.setPower(0);   // hold still (BRAKE) until the new position is in
        frontRightDrive.setPower(0);
        backLeftDrive.setPower(0);
        backRightDrive.setPower(0);
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, RESEED_X_INCHES, RESEED_Y_INCHES,
                AngleUnit.DEGREES, RESEED_HEADING_DEGREES));
        sleep(RESEED_WAIT_MS);

        // Read it back: did the Pinpoint take it?
        pinpoint.update();
        boolean readOk = pinpointReadOk();
        Pose2D now = pinpoint.getPosition();
        if (!readOk
                || Math.hypot(now.getX(DistanceUnit.INCH) - RESEED_X_INCHES, now.getY(DistanceUnit.INCH) - RESEED_Y_INCHES) > 1.0
                || Math.abs(AngleUnit.normalizeDegrees(now.getHeading(AngleUnit.DEGREES) - RESEED_HEADING_DEGREES)) > 2.0) {
            reseedStatus = "FAILED - press again";
            if (readOk) targetHeading = now.getHeading(AngleUnit.RADIANS);   // don't turn
            gamepad1.rumbleBlips(3);
            return;
        }

        targetHeading = Math.toRadians(RESEED_HEADING_DEGREES);
        lastGoodHeading = targetHeading;
        headingSettled = true;
        headingI = 0;
        lastHeadingErrorSign = 0;
        bAimSettled = false;
        llOffsetX = 0;
        llOffsetY = 0;
        llOffsetUpdates = 0;

        reseedStatus = String.format(java.util.Locale.US, "DONE - was off X %.1f  Y %.1f in  %.1f deg",
                old.getX(DistanceUnit.INCH) - RESEED_X_INCHES, old.getY(DistanceUnit.INCH) - RESEED_Y_INCHES,
                AngleUnit.normalizeDegrees(old.getHeading(AngleUnit.DEGREES) - RESEED_HEADING_DEGREES));
        gamepad1.rumble(500);
    }

    /**
     * Handles field-oriented driving calculations and updates chassis motor powers.
     */
    private void driveFieldOriented() {
        // Update Pinpoint odometer & IMU readings
        pinpoint.update();
        if (!pinpointReadOk()) {
            // Heading unknown: keep driving with the last good heading, but don't turn. Everything below
            // (aim target, distance, heading hold, LED aim) keeps its last values until the next good read.
            lastYaw = 0;
            driveField(lastGoodHeading, 0);
            return;
        }
        Pose2D pose = pinpoint.getPosition();
        double robotHeading = pose.getHeading(AngleUnit.RADIANS);
        lastGoodHeading = robotHeading;

        // Read the Limelight every loop (B held or not): gives this loop's aim and distance when the
        // reading is good, and keeps the Pinpoint X/Y offset up to date
        double turnRateDegPerSec = Math.abs(pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
        double speedInPerSec = Math.hypot(pinpoint.getVelX(DistanceUnit.INCH), pinpoint.getVelY(DistanceUnit.INCH));
        readLimelight(pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH), robotHeading, turnRateDegPerSec, speedInPerSec);

        // Always calculate heading and distance to the goal from the Pinpoint position + Limelight offset, so the
        // shooter RPM tracks distance all the time. The heading is only used for steering while B is held.
        // (also sets targetDistanceInches: the shooter distance is always the corrected Pinpoint distance -
        // smooth, no camera delay while driving, and no jump when tags come and go)
        goalHeading = calculateHeadingForLauncherAim(pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH), robotHeading);

        // Right stick sets absolute target heading (UP = 0 rad, LEFT = +PI/2, DOWN = PI, RIGHT = -PI/2)
        double rightStickX = gamepad1.right_stick_x;
        double rightStickY = -gamepad1.right_stick_y; // +1 = UP
        double rightStickMag = Math.hypot(rightStickX, rightStickY);

        boolean rightStickActive = rightStickMag > 0.2; // Deadzone check

        if (gamepad1.b) {
            // Limelight aim from readLimelight() above. It is only good when the robot is turning slowly -
            // images taken while rotating are blurred and give bad aim data, which made the robot oscillate.
            if (llReadingGood) {
                targetHeading = llHeading;
                limelightAimLocked = true;
                aimMethod = "TAGS";
            } else if (!limelightAimLocked) {
                // No steady Limelight reading yet this press - use Pinpoint odometry calculation
                targetHeading = goalHeading;
                aimMethod = "PINPOINT";
            } else {
                // Otherwise keep the last steady Limelight target (held via Pinpoint heading) while turning
                aimMethod = "TAGS HELD";
            }

            rightStickActive = true;
        } else if (rightStickActive) {
            // Target angle: UP=0, LEFT=+PI/2, DOWN=PI, RIGHT=-PI/2
            targetHeading = Math.atan2(-rightStickX, rightStickY);  //atan2(y,x) is java, but stick is rotated 90 from field coordinates
        } else if (rightStickWasActive) {
            // Stick was just released - hold wherever we are right now instead of continuing
            // to chase whatever heading the stick last pointed at
            targetHeading = robotHeading;
        }
        rightStickWasActive = rightStickActive;
        if (!gamepad1.b) {
            limelightAimLocked = false;
            aimMethod = "OFF";
        }

        // Calculate heading error using up-to-date targetHeading
        double headingError = AngleUnit.normalizeRadians(targetHeading - robotHeading);

        double aggression = 1.0;
        if (rightStickActive) {
            double stickDeflection = gamepad1.b ? B_AIM_STICK_EQUIVALENT : rightStickMag;
            double t = (stickDeflection - 0.2) / 0.8;
            aggression = 1.0 + t * (MAX_TURN_AGGRESSION - 1.0);
        }
        double effectiveKp = HEADING_KP * aggression;
        double effectiveMaxTurnPower = gamepad1.b ? B_AIM_MAX_TURN_POWER : MAX_TURN_POWER * aggression;

        // Time since last loop, for the integrator
        double nowSec = runtime.seconds();
        double dt = (lastHeadingTimeSec < 0) ? 0 : Math.max(0, Math.min(nowSec - lastHeadingTimeSec, HEADING_MAX_DT_SEC));
        lastHeadingTimeSec = nowSec;

        double absErrorDeg = Math.abs(Math.toDegrees(headingError));
        double errorSign = Math.signum(headingError);

        // Hysteresis: settle inside the inner band, wake up only past the outer band.
        // Crossed = settled: if a correction carries the robot past the target between two loops
        // (too fast to be seen inside the inner band) and it lands within the outer band, settle
        // instead of correcting back the other way.
        boolean crossedTarget = lastHeadingErrorSign != 0 && errorSign != 0 && errorSign != lastHeadingErrorSign;
        if (absErrorDeg < HEADING_SETTLE_DEGREES) {
            headingSettled = true;
        } else if (absErrorDeg > HEADING_TOLERANCE_DEGREES) {
            headingSettled = false;
        } else if (!headingSettled && crossedTarget) {
            headingSettled = true;
        }

        // I resets when settled, and when the error changes sign (target jumped past us, or crossed +/-180)
        if (headingSettled || errorSign != lastHeadingErrorSign) {
            headingI = 0;
        }
        lastHeadingErrorSign = errorSign;

        double yaw;
        if (headingSettled) {
            yaw = 0; // exactly 0 so the BRAKE mode holds the robot
        } else {
            // I builds only near the target; outside the zone it is frozen (not reset)
            if (absErrorDeg < HEADING_I_ZONE_DEGREES) {
                headingI += HEADING_KI * headingError * dt;
                headingI = Math.max(-HEADING_I_MAX, Math.min(HEADING_I_MAX, headingI));
            }
            double turnRateRadPerSec = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS); // signed, + = left
            yaw = errorSign * MIN_TURN_POWER + effectiveKp * headingError + headingI - HEADING_KD * turnRateRadPerSec;
            yaw = Math.max(-effectiveMaxTurnPower, Math.min(effectiveMaxTurnPower, yaw));
        }
        lastYaw = yaw;

        // Status LED aim check, from the heading controller only (see ledAimReady)
        if (gamepad1.b) {
            bAimSettled = headingSettled;           // on the release loop this still holds the last B-held value
            ledAimReady = headingSettled;
        } else {
            if (rightStickMag > 0.2) bAimSettled = false;  // driver turned by hand: no longer the B aim
            ledAimReady = bAimSettled && headingSettled;
        }

        driveField(robotHeading, yaw);
    }

    /**
     * Sends the drive motor powers: the left stick (field-oriented) plus the given turn power (+ = left).
     */
    private void driveField(double robotHeading, double yaw) {
        // Left stick field-oriented requests
        double fieldForward = -gamepad1.left_stick_y; // +1 = Move in +X field direction (away from driver)
        double fieldLeft = -gamepad1.left_stick_x;    // +1 = Move in +Y field direction (to driver's left)

        // Convert field movement (+X, +Y) to robot-relative frame (axial, strafe)
        double robotAxial = fieldForward * Math.cos(robotHeading) + fieldLeft * Math.sin(robotHeading);
        double robotStrafeLeft = -fieldForward * Math.sin(robotHeading) + fieldLeft * Math.cos(robotHeading);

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

        // Send power to drive motors
        frontLeftDrive.setPower(frontLeftPower);
        frontRightDrive.setPower(frontRightPower);
        backLeftDrive.setPower(backLeftPower);
        backRightDrive.setPower(backRightPower);
        frontLeftCmd = frontLeftPower;
        frontRightCmd = frontRightPower;
        backLeftCmd = backLeftPower;
        backRightCmd = backRightPower;
    }

    /**
     * Initializes the goBILDA Pinpoint computer with pod offsets, directions, and initial pose.
     * @param xPodOffsetInches X pod offset sideways from center (in inches)
     * @param yPodOffsetInches Y pod offset forward/backward from center (in inches)
     * @param startXInches Initial X coordinate in inches
     * @param startYInches Initial Y coordinate in inches
     * @param startHeadingDegrees Initial heading in degrees
     */
    private void initPinpoint(double xPodOffsetInches, double yPodOffsetInches, double startXInches, double startYInches, double startHeadingDegrees) {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");  //control hub ic2 port 1

        // Set odometry pod offsets in INCHES relative to center of robot
        pinpoint.setOffsets( 25.4*xPodOffsetInches, 25.4*yPodOffsetInches, DistanceUnit.MM);

        // Set encoder pod model and directions
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.REVERSED);

        // Reset IMU and position, then wait 300ms for onboard IMU calibration to complete
        pinpoint.resetPosAndIMU();
        sleep(500);

        // Assign initial starting pose in INCHES and DEGREES
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, startXInches, startYInches, AngleUnit.DEGREES, startHeadingDegrees));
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

    /**
     * Calculates heading in radians so the rearward-facing ball launcher exit point (-9in X, -4in Y)
     * aims directly at the center of the nearest hive opening.
     */
    private double calculateHeadingForLauncherAim(double robotX, double robotY, double robotHeading) {
        // Transform launcher exit offset (match2 robot was -9.0 in X, -4.0 in Y) into field coordinates
        double launcherX = robotX + laucherToRobotCenterX * Math.cos(robotHeading) - laucherToRobotCenterY * Math.sin(robotHeading);
        double launcherY = robotY + laucherToRobotCenterX * Math.sin(robotHeading) + laucherToRobotCenterY * Math.cos(robotHeading);

        // Correct the Pinpoint position with the Limelight offset (0 until the Limelight has seen tags)
        launcherX += llOffsetX;
        launcherY += llOffsetY;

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
     * If the alliance is NONE, does nothing.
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

    /**
     * Reads the Limelight - call once per loop, B held or not. A reading is good when the Limelight sees at
     * least 3 tags and the robot is turning slower than LIMELIGHT_MAX_TURN_RATE_DEG_PER_SEC (blurred images
     * otherwise). Sets llReadingGood, llHeading and llDistanceInches, and updates the Pinpoint X/Y offset
     * when the robot is also driving slower than LL_OFFSET_MAX_SPEED_IN_PER_SEC.
     * Limelight setup (see archive/HiveCenterLimelightTest): robot origin = launcher exit,
     * tag map origin = hive opening center, so getBotpose() is the launcher exit in the hive frame.
     */
    private void readLimelight(double robotX, double robotY, double robotHeadingRad,
                               double turnRateDegPerSec, double speedInPerSec) {
        llReadingGood = false;
        llHeading = Double.NaN;
        if (limelight == null || turnRateDegPerSec >= LIMELIGHT_MAX_TURN_RATE_DEG_PER_SEC) {
            return;
        }

        LLResult llResult = limelight.getLatestResult();
        if (llResult == null || !llResult.isValid()) {
            return;
        }

        // Must detect AT LEAST 3 fiducials (tags) to consider Limelight calculation valid
        if (llResult.getBotposeTagCount() < 3) {
            return;
        }

        Pose3D targetPose = llResult.getBotpose();
        if (targetPose == null) {
            return;
        }

        // 2D horizontal ground distance from launcher exit to hive opening center (x, y in meters)
        double xMeters = targetPose.getPosition().x;
        double yMeters = targetPose.getPosition().y;
        double distanceInches = Math.hypot(xMeters, yMeters) * 39.3701;

        double yawDegrees = targetPose.getOrientation().getYaw(AngleUnit.DEGREES);
        // METHOD B (see "Method B" in HiveCenterLimelightTest): treats yaw as the launcher's facing
        // in the hive frame and gets the direction to the hive from X/Y.
        // If the robot aims ~180 deg off, change turnDegrees to (bearingDegrees - yawDegrees + 180.0).
        double bearingDegrees = Math.toDegrees(Math.atan2(-yMeters, -xMeters));
        double turnDegrees = AngleUnit.normalizeDegrees(bearingDegrees - yawDegrees);

        llReadingGood = true;
        llHeading = AngleUnit.normalizeRadians(robotHeadingRad + Math.toRadians(turnDegrees));
        llDistanceInches = distanceInches;

        // ---- Pinpoint X/Y offset ----
        if (speedInPerSec > LL_OFFSET_MAX_SPEED_IN_PER_SEC) {
            return; // camera delay: the picture is already old by the time it arrives
        }

        // Launcher exit position from the Pinpoint alone (no offset)
        double ppLauncherX = robotX + laucherToRobotCenterX * Math.cos(robotHeadingRad) - laucherToRobotCenterY * Math.sin(robotHeadingRad);
        double ppLauncherY = robotY + laucherToRobotCenterX * Math.sin(robotHeadingRad) + laucherToRobotCenterY * Math.cos(robotHeadingRad);

        // Hive opening the Limelight is looking at: the one nearest the corrected Pinpoint position.
        // Both openings are at X = -12.75, so the nearest one is picked by the sign of Y.
        double hiveX = -12.75;
        double hiveY = (ppLauncherY + llOffsetY) < 0 ? -16.84 : 16.84;

        // The launcher faces the back of the robot (robot heading + 180 deg). Turning it by turnDegrees
        // points it at the hive, so the field direction from the launcher exit to the hive is:
        double toHiveRad = robotHeadingRad + Math.PI + Math.toRadians(turnDegrees);
        double llLauncherX = hiveX - distanceInches * Math.cos(toHiveRad);
        double llLauncherY = hiveY - distanceInches * Math.sin(toHiveRad);

        double newOffsetX = llLauncherX - ppLauncherX;
        double newOffsetY = llLauncherY - ppLauncherY;
        if (Math.hypot(newOffsetX, newOffsetY) > LL_OFFSET_MAX_INCHES) {
            return; // bad frame, or tags from the other hive: ignore
        }
        llOffsetX += LL_OFFSET_SMOOTHING * (newOffsetX - llOffsetX);
        llOffsetY += LL_OFFSET_SMOOTHING * (newOffsetY - llOffsetY);
        llOffsetUpdates++;
    }
}
