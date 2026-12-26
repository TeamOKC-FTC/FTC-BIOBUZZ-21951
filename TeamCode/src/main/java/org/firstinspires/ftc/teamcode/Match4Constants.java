package org.firstinspires.ftc.teamcode;

/*
 * Match4Constants
 * -----------------------------------------------------------------------------
 * Numbers that Match4TeleopPI and ALL the Match4 autos share.
 * Change a number here and it changes in every Match4 OpMode.
 *
 * Not here, because TeleOp and the autos use different values on purpose:
 *   HEADING_KP, HEADING_KD, MIN_TURN_POWER, MAX_TURN_POWER.
 *   Auto values are in Match4AutoBase. TeleOp values are in Match4TeleopPI.
 * Auto-only numbers (field positions, drive gains, ...) are in Match4AutoBase.
 *
 * Changed 2026-12-20: new file. These numbers used to be copied in every Match4 OpMode. No values changed.
 * -----------------------------------------------------------------------------
 */
public final class Match4Constants {

    private Match4Constants() { }   // only holds numbers, never created

    // ---- Launcher speed, pollen and nectar (nectar is only used in TeleOp) ----
    //   RPM = RPMGain * RPMSlope * distance(inches) + RPMOffset
    public static final double pollenShooterRPMSlope = 3.3;   // was 3.3 (12-20 auto testing); 3.0 (12-17 auto testing) 3.3 with new 68 deg
    public static final double pollenShooterRPMOffset = 2400.0;  // 2575 RPM at 40 in (was 2496.3 = 2628 RPM at 40 in, 12-20 auto testing)
    public static final double nectarShooterRPMSlope = 3.6;
    public static final double nectarShooterRPMOffset = 2570;  // ~2700 RPM at 36 in (nectar needs higher RPM than pollen; was 2441.3 with slope 3.3)
    public static final double SHOOTER_RPM_MAX_DISTANCE_INCHES = 65.0; // distance used in RPM calculation is limited to this

    // Smoothing time constant in seconds: higher = smoother/slower to settle. Uses the measured loop time, so it
    // smooths the same in the autos (~30-35 ms loops) and TeleOp (40 ms). Was 0.15 per loop (about the same).
    public static final double SHOOTER_RPM_FILTER_SEC = 0.20;

    // Launcher motor PIDF (speed control)
    public static final double POLLEN_SHOOTER_P = 300;   // was 350 (12-20)
    public static final double POLLEN_SHOOTER_I = 0;
    public static final double POLLEN_SHOOTER_D = 0;
    public static final double POLLEN_SHOOTER_F = 12.8;
    public static final double NECTAR_SHOOTER_P = 300;   // was 350 (12-20)
    public static final double NECTAR_SHOOTER_I = 0;
    public static final double NECTAR_SHOOTER_D = 0;
    public static final double NECTAR_SHOOTER_F = 12.8;

    // RPM ready check: smoothed RPM this close to the command, for this long in a row.
    //   Autos: opens the pollen gate. TeleOp: needed for the solid green LED (both launchers).
    public static final double RPM_TOLERANCE = 20;
    public static final double RPM_OK_DWELL_MS = 300;

    // ---- Hive openings, field inches from the field center (used for the Pinpoint distance and aim) ----
    public static final double HIVE1_X_INCHES = -12.75;   // audience side
    public static final double HIVE1_Y_INCHES = -16.84;
    public static final double HIVE2_X_INCHES = -12.75;   // far side
    public static final double HIVE2_Y_INCHES = 16.84;

    // ---- Launcher exit, measured from the robot center (inches) ----
    public static final double laucherToRobotCenterX=-9.0;
    public static final double laucherToRobotCenterY=0.0;  //was -4.0 on match2 robot

    // ---- Pinpoint pod offsets (inches) ----
    public static final double xPodOffsetInches = -3.123; // X pod offset + is left sideways from robot center (DriveTunerV3 Mode 0, 12-17; was -3.600)
    public static final double yPodOffsetInches = -6.429; // Y pod offset + is forward from robot center (DriveTunerV3 Mode 0, 12-17; was -6.500)

    // ---- Gate and flipper servo positions ----
    public static final double pollenGateClosed=1.0;
    public static final double pollenGateOpen=0.6;
    public static final double nectarGateClosed=0.35;
    public static final double flipperRightStowedPosition=0.75;
    public static final double flipperRightOpenPosition=0.0;
    public static final double flipperLeftStowedPosition=0.8;
    public static final double flipperLeftOpenPosition=0.05;

    // ---- Defense shield servo positions (servo "defenseServo", only used in TeleOp) ----
    //   Placeholders: TUNE on the robot.
    public static final double defenseShieldStowedPosition=0.14;
    public static final double defenseShieldDeployedPosition=0.51;

    // ---- Flower bar servo positions ----
    //   TUNE with Match3FlowerBarTunerV3 (now in TeamCode/archive). Lower servo value = bar higher.
    //   STOWED:    uppermost. Start, shooting, and driving. The intake can run with the bar STOWED.
    //   GATHERING: lowest. Used for retrieving pollen from a flower.
    public static final double flowerBarStowedPosition=0.14;
    public static final double flowerBarGatheringPosition=0.60;

    // ---- Status LED (goBILDA 3118-0808-0002): the servo position picks the color ----
    public static final double LED_RED = 0.279;
    public static final double LED_GREEN = 0.500;
    public static final double LED_BLUE = 0.611;
}
