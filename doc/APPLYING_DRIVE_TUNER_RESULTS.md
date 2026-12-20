# Applying DriveTunerV3 results (for Claude or a person)

Read this whole file before changing anything. The tuner writes:
- `DriveTuner_<date>_<time>_best.txt` - the report for one run (MODE 0, 1 or 2)
- `DriveTuner_progress.txt` - the latest values of everything (always current)

Folder: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`

## 1. Pod offsets (from a MODE 0 report)
Use them ONLY if the MODE 0 report says `PASS`. The report has a line like:

    NEW  xPodOffsetInches = -3.512;  yPodOffsetInches = -6.340;

Replace the value of these two fields (keep the comments, update the mm in the comment if you like):

    private double xPodOffsetInches = ...;
    private double yPodOffsetInches = ...;

in this file:
- Match4Constants.java (there it is `public static final double ...`; Match4TeleopPI and all five Match4 autos use it)

Also set the tuner's own defaults in DriveWaypointTunerV3.java:
`public static double X_POD_OFFSET_IN = ...;` and `public static double Y_POD_OFFSET_IN = ...;`

Do NOT edit anything in `TeamCode/archive/` (all Match3 files moved there 2026-12-20).

WARNING: new pod offsets move where the robot physically ends up at every auto waypoint
(by up to the change in offset). Tell the team to re-check auto positions on the field.

## 2. Drive settings (from a MODE 1 report)
The report has a block "Paste into the autos (changed values marked *)" with 10 lines like:

    * AXIAL_KP = 0.0310;  // was 0.0270
      AXIAL_MIN_POWER = 0.1500;

Use the block from the LAST MODE 1 run (it lists all 10 current values; `*` only marks what
changed in that run). `DriveTuner_progress.txt` has the same current values.

Set these 10 constants, which appear as `private static final double NAME = value;`:
AXIAL_KP, AXIAL_MIN_POWER, AXIAL_MAX_POWER, STRAFE_KP, STRAFE_MIN_POWER, STRAFE_MAX_POWER,
HEADING_KP, MIN_TURN_POWER, MAX_TURN_POWER, ZERO_POWER_BAND_FRACTION

in Match4AutoBase.java (one place for all five Match4 autos; it also has AXIAL_KD, STRAFE_KD and HEADING_KD),
and the matching `public static double NAME = ...;` defaults in DriveWaypointTunerV3.java.

NEVER change HEADING_KP, MIN_TURN_POWER or MAX_TURN_POWER in any TeleOp. The TeleOps use the
same names for a different controller (the heading hold); the tuner does not tune those.

Keep each line's comment; you may add `(tuned MM-DD)`. Do not change anything else.

## 3. Check your work
- Each value above should now appear the same in every listed file (grep for each name).
- Build: `gradlew :TeamCode:compileDebugJavaWithJavac` must pass.
- Say which files changed and list old -> new values.
- Leave the changes uncommitted (the team commits from Android Studio).

## 4. MODE 2 reports
Benchmarks only. Nothing to copy. Compare `total ... ms` and overshoot against an earlier benchmark.
