package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.Match4Constants.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/*
 * Match4Start1Hawk  (Driver Hub: Match4Start1Hawk)
 * Renamed 2026-12-28, was Match4Start1Strong (older videos and notes use the old name).
 * -----------------------------------------------------------------------------
 * Match 4 Autonomous OpMode: starts at S1. Same code as Match4Start1Rabbit except the steps below
 * (built from Match3 V3 techniques). Point names match 26-27 Season\Match4_Auto_Positions_Red.pptx.
 *   1. Shoot at SH1 (= S1, no move first).
 *   2. Garden first, before the first hive tip drops nectar and more pollen in it:
 *      flippers out, GA, intake on, drive into the garden until stalled (flower bar stays STOWED).
 *   3. Wait 3 s in the garden with the intake on -> flippers in -> pollen launcher on,
 *      back out to GA (pass-through). Intake stays on until SH2.
 *   4. SH2 = HC2: wait until HIVE_WAIT_UNTIL_SEC (match clock) for our hive to be up (shooter spinning).
 *      - Hive up (or no alliance seen at INIT, once the wait is over): shoot at SH2, then
 *          5. F2A -> Flower 2 pickup (skipped, straight to 10, only past FLOWER2_LATEST_START_SEC).
 *          6. Time left (SECOND_SHOT_LATEST_SEC): back to SH2 -> shoot again, then 10.
 *          7. Not enough time: straight from Flower 2 to park at P2 with the pollen.
 *      - Hive stays down: no more shots and no flower, straight to 10.
 *      10. P2P (pass-through) -> park at P2 (every path; always P2, the menu is ignored).
 * This file has only the start point, clock limits and steps. Positions and functions: Match4AutoBase.
 * INIT menu (gamepad1): dpad UP = park P3, dpad DOWN = park P2. Default P3. Shown in telemetry.
 *   (Not used by this auto's steps: the only park is P2.)
 * Status LED ("statusLED", optional): solid alliance color (RED, BLUE, or GREEN for NONE),
 *   same as Match4TeleopPI before PLAY. Stays on that color for the whole auto.
 * Nectar: not allowed in auto. The nectar gate is held closed and the nectar shooter stays off.
 * Flower bar (servo "flowerBar"): STOWED for the whole auto except GATHERING for Flower 2.
 * At the conclusion of autonomous, saves the final Pinpoint pose into
 * PoseStorage.currentPose so that TeleOp can carry over exact field position.
 * -----------------------------------------------------------------------------
 */

@Autonomous(name="Match4Start1Hawk", group="Linear OpMode", preselectTeleOp="Match4TeleopPI")
public class Match4Start1Hawk extends Match4AutoBase {

    // Match clock limits, this auto only (seconds since PLAY, same as "Match time" in telemetry).
    // 12-27: calculated = 30 s - 0.5 s margin - time still needed, from the move-time model in doc/Practice_2026-12-27_Notes.md
    // (was 23.0 / 22.0 / 21.0, estimates).
    private static final double HIVE_WAIT_UNTIL_SEC = 22.6;      // stop waiting for the hive at SH2: hive check, shot, P2P and park P2 (~6.9 s) still fit
    private static final double FLOWER2_LATEST_START_SEC = 20.9; // 1st SH2 shot done by this: Flower 2 and park P2 (~8.6 s) still fit
    private static final double SECOND_SHOT_LATEST_SEC = 20.0;   // Flower 2 gather done by this: SH2 shot, P2P and park P2 (~9.6 s) still fit, otherwise park with the pollen

    // Where the robot starts
    @Override
    protected void setStartPoint() {
        autoStartXInches = s1XInches;
        autoStartYInches = s1YInches;
        autoStartHeadingDegrees = s1HeadingDegrees;
    }

    @Override
    protected void runAutonomousSequence() {
        double nowMs = runtime.milliseconds();
        if (stepStartTimeMs < 0) {
            stepStartTimeMs = nowMs;
        }
        double elapsedInStep = nowMs - stepStartTimeMs;

        switch (autoStep) {
            case 0:
                shooterOn = true;
                advanceStep();
                break;

            case 1:
                // 1. First shot at SH1 (= S1, no move first)
                if (runCameraShot(nowMs, FIRST_SHOT_MAX_RPM_WAIT_MS)) {
                    advanceStep();
                }
                break;

            // ---- 2. Garden first, before the first hive tip drops nectar and more pollen in it: GA, drive in until stalled ----
            case 2:
                // Flippers out before the approach (flower bar stays STOWED at the garden)
                rightFlipper.setPosition(flipperRightOpenPosition);
                leftFlipper.setPosition(flipperLeftOpenPosition);
                advanceStep();
                break;

            case 3:
                // GA: precise full stop, so the drive into the garden is straight in
                if (moveToWaypoint(gardenHeadingDegrees, gaXInches, gaYInches, 5000, true, PRECISE_POSITION_TOLERANCE_INCHES, PRECISE_HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 8000.0) {
                    stopAllDriveMotors(false);
                    advanceStep();
                }
                break;

            case 4:
                // Intake on, drive into the garden until stalled against the wall, then push FLOWER_PUSH_MS more
                intake.setPower(1.0);
                if (driveUntilStall(STALL_PUSH_POWER, FLOWER_DRIVE_IN_TIMEOUT_MS, gardenHeadingDegrees)) {
                    advanceStep();
                }
                break;

            // ---- 3. Wait 3 s in the garden -> flippers in -> launcher on, back out to GA (intake stays on until SH2) ----
            case 5:
                if (elapsedInStep >= 3000.0) {
                    advanceStep();
                }
                break;

            case 6:
                rightFlipper.setPosition(flipperRightStowedPosition);
                leftFlipper.setPosition(flipperLeftStowedPosition);
                shooterOn = true;
                advanceStep();
                break;

            case 7:
                // Back out to GA (pass-through) before turning toward SH2, so the robot's corner doesn't swing into the wall.
                // Intake stays on until SH2.
                if (moveToWaypoint(gardenHeadingDegrees, gaXInches, gaYInches, 3000, false, PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES)
                        || elapsedInStep >= 5000.0) {
                    advanceStep();
                }
                break;

            // ---- 4. SH2 = HC2: wait for the hive to be up, shoot ----
            case 8:
                // SH2 with the shooter spinning. Intake (on since the garden) off once there.
                shooterOn = true;
                if (moveToWaypoint(sh2HeadingDegrees, sh2XInches, sh2YInches, 5000, true, PRECISE_POSITION_TOLERANCE_INCHES, PRECISE_HEADING_TOLERANCE_DEGREES)
                        || elapsedInStep >= 8000.0) {
                    if (elapsedInStep >= 8000.0) stopAllDriveMotors(false);
                    intake.setPower(0.0);
                    hiveTagsSeenSinceMs = -1;
                    advanceStep();
                }
                break;

            case 9:
                // Wait until HIVE_WAIT_UNTIL_SEC on the match clock for our hive to be up (at least 3 of our tags seen)
                if (hiveRiseDetected()) {
                    advanceStep(); // hive up - shoot
                } else if (runtime.seconds() >= HIVE_WAIT_UNTIL_SEC) {
                    if (allianceColor.equals("NONE")) {
                        // No alliance detected - the hive can't be checked, so shoot anyway once the wait is over
                        advanceStep();
                    } else {
                        // Hive stayed down - no more shots: P2P -> park P2
                        hiveDown = true;
                        shooterOn = false;
                        jumpToStep(22);
                    }
                }
                break;

            case 10:
                // Hive up: shoot at SH2. Then Flower 2, unless the hive came up so late that only the park still fits.
                if (runCameraShot(nowMs, SHOOT_MAX_RPM_WAIT_MS)) {
                    if (runtime.seconds() <= FLOWER2_LATEST_START_SEC) {
                        advanceStep();
                    } else {
                        jumpToStep(22);
                    }
                }
                break;

            // ---- 5. Flower 2 pickup ----
            case 11:
                // F2A: precise full stop, so the drive into the flower is straight in. Bar stays STOWED.
                if (moveToWaypoint(flower2HeadingDegrees, f2aXInches, f2aYInches, 5000, true, FLOWER_APPROACH_POSITION_TOLERANCE_INCHES, PRECISE_HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 8000.0) {
                    stopAllDriveMotors(false);
                    advanceStep();
                }
                break;

            case 12:
                // Just before the flower entry move: open both flippers, bar to GATHERING, intake on.
                // Wait for the bar to finish moving before driving into the flower.
                rightFlipper.setPosition(flipperRightOpenPosition);
                leftFlipper.setPosition(flipperLeftOpenPosition);
                flowerBar.setPosition(flowerBarGatheringPosition);
                intake.setPower(1.0); //bring in speciman
                if (elapsedInStep >= FLOWER_BAR_MOVE_MS) {
                    advanceStep();
                }
                break;

            case 13:
                // Drive into the flower until stalled, then push FLOWER_PUSH_MS more
                if (driveUntilStall(STALL_PUSH_POWER, FLOWER_DRIVE_IN_TIMEOUT_MS, flower2HeadingDegrees)) {
                    advanceStep();
                }
                break;

            case 14:
                // Back off FLOWER_BACKOFF_INCHES so the bar can cycle
                if (backOffFromStall(FLOWER_BACKOFF_INCHES, FLOWER_BACKOFF_POWER, FLOWER_BACKOFF_TIMEOUT_MS)) {
                    advanceStep();
                }
                break;

            case 15:
                // Pause in the flower, cycling the bar
                if (cycleFlowerBar(elapsedInStep)) {
                    advanceStep();
                }
                break;

            case 16:
                // Stow both flippers. Intake stays on while driving out of the flower.
                // Time left for the 2nd SH2 shot and the park? Otherwise straight to the park with the pollen.
                rightFlipper.setPosition(flipperRightStowedPosition);
                leftFlipper.setPosition(flipperLeftStowedPosition);
                if (runtime.seconds() <= SECOND_SHOT_LATEST_SEC) {
                    advanceStep();
                } else {
                    jumpToStep(20);
                }
                break;

            case 17:
                // Out of Flower 2 toward SH2, no stop at F2A: straight back 6 in. (bar strut), bar up, then
                // diagonal. At 12 in. out the next step takes over and turns the robot during the drive.
                shooterOn = true; // ready for the next shot
                if (leaveFlower(flower2HeadingDegrees, sh2XInches, sh2YInches)) {
                    advanceStep();
                } else if (elapsedInStep >= 5000.0) {
                    stopAllDriveMotors(false);
                    intake.setPower(0.0);
                    flowerBar.setPosition(flowerBarStowedPosition);
                    flowerExitActive = false;
                    advanceStep();
                }
                break;

            // ---- 6. SH2 -> shoot again, then 10 ----
            case 18:
                // SH2
                if (moveToWaypoint(sh2HeadingDegrees, sh2XInches, sh2YInches, 5000, true, PRECISE_POSITION_TOLERANCE_INCHES, PRECISE_HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 8000.0) {
                    stopAllDriveMotors(false);
                    advanceStep();
                }
                break;

            case 19:
                // Shoot at SH2, then 10. P2P -> park P2
                if (runCameraShot(nowMs, SHOOT_MAX_RPM_WAIT_MS)) {
                    jumpToStep(22);
                }
                break;

            // ---- 7. No time for the 2nd shot: out of Flower 2 straight to the park ----
            case 20:
                // Straight back 6 in. (bar strut), bar up, then diagonal toward P2. At 12 in. out the park step takes over.
                parkAtP3 = false; // this auto always parks at P2
                if (leaveFlower(flower2HeadingDegrees, p2XInches, p2YInches)) {
                    jumpToStep(STEP_PARK);
                } else if (elapsedInStep >= 5000.0) {
                    stopAllDriveMotors(false);
                    intake.setPower(0.0);
                    flowerBar.setPosition(flowerBarStowedPosition);
                    flowerExitActive = false;
                    jumpToStep(STEP_PARK);
                }
                break;

            // ---- 10. P2P -> park P2 (hive stayed down joins here) ----
            case 22:
                // P2P pass-through, facing -90 (same as Match3)
                if (moveToWaypoint(p2pHeadingDegrees, p2pXInches, p2pYInches, 5000, false, PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 7000.0) {
                    advanceStep();
                }
                break;

            case 23:
                // This path always parks at P2 (the INIT menu choice is ignored)
                parkAtP3 = false;
                jumpToStep(STEP_PARK);
                break;

            // ---- Park (every path): P2 or P3, picked in the INIT menu ----
            case STEP_PARK:
                shooterOn = false; // shooter off for the park (it is already off after any shot)
                {
                    double parkX = parkAtP3 ? p3XInches : p2XInches;
                    double parkY = parkAtP3 ? p3YInches : p2YInches;
                    double parkHeading = parkAtP3 ? p3HeadingDegrees : p2HeadingDegrees;
                    if (moveToWaypoint(parkHeading, parkX, parkY, 8000, true, PRECISE_POSITION_TOLERANCE_INCHES, PRECISE_HEADING_TOLERANCE_DEGREES)) {
                        advanceStep();
                    }
                }
                if (elapsedInStep >= 10000.0) {
                    stopAllDriveMotors(false);
                    advanceStep();
                }
                break;

            default:
                stopAllDriveMotors(true);
                break;
        }
    }
}
