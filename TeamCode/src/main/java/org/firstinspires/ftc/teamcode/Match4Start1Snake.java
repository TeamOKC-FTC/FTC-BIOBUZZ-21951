package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.Match4Constants.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/*
 * Match4Start1Snake  (Driver Hub: Match4Start1Snake)
 * Renamed 2026-12-28, was Match4Start1Avg (older videos and notes use the old name).
 * -----------------------------------------------------------------------------
 * Match 4 Autonomous OpMode: starts at S1. Same code as Match4Start1Rabbit except the steps below
 * (built from Match3 V3 techniques). Point names match 26-27 Season\Match4_Auto_Positions_Red.pptx.
 *   1. Shoot at SH1 (= S1, no move first).
 *   2. F2A -> Flower 2 pickup, then straight toward SH2.
 *   3. SH2 = HC2: check the hive.
 *      - Hive up:   shoot at SH2, then
 *          4. P2P (pass-through) -> park at the spot picked in the INIT menu (P2 or P3).
 *      - Hive down (or no alliance seen at INIT): no shot at SH2, go AROUND the hive:
 *          10. P2P (pass-through) -> V1 (pass-through, clears the hive corner)
 *          11. SHF1 (bar and flippers stowed, intake off): hive check, shoot.
 *              Hive not up there either: no shot.
 *          12. F1A (pass-through) -> park at the spot picked in the INIT menu (P2 or P3).
 * Changed 2026-12-20 (not robot tested yet):
 *   - No more driving under the hive (UH2, UH1, SH3 and W3 are not used). Hive check and shot at SH2,
 *     same as Match4Start1Rabbit. Hive down: around the hive to SHF1, same as Match4Start1Rabbit, but no Flower 1 gather.
 *   - The hive-up path now parks at the INIT menu choice (it was always P2).
 * This file has only the start point, clock limits and steps. Positions and functions: Match4AutoBase.
 * INIT menu (gamepad1): dpad UP = park P3, dpad DOWN = park P2. Default P3. Shown in telemetry.
 * Status LED ("statusLED", optional): solid alliance color (RED, BLUE, or GREEN for NONE),
 *   same as Match4TeleopPI before PLAY. Stays on that color for the whole auto.
 * Nectar: not allowed in auto. The nectar gate is held closed and the nectar shooter stays off.
 * Flower bar (servo "flowerBar"): STOWED for the whole auto except GATHERING for the flower.
 * At the conclusion of autonomous, saves the final Pinpoint pose into
 * PoseStorage.currentPose so that TeleOp can carry over exact field position.
 * -----------------------------------------------------------------------------
 */

@Autonomous(name="Match4Start1Snake", group="Linear OpMode", preselectTeleOp="Match4TeleopPI")
public class Match4Start1Snake extends Match4AutoBase {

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

            // ---- 2. Flower 2 pickup ----
            case 2:
                // F2A: precise full stop, so the drive into the flower is straight in. Bar stays STOWED.
                if (moveToWaypoint(flower2HeadingDegrees, f2aXInches, f2aYInches, 5000, true, FLOWER_APPROACH_POSITION_TOLERANCE_INCHES, PRECISE_HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 8000.0) {
                    stopAllDriveMotors(false);
                    advanceStep();
                }
                break;

            case 3:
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

            case 4:
                // Drive into the flower until stalled, then push FLOWER_PUSH_MS more
                if (driveUntilStall(STALL_PUSH_POWER, FLOWER_DRIVE_IN_TIMEOUT_MS, flower2HeadingDegrees)) {
                    advanceStep();
                }
                break;

            case 5:
                // Back off FLOWER_BACKOFF_INCHES so the bar can cycle
                if (backOffFromStall(FLOWER_BACKOFF_INCHES, FLOWER_BACKOFF_POWER, FLOWER_BACKOFF_TIMEOUT_MS)) {
                    advanceStep();
                }
                break;

            case 6:
                // Pause in the flower, cycling the bar
                if (cycleFlowerBar(elapsedInStep)) {
                    advanceStep();
                }
                break;

            case 7:
                // Stow both flippers. Intake stays on while driving out of the flower.
                rightFlipper.setPosition(flipperRightStowedPosition);
                leftFlipper.setPosition(flipperLeftStowedPosition);
                advanceStep();
                break;

            case 8:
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

            // ---- 3. SH2 = HC2: hive check, shoot if up ----
            case 9:
                // Spin the shooter up while driving to SH2.
                // No alliance detected: the hive can't be checked - assume down (hive-down path).
                shooterOn = true;
                if (moveToWaypoint(sh2HeadingDegrees, sh2XInches, sh2YInches, 5000, true, PRECISE_POSITION_TOLERANCE_INCHES, PRECISE_HEADING_TOLERANCE_DEGREES)
                        || elapsedInStep >= 8000.0) {
                    if (elapsedInStep >= 8000.0) stopAllDriveMotors(false);
                    hiveTagsSeenSinceMs = -1;
                    if (allianceColor.equals("NONE")) {
                        hiveDown = true;
                        jumpToStep(20);
                    } else {
                        advanceStep();
                    }
                }
                break;

            case 10:
                // Hive check: our tags seen -> hive up, shoot here. Not seen in time -> hive down: around the hive.
                if (hiveRiseDetected()) {
                    advanceStep();
                } else if (elapsedInStep >= HIVE_CHECK_WAIT_MS) {
                    hiveDown = true;
                    jumpToStep(20);
                }
                break;

            // ---- Hive up: shoot at SH2, 4. P2P -> park (INIT menu) ----
            case 11:
                // Hive up: shoot at SH2
                if (runCameraShot(nowMs, SHOOT_MAX_RPM_WAIT_MS)) {
                    advanceStep();
                }
                break;

            case 12:
                // P2P pass-through, arriving facing -90 (same as Match3), then park
                if (moveToWaypoint(p2pHeadingDegrees, p2pXInches, p2pYInches, 5000, false, PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES)) {
                    jumpToStep(STEP_PARK);
                }
                if (elapsedInStep >= 7000.0) {
                    stopAllDriveMotors(false);
                    jumpToStep(STEP_PARK);
                }
                break;

            // ---- Hive down at SH2 (or no alliance): 10. P2P -> V1, 11. SHF1 check and shot, 12. F1A -> park ----
            case 20:
                // P2P pass-through, arriving facing -90 (same as Match3). Shooter stays on for the SHF1 shot.
                if (moveToWaypoint(p2pHeadingDegrees, p2pXInches, p2pYInches, 5000, false, PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 7000.0) {
                    stopAllDriveMotors(false);
                    advanceStep();
                }
                break;

            case 21:
                // V1 pass-through: keeps clear of the hive corner. Turns to face the back wall on the way.
                if (moveToWaypoint(v1HeadingDegrees, v1XInches, v1YInches, 5000, false, PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES)
                        || elapsedInStep >= 7000.0) {
                    advanceStep();
                }
                break;

            case 22:
                // SHF1, full stop. Bar and flippers stay STOWED, intake off: this stop is only for the shot.
                if (moveToWaypoint(flower1ShootHeadingDegrees, shf1XInches, shf1YInches, 5000, true, PRECISE_POSITION_TOLERANCE_INCHES, PRECISE_HEADING_TOLERANCE_DEGREES)
                        || elapsedInStep >= 8000.0) {
                    if (elapsedInStep >= 8000.0) stopAllDriveMotors(false);
                    hiveTagsSeenSinceMs = -1;
                    if (allianceColor.equals("NONE")) {
                        jumpToStep(24);   // the hive can't be checked - assume up and shoot
                    } else {
                        advanceStep();
                    }
                }
                break;

            case 23:
                // Hive check: our tags seen -> shoot. Not seen in time -> no shot, park with the pollen.
                if (hiveRiseDetected()) {
                    advanceStep();
                } else if (elapsedInStep >= HIVE_CHECK_WAIT_MS) {
                    shooterOn = false;
                    jumpToStep(25);
                }
                break;

            case 24:
                // Shoot the Flower 2 pollen (shooter has been on since step 8)
                if (runCameraShot(nowMs, SHOOT_MAX_RPM_WAIT_MS)) {
                    advanceStep();
                }
                break;

            case 25:
                // 12. F1A pass-through (straight back, clear of the flower), then park
                if (moveToWaypoint(flower1HeadingDegrees, f1aXInches, f1aYInches, 3000, false, PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES)
                        || elapsedInStep >= 5000.0) {
                    jumpToStep(STEP_PARK);
                }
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
