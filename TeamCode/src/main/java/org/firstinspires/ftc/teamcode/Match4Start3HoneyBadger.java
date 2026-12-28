package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.Match4Constants.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/*
 * Match4Start3HoneyBadger  (Driver Hub: Match4Start3HoneyBadger)
 * Renamed 2026-12-28, was Match4Start3AvgStrong (older videos and notes use the old name).
 * -----------------------------------------------------------------------------
 * Match 4 Autonomous OpMode: starts at S3. Same code as Match4Start1Rabbit except the start point
 * and the steps below (built from Match3Start3FlowerAutoV3 techniques).
 * Point names match 26-27 Season\Match4_Auto_Positions_Red.pptx.
 * From S3 only the OPPOSING alliance's tags are visible during INIT, so our alliance is the
 * opposite of the color seen (shared code does this for any S3 start).
 *   1. Move to SH3 = HC3 and wait up to HIVE_RISE_WAIT_MS (10 s) for our hive to rise
 *      (shooter spinning the whole time). Hive never up -> step 5.
 *   2. Shoot at SH3 -> W3 (pass-through).
 *   3. F1A -> Flower 1 pickup.
 *   4. 1 in. back, aim, hive check, shoot from Flower 1 (no shot if the hive is down), then park.
 *   5. Hive never up in step 1: W3 (pass-through) -> F1A (pass-through) -> park at the spot picked in the INIT menu (P2 or P3).
 * No alliance seen at INIT: the hive can't be checked - assume up and shoot once the 10 s wait is over.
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

@Autonomous(name="Match4Start3HoneyBadger", group="Linear OpMode", preselectTeleOp="Match4TeleopPI")
public class Match4Start3HoneyBadger extends Match4AutoBase {

    // Where the robot starts
    @Override
    protected void setStartPoint() {
        autoStartXInches = s3XInches;
        autoStartYInches = s3YInches;
        autoStartHeadingDegrees = s3HeadingDegrees;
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
                // Spin up the shooter now so it's ready when the hive rises
                shooterOn = true;
                advanceStep();
                break;

            // ---- 1. SH3 = HC3: wait for the hive to rise ----
            case 1:
                // SH3: 1 in. off the back wall, turned to 85 deg
                if (moveToWaypoint(sh3HeadingDegrees, sh3XInches, sh3YInches, 2000, true, POSITION_TOLERANCE_INCHES, HEADING_TOLERANCE_DEGREES)) {
                    hiveTagsSeenSinceMs = -1;
                    advanceStep();
                }
                if (elapsedInStep >= 5000.0) {
                    stopAllDriveMotors(false);
                    hiveTagsSeenSinceMs = -1;
                    advanceStep();
                }
                break;

            case 2:
                // Wait up to HIVE_RISE_WAIT_MS for our hive to rise (at least 3 of our tags appear)
                if (hiveRiseDetected()) {
                    advanceStep(); // hive up - shoot
                } else if (elapsedInStep >= HIVE_RISE_WAIT_MS && allianceColor.equals("NONE")) {
                    // No alliance detected - the hive can't be checked, so shoot anyway once the wait is over
                    advanceStep();
                } else if (elapsedInStep >= HIVE_RISE_WAIT_MS) {
                    // Hive never up - no shots, no flower: W3 -> F1A -> park
                    hiveDown = true;
                    shooterOn = false;
                    jumpToStep(15);
                }
                break;

            // ---- 2. Shoot at SH3 -> W3 ----
            case 3:
                // Shoot. RPM is usually already OK, since the shooter has been spinning during the hive wait.
                if (runCameraShot(nowMs, SHOOT_MAX_RPM_WAIT_MS)) {
                    advanceStep();
                }
                break;

            case 4:
                // W3 pass-through
                if (moveToWaypoint(w3HeadingDegrees, w3XInches, w3YInches, 3000, false, PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 5000.0) {
                    advanceStep();
                }
                break;

            // ---- 3. F1A -> Flower 1 pickup, 4. shoot from Flower 1, park ----
            case 5:
                // F1A: precise full stop, so the drive into the flower is straight in. Bar stays STOWED.
                if (moveToWaypoint(flower1HeadingDegrees, f1aXInches, f1aYInches, 5000, true, FLOWER_APPROACH_POSITION_TOLERANCE_INCHES, PRECISE_HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 8000.0) {
                    stopAllDriveMotors(false);
                    advanceStep();
                }
                break;

            case 6:
                // Open both flippers, bar to GATHERING, intake on, wait for the bar
                rightFlipper.setPosition(flipperRightOpenPosition);
                leftFlipper.setPosition(flipperLeftOpenPosition);
                flowerBar.setPosition(flowerBarGatheringPosition);
                intake.setPower(1.0); //bring in speciman
                if (elapsedInStep >= FLOWER_BAR_MOVE_MS) {
                    advanceStep();
                }
                break;

            case 7:
                // Drive into the flower until stalled, then push FLOWER_PUSH_MS more
                if (driveUntilStall(STALL_PUSH_POWER, FLOWER_DRIVE_IN_TIMEOUT_MS, flower1HeadingDegrees)) {
                    advanceStep();
                }
                break;

            case 8:
                // Back off FLOWER_BACKOFF_INCHES so the bar can cycle
                if (backOffFromStall(FLOWER_BACKOFF_INCHES, FLOWER_BACKOFF_POWER, FLOWER_BACKOFF_TIMEOUT_MS)) {
                    advanceStep();
                }
                break;

            case 9:
                // Pause in the flower, cycling the bar
                shooterOn = true; // ready for the shot from Flower 1
                if (cycleFlowerBar(elapsedInStep)) {
                    advanceStep();
                }
                break;

            case 10:
                // Stow both flippers and stop 1 in. back from the flower. Bar stays down (it can't be raised until
                // ~6 in. out). Intake stays on.
                rightFlipper.setPosition(flipperRightStowedPosition);
                leftFlipper.setPosition(flipperLeftStowedPosition);
                if (backOffFromStall(FLOWER_SHOT_BACKOFF_INCHES, FLOWER_BACKOFF_POWER, FLOWER_SHOT_BACKOFF_TIMEOUT_MS)) {
                    advanceStep();
                }
                break;

            case 11:
                // Turn in place to the preset Flower 1 shot heading. No alliance detected: the hive can't be checked - assume up and shoot.
                if (turnInPlace(flower1ShootHeadingDegrees, AIM_TURN_TIMEOUT_MS)) {
                    // Intake stays on (12-27: the 4th pollen wasn't over the wall yet). runShot stops it when the gate opens.
                    hiveTagsSeenSinceMs = -1;
                    if (allianceColor.equals("NONE")) {
                        jumpToStep(13);
                    } else {
                        advanceStep();
                    }
                }
                break;

            case 12:
                // Hive check: our tags seen -> hive up, shoot. Not seen in time -> hive down: no shot, leave and park.
                if (hiveRiseDetected()) {
                    advanceStep();
                } else if (elapsedInStep >= HIVE_CHECK_WAIT_MS) {
                    hiveDown = true;
                    shooterOn = false;
                    jumpToStep(14);
                }
                break;

            case 13:
                // Shoot from Flower 1 (shooter has been on since the bar cycling)
                if (runCameraShot(nowMs, SHOOT_MAX_RPM_WAIT_MS)) {
                    advanceStep();
                }
                break;

            case 14:
                // Out of Flower 1 toward the park spot: straight back 6 in. at the aim heading (bar strut), bar up,
                // then diagonal. At 12 in. out the park step takes over.
                if (leaveFlower(aimHeadingDegrees, parkAtP3 ? p3XInches : p2XInches, parkAtP3 ? p3YInches : p2YInches)) {
                    jumpToStep(STEP_PARK);
                } else if (elapsedInStep >= 5000.0) {
                    stopAllDriveMotors(false);
                    intake.setPower(0.0);
                    flowerBar.setPosition(flowerBarStowedPosition);
                    flowerExitActive = false;
                    jumpToStep(STEP_PARK);
                }
                break;

            // ---- 5. Hive never up: W3 -> F1A -> park ----
            case 15:
                // W3 pass-through
                if (moveToWaypoint(w3HeadingDegrees, w3XInches, w3YInches, 3000, false, PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 5000.0) {
                    advanceStep();
                }
                break;

            case 16:
                // F1A pass-through, then park
                if (moveToWaypoint(flower1HeadingDegrees, f1aXInches, f1aYInches, 3000, false, PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES)) {
                    jumpToStep(STEP_PARK);
                }
                if (elapsedInStep >= 5000.0) {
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
