package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.Match4Constants.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/*
 * Match4Start1Rabbit  (Driver Hub: Match4Start1Rabbit)
 * Renamed 2026-12-28, was Match4Start1Weak (older videos and notes use the old name).
 * -----------------------------------------------------------------------------
 * Match 4 Autonomous OpMode: starts at S1. Built from Match3Start1Flower2AutoV3 (same shot,
 * Flower 2 pickup, SH2 hive check, shot and park techniques). Point names match
 * 26-27 Season\Match4_Auto_Positions_Red.pptx.
 *   1. Shoot at SH1 (= S1, no move first).
 *   2. F2A -> Flower 2 pickup, then straight toward SH2.
 *   3. SH2 = HC2: check the hive.
 *      - Hive up:   shoot at SH2, then
 *          4. P2P (pass-through) -> V1 (pass-through, clears the hive corner)
 *          5. F1A -> Flower 1 pickup, then 1 in. back, aim, hive check, shoot (no shot if the hive is down)
 *             Gather done after LAST_SHOT_LATEST_SEC_P3 / _P2 (match clock): no shot, park with the pollen.
 *          6. Park at the spot picked in the INIT menu (P2 or P3).
 *      - Hive down (or no alliance seen at INIT): no shot at SH2, then
 *          10. P2P (pass-through) -> V1 (pass-through, clears the hive corner)
 *          11. SHF1 (bar and flippers stowed, intake off): hive check, shoot, then 5 and 6.
 *              Hive not up there either: no shot, F1A (pass-through) -> park.
 * Changed 2026-12-19 (not robot tested yet):
 *   - Hive-down path: W3 and SH3 removed, they cost time. It now shoots at SHF1, then also gathers from Flower 1.
 *   - After the Flower 1 gather, the match clock decides the last shot: LAST_SHOT_LATEST_SEC_P3 / _P2 (23.0 / 22.3 s,
 *     12-27) leave time to back out, check the hive, shoot and park. Later than that: park with the pollen.
 * This file has only the start point, clock limits and steps. Positions and functions: Match4AutoBase.
 * INIT menu (gamepad1): dpad UP = park P3, dpad DOWN = park P2. Default P3. Shown in telemetry.
 * Status LED ("statusLED", optional): solid alliance color (RED, BLUE, or GREEN for NONE),
 *   same as Match4TeleopPI before PLAY. Stays on that color for the whole auto.
 * Nectar: not allowed in auto. The nectar gate is held closed and the nectar shooter stays off.
 * Flower bar (servo "flowerBar"): STOWED for the whole auto except GATHERING for the flowers.
 * At the conclusion of autonomous, saves the final Pinpoint pose into
 * PoseStorage.currentPose so that TeleOp can carry over exact field position.
 * -----------------------------------------------------------------------------
 */

@Autonomous(name="Match4Start1Rabbit", group="Linear OpMode", preselectTeleOp="Match4TeleopPI")
public class Match4Start1Rabbit extends Match4AutoBase {

    // Match clock limits, this auto only (seconds since PLAY, same as "Match time" in telemetry).
    // Flower 1 gather done by this: back-out, hive check, shot and park still fit, otherwise park with the pollen.
    // 12-27: 30 s - 0.5 s margin - time still needed (doc/Practice_2026-12-27_Notes.md).
    private static final double LAST_SHOT_LATEST_SEC_P3 = 23.0; // ~6.5 s needed, measured
    private static final double LAST_SHOT_LATEST_SEC_P2 = 22.3; // ~7.2 s needed (longer park with a big turn), calculated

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
                        jumpToStep(30);
                    } else {
                        advanceStep();
                    }
                }
                break;

            case 10:
                // Hive check: our tags seen -> hive up, shoot here. Not seen in time -> hive down.
                if (hiveRiseDetected()) {
                    advanceStep();
                } else if (elapsedInStep >= HIVE_CHECK_WAIT_MS) {
                    hiveDown = true;
                    jumpToStep(30);
                }
                break;

            case 11:
                // Hive up: shoot at SH2
                if (runCameraShot(nowMs, SHOOT_MAX_RPM_WAIT_MS)) {
                    advanceStep();
                }
                break;

            // ---- Hive up: 4. P2P, 5. Flower 1 pickup and shot, 6. park ----
            case 12:
                // P2P pass-through, arriving facing -90 (same as Match3)
                if (moveToWaypoint(p2pHeadingDegrees, p2pXInches, p2pYInches, 5000, false, PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 7000.0) {
                    stopAllDriveMotors(false);
                    advanceStep();
                }
                break;

            case 13:
                // V1 pass-through: keeps clear of the hive corner. Turns to face the back wall on the way.
                if (moveToWaypoint(v1HeadingDegrees, v1XInches, v1YInches, 5000, false, PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES)
                        || elapsedInStep >= 7000.0) {
                    advanceStep();
                }
                break;

            case 14:
                // F1A: precise full stop, so the drive into the flower is straight in. Bar stays STOWED.
                if (moveToWaypoint(flower1HeadingDegrees, f1aXInches, f1aYInches, 5000, true, FLOWER_APPROACH_POSITION_TOLERANCE_INCHES, PRECISE_HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 8000.0) {
                    stopAllDriveMotors(false);
                    advanceStep();
                }
                break;

            case 15:
                // Open both flippers, bar to GATHERING, intake on, wait for the bar
                rightFlipper.setPosition(flipperRightOpenPosition);
                leftFlipper.setPosition(flipperLeftOpenPosition);
                flowerBar.setPosition(flowerBarGatheringPosition);
                intake.setPower(1.0);
                if (elapsedInStep >= FLOWER_BAR_MOVE_MS) {
                    advanceStep();
                }
                break;

            case 16:
                if (driveUntilStall(STALL_PUSH_POWER, FLOWER_DRIVE_IN_TIMEOUT_MS, flower1HeadingDegrees)) {
                    advanceStep();
                }
                break;

            case 17:
                if (backOffFromStall(FLOWER_BACKOFF_INCHES, FLOWER_BACKOFF_POWER, FLOWER_BACKOFF_TIMEOUT_MS)) {
                    advanceStep();
                }
                break;

            case 18:
                shooterOn = true; // ready for the shot from Flower 1
                if (cycleFlowerBar(elapsedInStep)) {
                    // Time left for the last shot and the park? Otherwise straight to the park with the pollen.
                    if (runtime.seconds() <= (parkAtP3 ? LAST_SHOT_LATEST_SEC_P3 : LAST_SHOT_LATEST_SEC_P2)) {
                        advanceStep();
                    } else {
                        shooterOn = false;
                        rightFlipper.setPosition(flipperRightStowedPosition);
                        leftFlipper.setPosition(flipperLeftStowedPosition);
                        aimHeadingDegrees = flower1HeadingDegrees; // not turned to the shot heading: back straight out at 90
                        jumpToStep(23);
                    }
                }
                break;

            case 19:
                // Stow both flippers and stop 1 in. back from the flower. Bar stays down (it can't be raised until
                // ~6 in. out). Intake stays on.
                rightFlipper.setPosition(flipperRightStowedPosition);
                leftFlipper.setPosition(flipperLeftStowedPosition);
                if (backOffFromStall(FLOWER_SHOT_BACKOFF_INCHES, FLOWER_BACKOFF_POWER, FLOWER_SHOT_BACKOFF_TIMEOUT_MS)) {
                    advanceStep();
                }
                break;

            case 20:
                // Turn in place to the preset Flower 1 shot heading. No alliance detected: the hive can't be checked - assume up and shoot.
                if (turnInPlace(flower1ShootHeadingDegrees, AIM_TURN_TIMEOUT_MS)) {
                    // Intake stays on (12-27: the 4th pollen wasn't over the wall yet). runShot stops it when the gate opens.
                    hiveTagsSeenSinceMs = -1;
                    if (allianceColor.equals("NONE")) {
                        jumpToStep(22);
                    } else {
                        advanceStep();
                    }
                }
                break;

            case 21:
                // Hive check: our tags seen -> hive up, shoot. Not seen in time -> hive down: no shot, leave and park.
                if (hiveRiseDetected()) {
                    advanceStep();
                } else if (elapsedInStep >= HIVE_CHECK_WAIT_MS) {
                    hiveDown = true;
                    shooterOn = false;
                    jumpToStep(23);
                }
                break;

            case 22:
                // Shoot from Flower 1 (shooter has been on since the bar cycling)
                if (runCameraShot(nowMs, SHOOT_MAX_RPM_WAIT_MS)) {
                    advanceStep();
                }
                break;

            case 23:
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

            // ---- Hive down at SH2 (or no alliance): 10. P2P -> V1, 11. SHF1 check and shot, then 5 (F1A, gather, shoot, park) ----
            case 30:
                // P2P pass-through, arriving facing -90 (same as Match3). Shooter stays on for the SHF1 shot.
                if (moveToWaypoint(p2pHeadingDegrees, p2pXInches, p2pYInches, 5000, false, PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES)) {
                    advanceStep();
                }
                if (elapsedInStep >= 7000.0) {
                    stopAllDriveMotors(false);
                    advanceStep();
                }
                break;

            case 31:
                // V1 pass-through: keeps clear of the hive corner. Turns to face the back wall on the way.
                if (moveToWaypoint(v1HeadingDegrees, v1XInches, v1YInches, 5000, false, PASS_THROUGH_POSITION_TOLERANCE_INCHES, PASS_THROUGH_HEADING_TOLERANCE_DEGREES)
                        || elapsedInStep >= 7000.0) {
                    advanceStep();
                }
                break;

            case 32:
                // SHF1, full stop. Bar and flippers stay STOWED, intake off: this stop is only for the shot.
                if (moveToWaypoint(flower1ShootHeadingDegrees, shf1XInches, shf1YInches, 5000, true, PRECISE_POSITION_TOLERANCE_INCHES, PRECISE_HEADING_TOLERANCE_DEGREES)
                        || elapsedInStep >= 8000.0) {
                    if (elapsedInStep >= 8000.0) stopAllDriveMotors(false);
                    hiveTagsSeenSinceMs = -1;
                    if (allianceColor.equals("NONE")) {
                        jumpToStep(34);   // the hive can't be checked - assume up and shoot
                    } else {
                        advanceStep();
                    }
                }
                break;

            case 33:
                // Hive check: our tags seen -> shoot. Not seen in time -> no shot, and the robot is still full: park.
                if (hiveRiseDetected()) {
                    advanceStep();
                } else if (elapsedInStep >= HIVE_CHECK_WAIT_MS) {
                    shooterOn = false;
                    jumpToStep(35);
                }
                break;

            case 34:
                // Shoot the Flower 2 pollen (shooter has been on since step 8), then back up to F1A for the normal gather
                if (runCameraShot(nowMs, SHOOT_MAX_RPM_WAIT_MS)) {
                    jumpToStep(14);
                }
                break;

            case 35:
                // Hive not up at SHF1 either: F1A pass-through (clear of the flower), then park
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
