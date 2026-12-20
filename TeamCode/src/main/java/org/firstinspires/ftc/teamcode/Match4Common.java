package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.Match4Constants.*;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

/*
 * Match4Common
 * -----------------------------------------------------------------------------
 * Functions that Match4TeleopPI AND the Match4 autos both use. Not an OpMode, so it is not on the Driver Hub.
 * "extends Match4Common" gives a TeleOp everything in this file, as if it were typed in the TeleOp.
 *
 *   Match4Common  ->  Match4TeleopPI
 *                 ->  Match4AutoBase (auto functions)  ->  the five Match4 autos
 *
 * Changed 2026-12-20: new file. These functions used to be copied in every Match4 OpMode. No functions changed.
 * -----------------------------------------------------------------------------
 */
public abstract class Match4Common extends LinearOpMode {

    // goBILDA Pinpoint Odometry Computer & Limelight 3A
    protected GoBildaPinpointDriver pinpoint = null;
    protected Limelight3A limelight = null;
    protected String allianceColor = "NONE"; // "RED", "BLUE", or "NONE"

    // Pinpoint dropout guard
    protected boolean pinpointLost = false;    // the last Pinpoint read failed (see pinpointReadOk)
    protected int pinpointDropouts = 0;        // dropouts since INIT (telemetry)

    protected long lastRpmFilterNs = 0;   // time of the last shooterRpmFilterAlpha() call

    /**
     * Call right after pinpoint.update(). False = that read failed (I2C dropout, about 0.1-0.2 s at a time):
     * the Pinpoint's X, Y, heading and speeds then all read 0 and must not be used.
     * A good read always has the Pinpoint's own loop time in it (500-1100 us); a failed read has 0.
     * This still works when the robot really is at 0, 0, 0.
     */
    protected boolean pinpointReadOk() {
        boolean ok = pinpoint.getLoopTime() > 0;
        if (!ok && !pinpointLost) pinpointDropouts++;
        pinpointLost = !ok;
        return ok;
    }

    /**
     * Looks at all AprilTags the Limelight sees and picks the one closest to the center of the
     * camera view. Red tags are IDs 30-37, blue tags are IDs 38-45.
     * Needs Pipeline 0 (all tags) to be active.
     * @return "RED", "BLUE", or "NONE" if no hive tag is seen
     */
    protected String detectAllianceColor() {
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
     * If the alliance is NONE, stays on Pipeline 0 (all tags).
     */
    protected void selectAlliancePipeline() {
        if (limelight == null) {
            return;
        }
        if (allianceColor.equals("RED")) {
            limelight.pipelineSwitch(1);
        } else if (allianceColor.equals("BLUE")) {
            limelight.pipelineSwitch(2);
        }
    }

    /** Share of the new RPM reading to use this loop, from the time since the last loop. Call once per loop. */
    protected double shooterRpmFilterAlpha() {
        long nowNs = System.nanoTime();
        double dtSec = lastRpmFilterNs == 0 ? 0.035 : (nowNs - lastRpmFilterNs) / 1e9;
        lastRpmFilterNs = nowNs;
        return 1.0 - Math.exp(-dtSec / SHOOTER_RPM_FILTER_SEC);
    }
}
