package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

/*
 * DefenseServoTuner
 * --------------------------------------------------------------------------------
 * Finds the STOWED and DEPLOYED positions of the defense shield servo ("defenseServo", Control Hub).
 * Both start at 0.5 (servo centered). Write the final numbers into Match4Constants:
 *   defenseShieldStowedPosition and defenseShieldDeployedPosition.
 *
 * Controls (gamepad1):
 *   dpad up / down    : DEPLOYED position + / -  (servo moves to DEPLOYED)
 *   dpad right / left : STOWED position + / -    (servo moves to STOWED)
 *   A                 : toggle the servo between STOWED and DEPLOYED (to test the two positions)
 *   hold left bumper  : fine steps (0.002 instead of 0.01)
 *
 * First test with the shield off the servo: a position past the shield's travel can stall the servo.
 * --------------------------------------------------------------------------------
 */
@TeleOp(name = "DefenseServoTuner", group = "Tuning")
public class DefenseServoTuner extends LinearOpMode {

    private static final double STEP = 0.01;
    private static final double FINE_STEP = 0.002;

    private double stowedPosition = 0.14;
    private double deployedPosition = 0.51;
    private boolean atDeployed = false;   // which position the servo is at

    private boolean lastUp, lastDown, lastRight, lastLeft, lastA;

    @Override
    public void runOpMode() {
        Servo defenseServo = hardwareMap.get(Servo.class, "defenseServo");

        telemetry.addLine("DefenseServoTuner: servo goes to 0.5 at PLAY.");
        telemetry.addLine("dpad up/down = DEPLOYED, dpad right/left = STOWED, A = toggle, left bumper = fine");
        telemetry.update();

        waitForStart();
        defenseServo.setPosition(stowedPosition);

        while (opModeIsActive()) {
            double step = gamepad1.left_bumper ? FINE_STEP : STEP;

            if (gamepad1.dpad_up && !lastUp) {
                deployedPosition = clip(deployedPosition + step);
                atDeployed = true;
            }
            if (gamepad1.dpad_down && !lastDown) {
                deployedPosition = clip(deployedPosition - step);
                atDeployed = true;
            }
            if (gamepad1.dpad_right && !lastRight) {
                stowedPosition = clip(stowedPosition + step);
                atDeployed = false;
            }
            if (gamepad1.dpad_left && !lastLeft) {
                stowedPosition = clip(stowedPosition - step);
                atDeployed = false;
            }
            if (gamepad1.a && !lastA) {
                atDeployed = !atDeployed;
            }
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;
            lastRight = gamepad1.dpad_right;
            lastLeft = gamepad1.dpad_left;
            lastA = gamepad1.a;

            defenseServo.setPosition(atDeployed ? deployedPosition : stowedPosition);

            telemetry.addData("Servo at", atDeployed ? "DEPLOYED" : "STOWED");
            telemetry.addData("STOWED position", "%.3f   (dpad right/left)", stowedPosition);
            telemetry.addData("DEPLOYED position", "%.3f   (dpad up/down)", deployedPosition);
            telemetry.addData("Step", "%.3f   (hold left bumper for fine)", step);
            telemetry.addLine("A = toggle STOWED / DEPLOYED");
            telemetry.addLine("Put the numbers in Match4Constants: defenseShieldStowedPosition / defenseShieldDeployedPosition");
            telemetry.update();
            sleep(20);
        }
    }

    private static double clip(double position) {
        return Math.max(0.0, Math.min(1.0, position));
    }
}
