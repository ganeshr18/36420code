package org.firstinspires.ftc.teamcode.pedro;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Flywheel P and F tuner. Do this first, so the flywheel really holds the speed it is asked for.
 * Then use "Turret Odometry TeleOp" to tune the speed for each distance.
 *
 * WARNING: the flywheel, intake and transfer start as soon as you press Play and run until
 * you press Stop. Keep hands clear, and block the robot up or hold it still.
 *
 * Controls (gamepad1):
 *   Y             -> switch the target between highVel (1800) and lowVel (900)
 *   D-pad left    -> raise F          D-pad right -> lower F
 *   D-pad up      -> raise P          D-pad down  -> lower P
 *   B             -> change the step size: 1, 0.1, 0.01, 0.001, 0.0001, 10, then 1 again
 *
 * Steps (charged battery, no game pieces in the robot):
 *   1. Press Play, then D-pad down until "p" is 0.
 *   2. F: adjust until "cur" matches "target". Press Y and check the other speed too.
 *      If one is a little high and the other a little low, favor 1800.
 *   3. P: raise it, pressing Y to switch speeds, until "cur" gets to "target" quickly.
 *      If "cur" keeps bouncing above and below "target", lower P until it stops.
 *   4. Write down "p" and "F" before pressing Stop. Put them in FLYWHEEL_P and FLYWHEEL_F in
 *      TurretTeleop, and in the PIDFCoefficients line in Teleop.
 *
 * If "cur" stays at 0 while the flywheel spins, check its encoder cable.
 */
@Config
@TeleOp(name = "Flywheel PID Tuner", group = "Tuning")
public class FlywheelPIDTuner extends OpMode {
    public DcMotorEx flywheel;
    public DcMotor intakeMotor;
    public DcMotor transferMotor;

    public double highVel = 1800;
    public double lowVel = 900;

    double curTargetDih = highVel;

    double F = 11;

    double P = 32;

    double[] steps = {10.0, 1.0, 0.1, 0.01, 0.001, 0.0001};

    int stepIDX = 1;

    @Override
    public void init(){
        flywheel = hardwareMap.get(DcMotorEx.class, "turrent");
        intakeMotor = hardwareMap.get(DcMotor.class, "intake");
        transferMotor = hardwareMap.get(DcMotor.class, "transfer");
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setDirection(DcMotorSimple.Direction.REVERSE);

        PIDFCoefficients puh = new PIDFCoefficients(P, 0, 0, F);
        
        flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, puh);
        telemetry.addLine("init complete");
    }
    @Override
    public void loop(){
        if(gamepad1.yWasPressed()){
            if (curTargetDih == highVel) {
                curTargetDih = lowVel;
            }else{ curTargetDih = highVel; };
        }

        if(gamepad1.bWasPressed()){
            stepIDX = (stepIDX + 1) % steps.length;
        }

        if (gamepad1.dpadLeftWasPressed()){
            F += steps[stepIDX];
        }

        if (gamepad1.dpadRightWasPressed()){
            F -= steps[stepIDX];
        }

        if (gamepad1.dpadUpWasPressed()){
            P += steps[stepIDX];
        }

        if (gamepad1.dpadDownWasPressed()){
            P -= steps[stepIDX];
        }

        PIDFCoefficients puh = new PIDFCoefficients(P, 0, 0, F);

        flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, puh);

        flywheel.setVelocity(curTargetDih);
        intakeMotor.setPower(1.0);
        transferMotor.setPower(1.0);
        double curVel = flywheel.getVelocity();
        double error = curVel - curTargetDih;

        telemetry.addData("target", curTargetDih);
        telemetry.addData("cur", curVel);
        telemetry.addData("p", P);
        telemetry.addData("F", F);
        telemetry.addData("step", steps[stepIDX]);
    }
}
