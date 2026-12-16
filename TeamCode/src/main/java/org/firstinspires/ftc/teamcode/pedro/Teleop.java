package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Mecanum drive + flywheel + turret + intake/transfer.
 *
 * Controls (gamepad1):
 *   Left stick Y  -> drive forward / backward
 *   Left stick X  -> strafe left / right
 *   Right stick X -> turn (rotate) left / right
 *   Left trigger  -> hold for slow mode (precision driving)
 *   D-pad right   -> rotate turret clockwise (slowly)
 *   D-pad left    -> rotate turret counter-clockwise (slowly)
 *   Left bumper   -> press once to toggle the flywheel on/off
 *   Right trigger -> press once to toggle intake + transfer on/off
 *   A             -> press once to reverse the intake + transfer direction
 *
 * The flywheel is off when you press Play, until you press the left bumper.
 *
 * Hardware configuration names (set these in the Driver Station config):
 *   front_left, front_right, back_left, back_right  (drive)
 *   turrent       (flywheel)
 *   turrent dihh  (turret)
 *   intake, transfer
 */
@TeleOp(name = "Mecanum TeleOp", group = "Drive")
public class Teleop extends OpMode {

    // Drive speed scaling
    private static final double NORMAL_POWER_SCALE = 1.0;
    private static final double SLOW_POWER_SCALE = 0.4;
    // Mechanism powers (tune these for your robot)
    private static final double FLYWHEEL_POWER = 1800;   // make negative if it spins the wrong way
    private static final double TURRET_POWER = -0.25;    // kept low so the wires aren't stressed
    private static final double INTAKE_POWER = 0.7;
    private static double TRANSFER_POWER = 1.0;

    // Transfer ramp velocity PID (needs the encoder cable plugged in; tune these on the robot)
    private static final double TRANSFER_VELOCITY = 3200;   // ticks/sec at TRANSFER_POWER = 1.0
    private static final double TRANSFER_P = 10;
    private static final double TRANSFER_I = 0;
    private static final double TRANSFER_D = 0;
    private static final double TRANSFER_F = 14.75;

    // Flywheel velocity PID
    private static final double FLYWHEEL_P = 32;
    private static final double FLYWHEEL_F = 11.75;
    // How much of the low-battery boost the flywheel gets (1 = full, 0.5 = half, 0 = none)
    private static final double FLYWHEEL_VOLTAGE_STRENGTH = 0.5;

    // How far the right trigger must be pressed to count as a "click"
    private static final double TRIGGER_THRESHOLD = 0.5;

    private Follower follower;

    private DcMotorEx flywheelMotor;
    private DcMotor turretMotor;
    private DcMotor intakeMotor;
    private DcMotorEx transferMotor;

    // Battery voltage compensation, so a low battery doesn't slow the mechanisms down
    private VoltageCompensation voltageComp;
    private VoltageCompensation.VelocityMotor flywheelVelocity;
    private VoltageCompensation.VelocityMotor transferVelocity;

    private Servo temp;
    private int temp2 = 0;
    private boolean gateOpen = false;
    private Servo flower;
    // Toggle state for flywheel and intake/transfer
    private boolean flywheelRunning = false;
    private boolean intakeAndTransferRunning = false;
    private boolean rightTriggerWasPressed = false;
    int intake_reversed = 1;

    @Override
    public void init() {
        // Drive motors and odometry, set up in Constants.java
        follower = Constants.create(hardwareMap);


        flywheelMotor = hardwareMap.get(DcMotorEx.class, "turrent");
        turretMotor = hardwareMap.get(DcMotor.class, "turrent dihh");
        intakeMotor = hardwareMap.get(DcMotor.class, "intake");
        transferMotor = hardwareMap.get(DcMotorEx.class, "transfer");

        temp = hardwareMap.get(Servo.class, "gate");
        flower = hardwareMap.get(Servo.class, "flower");
        // Mechanism directions: flip any of these if a mechanism spins the wrong way.
        flywheelMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        turretMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        transferMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        // Flywheel coasts down freely; the turret holds position when not moving.
        flywheelMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        transferMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // PIDF gains are sent by voltageComp, scaled to the battery voltage.
        voltageComp = new VoltageCompensation(hardwareMap);
        flywheelVelocity = new VoltageCompensation.VelocityMotor(
                flywheelMotor, FLYWHEEL_P, 0, 0, FLYWHEEL_F, FLYWHEEL_VOLTAGE_STRENGTH);
        transferVelocity = new VoltageCompensation.VelocityMotor(
                transferMotor, TRANSFER_P, TRANSFER_I, TRANSFER_D, TRANSFER_F);
        voltageComp.applyVelocityPIDF(flywheelVelocity);
        voltageComp.applyVelocityPIDF(transferVelocity);

        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void start() {
        // Discard presses made during init, so nothing toggles on the first loop.
        gamepad1.leftBumperWasPressed();
        gamepad1.aWasPressed();
    }

    @Override
    public void loop() {
        // =====================
        // Mecanum drive
        // =====================
        // The gamepad's Y axis is negative when pushed up, so invert it
        // so that pushing forward gives a positive drive value.
        double drive = -gamepad1.left_stick_y;  // forward / backward
        double strafe = gamepad1.left_stick_x;  // left / right
        double turn = gamepad1.right_stick_x;   // rotate

        // Slow mode while left trigger is held.
        double powerScale = gamepad1.left_trigger_pressed ? SLOW_POWER_SCALE : NORMAL_POWER_SCALE;

        // Pedro does the mecanum math. Its strafe is positive to the left and its turn is
        // positive counter-clockwise, so both sticks are negated.
        // Normalize before slowing down, so slow mode stays slow with several sticks pushed.
        double scale = powerScale / Math.max(1.0, Math.abs(drive) + Math.abs(strafe) + Math.abs(turn));
        follower.manual(drive * scale, -strafe * scale, -turn * scale);
        follower.update();

        // =====================
        // Flywheel
        // =====================

        if (gamepad1.leftBumperWasPressed()){
            flywheelRunning = !flywheelRunning;
        }
        double flywheelPower = flywheelRunning ? FLYWHEEL_POWER : 0.0;

        // Scale the flywheel + transfer PIDF to the battery voltage
        voltageComp.update();
        voltageComp.applyVelocityPIDF(flywheelVelocity);
        voltageComp.applyVelocityPIDF(transferVelocity);

        flywheelMotor.setVelocity(flywheelPower);

        // =====================
        // Turret (slow, D-pad)
        // =====================
        double turretPower = 0.0;
        if (gamepad1.dpad_right) {
            turretPower = TURRET_POWER;
        } else if (gamepad1.dpad_left) {
            turretPower = -TURRET_POWER;
        }
        turretMotor.setPower(voltageComp.power(turretPower));

        // =====================
        // Intake + transfer toggle (right trigger)
        // =====================
        // Only flip the toggle on the moment the trigger crosses the threshold,
        // not every loop while it is held down.
        if (gamepad1.aWasPressed()){
            intake_reversed = -intake_reversed;
        }
        boolean rightTriggerPressed = gamepad1.right_trigger > TRIGGER_THRESHOLD;
        if (rightTriggerPressed && !rightTriggerWasPressed) {
            intakeAndTransferRunning = !intakeAndTransferRunning;
        }
        rightTriggerWasPressed = rightTriggerPressed;

        if (gamepad1.right_trigger_pressed||gateOpen) {
            intakeMotor.setPower(voltageComp.power(intake_reversed * INTAKE_POWER));
            // Half speed while the gate is closed
            double gateScale = gateOpen ? 1.0 : 0.5;
            transferMotor.setVelocity(intake_reversed * TRANSFER_POWER * gateScale * TRANSFER_VELOCITY);
        } else {
            intakeMotor.setPower(0.0);
            transferMotor.setPower(0.0);
        }

        //turrent
        //TRANSFER_POWER = 0.5;
        gateOpen = false;
        if (gamepad1.right_bumper){
            temp.setPosition(0.3);
            temp2++;
            if(temp2 > 20){
                TRANSFER_POWER = 1.0;
                gateOpen = true;
            }
        }
        else{
            temp.setPosition(0.58);
            temp2 = 0;

            //flower.setPosition(0.0);
        }





        // =====================
        // Telemetry
        // =====================
        telemetry.addData("Drive / Strafe / Turn", "%.2f / %.2f / %.2f", drive, strafe, turn);
        telemetry.addData("Power scale", "%.2f", powerScale);
        telemetry.addData("Battery / compensation", "%.2f V / x%.2f",
                voltageComp.voltage(), voltageComp.scale());
        telemetry.addData("Flywheel", "%.2f", flywheelPower);
        telemetry.addData("Turret", "%.2f", turretPower);
        telemetry.addData("Intake/Transfer", intakeAndTransferRunning ? "ON" : "OFF");
        telemetry.update();
    }

    @Override
    public void stop() {
        // stop() only changes the mode, update() is what sends zero to the motors.
        follower.stop();
        follower.update();
        flywheelMotor.setPower(0);
        turretMotor.setPower(0);
        intakeMotor.setPower(0);
        transferMotor.setPower(0);
    }
}