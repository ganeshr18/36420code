package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.Map;
import java.util.TreeMap;

/**
 * "Mecanum TeleOp" plus the robot's X / Y position on the field, from odometry only
 * (Pinpoint + two dead wheels). That position aims the turret at our HIVE and picks the
 * flywheel speed from the distance to it.
 *
 * Field coordinates (inches), standing at the audience wall and looking at the field:
 *   (0, 0) is the near left corner, X goes right, Y goes away from the audience.
 *   The field is 144 x 144. Heading 0 faces +X (right), 90 faces +Y (away from the audience).
 *
 * START POSITION: pushed into our alliance's empty corner, touching both walls.
 *   Blue (IS_BLUE = true):  near right corner, back on the audience wall, right side on the
 *                           blue wall, facing away from the audience. X = 136.3, Y = 7.5, heading 90.
 *   Red  (IS_BLUE = false): far left corner, back on the far wall, right side on the
 *                           red wall, facing the audience. X = 7.7, Y = 136.4, heading 270.
 *   The other two corners are the GARDENs, which have POLLEN in them.
 *
 * Odometry only knows how far the robot has moved, so X / Y are only right if the robot
 * is really at the start position when you press Play. Keep it still during INIT
 * (the Pinpoint IMU calibrates).
 *
 * TURRET: point it straight forward on the robot BEFORE pressing INIT. That is 0 degrees.
 *   Positive angles are counter-clockwise (to the robot's left), like the robot's heading.
 *
 * CHECK AUTO-AIM (do this once, before pressing Y):
 *   1. INIT with the turret facing forward, then press Play. Hold D-pad left: the turret must turn
 *      counter-clockwise and "Turret ticks" must go UP. If the ticks go down, set
 *      TURRET_ENCODER_SIGN to -1.
 *   2. Turn the turret exactly 90 degrees left. "Turret ticks" should be about 385
 *      and "Turret angle" about 90.
 *   3. Set TURRET_MIN_ANGLE / TURRET_MAX_ANGLE to what the wires allow.
 *
 * TUNE FLYWHEEL SPEED BY DISTANCE (do "Flywheel PID Tuner" and CHECK AUTO-AIM first):
 *   1. Put the robot at the start position, turret forward. INIT, then Play. The flywheel
 *      starts running right away.
 *   2. "Distance" must say about 72. If it doesn't, the robot isn't at the start position:
 *      fix that and hold Back for 1 second.
 *   3. Drive to a spot you shoot from and stop. Press Y if auto-aim is off.
 *   4. Wait until "Flywheel target / actual" match, then hold the right bumper to shoot.
 *      Short: D-pad up. Long: D-pad down. Each press is 25 ticks per second.
 *   5. When about 5 shots in a row go in, press X to save that distance and speed.
 *      Saving again at the same distance (to the nearest inch) replaces the old row.
 *   6. Repeat at 4 or more distances, from the closest to the farthest you shoot from.
 *      Every couple of spots, go back to the start position and check for 72 again (step 2).
 *   7. BEFORE pressing Stop, copy the saved rows from telemetry. Stop erases them.
 *   8. Replace the rows in SHOT_TABLE with them and upload the code. Then shoot from a distance
 *      between two rows, without touching D-pad up/down, to check it.
 *   Use a charged battery, and redo the table if FLYWHEEL_P or FLYWHEEL_F changes.
 *
 * Controls (gamepad1), same as Mecanum TeleOp:
 *   Left stick Y  -> drive forward / backward
 *   Left stick X  -> strafe left / right
 *   Right stick X -> turn (rotate) left / right
 *   Left trigger  -> hold for slow mode (precision driving)
 *   D-pad right   -> rotate turret clockwise (slowly)
 *   D-pad left    -> rotate turret counter-clockwise (slowly)
 *   Left bumper   -> press once to toggle the flywheel on/off
 *   Right trigger -> hold to run intake + transfer (transfer at half speed while the gate is closed)
 *   Right bumper  -> hold to open the gate, then intake + transfer run at full speed to shoot
 *   A             -> press once to reverse the intake + transfer direction
 * New:
 *   Y             -> press once to toggle turret auto-aim on/off (off at Play).
 *                    Holding the D-pad still moves the turret by hand.
 *   B             -> press to switch which HIVE opening the turret aims at (see
 *                    HIVE_OPENING_NAMES). Telemetry shows the current one.
 *   Back (hold)   -> put the robot back at the start position, then hold Back (also called
 *                    Share / Select) for 1 second to reset X / Y. Telemetry shows when it's done.
 *   D-pad up/down -> raise / lower the flywheel speed, for filling in SHOT_TABLE
 *   X             -> save the current distance and flywheel speed as a SHOT_TABLE row
 */
@TeleOp(name = "Turret Odometry TeleOp", group = "Drive")
public class TurretTeleop extends OpMode {

    // Which alliance we are on: true = blue, false = red
    static final boolean IS_BLUE = true;

    // Full robot size, converted from mm to inches
    private static final double ROBOT_LENGTH = 383.535 / 25.4;  // front to back
    private static final double ROBOT_WIDTH = 392/ 25.4;       // left to right
    private static final double FIELD_SIZE = 144;

    // Start position of the robot's CENTER (inches, degrees), so it is half the robot's
    // size away from each wall. Red is blue's spot rotated half a turn around the field.
    private static final double BLUE_START_X = FIELD_SIZE - ROBOT_WIDTH / 2;
    private static final double BLUE_START_Y = ROBOT_LENGTH / 2;
    private static final double START_X = IS_BLUE ? BLUE_START_X : FIELD_SIZE - BLUE_START_X;
    private static final double START_Y = IS_BLUE ? BLUE_START_Y : FIELD_SIZE - BLUE_START_Y;
    private static final double START_HEADING = IS_BLUE ? 90 : 270;

    // Center of our HIVE (inches). Blue's is measured from the walls of blue's start corner:
    // 58 from the blue wall, 59 from the audience wall. Red is rotated half a turn, like the start.
    private static final double BLUE_HIVE_X = FIELD_SIZE - 58;
    private static final double BLUE_HIVE_Y = 59;
    private static final double HIVE_X = IS_BLUE ? BLUE_HIVE_X : FIELD_SIZE - BLUE_HIVE_X;
    private static final double HIVE_Y = IS_BLUE ? BLUE_HIVE_Y : FIELD_SIZE - BLUE_HIVE_Y;

    // HIVE openings the turret can aim at, cycled with B. Each row is a name and where that
    // opening is from the hive's center, for BLUE (inches): {X offset, Y offset}, field X / Y
    // directions as described at the top of this file. Red uses the same rows rotated half a
    // turn, like the start position, so only measure them once, on blue.
    // MEASURE: the LEFT / RIGHT offsets are 0 until measured, so they aim at the center.
    // Add or remove rows to match the hive; the first row is the one selected at Play.
    private static final String[] HIVE_OPENING_NAMES = {"CENTER", "LEFT", "RIGHT"};
    private static final double[][] BLUE_HIVE_OPENING_OFFSETS = {
            {0, 0},     // CENTER
            {0, 0},     // LEFT  (MEASURE)
            {0, 0},     // RIGHT (MEASURE)
    };

    // Turret geometry (degrees, 0 = forward, positive = counter-clockwise).
    // goBILDA 5203 435 RPM motor (13.7:1 built in) = 384.5 encoder ticks per output shaft turn.
    // Its 16 tooth gear drives the 64 tooth turret gear, so 4 shaft turns = 1 turret turn.
    private static final double TURRET_MOTOR_TICKS_PER_REV = 384.5;
    private static final double TURRET_GEAR_RATIO = 64.0 / 16.0;
    static final double TURRET_TICKS_PER_DEGREE =
            TURRET_MOTOR_TICKS_PER_REV * TURRET_GEAR_RATIO /    360.0;     // about 4.27
    static final double TURRET_ENCODER_SIGN = 1;
    private static final double TURRET_MIN_ANGLE = -90;
    private static final double TURRET_MAX_ANGLE = 90;
    // MEASURE: where the turret's spin axis is, in inches from the robot's center.
    private static final double TURRET_FORWARD_IN = 0.0;    // negative = behind the center
    private static final double TURRET_LEFT_IN = 0.0;       // negative = right of the center

    // Auto-aim strength (starting guesses)
    private static final double AIM_MAX_POWER = 0.6;        // top speed, raise to go faster
    private static final double AIM_KP = 0.015;             // power per degree of error
    private static final double AIM_KD = 0.0008;            // slows down near the target, raise if it overshoots
    private static final double AIM_FRICTION_POWER = 0.08;  // just enough to get the turret moving
    // Once within AIM_STOP_ERROR the turret rests, and it stays off until the error
    // grows past AIM_RESTART_ERROR, so it doesn't keep twitching around the target.
    private static final double AIM_STOP_ERROR = 1.0;       // degrees
    private static final double AIM_RESTART_ERROR = 2.0;    // degrees

    private static final double AIM_OFFSET_DEG = 0.0;       // shots land right of target: raise. Left: lower.

    private static final double DEFAULT_VELOCITY = 1900;    // encoder ticks per second

    // Flywheel speed by distance: {inches, ticks per second}, nearest distance first.
    // To fill in, follow TUNE FLYWHEEL SPEED BY DISTANCE at the top of this file.
    private static final double[][] SHOT_TABLE = {
            {36, 1750},
            {67, 1800},
            {72, DEFAULT_VELOCITY},
            {92, 2075},
    };
    private static final double VELOCITY_TRIM_STEP = 25;

    // Drive speed scaling
    private static final double NORMAL_POWER_SCALE = 1.0;
    private static final double SLOW_POWER_SCALE = 0.4;

    // Mechanism settings, same values as Mecanum TeleOp
    private static final double FLYWHEEL_P = 35;
    private static final double FLYWHEEL_F = 11.75;
    // How much of the low-battery boost the flywheel gets (1 = full, 0.5 = half, 0 = none)
    private static final double FLYWHEEL_VOLTAGE_STRENGTH = 0.5;
    static final double TURRET_POWER = -0.25;       // kept low so the wires aren't stressed
    private static final double INTAKE_POWER = 0.7;
    private static final double TRANSFER_POWER = 1.0;
    private static final double GATE_CLOSED_TRANSFER_SCALE = 0.5;   // half speed while the gate is closed
    private static final double GATE_OPEN_POSITION = 0.3;
    private static final double GATE_CLOSED_POSITION = 0.58;
    private static final int GATE_OPEN_LOOPS = 20;  // loops to wait for the gate to finish opening

    // How long Back must be held to reset odometry to the start position
    private static final double RESET_HOLD_SECONDS = 1.0;

    // Transfer ramp velocity PID (needs the encoder cable plugged in)
    private static final double TRANSFER_VELOCITY = 3200;   // ticks/sec at TRANSFER_POWER = 1.0
    private static final double TRANSFER_P = 10;
    private static final double TRANSFER_I = 0;
    private static final double TRANSFER_D = 0;
    private static final double TRANSFER_F = 14.75;

    private Follower follower;

    private DcMotorEx flywheelMotor;
    private DcMotorEx turretMotor;
    private DcMotor intakeMotor;
    private DcMotorEx transferMotor;
    private Servo gate;

    // Battery voltage compensation, so a low battery doesn't slow the mechanisms down
    private VoltageCompensation voltageComp;
    private VoltageCompensation.VelocityMotor flywheelVelocity;
    private VoltageCompensation.VelocityMotor transferVelocity;

    private boolean flywheelRunning = true;
    private int gateLoops = 0;  // loops the right bumper has been held
    private int intakeDirection = 1;
    private boolean autoAimEnabled = false;
    private boolean onTarget = false;
    private int hiveOpening = 0;    // index into HIVE_OPENING_NAMES

    private double velocityTrim = 0.0;
    private final ElapsedTime resetHoldTimer = new ElapsedTime();
    private boolean resetDoneThisHold = false;
    private int resetCount = 0;
    // Shots saved with X: inches -> ticks per second, kept nearest first like SHOT_TABLE
    private final TreeMap<Long, Long> savedShots = new TreeMap<>();

    @Override
    public void init() {
        // Drive motors and odometry, set up in Constants.java
        follower = Constants.create(hardwareMap);


        flywheelMotor = hardwareMap.get(DcMotorEx.class, "turrent");
        turretMotor = hardwareMap.get(DcMotorEx.class, "turrent dihh");
        intakeMotor = hardwareMap.get(DcMotor.class, "intake");
        transferMotor = hardwareMap.get(DcMotorEx.class, "transfer");
        gate = hardwareMap.get(Servo.class, "gate");

        flywheelMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        turretMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        transferMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        // Flywheel coasts down freely; the turret holds position when not moving.
        flywheelMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Wherever the turret points right now (straight forward) becomes 0 degrees.
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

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
        telemetry.addData("Alliance", IS_BLUE ? "BLUE" : "RED");
        telemetry.addData("Place robot at X / Y / Heading", "%.1f / %.1f / %.1f",
                START_X, START_Y, START_HEADING);
        telemetry.addData("Turret", "must be facing straight forward when you press INIT");
        telemetry.update();
    }

    @Override
    public void start() {
        // Discard presses made during init, so nothing toggles on the first loop.
        gamepad1.leftBumperWasPressed();
        gamepad1.aWasPressed();
        gamepad1.xWasPressed();
        gamepad1.yWasPressed();
        gamepad1.bWasPressed();
        gamepad1.dpadUpWasPressed();
        gamepad1.dpadDownWasPressed();

        // Set at Play, so moving the robot into place after INIT doesn't throw off X / Y.
        resetToStart();
    }

    @Override
    public void loop() {
        // =====================
        // Drive and odometry (Pedro)
        // =====================
        // Reset only after Back has been held for RESET_HOLD_SECONDS, once per hold,
        // so a quick bump of the button can't throw off X / Y mid-match.
        if (!gamepad1.back) {
            resetHoldTimer.reset();
            resetDoneThisHold = false;
        } else if (!resetDoneThisHold && resetHoldTimer.seconds() >= RESET_HOLD_SECONDS) {
            resetToStart();
            resetDoneThisHold = true;
            resetCount++;
        }

        // The gamepad's Y axis is negative when pushed up, so invert it.
        double drive = -gamepad1.left_stick_y;  // forward / backward
        double strafe = gamepad1.left_stick_x;  // left / right
        double turn = gamepad1.right_stick_x;   // rotate

        double powerScale = gamepad1.left_trigger_pressed ? SLOW_POWER_SCALE : NORMAL_POWER_SCALE;

        // Pedro's strafe is positive to the left and its turn is positive counter-clockwise,
        // so both sticks are negated.
        // Normalize before slowing down, so slow mode stays slow with several sticks pushed.
        double scale = powerScale / Math.max(1.0, Math.abs(drive) + Math.abs(strafe) + Math.abs(turn));
        follower.manual(drive * scale, -strafe * scale, -turn * scale);
        follower.update();  // updates odometry and powers the drive motors

        // =====================
        // Battery voltage compensation
        // =====================
        voltageComp.update();
        voltageComp.applyVelocityPIDF(flywheelVelocity);
        voltageComp.applyVelocityPIDF(transferVelocity);

        Pose pose = follower.pose();
        double robotX = pose.x();
        double robotY = pose.y();

        // =====================
        // Flywheel
        // =====================
        if (gamepad1.leftBumperWasPressed()) {
            flywheelRunning = !flywheelRunning;
        }
        if (gamepad1.dpadUpWasPressed()) {
            velocityTrim += VELOCITY_TRIM_STEP;
        }
        if (gamepad1.dpadDownWasPressed()) {
            velocityTrim -= VELOCITY_TRIM_STEP;
        }

        // =====================
        // Turret (auto-aim, or slow with the D-pad)
        // =====================
        if (gamepad1.yWasPressed()) {
            autoAimEnabled = !autoAimEnabled;
        }
        int turretTicks = turretMotor.getCurrentPosition();
        double turretAngle = TURRET_ENCODER_SIGN * turretTicks / TURRET_TICKS_PER_DEGREE;

        // The turret's spot on the field: the robot's center plus the turret's offset, turned
        // to match the robot's heading.
        double cos = Math.cos(pose.heading());
        double sin = Math.sin(pose.heading());
        double turretX = robotX + TURRET_FORWARD_IN * cos - TURRET_LEFT_IN * sin;
        double turretY = robotY + TURRET_FORWARD_IN * sin + TURRET_LEFT_IN * cos;

        // B picks the next hive opening to aim at, wrapping back to the first.
        if (gamepad1.bWasPressed()) {
            hiveOpening = (hiveOpening + 1) % HIVE_OPENING_NAMES.length;
        }
        // Red's offsets are blue's rotated half a turn, so both directions flip.
        double[] openingOffset = BLUE_HIVE_OPENING_OFFSETS[hiveOpening];
        double allianceSign = IS_BLUE ? 1 : -1;
        double aimX = HIVE_X + allianceSign * openingOffset[0];
        double aimY = HIVE_Y + allianceSign * openingOffset[1];

        // Arctan gives the direction from the turret to the hive opening on the field.
        // Subtracting the robot's heading gives the direction from the front of the robot.
        double hiveDirection = Math.toDegrees(Math.atan2(aimY - turretY, aimX - turretX));
        double hiveAngle = wrapDegrees(
                hiveDirection - Math.toDegrees(pose.heading()) + AIM_OFFSET_DEG);
        double distance = Math.hypot(aimX - turretX, aimY - turretY);

        // With the hive almost directly behind, stay on the current side instead of
        // swinging back and forth between the two limits.
        if (Math.abs(hiveAngle) > 170 && hiveAngle * turretAngle < 0) {
            hiveAngle = -hiveAngle;
        }
        double turretTarget = Range.clip(hiveAngle, TURRET_MIN_ANGLE, TURRET_MAX_ANGLE);

        double turretPower = 0.0;
        if (gamepad1.dpad_right) {
            turretPower = TURRET_POWER;
        } else if (gamepad1.dpad_left) {
            turretPower = -TURRET_POWER;
        } else if (autoAimEnabled) {
            double turretSpeed = TURRET_ENCODER_SIGN * turretMotor.getVelocity() / TURRET_TICKS_PER_DEGREE;
            turretPower = aimPower(turretTarget - turretAngle, turretSpeed);
        }
        turretMotor.setPower(voltageComp.power(turretPower));

        double flywheelTarget = shotVelocity(distance) + velocityTrim;
        flywheelMotor.setVelocity(flywheelRunning ? flywheelTarget : 0.0);
        if (gamepad1.xWasPressed()) {
            savedShots.put(Math.round(distance), Math.round(flywheelTarget));
        }

        // =====================
        // Gate (right bumper) and intake + transfer (right trigger)
        // =====================
        if (gamepad1.aWasPressed()) {
            intakeDirection = -intakeDirection;
        }

        if (gamepad1.right_bumper) {
            gate.setPosition(GATE_OPEN_POSITION);
            gateLoops++;
        } else {
            gate.setPosition(GATE_CLOSED_POSITION);
            gateLoops = 0;
        }
        boolean gateOpen = gateLoops > GATE_OPEN_LOOPS;

        // Runs while the trigger is held, and by itself once the gate is open.
        boolean intakeAndTransferRunning = gamepad1.right_trigger_pressed || gateOpen;
        if (intakeAndTransferRunning) {
            double gateScale = gateOpen ? 1.0 : GATE_CLOSED_TRANSFER_SCALE;
            intakeMotor.setPower(voltageComp.power(intakeDirection * INTAKE_POWER));
            transferMotor.setVelocity(intakeDirection * TRANSFER_POWER * gateScale * TRANSFER_VELOCITY);
        } else {
            intakeMotor.setPower(0.0);
            transferMotor.setPower(0.0);
        }

        // =====================
        // Telemetry
        // =====================
        telemetry.addData("Field X (in)", "%.1f", robotX);
        telemetry.addData("Field Y (in)", "%.1f", robotY);
        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
        if (gamepad1.back && !resetDoneThisHold) {
            telemetry.addData("Odometry reset", "keep holding Back... %.1f s",
                    Math.max(0, RESET_HOLD_SECONDS - resetHoldTimer.seconds()));
        } else {
            telemetry.addData("Odometry resets (hold Back)", resetCount);
        }
        telemetry.addData("Power scale", "%.2f", powerScale);
        telemetry.addData("Battery / compensation", "%.2f V / x%.2f",
                voltageComp.voltage(), voltageComp.scale());
        telemetry.addData("Flywheel", flywheelRunning ? "ON" : "OFF");
        telemetry.addData("Auto-aim", autoAimEnabled ? "ON" : "OFF");
        telemetry.addData("Hive opening (B to change)", HIVE_OPENING_NAMES[hiveOpening]);
        telemetry.addData("Distance (in)", "%.1f", distance);
        telemetry.addData("Flywheel target / actual", "%.0f / %.0f", flywheelTarget, flywheelMotor.getVelocity());
        telemetry.addData("Turret angle / target", "%.1f / %.1f", turretAngle, turretTarget);
        telemetry.addData("Turret can reach hive", turretTarget == hiveAngle ? "YES" : "NO, turn the robot");
        telemetry.addData("Turret ticks", turretTicks);
        telemetry.addData("Turret power", "%.2f", turretPower);
        telemetry.addData("Intake/Transfer", intakeAndTransferRunning ? "ON" : "OFF");
        telemetry.addLine("Saved shots (X to save), copy into SHOT_TABLE:");
        for (Map.Entry<Long, Long> shot : savedShots.entrySet()) {
            telemetry.addLine("{" + shot.getKey() + ", " + shot.getValue() + "},");
        }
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

    /**
     * Motor power that turns the turret toward the target. Positive = counter-clockwise.
     * Returns 0 while the turret is already close enough.
     */
    private double aimPower(double errorDegrees, double degreesPerSecond) {
        double error = Math.abs(errorDegrees);
        if (error <= AIM_STOP_ERROR) {
            onTarget = true;
        } else if (error > AIM_RESTART_ERROR) {
            onTarget = false;
        }
        if (onTarget) {
            return 0.0;
        }
        double power = AIM_KP * errorDegrees
                - AIM_KD * degreesPerSecond
                + AIM_FRICTION_POWER * Math.signum(errorDegrees);
        return Range.clip(power, -AIM_MAX_POWER, AIM_MAX_POWER);
    }

    /** Flywheel speed for a distance, blending between the two nearest SHOT_TABLE rows. */
    private static double shotVelocity(double distance) {
        if (distance <= SHOT_TABLE[0][0]) {
            return SHOT_TABLE[0][1];
        }
        for (int i = 1; i < SHOT_TABLE.length; i++) {
            double[] low = SHOT_TABLE[i - 1];
            double[] high = SHOT_TABLE[i];
            if (distance <= high[0]) {
                return low[1] + (high[1] - low[1]) * (distance - low[0]) / (high[0] - low[0]);
            }
        }
        return SHOT_TABLE[SHOT_TABLE.length - 1][1];
    }

    /** Wraps an angle to between -180 and 180 degrees. */
    private static double wrapDegrees(double angle) {
        return angle - 360 * Math.floor((angle + 180) / 360);
    }

    /** Tells odometry that the robot is at the start position right now. */
    private void resetToStart() {
        follower.setPose(new Pose(START_X, START_Y, Math.toRadians(START_HEADING)));
    }
}
