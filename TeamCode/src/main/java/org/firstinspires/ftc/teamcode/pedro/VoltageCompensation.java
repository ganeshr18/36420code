package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Makes motors act the same on a low battery as on the battery they were tuned on.
 *
 * A motor power of 0.7 means "70% of the battery voltage", so a 12 V battery gives
 * less push than a 13 V one. This scales powers (and velocity PIDF gains) up by
 * NOMINAL_VOLTAGE / battery voltage, so a low battery gets more power to make up for it.
 *
 * Call update() once per loop, then use power() for setPower motors and
 * applyVelocityPIDF() for setVelocity motors.
 */
public class VoltageCompensation {

    /** The battery voltage the powers and PIDF gains were tuned at. Set this to what
     *  the Driver Station showed while tuning (a fresh battery is about 13). */
    public static final double NOMINAL_VOLTAGE = 13.0;

    // Ignore silly readings (sensor glitch, or the battery is nearly dead)
    private static final double MIN_VOLTAGE = 9.0;
    private static final double MAX_VOLTAGE = 14.5;
    // Reading the voltage costs loop time, so only read it this often
    private static final double READ_INTERVAL_SECONDS = 0.1;
    // Smooths the reading so a quick sag from hard driving doesn't make things jumpy.
    // 1.0 = no smoothing, lower = smoother but slower to react.
    private static final double SMOOTHING = 0.3;
    // Only re-send PIDF gains to the hub when the scale changes by more than this
    private static final double PIDF_RESEND_CHANGE = 0.01;

    private final VoltageSensor sensor;
    private final ElapsedTime readTimer = new ElapsedTime();
    private double voltage = NOMINAL_VOLTAGE;

    public VoltageCompensation(HardwareMap hardwareMap) {
        sensor = hardwareMap.voltageSensor.iterator().next();
        voltage = clipVoltage(sensor.getVoltage());
        readTimer.reset();
    }

    /** Reads the battery voltage (at most every READ_INTERVAL_SECONDS). Call once per loop. */
    public void update() {
        if (readTimer.seconds() < READ_INTERVAL_SECONDS) {
            return;
        }
        readTimer.reset();
        voltage += SMOOTHING * (clipVoltage(sensor.getVoltage()) - voltage);
    }

    /** Smoothed battery voltage. */
    public double voltage() {
        return voltage;
    }

    /** How much to multiply powers by: above 1 on a low battery. */
    public double scale() {
        return NOMINAL_VOLTAGE / voltage;
    }

    /** A setPower value, made stronger on a low battery. Never goes past +-1. */
    public double power(double power) {
        return Range.clip(power * scale(), -1.0, 1.0);
    }

    /**
     * Velocity control (setVelocity) on the hub works in power units too, so its feedforward
     * falls short on a low battery and the motor runs slow. This scales the gains to match.
     * Call every loop; it only talks to the hub when the scale has actually changed.
     */
    public void applyVelocityPIDF(VelocityMotor motor) {
        // strength 1 = full boost, 0.5 = half the boost, 0 = no boost
        double scale = 1.0 + motor.strength * (scale() - 1.0);
        if (Math.abs(scale - motor.sentScale) <= PIDF_RESEND_CHANGE) {
            return;
        }
        PIDFCoefficients base = motor.baseGains;
        motor.motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(base.p * scale, base.i * scale, base.d * scale, base.f * scale));
        motor.sentScale = scale;
    }

    private static double clipVoltage(double v) {
        return Range.clip(v, MIN_VOLTAGE, MAX_VOLTAGE);
    }

    /** A setVelocity motor plus the PIDF gains it was tuned with at NOMINAL_VOLTAGE. */
    public static class VelocityMotor {
        final DcMotorEx motor;
        final PIDFCoefficients baseGains;
        final double strength;
        double sentScale = Double.NaN;  // NaN so the first applyVelocityPIDF() always sends

        /** Full low-battery boost. */
        public VelocityMotor(DcMotorEx motor, double p, double i, double d, double f) {
            this(motor, p, i, d, f, 1.0);
        }

        /** strength: how much of the low-battery boost to use (1 = all, 0.5 = half, 0 = none). */
        public VelocityMotor(DcMotorEx motor, double p, double i, double d, double f, double strength) {
            this.motor = motor;
            this.baseGains = new PIDFCoefficients(p, i, d, f);
            this.strength = strength;
        }
    }
}
