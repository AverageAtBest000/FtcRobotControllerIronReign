package org.firstinspires.ftc.teamcode.robots.bumblebee.util;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * A "virtual motor" made of two motors that are mechanically ganged on one shaft.
 *
 * WHY NOT setVelocity() ON BOTH MOTORS?
 * Each hub port runs its own velocity PID. On a shared shaft, two independent loops
 * fight each other: tiny differences in encoders/tuning make one motor drive while the
 * other brakes. That wastes current and caps speed.
 *
 * HOW THIS WORKS
 * - ONE velocity loop runs here in software, using the LEADER's encoder as feedback.
 * - The SAME power is sent to both motors (RUN_WITHOUT_ENCODER), so they share the load.
 * - The follower's encoder is optional. If it is wired, it is used as a direction check.
 *
 * DIRECTIONS
 * Set each motor's direction so that positive power spins the mechanism the SAME way.
 * Motors mounted facing each other usually need opposite directions.
 * If the follower direction is wrong, the motors stall each other at high current.
 * Watch the per-motor amps the first time you run it, and start at low speed.
 *
 * THREE-PHASE USAGE (matches Subsystem):
 *   readSensors(): refresh()
 *   calc():        setTargetVelocity(...) then calc()
 *   act():         flush()
 *
 * Units: velocities are MOTOR encoder ticks per second (before any gearbox).
 */
public class GangedMotor {

    // ==================== HARDWARE ====================
    private final DcMotorEx leader;
    private final DcMotorEx follower;        // null if not in the robot config
    private final VoltageSensor voltageSensor;
    private final String name;

    // ==================== CONTROL GAINS ====================
    // Power = (kS*sign + kV*target) * (nominalVoltage / batteryVoltage) + kP*error + kI*integral
    public double kS = 0.0;                  // static friction power
    public double kV = 1.0 / 2800.0;         // power per tick/s (bare 6000 RPM motor, 28 ticks/rev = 2800 t/s at 12 V)
    public double kP = 0.0005;               // power per tick/s of error
    public double kI = 0.0;                  // power per (tick/s * s) of accumulated error
    public double integralLimit = 0.3;       // max power contributed by the integral term
    public double nominalVoltage = 12.0;

    // ==================== OPTIONS ====================
    private boolean readCurrent = true;      // each current read is a separate hub command (~2 ms)
    public double directionCheckMinVel = 100; // ticks/s; below this the direction check is skipped

    // ==================== STATE ====================
    private double targetVelocity = 0;       // ticks/s
    private boolean openLoop = false;
    private double openLoopPower = 0;

    private double leaderVelocity = 0;
    private double followerVelocity = 0;
    private double leaderAmps = 0;
    private double followerAmps = 0;
    private double batteryVoltage = 12.0;

    private double appliedPower = 0;
    private double lastFlushedPower = Double.NaN;
    private double integral = 0;
    private long lastCalcNanos = 0;
    private boolean saturated = false;
    private boolean directionMismatch = false;

    /**
     * @param followerName hardware name of the follower. If it is not in the robot config,
     *                     the ganged motor runs on the leader alone (see hasFollower()).
     */
    public GangedMotor(HardwareMap hardwareMap, String name,
                       String leaderName, DcMotorSimple.Direction leaderDirection,
                       String followerName, DcMotorSimple.Direction followerDirection) {
        this.name = name;

        leader = hardwareMap.get(DcMotorEx.class, leaderName);
        configure(leader, leaderDirection);

        follower = hardwareMap.tryGet(DcMotorEx.class, followerName);
        if (follower != null) configure(follower, followerDirection);

        voltageSensor = hardwareMap.voltageSensor.iterator().next();
    }

    private static void configure(DcMotorEx motor, DcMotorSimple.Direction direction) {
        motor.setDirection(direction);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        // Encoder still counts and reports velocity in RUN_WITHOUT_ENCODER;
        // this mode just turns off the hub's own velocity PID.
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    // ==================== PHASE 1: READ SENSORS ====================

    public void refresh() {
        leaderVelocity = leader.getVelocity();
        followerVelocity = (follower != null) ? follower.getVelocity() : 0;
        batteryVoltage = voltageSensor.getVoltage();

        if (readCurrent) {
            leaderAmps = leader.getCurrent(CurrentUnit.AMPS);
            followerAmps = (follower != null) ? follower.getCurrent(CurrentUnit.AMPS) : 0;
        }
    }

    // ==================== PHASE 2: CALCULATIONS ====================

    /** Closed-loop velocity request, in motor ticks per second. */
    public void setTargetVelocity(double ticksPerSecond) {
        if (openLoop || Math.signum(ticksPerSecond) != Math.signum(targetVelocity)) integral = 0;
        openLoop = false;
        targetVelocity = ticksPerSecond;
    }

    /** Open-loop power request (-1..1), bypasses the velocity loop. Useful for testing. */
    public void setPower(double power) {
        openLoop = true;
        openLoopPower = Range.clip(power, -1, 1);
        targetVelocity = 0;
        integral = 0;
    }

    public void calc() {
        long now = System.nanoTime();
        double dt = (lastCalcNanos == 0) ? 0 : (now - lastCalcNanos) / 1e9;
        lastCalcNanos = now;

        // Direction check: if both encoders report motion in opposite directions,
        // the follower direction setting is wrong and the motors are fighting.
        directionMismatch = follower != null
                && Math.abs(leaderVelocity) > directionCheckMinVel
                && Math.abs(followerVelocity) > directionCheckMinVel
                && Math.signum(leaderVelocity) != Math.signum(followerVelocity);

        if (openLoop) {
            appliedPower = openLoopPower;
            saturated = Math.abs(appliedPower) >= 1.0;
            return;
        }

        if (targetVelocity == 0) {
            appliedPower = 0;
            integral = 0;
            saturated = false;
            return;
        }

        double voltageScale = nominalVoltage / Math.max(batteryVoltage, 6.0);
        double feedforward = (kS * Math.signum(targetVelocity) + kV * targetVelocity) * voltageScale;
        double error = targetVelocity - leaderVelocity;

        double unclipped = feedforward + kP * error + kI * integral;
        saturated = Math.abs(unclipped) >= 1.0;

        // Only integrate while not saturated (anti-windup)
        if (!saturated && kI != 0) {
            integral += error * dt;
            double maxIntegral = integralLimit / kI;
            integral = Range.clip(integral, -Math.abs(maxIntegral), Math.abs(maxIntegral));
        }

        appliedPower = Range.clip(feedforward + kP * error + kI * integral, -1, 1);
    }

    // ==================== PHASE 3: ACT ====================

    public void flush() {
        if (appliedPower != lastFlushedPower) {
            leader.setPower(appliedPower);
            if (follower != null) follower.setPower(appliedPower);
            lastFlushedPower = appliedPower;
        }
    }

    /** Immediate stop, bypassing the three-phase cycle. */
    public void stop() {
        targetVelocity = 0;
        openLoop = false;
        appliedPower = 0;
        integral = 0;
        leader.setPower(0);
        if (follower != null) follower.setPower(0);
        lastFlushedPower = 0;
    }

    // ==================== CONFIG / GETTERS ====================

    public void setGains(double kS, double kV, double kP, double kI) {
        this.kS = kS;
        this.kV = kV;
        this.kP = kP;
        this.kI = kI;
    }

    public void enableCurrentRead(boolean enabled) { readCurrent = enabled; }

    public String getName() { return name; }
    public boolean hasFollower() { return follower != null; }
    public double getTargetVelocity() { return targetVelocity; }
    public double getLeaderVelocity() { return leaderVelocity; }
    public double getFollowerVelocity() { return followerVelocity; }
    public double getLeaderAmps() { return leaderAmps; }
    public double getFollowerAmps() { return followerAmps; }
    public double getTotalAmps() { return leaderAmps + followerAmps; }
    public double getAppliedPower() { return appliedPower; }
    public double getBatteryVoltage() { return batteryVoltage; }
    /** True when the loop wants more than full power: the mechanism is at its ceiling. */
    public boolean isSaturated() { return saturated; }
    /** True when the encoders say the two motors are turning opposite ways (follower direction wrong). */
    public boolean isDirectionMismatch() { return directionMismatch; }
}
