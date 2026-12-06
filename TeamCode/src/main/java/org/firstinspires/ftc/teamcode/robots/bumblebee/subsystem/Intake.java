package org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.robots.bumblebee.util.GangedMotor;

import java.util.LinkedHashMap;
import java.util.Map;

/**
 * Intake driven by two ganged motors ("intake" = leader, "intakeFollower" = follower).
 * See GangedMotor for how the pair is controlled.
 *
 * If "intakeFollower" is not in the robot config, the intake runs on the leader alone.
 */
@Config(value = "BumbleBee_Intake")
public class Intake implements Subsystem {

    // ==================== HARDWARE NAMES ====================
    public static final String LEADER_NAME = "intake";
    public static final String FOLLOWER_NAME = "intakeFollower";

    // Directions are applied at init. Change, then re-init the OpMode.
    // Set so positive power spins both motors the same way at the rollers.
    public static boolean leaderReversed = false;
    public static boolean followerReversed = true;

    // ==================== SPEED ====================
    public static double goalRPM = 1000;     // intake (output) RPM

<<<<<<< HEAD
    private double bareTicksPerRev  = 28.0;
    private double gearRatio = 1.0;
    private double ticksPerRev = bareTicksPerRev * gearRatio;
    private double ticksPerSecond = (ticksPerRev * goalRPM) / 60.0;


    //INTAKING STATES
=======
    private static final double BARE_TICKS_PER_REV = 28.0;
    // Motor revs per intake rev. 3.0 = 3:1 reduction (intake slower than motor).
    // Confirmed on the robot (3:1 reduction). Tunable live in Dashboard.
    public static double gearRatio = 3.0;

    // DIAGNOSTIC: if non-zero, INTAKING/EJECTING run at this fixed power (0..1)
    // instead of the velocity loop. Use it to measure max speed and amps.
    public static double testPower = 0.0;

    // ==================== VELOCITY LOOP GAINS (tune in Dashboard) ====================
    public static double kS = 0.0;
    public static double kV = 1.0 / 2800.0;
    public static double kP = 0.0005;
    public static double kI = 0.0;
    public static boolean readCurrent = true;

    // ==================== STATES ====================
>>>>>>> 6b728bfd5a7a06cb6282657fad5c5e113a405134
    public static enum Behavior {
        OFF,
        INTAKING,
        EJECTING
    }

    private Behavior behavior = Behavior.OFF;

    private final GangedMotor motors;

    public Intake(HardwareMap hardwareMap) {
        motors = new GangedMotor(hardwareMap, "intake",
                LEADER_NAME, direction(leaderReversed),
                FOLLOWER_NAME, direction(followerReversed));
    }

    private static DcMotorSimple.Direction direction(boolean reversed) {
        return reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }

    @Override
    public void readSensors() {
        motors.enableCurrentRead(readCurrent);
        motors.refresh();
    }

    @Override
    public void calc(Canvas fieldOverlay) {
        motors.setGains(kS, kV, kP, kI);

        double ticksPerSecond = rpmToTicks(goalRPM);

        if (testPower != 0 && behavior != Behavior.OFF) {
            motors.setPower(behavior == Behavior.INTAKING ? testPower : -testPower);
            motors.calc();
            return;
        }

        switch (behavior) {
            case OFF:
                motors.setTargetVelocity(0);
                break;
            case INTAKING:
                motors.setTargetVelocity(ticksPerSecond);
                break;
            case EJECTING:
                motors.setTargetVelocity(-ticksPerSecond);
                break;
        }

        motors.calc();
    }

    @Override
    public void act() {
        motors.flush();
    }

    @Override
    public void stop() {
        behavior = Behavior.OFF;
        motors.stop();
    }

    public void setBehavior(Behavior behavior) {
        this.behavior = behavior;
    }

    public Behavior getBehavior() {
        return behavior;
    }

    @Override
    public void resetStates() {
        behavior = Behavior.OFF;
    }

    private double rpmToTicks(double rpm) {
        return rpm * BARE_TICKS_PER_REV * gearRatio / 60.0;
    }

    private double ticksToRpm(double ticksPerSecond) {
        return ticksPerSecond * 60.0 / (BARE_TICKS_PER_REV * gearRatio);
    }

    @Override
    public Map<String, Object> getTelemetry(boolean debug) {
        Map<String, Object> telemetry = new LinkedHashMap<>();

        telemetry.put("Behavior", behavior);
        telemetry.put("Requested RPM", testPower != 0 && behavior != Behavior.OFF ? "TEST POWER " + testPower : String.format("%.0f", ticksToRpm(motors.getTargetVelocity())));
        telemetry.put("Motor ticks/s (req/actual)", String.format("%.0f / %.0f", motors.getTargetVelocity(), motors.getLeaderVelocity()));
        telemetry.put("Actual RPM", String.format("%.0f", ticksToRpm(motors.getLeaderVelocity())));
        if (motors.hasFollower()) {
            telemetry.put("Follower RPM", String.format("%.0f", ticksToRpm(motors.getFollowerVelocity())));
        }
        telemetry.put("Power", String.format("%.2f%s", motors.getAppliedPower(),
                motors.isSaturated() ? "  SATURATED" : ""));
        if (readCurrent) {
            telemetry.put("Amps (lead/follow/total)", String.format("%.2f / %.2f / %.2f",
                    motors.getLeaderAmps(), motors.getFollowerAmps(), motors.getTotalAmps()));
        }
        if (!motors.hasFollower()) {
            telemetry.put("Follower", "NOT CONFIGURED (\"" + FOLLOWER_NAME + "\")");
        }
        if (motors.isDirectionMismatch()) {
            telemetry.put("WARNING", "follower turning opposite to leader - flip followerReversed");
        }
        if (debug) {
            telemetry.put("Battery V", String.format("%.2f", motors.getBatteryVoltage()));
        }

        return telemetry;
    }

    @Override
    public String getTelemetryName() {
        return "Intake";
    }
}
