package org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem;

import static org.firstinspires.ftc.teamcode.robots.csbot.util.Utils.servoNormalize;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.robots.bumblebee.util.LazyServo;

import java.util.LinkedHashMap;
import java.util.Map;

@Config(value = "BumbleBee_Flywheel")
public class Flywheel implements Subsystem {

    // ==================== HARDWARE  ====================
    private final DcMotorEx flywheel;
    // CH Servo Port 4 - Port 3 is dead
    private final LazyServo gate;

    // ==================== CONSTANTS ====================
    public static double GOAL_RPM = 2750;
    public static double RPM_TOLERANCE = 25;
    public static long FEED_TIME_MS = 4000L;
    public static long SPIN_UP_TIMEOUT_MS = 2000L;
    // Flywheel spins at GOAL_RPM * IDLE_POWER_FRACTION when it is idle
    public static double IDLE_POWER_FRACTION = 0.5;
    public static double OPEN_POS_TICKS = 1600.0;
    public static double CLOSE_POS_TICKS = 1520.0;
    private static final double BARE_TICKS_PER_REV = 28.0;

    // Motor revs per flywheel rev. 48/30 = motor turns 1.6x per flywheel turn.
    // GOAL_RPM 2750 was tuned with this ratio (52a1c70c).
    private static final double GEAR_RATIO = 48.0 / 30.0;
    private double ticksPerSecond = 0;
    private double measuredTicksPerSecond = 0;
    private static final double ticksPerRev = BARE_TICKS_PER_REV * GEAR_RATIO;

    private double currentRPM = 0;
    private boolean feeding = false;
    private final ElapsedTime feedTimer = new ElapsedTime();
    private final ElapsedTime spinUpTimer = new ElapsedTime();

    private final ElapsedTime bangBangTimer = new ElapsedTime();
    public static double bangBangTimeDelay_ms = 0.0;

    public static double bangBangDuration = 4;

    public static enum Behavior {
        STOPPED,
        IDLE,
        LAUNCHING,
        LAUNCHING_BANG_BANG
    }

    private Behavior behavior = Behavior.STOPPED;

    // ==================== PULSE MODE ====================
    // Opens and closes gate maxPulse times
    // open for pulseOpenTime_ms, then closed for pulseClosedTime_ms.
    public static boolean pulse = true;
    public static double pulseOpenTime_ms = 200.0;
    public static double pulseClosedTime_ms = 200.0;
    public static int maxPulse = 6;
    public static int waitForPulse = 2;

    // ==================== BANG-BANG MODE ====================
    private boolean bangBang = false;

    // Named for where the gate physically is
    private enum PulseState {
        CLOSED,
        OPEN
    }

    private PulseState pulseState = PulseState.CLOSED;
    private int pulseCount = 0;
    private final ElapsedTime pulseTimer = new ElapsedTime();

    // ==================== VELOCITY PID VARS ====================

    public Flywheel(HardwareMap hardwareMap) {
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setDirection(DcMotorSimple.Direction.REVERSE);

        gate = new LazyServo(hardwareMap, "gate");
    }

    @Override
    public void readSensors() {}

    @Override
    public void calc(Canvas fieldOverlay) {
        measuredTicksPerSecond = flywheel.getVelocity();
        currentRPM = (measuredTicksPerSecond * 60.0) / ticksPerRev;

        boolean atSpeed = Math.abs(currentRPM - GOAL_RPM) <= RPM_TOLERANCE;
        boolean spinUpTimedOut = spinUpTimer.milliseconds() >= SPIN_UP_TIMEOUT_MS;

        if (!feeding && (atSpeed || spinUpTimedOut)) {
            feeding = true;
            feedTimer.reset();
        }
        switch (behavior) {
            case STOPPED:
                handleStoppedMode();
                break;

            case IDLE:
                handleIdleMode();
                break;

            case LAUNCHING:
                handleLaunchMode();
                break;

            case LAUNCHING_BANG_BANG:
                handleLaunchModeBangBang();
                break;
        }
    }

    @Override
    public void act() {

        //if (bangBang) flywheel.setPower(1.0);
        //else flywheel.setVelocity(ticksPerSecond);

        gate.flush();
    }

    @Override
    public void stop() {
        flywheel.setPower(0);
        gate.setPosition(servoNormalize(CLOSE_POS_TICKS));
        gate.flush();
        feeding = false;
        behavior = Behavior.STOPPED;
        bangBang = false;
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    private void handleIdleMode() {

        ticksPerSecond = (ticksPerRev * GOAL_RPM * IDLE_POWER_FRACTION) / 60.0;
        feeding = false;
        gate.setPosition(servoNormalize(CLOSE_POS_TICKS));
    }

    private void handleStoppedMode() {
        ticksPerSecond = 0;
        feeding = false;
        gate.setPosition(servoNormalize(CLOSE_POS_TICKS));
    }

    private void handleLaunchMode() {
        ticksPerSecond = (ticksPerRev * GOAL_RPM) / 60.0;
        if (pulse) {
            if (feeding) choosePos();
            double gatePos = (pulseState == PulseState.OPEN) ? OPEN_POS_TICKS : CLOSE_POS_TICKS;
            gate.setPosition(servoNormalize(gatePos));

            if (pulseCount >= maxPulse) {
                behavior = Behavior.IDLE;
                ticksPerSecond = (ticksPerRev * GOAL_RPM * IDLE_POWER_FRACTION) / 60.0;
                feeding = false;
            }
        } else {
            if (feeding) {
                gate.setPosition(servoNormalize(OPEN_POS_TICKS));

                if (feedTimer.milliseconds() >= FEED_TIME_MS) {
                    behavior = Behavior.IDLE;
                    ticksPerSecond = (ticksPerRev * GOAL_RPM * IDLE_POWER_FRACTION) / 60.0;
                    feeding = false;
                }
            } else {
                gate.setPosition(servoNormalize(CLOSE_POS_TICKS));
            }
        }
    }


    private boolean began  = false;
    private void handleLaunchModeBangBang() {


        ticksPerSecond = (ticksPerRev * GOAL_RPM) / 60.0;

//        if (feeding) {
//            choosePos();
//            // Switch to full power once
//            if (pulseCount >= waitForPulse && !bangBang) {
//                flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//                bangBang = true;
//            }
//        }

        if(feeding){
            gate.setPosition(servoNormalize(OPEN_POS_TICKS));
            if(bangBangTimer.milliseconds() >= bangBangTimeDelay_ms && !bangBang){
                flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                bangBang = true;
            }
        }

//        double gatePos = (pulseState == PulseState.OPEN) ? OPEN_POS_TICKS : CLOSE_POS_TICKS;
//        gate.setPosition(servoNormalize(gatePos));

        if (bangBangTimer.seconds() >= bangBangDuration) {
            endBangBang();
        }
    }

 // Swaps between two servo poses when in pulse mode.
    private void choosePos(){
        double pulseElapsed = pulseTimer.milliseconds();
        if (pulseState == PulseState.CLOSED
                && (pulseCount == 0 || pulseElapsed >= pulseClosedTime_ms)) {
            pulseState = PulseState.OPEN;
            pulseTimer.reset();
        } else if (pulseState == PulseState.OPEN && pulseElapsed >= pulseOpenTime_ms) {
            pulseState = PulseState.CLOSED;
            pulseTimer.reset();
            pulseCount++;
        }
    }

    private void endBangBang() {
        bangBang = false;
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        behavior = Behavior.IDLE;
        ticksPerSecond = (ticksPerRev * GOAL_RPM * IDLE_POWER_FRACTION) / 60.0;
        feeding = false;
    }

    public Behavior getBehavior() {
        return behavior;
    }

    public void setBehavior(Behavior behavior) {
        if (this.behavior != behavior) {
            feeding = false;
            spinUpTimer.reset();
            // Reset pulse sequence for every launch
            pulseState = PulseState.CLOSED;
            pulseCount = 0;
            pulseTimer.reset();
            bangBangTimer.reset();
        }

        if (behavior != Behavior.LAUNCHING_BANG_BANG && bangBang) {
            bangBang = false;
            flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        this.behavior = behavior;
    }

    @Override
    public void resetStates() {
        bangBang = false;
        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    @Override
    public Map<String, Object> getTelemetry(boolean debug) {

        Map<String, Object> telemetry = new LinkedHashMap<>();

        telemetry.put("Behavior", behavior);
        telemetry.put("RPM", currentRPM);
        telemetry.put("Goal RPM", GOAL_RPM);
        telemetry.put("Current", flywheel.getCurrent(CurrentUnit.AMPS) * 340.0 );
        telemetry.put("Power", flywheel.getPower() * 2350 );
        telemetry.put("Ticks Per Second", flywheel.getVelocity());
        telemetry.put(
                "Motor ticks/s (req/actual)",
                String.format("%.0f / %.0f", ticksPerSecond, measuredTicksPerSecond));
        telemetry.put("Feeding", feeding);
        return telemetry;
    }

    @Override
    public String getTelemetryName() {
        return "Flywheel";
    }
}
