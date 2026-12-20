package org.firstinspires.ftc.teamcode.robots.bumblebee;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem.DeployServo;
import org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem.Intake;
import org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem.Flywheel;
import org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem.Ramp;
import org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem.Subsystem;
import org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem.drivetrain.DriveTrain;

import com.acmerobotics.roadrunner.Pose2d;
import org.firstinspires.ftc.teamcode.robots.bumblebee.util.TelemetryProvider;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Robot coordinator class for Bumblebee.
 *
 * THREE-PHASE UPDATE CYCLE:
 * Every loop, Robot.update() executes:
 *   Phase 1: readSensors() - All I2C reads, bulk cache clear
 *   Phase 2: calc()        - Subsystem state machines
 *   Phase 3: act()         - Flush motor/servo commands
 */

@Config(value = "Bumblebee_Robot")
public class Robot implements TelemetryProvider {

    // Subsystems
    public final DriveTrain driveTrain;
    public final Intake intake;
    public final Flywheel flywheel;
    public final Ramp ramp;
    public final DeployServo deployServo;
    public final List<Subsystem> subsystems = new ArrayList<>();
    private final List<LynxModule> hubs;

    private final VoltageSensor voltageSensor;
    private double voltage = 12.0;

    // Configuration
    public static boolean isRedAlliance = true;
    public static boolean driveRobotCentric = true;

    // Starting position configuration
    public enum StartingPosition {
        UNKNOWN,      // Position unknown
        AUDIENCE,     // Touching audience wall
        CALIBRATION   // Field center facing blue goal
    }
    private StartingPosition startingPosition = StartingPosition.AUDIENCE;
    private boolean initialPositionSet = true;

    public static final Pose2d CALIBRATION_POSE = new Pose2d(0, 0, 0);

    public Robot(HardwareMap hardwareMap) {
        // MANUAL bulk caching - requires clearBulkCache() at the start of each loop
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        driveTrain = new DriveTrain(hardwareMap, FieldMap.get(FieldMap.START_AUDIENCE,isRedAlliance).toPose2d(), driveRobotCentric);
        intake = new Intake(hardwareMap);
        flywheel = new Flywheel(hardwareMap);
        ramp = new Ramp(hardwareMap);
        deployServo = new DeployServo(hardwareMap);

        subsystems.add(driveTrain);
        subsystems.add(intake);
        subsystems.add(flywheel);
        subsystems.add(ramp);
        subsystems.add(deployServo);

        voltageSensor = hardwareMap.voltageSensor.iterator().next();
    }

    /**
     * Main update method - called every loop cycle.
     *
     * @param fieldOverlay Canvas for drawing on FTC Dashboard
     */
    public void update(Canvas fieldOverlay) {

        // ===== PHASE 1: READ ALL SENSORS =====
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }

        for (Subsystem subsystem : subsystems) {
            subsystem.readSensors();
        }

        voltage = voltageSensor.getVoltage();

        // ===== PHASE 2: CALCULATIONS =====
        for (Subsystem subsystem : subsystems) {
            subsystem.calc(fieldOverlay);
        }

        // ===== PHASE 3: WRITE ALL OUTPUTS =====
        for (Subsystem subsystem : subsystems) {
            subsystem.act();
        }
    }

    /**
     * Set alliance color. Re-applies starting pose if position is already selected,
     * since pose coordinates depend on alliance (Y and heading are reflected for blue).
     */
    public void setAlliance(boolean isRed) {
        isRedAlliance = isRed;

        if (startingPosition != StartingPosition.UNKNOWN && initialPositionSet) {
            driveTrain.setPose(getStartingPose(startingPosition));
        }
    }

    // ==================== STARTING POSITION ====================

    /**
     * Set starting position and initialize drivetrain pose.
     * Call during init_loop based on driver selection.
     */
    public void setStartingPosition(StartingPosition position) {
        this.startingPosition = position;

        if (position == StartingPosition.UNKNOWN) {
            initialPositionSet = false;
        } else {
            driveTrain.setPose(getStartingPose(position));
            initialPositionSet = true;
        }
    }

    /**
     * Get the starting pose for a given position based on current alliance.
     */
    public Pose2d getStartingPose(StartingPosition position) {
        if (position == StartingPosition.CALIBRATION) {
            return CALIBRATION_POSE;
        }

        return FieldMap.getPose(FieldMap.START_AUDIENCE, isRedAlliance);
    }

    public double getDriverForward() {
        return isRedAlliance ? Math.PI / 2 : -Math.PI / 2;
    }

    public StartingPosition getStartingPosition() {
        return startingPosition;
    }

    public void stop() {
        for (Subsystem subsystem : subsystems) {
            subsystem.stop();
        }
    }

    public void resetStates() {
        for (Subsystem subsystem : subsystems) {
            subsystem.resetStates();
        }
    }

    @Override
    public String getTelemetryName() {
        return "Robot";
    }

    @Override
    public Map<String, Object> getTelemetry(boolean debug) {
        Map<String, Object> telemetry = new LinkedHashMap<>();

        telemetry.put("Alliance", isRedAlliance ? "RED" : "BLUE");
        telemetry.put("Start Pos", startingPosition + (initialPositionSet ? "" : " (unset)"));

        if (debug) {
            telemetry.put("Voltage", String.format("%.1f V", voltage));
        }

        return telemetry;
    }
}
