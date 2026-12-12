package org.firstinspires.ftc.teamcode.robots.bumblebee;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem.Flywheel;
import org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem.Intake;
import org.firstinspires.ftc.teamcode.robots.lebot2.util.TelemetryProvider;

import java.util.LinkedHashMap;
import java.util.Map;

@Config(value = "BumblebeeRRAuton")
public class Autonomous implements TelemetryProvider {

    private enum AutonState {
        LAUNCH_PRELOADS,
        INTAKE_FROM_GARDEN,
        GO_TO_LAUNCH,
        LAUNCH_INTAKED,
        DONE,
        DRIVE_FORTH
    }
    public static boolean temp = true;
    public static double DRIVE_FORTH_INCHES = 12.0;
    private Robot robot;
    private AutonState autonState = AutonState.LAUNCH_PRELOADS;
    private boolean pathStarted = false;
    private final ElapsedTime autonTimer = new ElapsedTime();

    // Autonomous time limit
    public static final double AUTON_DURATION_SECONDS = 30.0;

    public Autonomous(Robot robot) {
        this.robot = robot;
    }

    public void init() {
        if (robot.getStartingPosition() == Robot.StartingPosition.UNKNOWN)
            robot.setStartingPosition(Robot.StartingPosition.AUDIENCE);
    }

    public void start() {
        robot.flywheel.setBehavior(Flywheel.Behavior.LAUNCHING);
        autonState = AutonState.LAUNCH_PRELOADS;
        autonTimer.reset();
    }

    public void loop() {
        switch (autonState) {
            case LAUNCH_PRELOADS:
                if (robot.flywheel.getBehavior() != Flywheel.Behavior.IDLE)
                    robot.flywheel.setBehavior(Flywheel.Behavior.LAUNCHING);
                else if(temp) autonState = AutonState.DRIVE_FORTH;
                else autonState = AutonState.INTAKE_FROM_GARDEN;
                break;

            case INTAKE_FROM_GARDEN:
                if (!pathStarted) {
                    robot.intake.setBehavior(Intake.Behavior.INTAKING);
                    Pose2d current = robot.driveTrain.getPose();
                    Pose2d leaveWall = FieldMap.getPose(FieldMap.LEAVE_WALL, robot.isRedAlliance);
                    Pose2d rowStart = FieldMap.getPose(FieldMap.BALL_ROW_START, robot.isRedAlliance);
                    Pose2d intake = FieldMap.getPose(FieldMap.INTAKE_GARDEN, robot.isRedAlliance);
                    robot.driveTrain.setAction(
                            robot.driveTrain
                                    .actionBuilder(current)
                                    .strafeTo(leaveWall.position) // get off the wall before turning
                                    // finish turning BEFORE reaching the POLLEN
                                    .strafeToLinearHeading(
                                            rowStart.position, rowStart.heading.toDouble())
                                    // sweep along the audience wall into the corner
                                    .strafeTo(intake.position)
                                    .build());
                    pathStarted = true;
                } else if (!robot.driveTrain.isBusy()) {
                    pathStarted = false;
                    autonState = AutonState.GO_TO_LAUNCH;
                }
                break;

            case GO_TO_LAUNCH:
                if (!pathStarted) {
                    Pose2d current = robot.driveTrain.getPose();
                    // Back straight out of the GARDEN corner first. Turning or curving from inside
                    // the corner hits the wall, and a direct path clips the red wall FLOWER.
                    Pose2d backOut = FieldMap.getPose(FieldMap.BALL_ROW_START, robot.isRedAlliance);
                    Pose2d midpoint = FieldMap.getPose(FieldMap.LAUNCH_MIDPOINT, robot.isRedAlliance);
                    Pose2d launch = FieldMap.getPose(FieldMap.FIRE_1, robot.isRedAlliance);
                    double midToLaunch =
                            Math.atan2(
                                    launch.position.y - midpoint.position.y,
                                    launch.position.x - midpoint.position.x);
                    robot.driveTrain.setAction(
                            robot.driveTrain
                                    .actionBuilder(current)
                                    .strafeTo(backOut.position)
                                    .setTangent(
                                            Math.atan2(
                                                    midpoint.position.y - backOut.position.y,
                                                    midpoint.position.x - backOut.position.x))
                                    .splineToLinearHeading(midpoint, midToLaunch)
                                    .splineToLinearHeading(launch, midToLaunch)
                                    .build());
                    pathStarted = true;
                } else if (!robot.driveTrain.isBusy()) {
                    pathStarted = false;
                    robot.flywheel.setBehavior(Flywheel.Behavior.LAUNCHING);
                    autonState = AutonState.LAUNCH_INTAKED;
                }
                break;

            case LAUNCH_INTAKED:
                if (robot.flywheel.getBehavior() == Flywheel.Behavior.IDLE) {
                    robot.intake.setBehavior(Intake.Behavior.OFF);
                    autonState = AutonState.DONE;
                }
                break;

            case DRIVE_FORTH:
                // Drive straight forward (the way the robot is facing) and stop.
                if (!pathStarted) {
                    Pose2d current = robot.driveTrain.getPose();
                    robot.driveTrain.setAction(
                            robot.driveTrain
                                    .actionBuilder(current)
                                    .strafeTo(current.position.plus(
                                            current.heading.vec().times(DRIVE_FORTH_INCHES)))
                                    .build());
                    pathStarted = true;
                } else if (!robot.driveTrain.isBusy()) {
                    pathStarted = false;
                    autonState = AutonState.DONE;
                }
                break;

            case DONE:
                break;
        }
    }

    /** Get time remaining in autonomous period. */
    public double getTimeRemaining() {
        return Math.max(0, AUTON_DURATION_SECONDS - autonTimer.seconds());
    }

    // ==================== TELEMETRY ====================

    @Override
    public String getTelemetryName() {
        return "Autonomous";
    }

    @Override
    public Map<String, Object> getTelemetry(boolean debug) {
        Map<String, Object> telemetry = new LinkedHashMap<>();

        telemetry.put("State", autonState);
        telemetry.put("Time Remaining", String.format("%.1fs", getTimeRemaining()));

        return telemetry;
    }
}
