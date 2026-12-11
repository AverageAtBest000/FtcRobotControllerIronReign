package org.firstinspires.ftc.teamcode.robots.bumblebee;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem.Flywheel;

import java.awt.Robot;

@Config(value = "BumblebeeRRAuton")
@Autonomous(name = "BumbleBee RR", group = "BumbleBee")
public class Auton extends OpMode {

    private enum Stage {
        LAUNCH_PRELOADS,
        INTAKE_FROM_GARDEN,
        GO_TO_LAUNCH,
        DONE
    }

    public static boolean RED_ALLIANCE = true;

    private Robot robot;
    private Stage stage = Stage.LAUNCH_PRELOADS;
    private boolean pathStarted = false;

    public Auton(Robot robot) {
        this.robot = robot;
    }

    @Override
    public void init() {
        robot.driveTrain.setPose(FieldMap.getPose(FieldMap.START_AUDIENCE, RED_ALLIANCE));
    }

    @Override
    public void start() {
        robot.flywheel.setBehavior(Flywheel.Behavior.LAUNCHING);
        stage = Stage.LAUNCH_PRELOADS;
    }

    @Override
    public void loop() {
        switch (stage) {
            case LAUNCH_PRELOADS:
                if (robot.flywheel.getBehavior() != Flywheel.Behavior.IDLE)
                    robot.flywheel.setBehavior(Flywheel.Behavior.LAUNCHING);
                else stage = Stage.INTAKE_FROM_GARDEN;
                break;

            case INTAKE_FROM_GARDEN:
                if (!pathStarted) {
                    Pose2d current = robot.driveTrain.getPose();
                    Pose2d leaveWall = FieldMap.getPose(FieldMap.LEAVE_WALL, RED_ALLIANCE);
                    Pose2d intake = FieldMap.getPose(FieldMap.INTAKE_GARDEN, RED_ALLIANCE);
                    robot.driveTrain.setAction(
                            robot.driveTrain
                                    .actionBuilder(current)
                                    .strafeTo(leaveWall.position) // get off the wall before turning
                                    .strafeToLinearHeading(
                                            intake.position, intake.heading.toDouble())
                                    .build());
                    pathStarted = true;
                } else if (!robot.driveTrain.isBusy()) {
                    pathStarted = false;
                    stage = Stage.GO_TO_LAUNCH;
                }
                break;

            case GO_TO_LAUNCH:
                if (!pathStarted) {
                    Pose2d current = robot.driveTrain.getPose();
                    Pose2d midpoint = FieldMap.getPose(FieldMap.LAUNCH_MIDPOINT, RED_ALLIANCE);
                    Pose2d launch = FieldMap.getPose(FieldMap.FIRE_1, RED_ALLIANCE);
                    double midToLaunch =
                            Math.atan2(
                                    launch.position.y - midpoint.position.y,
                                    launch.position.x - midpoint.position.x);
                    robot.driveTrain.setAction(
                            robot.driveTrain
                                    .actionBuilder(current)
                                    // leave heading toward the midpoint
                                    .setTangent(
                                            Math.atan2(
                                                    midpoint.position.y - current.position.y,
                                                    midpoint.position.x - current.position.x))
                                    .splineToLinearHeading(midpoint, midToLaunch)
                                    .splineToLinearHeading(launch, midToLaunch)
                                    .build());
                    pathStarted = true;
                } else if (!robot.driveTrain.isBusy()) {
                    pathStarted = false;
                    stage = Stage.DONE;
                }
                break;

            case DONE:
                break;
        }

        TelemetryPacket packet = new TelemetryPacket();

        robot.readSensors();
        robot.calc(packet.fieldOverlay());
        robot.act();

        telemetry.addData("Stage", stage);
        packet.put("Stage", stage);
        robot.updateTelemetry(telemetry, packet);

        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

    @Override
    public void stop() {
        robot.stop();
    }
}
