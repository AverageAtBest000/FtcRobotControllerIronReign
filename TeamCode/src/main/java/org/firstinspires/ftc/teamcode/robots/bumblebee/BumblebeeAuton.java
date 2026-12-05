package org.firstinspires.ftc.teamcode.robots.bumblebee;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcontroller.external.samples.RobotTeleopTank_Iterative;
import org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem.Flywheel;

@Config(value = "BumblebeeAuton")
@Autonomous(name = "BumbleBee", group = "BumbleBee")
//TODO implement waypoint class for position access
public class BumblebeeAuton extends OpMode {

    public static double driveDelay_ms = 0;
    public static double drivePower = 0.25;
    public static double driveTime_ms = 250;
    public static double shootTimeout_ms = 6000;
    private enum Stage { LAUNCH_PRELOADS, INTAKE_FROM_GARDEN, GO_TO_LAUNCH, DONE }
    public static double INTAKE_GARDEN_X = 60.0;
    public static double INTAKE_GARDEN_Y =  -60.0;

    public static double LAUNCH_MIDPOINT_X = -44.0;
    public static double LAUNCH_MIDPOINT_Y = -32.0;

    public static double LAUNCH_AFTER_TIP_X = -34.0;

    public static double LAUNCH_AFTER_TIP_Y = -12.0;

    private Robot robot;
    private Stage stage = Stage.LAUNCH_PRELOADS;
    private boolean pathStarted = false;

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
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
                if(robot.flywheel.getBehavior() != Flywheel.Behavior.IDLE) robot.flywheel.setBehavior(Flywheel.Behavior.LAUNCHING);
                else stage = Stage.INTAKE_FROM_GARDEN;
                break;

            case INTAKE_FROM_GARDEN:
                if (!pathStarted) {
                    Pose2d current = robot.driveTrain.getPose();
                    robot.driveTrain.setAction(robot.driveTrain.actionBuilder(current)
                            .strafeTo(new Vector2d(50, current.position.y))
                            .strafeToLinearHeading(new Vector2d(INTAKE_GARDEN_X, INTAKE_GARDEN_Y), Math.toRadians(-90))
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
                    double midToLaunch = Math.atan2(LAUNCH_AFTER_TIP_Y - LAUNCH_MIDPOINT_Y, LAUNCH_AFTER_TIP_X - LAUNCH_MIDPOINT_X);
                    robot.driveTrain.setAction(robot.driveTrain.actionBuilder(current)
                            .setTangent(Math.atan2(LAUNCH_MIDPOINT_Y - current.position.y, LAUNCH_MIDPOINT_X - current.position.x)) // leave heading toward the midpoint
                            .splineToLinearHeading(new Pose2d(LAUNCH_MIDPOINT_X, LAUNCH_MIDPOINT_Y, Math.toRadians(-45)), midToLaunch)
                            .splineToLinearHeading(new Pose2d(LAUNCH_AFTER_TIP_X, LAUNCH_AFTER_TIP_Y, Math.toRadians(0)), midToLaunch)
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

        robot.readSensors();
        robot.calc(new Canvas());
        robot.act();

        telemetry.addData("Stage", stage);
        telemetry.update();
    }

    @Override
    public void stop() {
        robot.stop();
    }
}
