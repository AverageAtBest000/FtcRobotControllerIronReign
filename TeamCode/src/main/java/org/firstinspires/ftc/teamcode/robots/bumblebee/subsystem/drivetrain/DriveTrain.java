package org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem.drivetrain;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Drawing;
import org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem.Subsystem;

import java.util.LinkedHashMap;
import java.util.Map;

@Config(value = "BumbleBee_DriveTrain")
public class DriveTrain implements Subsystem {
    //  SET TO FALSE FOR FIELD CENTRIC
    public boolean isRobotCentric;

    // ======================= DRIVE DECLARATIONS =====================================
    private final MecanumDrive mecanumDrive;
    private PoseVelocity2d powers = new PoseVelocity2d(new Vector2d(0, 0), 0);

    private double forward;
    private double strafe;
    private double turn;

    private Action action = null;

    public static enum Behavior {
        MANUAL,
        TRAJECTORY
    }

    Behavior behavior = Behavior.MANUAL;

    public DriveTrain(HardwareMap hardwareMap, Pose2d startPos, boolean isRobotCentric) {
        mecanumDrive = new MecanumDrive(hardwareMap, startPos);
        this.isRobotCentric = isRobotCentric;
    }

    @Override
    public void readSensors() {
        mecanumDrive.localizer.refresh();
    }

    @Override
    public void calc(Canvas fieldOverlay) {
        fieldOverlay.setStroke("#3F51B5");
        Drawing.drawRobot(fieldOverlay, getPose());

        switch (behavior) {
            case MANUAL:
                powers = new PoseVelocity2d(new Vector2d(forward, -strafe), -turn);
                break;

            case TRAJECTORY:
                if (!action.run(new TelemetryPacket())) {
                    action = null;
                    behavior = Behavior.MANUAL;
                }

                break;
        }
    }

    @Override
    public void act() {
        if (behavior != Behavior.TRAJECTORY) mecanumDrive.setDrivePowers(powers);
    }

    @Override
    public void stop() {
        action = null;
        behavior = Behavior.MANUAL;
        powers = new PoseVelocity2d(new Vector2d(0.0, 0.0), 0.0);
        mecanumDrive.setDrivePowers(powers);
    }

    public Pose2d getPose() {
        return mecanumDrive.localizer.getPose();
    }

    // ============================ ROAD RUNNER =========================
    /** Start following an action. It runs one step per loop inside calc(). */
    public void setAction(Action action) {
        this.action = action;
        behavior = Behavior.TRAJECTORY;
    }

    public TrajectoryActionBuilder actionBuilder(Pose2d startPose) {
        return mecanumDrive.actionBuilder(startPose);
    }

    public boolean isBusy() {
        return behavior == Behavior.TRAJECTORY;
    }

    /** Tell the localizer where the robot really is (field coordinates, inches/radians). */
    public void setPose(Pose2d pose) {
        mecanumDrive.localizer.setPose(pose);
    }

    public void resetHeading(double heading) {
        setPose(new Pose2d(getPose().position, heading));
    }

    @Override
    public void resetStates() {}

    // ============================ TELE-OP =============================
    public void drive(double forward, double strafe, double turn) {
        this.forward = forward;
        this.strafe = strafe;
        this.turn = turn;
    }

    public void driveFieldCentric(double forward, double strafe, double turn, double driverForward) {

        double theta = Math.atan2(forward, strafe);
        double r = Math.hypot(strafe, forward);

        theta = AngleUnit.normalizeRadians(theta - (getPose().heading.toDouble() - driverForward));

        double newForward = r * Math.sin(theta);
        double newStrafe = r * Math.cos(theta);

        this.forward = newForward;
        this.strafe = newStrafe;
        this.turn = turn;
    }

    // ============================ TELEMETRY ===========================
    @Override
    public Map<String, Object> getTelemetry(boolean debug) {
        Map<String, Object> telemetry = new LinkedHashMap<>();

        telemetry.put("Pose X: ", getPose().position.x);
        telemetry.put("Pose Y: ", getPose().position.y);
        telemetry.put("Heading (deg): ", Math.toDegrees(getPose().heading.toDouble()));

        return telemetry;
    }

    @Override
    public String getTelemetryName() {
        return "DriveTrain";
    }
}
