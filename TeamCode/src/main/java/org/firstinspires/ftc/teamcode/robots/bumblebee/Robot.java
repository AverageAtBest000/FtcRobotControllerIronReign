package org.firstinspires.ftc.teamcode.robots.bumblebee;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import com.acmerobotics.roadrunner.Pose2d;


import org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem.drivetrain.DriveTrain;
import org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem.Intake;
import org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem.Flywheel;
import org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem.Ramp;
import org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem.Subsystem;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Map;

public class Robot implements Subsystem{

    public final DriveTrain driveTrain;
    private boolean driveRobotCentric = true;

    public final Intake intake;

    public final Flywheel flywheel;

    public final Ramp ramp;

    private final List<Subsystem> subsystems = new ArrayList<>();

    public static double startPosX = 0.0;
    public static double startPozY = 0.0;
    public static double startHeading = 0.0; 

    public Pose2d Pose = new Pose2d(startPosX, startPozY, startHeading);

    public Robot(HardwareMap hardwareMap){

        intake = new Intake(hardwareMap);
        driveTrain = new DriveTrain(hardwareMap, Pose, driveRobotCentric);
        flywheel = new Flywheel(hardwareMap);
        ramp = new Ramp(hardwareMap);

        subsystems.add(driveTrain);
        subsystems.add(intake);
        subsystems.add(flywheel);
        subsystems.add(ramp);
    }


    @Override
    public void readSensors() {
        // I2C SENSOR READ
        for(Subsystem subsystem : subsystems)
            subsystem.readSensors();


    }

    @Override
    public void calc(Canvas fieldOverlay) {
        // RUN CALCULATIONS
        for (Subsystem subsystem : subsystems)
            subsystem.calc(fieldOverlay);
    }

    @Override
    public void act() {
        //FLUSH PENDING COMMANDS
        for (Subsystem subsystem : subsystems)
            subsystem.act();

    }

    @Override
    public void stop() {
        for(Subsystem subsystem : subsystems)
            subsystem.stop();
    }

    @Override
    public void resetStates() {
        for(Subsystem subsystem : subsystems)
            subsystem.resetStates();
    }

    /**
     * Sends subsystem telemetry to the Driver Station AND, if packet is not null,
     * to FTC Dashboard. The caller must still send the packet with
     * FtcDashboard.getInstance().sendTelemetryPacket(packet).
     */
    public void updateTelemetry(Telemetry telemetry, TelemetryPacket packet) {
        for (Subsystem subsystem : subsystems)
            for (Map.Entry<String, Object> entry : subsystem.getTelemetry(false).entrySet()) {
                String key = subsystem.getTelemetryName() + " " + entry.getKey();
                telemetry.addData(key, entry.getValue());
                if (packet != null) packet.put(key, entry.getValue());
            }
        telemetry.update();
    }

    public void updateTelemetry(Telemetry telemetry) {
        updateTelemetry(telemetry, null);
    }

    @Override
    public Map<String, Object> getTelemetry(boolean debug) {
        return Collections.emptyMap();
    }

    @Override
    public String getTelemetryName() {
        return "";
    }
}
