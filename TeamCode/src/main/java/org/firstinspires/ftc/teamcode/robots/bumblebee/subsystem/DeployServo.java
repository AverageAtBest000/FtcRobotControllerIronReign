package org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem;

import static org.firstinspires.ftc.teamcode.robots.r2v2.util.Utils.servoNormalize;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.robots.bumblebee.util.LazyServo;

import java.util.LinkedHashMap;
import java.util.Map;

@Config(value = "Bumblebee_DeployServo")
public class DeployServo implements Subsystem {
    public static double deployedPosition = 1240.0;
    public static double retractedPosition = 1675.0;
    private final LazyServo servo;
    private boolean deployed = true;
    public DeployServo(HardwareMap hardwareMap) { servo = new LazyServo(hardwareMap, "deployServo");}
    public void deploy() {
        deployed = true;
    }
    public void retract() {
        deployed = false;
    }
    public boolean isDeployed() {
        return deployed;
    }
    @Override
    public void readSensors() {}
    @Override
    public void calc(Canvas fieldOverlay) {  servo.setPosition(servoNormalize(deployed ? deployedPosition : retractedPosition));}
    @Override
    public void act() { servo.flush(); }
    @Override
    public void stop() {}
    @Override
    public void resetStates() {}
    @Override
    public Map<String, Object> getTelemetry(boolean debug) {
        Map<String, Object> telemetry = new LinkedHashMap<>();
        telemetry.put("State", deployed ? "Up" : "Down");
        return telemetry;
    }
    @Override
    public String getTelemetryName() { return "Deploy Servo";}
}
