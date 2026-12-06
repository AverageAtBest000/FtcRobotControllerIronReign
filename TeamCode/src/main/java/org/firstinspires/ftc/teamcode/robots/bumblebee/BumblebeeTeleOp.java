package org.firstinspires.ftc.teamcode.robots.bumblebee;



import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Bumblebee", group = "Bumblebee")
public class BumblebeeTeleOp extends OpMode {

    private Robot robot;
    private DriverControls driverControls;
    
    @Override
    public void init(){
      robot = new Robot(hardwareMap);
      driverControls = new DriverControls(robot, gamepad1);
    }

    @Override
    public void loop(){
        TelemetryPacket packet = new TelemetryPacket();

        robot.readSensors();
        driverControls.update();
        robot.calc(packet.fieldOverlay());
        robot.act();
        robot.updateTelemetry(telemetry, packet);

        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

    @Override
    public void stop(){
      robot.stop();
    }  


}
