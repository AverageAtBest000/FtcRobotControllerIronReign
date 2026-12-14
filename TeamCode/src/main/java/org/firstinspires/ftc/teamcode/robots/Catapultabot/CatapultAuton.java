package org.firstinspires.ftc.teamcode.robots.Catapultabot;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config(value = "CatapultAuton")
@Autonomous(name = "CatapultabotAuton", group = "Catapultabot")
public class CatapultAuton extends OpMode {

    private Robot robot;

    private enum Action {
        Buffer,
        LeaveDoc,
        Park,
        Wait,
        FIRE,
    }

    private final ElapsedTime timer = new ElapsedTime();
    private static long leaveTime_ms = 5000L;

    private Action stage = Action.Buffer;
    private boolean left = false;

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        //stage = Action.Buffer;
    }

    @Override
    public void loop() {
        switch(stage){
            case Buffer:
                timer.reset();
                stage = Action.LeaveDoc;
                break;
            case LeaveDoc:

                if(timer.milliseconds()<leaveTime_ms && !robot.drive_train.driving){
                    robot.drive_train.drive(0.3, 0.0, 0.0);
                    robot.drive_train.act();
                } else{
                        robot.drive_train.drive(0, 0, 0);
                        robot.drive_train.act();
                        stage = Action.Park;
                        timer.reset();
                }
                break;
            case Park:

                if(timer.milliseconds()<leaveTime_ms){
                   // robot.drive_train.drive(-0.3, 0.0, 0.0);
                    //robot.drive_train.act();
                } else{
                    //robot.drive_train.drive(0, 0, 0);
                    //robot.drive_train.act();
                    stage = Action.Wait;
                    timer.reset();
                }

                break;
            case Wait:
                break;
            /*
            case FIRE:
            
            break;
             */        }

        robot.readSensors();
        robot.calc(new Canvas());
        robot.act();

        telemetry.addData("Stage", stage);
        telemetry.update();

    }

    @Override
    public void stop(){robot.stop();}
}
