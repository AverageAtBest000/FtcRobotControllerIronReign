package org.firstinspires.ftc.teamcode.robots.Catapultabot.Subsystems;

import static org.firstinspires.ftc.teamcode.robots.core.rr_localize.MecanumDriveCore.PARAMS;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.ftc.LazyHardwareMapImu;
import com.acmerobotics.roadrunner.ftc.LazyImu;
import com.qualcomm.hardware.bosch.BNO055IMU;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.Map;

public class MeccanumDrive implements Subsystem
{
    //4 motors for 4 wheels
    private final DcMotorEx fleft, fright,  bleft, bright;
    private double forward, strafe, turn;
    private double flp, frp, blp, brp;

    public boolean driving = false;

    //private final IMU heading;
    private final IMU heading;
    // NOTE: try LazyImu;
    public static boolean isFieldCentric = true;

    public MeccanumDrive(HardwareMap controller)
    {
        //assign vars
        fleft = controller.get(DcMotorEx.class, "fleft");
        fright = controller.get(DcMotorEx.class, "fright");
        bleft = controller.get(DcMotorEx.class, "bleft");
        bright = controller.get(DcMotorEx.class, "bright");

        fleft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fright.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bleft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bright.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        fleft.setDirection(DcMotor.Direction.REVERSE);
        bleft.setDirection(DcMotor.Direction.REVERSE);

        //if(isFieldCentric)
        heading = controller.get(IMU.class, "imu");
        //What Octavio Uses (LazyImu):
                //heading = new LazyHardwareMapImu(controller, "imu", new RevHubOrientationOnRobot(
                        //PARAMS.logoFacingDirection, PARAMS.usbFacingDirection));
        IMU.Parameters params = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD,
                RevHubOrientationOnRobot.UsbFacingDirection.LEFT
                )
        );
        heading.initialize(params);
    }

    //Sets motor power based on controll input+maths to drive
    public void drive(double forward, double strafe, double turn) {
            //math for moving
            double fl, fr, bl, br;
            fl = forward + strafe + turn;
            fr = forward - strafe - turn;
            bl = forward - strafe + turn;
            br = forward + strafe - turn;
            //math for mapping to -1 to 1 on a motor if they are greater than 1
            double max = Math.max(
                       1.0, Math.max(
                                     Math.max(
                                             Math.abs(fl), Math.abs(fr)), Math.max(Math.abs(bl),Math.abs(br)
                                              )
                                     )
                       );
            flp = fl/max;
            frp = fr/max;
            blp = bl/max;
            brp = br/max;
    }
    public void driveFieldCentric(double forward, double strafe, double turn){
        double headCur = -getHeading();

        double newF = strafe * Math.sin(headCur) + forward * Math.cos(headCur);
        double newS = strafe * Math.cos(headCur) - forward * Math.sin(headCur);

        drive(newF, newS, turn);
    }

    public double getHeading(){
        return heading.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        //return -1;
    }
    public void resetHeading(){
        heading.resetYaw();
    }

    public void setPower(double f, double s, double t){
        forward = f;
        strafe = s;
        turn = t;
    }

    @Override
    public void readSensors() {return;}

    @Override
    public void calc(Canvas fieldOverlay) {
        if(isFieldCentric) {
            driveFieldCentric(forward, strafe, turn);
        }else {
            drive(forward, strafe, turn);
        }
        driving = flp != 0 || frp != 0 || blp !=0 || brp != 0;
    }

    @Override
    public void act() {
        fleft.setPower(flp);
        fright.setPower(frp);
        bleft.setPower(blp);
        bright.setPower(brp);
    }

    @Override
    public void stop() {
        resetStates();
    }

    @Override
    public void resetStates() {
        fleft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        fright.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        bleft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        bright.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        fleft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        fright.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        bleft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        bright.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    @Override
    public Map<String, Object> getTelemetry(boolean debug) {
        Map<String, Object> telemetry = new LinkedHashMap<>();

        telemetry.put("Heading", getHeading());

        return telemetry;
    }

    @Override
    public String getTelemetryName() {
        return "MeccanumDrive";
    }
}
