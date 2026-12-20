package org.firstinspires.ftc.teamcode.robots.bumblebee;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem.Flywheel;
import org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem.Intake;
import org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem.Ramp;
import org.firstinspires.ftc.teamcode.robots.csbot.util.StickyGamepad;

/**
 * Driver controls handler for Bumblebee.
 * Init
 *   X = Blue alliance         B = Red alliance
 *   A = Audience start        Y = Unknown start       Back = Calibration start
 *   RT = Cycle game state
 *
 * TeleOp
 *   Left stick = Drive/strafe Right stick X = Turn
 *   RB = Toggle intake        D-pad up = Toggle eject
 *   RT = Toggle launch        LT = Toggle flywheel stop/idle
 *   A = Toggle ramp
 */
@Config(value = "Bumblebee_DriverControls")
public class DriverControls {
    private final Robot robot;
    private final Gamepad gamepad1;
    private final StickyGamepad stickyGamepad1;
    public static boolean bangbang = false;

    public DriverControls(Robot robot, Gamepad gamepad1){
        this.robot = robot;
        this.gamepad1 = gamepad1;
        this.stickyGamepad1 = new StickyGamepad(gamepad1);
    }

    /**
     * Update sticky gamepads - call once per loop.
     */
    public void updateStickyGamepads() {
        stickyGamepad1.update();
    }

    // ==================== INIT ====================

    /**
     * Handle controls during init_loop (before match starts).
     */
    public void initLoop() {
        updateStickyGamepads();
        handleGameStateSwitch();
        handleAllianceSelection();
        handleStartingPositionSelection();
    }

    /**
     * Right trigger: cycle through game states.
     */
    private void handleGameStateSwitch() {
        if (stickyGamepad1.right_trigger) {
            int next = (Bumblebee_6832.gameState.ordinal() + 1) % Bumblebee_6832.GameState.values().length;
            Bumblebee_6832.gameState = Bumblebee_6832.GameState.getgameState(next);
        }
    }

    /**
     * X = Blue alliance, B = Red alliance.
     */
    private void handleAllianceSelection() {
        if (stickyGamepad1.x) {
            robot.setAlliance(false);
        }

        if (stickyGamepad1.b) {
            robot.setAlliance(true);
            robot.deployServo.retract();
        }
    }

    /**
     * Starting position sets the initial Pinpoint pose.
     * Blue positions are reflections of Red positions across field X axis.
     */
    private void handleStartingPositionSelection() {
        // A button: Audience wall position
        if (stickyGamepad1.a) {
            robot.setStartingPosition(Robot.StartingPosition.AUDIENCE);
        }

        // Y button: Unknown position
        if (stickyGamepad1.y) {
            robot.setStartingPosition(Robot.StartingPosition.UNKNOWN);
        }

        // Back button: Calibration position (field center)
        if (stickyGamepad1.back) {
            robot.setStartingPosition(Robot.StartingPosition.CALIBRATION);
        }
    }

    // ==================== TELEOP ====================

    /**
     * Handle main driving controls.
     */
    public void joystickDrive(){
        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double turn = gamepad1.right_stick_x;

        if(robot.driveTrain.isRobotCentric) robot.driveTrain.drive(forward, strafe, turn);
        else robot.driveTrain.driveFieldCentric(forward, strafe, turn, robot.getDriverForward());
    }

    /**
     * Handle subsystem buttons during teleop.
     */
    public void handleButtons(){
        handleIntake();
        handleFlywheel();
        handleRamp();
        handleHeadingReset();
    }

    private void handleHeadingReset(){
        if(stickyGamepad1.back){
            robot.driveTrain.resetHeading(robot.getDriverForward());
        }
    }

    private void handleIntake(){
        // Right bumper: toggle intake
        if(stickyGamepad1.right_bumper){
            if(robot.intake.getBehavior() == Intake.Behavior.INTAKING) robot.intake.setBehavior(Intake.Behavior.OFF);
            else robot.intake.setBehavior(Intake.Behavior.INTAKING);
        // D-pad up: toggle eject
        }else if(stickyGamepad1.dpad_up){
            if(robot.intake.getBehavior() == Intake.Behavior.EJECTING) robot.intake.setBehavior(Intake.Behavior.OFF);
            else robot.intake.setBehavior(Intake.Behavior.EJECTING);
        }
    }

    private void handleFlywheel(){
//        // Right trigger: toggle launching / idle
//        if(stickyGamepad1.right_trigger){
//            if(!bangbang){
//                if(robot.flywheel.getBehavior() == Flywheel.Behavior.LAUNCHING) robot.flywheel.setBehavior(Flywheel.Behavior.STOPPED);
//                else robot.flywheel.setBehavior(Flywheel.Behavior.LAUNCHING);
//            }else{
//                if(robot.flywheel.getBehavior() == Flywheel.Behavior.LAUNCHING_BANG_BANG) robot.flywheel.setBehavior(Flywheel.Behavior.STOPPED);
//                else robot.flywheel.setBehavior(Flywheel.Behavior.LAUNCHING_BANG_BANG);
//            }
//            // Left trigger: toggle stopped / idle
//        }else if(stickyGamepad1.left_trigger){
//            if(robot.flywheel.getBehavior() == Flywheel.Behavior.STOPPED) robot.flywheel.setBehavior(Flywheel.Behavior.STOPPED);
//            else robot.flywheel.setBehavior(Flywheel.Behavior.STOPPED);
//        }
    }

    private void handleRamp(){
        // A button: toggle ramp raised / lowered
        if(stickyGamepad1.a){
            if(robot.ramp.getBehavior() == Ramp.Behavior.RAISED) robot.ramp.setBehavior(Ramp.Behavior.LOWERED);
            else robot.ramp.setBehavior(Ramp.Behavior.RAISED);
        }
    }
}
