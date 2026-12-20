package org.firstinspires.ftc.teamcode.robots.bumblebee;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.internal.system.Misc;
import org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem.Subsystem;

import java.util.Map;

@com.qualcomm.robotcore.eventloop.opmode.Autonomous(name = "Bumblebee_6832", group = "Bumblebee")
@Config(value = "Bumblebee_OpMode")
public class Bumblebee_6832 extends OpMode {

    // ==================== COMPONENTS ====================
    public static Robot robot;
    public static DriverControls driverControls;
    private FtcDashboard dashboard;
    private Autonomous autonomous;

    long startTime = System.currentTimeMillis();
    private boolean debugTelemetryEnabled = false;

    public enum GameState {
        AUTONOMOUS("AUTONOMOUS", true),
        TELEOP("TELEOP", false),
        TEST("TEST", false);

        private final String name;
        private final boolean isAutonomous;

        GameState(String name, boolean isAutonomous) {
            this.name = name;
            this.isAutonomous = isAutonomous;
        }

        public String getName() {
            return name;
        }

        public boolean isAutonomous() {
            return isAutonomous;
        }

        public static GameState getgameState(int index) {
            switch (index) {
                case 0:
                    return AUTONOMOUS;
                case 2:
                    return TEST;
                default:
                    return TELEOP;
            }
        }
    }

    public static GameState gameState = GameState.TELEOP;

    @Override
    public void init() {
        telemetry.addData("Status", "Initializing...");
        telemetry.update();
        // Initialize dashboard
        dashboard = FtcDashboard.getInstance();
        dashboard.setTelemetryTransmissionInterval(250);

        // Initialize robot
        robot = new Robot(hardwareMap);
        driverControls = new DriverControls(robot, gamepad1);

        // Create Auton
        autonomous = new Autonomous(robot);

        // Set telemetry transmission rate
        telemetry.setMsTransmissionInterval(250);

        telemetry.addData("Status", "Initialized. Use triggers to change mode.");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        TelemetryPacket packet = new TelemetryPacket();

        // Handle pre-match controls
        driverControls.initLoop();
        driverControls.joystickDrive();

        // Update robot (for any calibration routines)
        robot.update(packet.fieldOverlay());

        // Telemetry
        telemetry.addData("Game State", gameState.getName());
        telemetry.addData("Alliance", Robot.isRedAlliance ? "RED" : "BLUE");

        telemetry.addLine();
        telemetry.addData("Controls", "X=Blue, B=Red + Retract Deploy Servo, A=Audience, Y=Unknown, Back=Calibration, RT=Cycle Mode");

        handleTelemetry(robot.getTelemetry(false), robot.getTelemetryName(), packet);

        telemetry.update();
        dashboard.sendTelemetryPacket(packet);
    }



    @Override
    public void start() {
        startTime = System.currentTimeMillis();

        // Reset robot for match start
        robot.resetStates();

        // Release the one-shot servo now that Play has been pressed
        robot.deployServo.deploy();

        // Initialize autonomous if starting in autonomous mode
        if (gameState.isAutonomous()) {
            autonomous.init();
            autonomous.start();
        }
    }

    @Override
    public void loop() {
        TelemetryPacket packet = new TelemetryPacket();

        // Update sticky gamepads
        driverControls.updateStickyGamepads();

        // Handle game state
        switch (gameState) {
            case AUTONOMOUS:
                handleAutonomous(packet);
                break;

            case TELEOP:
                handleTeleOp(packet);
                break;

            case TEST:
                handleTest(packet);
                break;
        }

        // Update robot
        robot.update(packet.fieldOverlay());

        // Telemetry
        buildTelemetry(packet);

        telemetry.update();
        dashboard.sendTelemetryPacket(packet);
    }

    @Override
    public void stop() {
        robot.stop();
        gameState = GameState.TELEOP; // Reset for next run
    }

    // ==================== GAME STATE HANDLERS ====================

    private void handleAutonomous(TelemetryPacket packet) {
        autonomous.loop();

        // Auto-transition to TeleOp after 30 seconds
        long elapsed = System.currentTimeMillis() - startTime;
        if (elapsed > 30000) {
            gameState = GameState.TELEOP;
        }
    }

    private void handleTeleOp(TelemetryPacket packet) {
        driverControls.joystickDrive();
        // Handle button inputs
        driverControls.handleButtons();
    }

    private void handleTest(TelemetryPacket packet) {
        // In test mode, enable debug telemetry and allow all controls
        debugTelemetryEnabled = true;
        driverControls.joystickDrive();
    }

    // ==================== TELEMETRY ====================

    private void buildTelemetry(TelemetryPacket packet) {
        // OpMode info
        telemetry.addData("Mode", gameState.getName());
        telemetry.addLine();

        // Robot telemetry
        handleTelemetry(robot.getTelemetry(debugTelemetryEnabled),
                robot.getTelemetryName(), packet);

        for(Subsystem subsystem: robot.subsystems){
            handleTelemetry(subsystem.getTelemetry(debugTelemetryEnabled), subsystem.getTelemetryName(),packet);
        }

        // Autonomous telemetry (when in autonomous mode)
        if (gameState == GameState.AUTONOMOUS) {
            handleTelemetry(autonomous.getTelemetry(debugTelemetryEnabled),
                    autonomous.getTelemetryName(), packet);
        }

    }

    private void handleTelemetry(Map<String, Object> telemetryMap, String name, TelemetryPacket packet) {
        telemetry.addLine(name);
        packet.addLine(name);

        for (Map.Entry<String, Object> entry : telemetryMap.entrySet()) {
            String line = Misc.formatInvariant("%s: %s", entry.getKey(), entry.getValue());
            telemetry.addLine(line);
            packet.addLine(line);

            // Auto-register numeric values for Dashboard graphing
            if (entry.getValue() instanceof Number) {
                packet.put(name + "_" + entry.getKey(), ((Number) entry.getValue()).doubleValue());
            }
        }

        telemetry.addLine();
        packet.addLine("");
    }
}
