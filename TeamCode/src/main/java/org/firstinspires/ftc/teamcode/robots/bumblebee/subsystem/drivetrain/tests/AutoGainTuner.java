package org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem.drivetrain.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem.drivetrain.MecanumDrive;

import java.util.ArrayList;
import java.util.List;

/**
 * Tunes one Road Runner path gain per run: AXIAL, then HEADING, then LATERAL.
 * Set GAIN on the dashboard during init, press Play, then copy the result into MecanumDrive.Params.
 */
@Config("Bumblebee_AutoGainTuner")
public final class AutoGainTuner extends LinearOpMode {
    public enum Gain { AXIAL, HEADING, LATERAL }

    public static Gain GAIN = Gain.AXIAL;
    public static double DISTANCE = 24;
    public static double TURN_DEGREES = 90;
    public static double KICK_INCHES = 2;
    public static double KICK_DEGREES = 8;
    public static double MAX_ERROR_INCHES = 10;
    public static double MAX_ERROR_DEGREES = 45;

    private MecanumDrive drive;
    private Gain which;
    private Pose2d home;
    private final List<String> tried = new ArrayList<>();

    @Override
    public void runOpMode() throws InterruptedException {
        drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));

        while (opModeInInit()) {
            telemetry.addData("Tuning", GAIN);
            telemetry.addData("Space Needed", GAIN == Gain.AXIAL ? (int) (DISTANCE + 12) + " in clear in front"
                    : GAIN == Gain.LATERAL ? (int) (DISTANCE + 12) + " in clear to the left"
                    : "Room to spin in place");
            telemetry.addLine("Keep the robot still, then press Play. Takes about 1 minute.");
            telemetry.update();
            sleep(100);
        }
        if (isStopRequested()) return;

        which = GAIN;
        double original = getGain();
        drive.updatePoseEstimate();
        home = drive.localizer.getPose();

        double best = 0, bestScore = Double.POSITIVE_INFINITY;
        boolean finished = false;
        try {
            for (double g = 1; g <= 16; g *= 2) {
                double s = score(g);
                if (s < bestScore) { best = g; bestScore = s; }
                if (Double.isInfinite(s)) break;
            }
            if (!Double.isInfinite(bestScore)) {
                double center = best;
                for (double g : new double[]{center / Math.sqrt(2), center * Math.sqrt(2)}) {
                    double s = score(g);
                    if (s < bestScore) { best = g; bestScore = s; }
                }
            }
            finished = true;
        } catch (InterruptedException e) {
            // Stop pressed
        } finally {
            stopMotors();
            setGain(finished && !Double.isInfinite(bestScore) ? best : original);
        }
        if (!finished) return;

        while (opModeIsActive()) {
            if (Double.isInfinite(bestScore)) {
                telemetry.addLine("Every gain went too far off the path. Check feedforward and localization first.");
            } else {
                telemetry.addLine("Done! Copy this into MecanumDrive.Params:");
                telemetry.addLine(String.format("public double %s = %.2f;", paramName(), best));
                telemetry.addLine("(It's already live until the app restarts.)");
            }
            for (String line : tried) telemetry.addLine(line);
            telemetry.update();
            sleep(200);
        }
    }

    private double score(double gain) throws InterruptedException {
        setGain(gain);
        double total = 0;
        for (int sign : new int[]{1, -1}) {
            telemetry.addData("Testing", "%s = %.2f", paramName(), gain);
            for (String line : tried) telemetry.addLine(line);
            telemetry.update();

            double s = run(sign);
            if (Double.isInfinite(s)) {
                tried.add(String.format("%.2f: Too shaky", gain));
                return s;
            }
            total += s;
        }
        tried.add(String.format("%.2f: Score %.2f", gain, total / 2));
        return total / 2;
    }

    private double run(int kickSign) throws InterruptedException {
        double k = kickSign * KICK_INCHES;
        TrajectoryActionBuilder b;
        Action path;
        switch (which) {
            case AXIAL:
                b = drive.actionBuilder(home.times(new Pose2d(k, 0, 0)));
                path = b.strafeTo(home.times(new Vector2d(DISTANCE, 0))).strafeTo(home.position).build();
                break;
            case LATERAL:
                b = drive.actionBuilder(home.times(new Pose2d(0, k, 0)));
                path = b.strafeTo(home.times(new Vector2d(0, DISTANCE))).strafeTo(home.position).build();
                break;
            default:
                b = drive.actionBuilder(home.times(new Pose2d(0, 0, Math.toRadians(kickSign * KICK_DEGREES))));
                path = b.turn(Math.toRadians(TURN_DEGREES)).turnTo(home.heading).build();
                break;
        }

        double sumSquares = 0, wiggle = 0, last = Double.NaN;
        int samples = 0;
        drive.lastError = new Pose2d(0, 0, 0);
        ElapsedTime timer = new ElapsedTime();
        boolean running = true;
        while (running) {
            if (isStopRequested()) throw new InterruptedException();
            TelemetryPacket packet = new TelemetryPacket();
            running = path.run(packet);
            FtcDashboard.getInstance().sendTelemetryPacket(packet);
            if (!running) break;

            if (tooFarOff(drive.lastError)) {
                stopMotors();
                sleep(300);
                goHome();
                return Double.POSITIVE_INFINITY;
            }
            double e = errorFor(drive.lastError);
            sumSquares += e * e;
            samples++;
            if (!Double.isNaN(last)) wiggle += Math.abs(e - last);
            last = e;
        }
        double seconds = Math.max(timer.seconds(), 0.1);

        ElapsedTime settle = new ElapsedTime();
        while (settle.seconds() < 0.35) {
            if (isStopRequested()) throw new InterruptedException();
            drive.updatePoseEstimate();
        }
        double end = Math.abs(errorFor(home.minusExp(drive.localizer.getPose())));

        double rms = samples > 0 ? Math.sqrt(sumSquares / samples) : 0;
        // Lower is better: RMS error + error after stopping + 0.1 × wiggle per second
        return rms + end + 0.1 * wiggle / seconds;
    }

    // After a too-shaky run, drive home with feedback off (feedforward only) so it stays calm.
    private void goHome() throws InterruptedException {
        double gain = getGain();
        setGain(0);
        drive.updatePoseEstimate();
        Pose2d pose = drive.localizer.getPose();
        TrajectoryActionBuilder b = drive.actionBuilder(pose);
        Action back = home.minusExp(pose).position.norm() > 1
                ? b.strafeToLinearHeading(home.position, home.heading).build()
                : b.turnTo(home.heading).build();
        while (back.run(new TelemetryPacket())) {
            if (isStopRequested()) throw new InterruptedException();
        }
        setGain(gain);
    }

    private double errorFor(Pose2d error) {
        switch (which) {
            case AXIAL: return error.position.x;
            case LATERAL: return error.position.y;
            default: return Math.toDegrees(error.heading.toDouble());
        }
    }

    private static boolean tooFarOff(Pose2d error) {
        return error.position.norm() > MAX_ERROR_INCHES
                || Math.abs(Math.toDegrees(error.heading.toDouble())) > MAX_ERROR_DEGREES;
    }

    private String paramName() {
        switch (which) {
            case AXIAL: return "axialGain";
            case LATERAL: return "lateralGain";
            default: return "headingGain";
        }
    }

    private double getGain() {
        switch (which) {
            case AXIAL: return MecanumDrive.PARAMS.axialGain;
            case LATERAL: return MecanumDrive.PARAMS.lateralGain;
            default: return MecanumDrive.PARAMS.headingGain;
        }
    }

    private void setGain(double gain) {
        switch (which) {
            case AXIAL: MecanumDrive.PARAMS.axialGain = gain; break;
            case LATERAL: MecanumDrive.PARAMS.lateralGain = gain; break;
            default: MecanumDrive.PARAMS.headingGain = gain; break;
        }
    }

    private void stopMotors() {
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
    }
}
