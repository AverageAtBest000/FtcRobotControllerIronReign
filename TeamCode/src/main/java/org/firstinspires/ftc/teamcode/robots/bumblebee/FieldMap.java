package org.firstinspires.ftc.teamcode.robots.bumblebee;

import android.os.Environment;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;
import java.util.Set;

@Config(value = "Bublebee_FieldMap")
public class FieldMap {

    // ==================== VISUALIZATION CONFIG ====================
    public static boolean DRAW_WAYPOINTS = true; // Toggle waypoint visualization
    public static double WAYPOINT_RADIUS = 4.0; // 8" diameter = 4" radius

    public static boolean DUMP_WAYPOINTS = false;

    public static class Waypoint {
        // Non-final so FTC Dashboard can edit x/y/heading live when a Waypoint is
        // exposed as a public static @Config field (see WP_* fields below).
        public double x; // inches
        public double y; // inches
        public double heading; // degrees

        public Waypoint(double x, double y, double heading) {
            this.x = x;
            this.y = y;
            this.heading = heading;
        }

        /** Convert to RoadRunner Pose2d (heading in radians). */
        public Pose2d toPose2d() {
            return new Pose2d(x, y, Math.toRadians(heading));
        }

        /**
         * Reflect across X and Y axis for opposite alliance. Y negates, X negates, heading negates
         * (180 degree rotation).
         */
        public Waypoint reflected() {
            return new Waypoint(-x, -y, AngleUnit.normalizeDegrees(heading + 180));
        }

        /**
         * Reflect across X axis with an additional X offset. Used for asymmetric mechanisms like
         * intake.
         */
        public Waypoint reflectedWithOffsets(double xOffset, double yOffset) {
            return new Waypoint(
                    -(x + xOffset), -(y + yOffset), AngleUnit.normalizeDegrees(heading + 180));
        }

        @Override
        public String toString() {
            return String.format("(%.1f, %.1f, %.1f°)", x, y, heading);
        }
    }

    // ==================== RED ALLIANCE WAYPOINTS ====================
    // All waypoints defined for RED alliance (negative Y side)
    // Blue alliance waypoints are auto-generated via reflection

    private static final Map<String, Waypoint> RED_WAYPOINTS = new LinkedHashMap<>();

    public static Waypoint WP_START_AUDIENCE = new Waypoint(60.0, -12.0, 0.0);
    public static Waypoint WP_LEAVE_WALL = new Waypoint(50.0, -12.0, 0.0); // off the audience wall before turning

    public static Waypoint WP_INTAKE_GARDEN = new Waypoint(60.0, -60.0, -90.0);

    public static Waypoint WP_LAUNCH_MIDPOINT = new Waypoint(-44.0, -32.0, -45.0); // clears the HIVE corner

    public static Waypoint WP_FIRE_1 = new Waypoint(-34.0, -12.0, 0.0); // front of the robot stays off the HIVE
    public static Waypoint WP_FIRE_2 = new Waypoint(0.0, 0.0, 0.0);

    public static Waypoint WP_BALL_ROW_START = new Waypoint(0.0, 0.0, 0.0);
    public static Waypoint WP_BALL_ROW_END = new Waypoint(0.0, 0.0, 0.0);

    public static Waypoint WP_FLOWER_1 = new Waypoint(0.0, 0.0, 0.0);
    public static Waypoint WP_FLOWER_2 = new Waypoint(0.0, 0.0, 0.0);

    static {
        // ----- Starting Positions -----
        RED_WAYPOINTS.put("START_AUDIENCE", WP_START_AUDIENCE);
        RED_WAYPOINTS.put("LEAVE_WALL", WP_LEAVE_WALL);

        // ---- Intake / Transit ----
        RED_WAYPOINTS.put("INTAKE_GARDEN", WP_INTAKE_GARDEN);
        RED_WAYPOINTS.put("LAUNCH_MIDPOINT", WP_LAUNCH_MIDPOINT);

        // ---- Auton Firing Positions ----
        RED_WAYPOINTS.put("FIRE_1", WP_FIRE_1);
        RED_WAYPOINTS.put("FIRE_2", WP_FIRE_2);

        // ---- Flower Positions ----
        RED_WAYPOINTS.put("FLOWER_1", WP_FLOWER_1);
        RED_WAYPOINTS.put("FLOWER_2", WP_FLOWER_2);

        // ----- Ball Pickup Waypoints -----
        RED_WAYPOINTS.put("BALL_ROW_START", WP_BALL_ROW_START);

        // ----- Ball Row Endpoints -----
        RED_WAYPOINTS.put("BALL_ROW_END", WP_BALL_ROW_END);

        // ----- Team Bases -----
        // Safe parking spots for each alliance
        RED_WAYPOINTS.put("BASE", new Waypoint(0.0, 0.0, 0.0));
    }

    // ==================== WAYPOINT ACCESS ====================

    /**
     * Get a waypoint by name, automatically reflected for blue alliance. so Dashboard changes take
     * effect immediately.
     *
     * @param name Waypoint name (e.g., "FIRE_1", "BALL_ROW_START")
     * @param isRedAlliance true for red, false for blue
     * @return The waypoint reflected if blue alliance
     * @throws IllegalArgumentException if waypoint name not found
     */
    public static Waypoint get(String name, boolean isRedAlliance) {

        Waypoint waypoint = RED_WAYPOINTS.get(name);

        if (waypoint == null) {
            throw new IllegalArgumentException("Unknown waypoint: " + name);
        }

        if (isRedAlliance) {
            return waypoint;
        }

        return waypoint.reflected();
    }

    /**
     * Get a waypoint as a Pose2d, automatically reflected for blue alliance.
     *
     * @param name Waypoint name
     * @param isRedAlliance true for red, false for blue
     * @return Pose2d with heading in radians
     */
    public static Pose2d getPose(String name, boolean isRedAlliance) {
        return get(name, isRedAlliance).toPose2d();
    }

    /** Get all available waypoint names. */
    public static Set<String> getWaypointNames() {
        return RED_WAYPOINTS.keySet();
    }

    /** Check if a waypoint exists. */
    public static boolean hasWaypoint(String name) {
        return RED_WAYPOINTS.containsKey(name);
    }

    /**
     * Add a waypoint at runtime (for testing/tuning via dashboard). Waypoint is defined for red
     * alliance, auto-reflected for blue.
     */
    public static void addWaypoint(String name, double x, double y, double heading) {
        RED_WAYPOINTS.put(name, new Waypoint(x, y, heading));
    }

    /**
     * Build a paste-ready dump of all current RED waypoints (base coords, before offsets). After
     * tuning the WP_* waypoints on Dashboard, set DUMP_WAYPOINTS=true to print this to logcat, then
     * copy the lines back into the static block / WP_* fields so the tuned values survive in code
     * (Dashboard edits are not persisted to source).
     */
    public static String dumpWaypoints() {
        StringBuilder sb =
                new StringBuilder("==== FieldMap waypoint dump (RED base coords) ====\n");
        // Non-row waypoints from the map (rows are decoupled — handled explicitly below)
        for (Map.Entry<String, Waypoint> e : RED_WAYPOINTS.entrySet()) {
            if (e.getKey().startsWith("BALL_ROW")) continue;
            Waypoint w = e.getValue();
            sb.append(dumpLine(e.getKey(), w));
        }
        // Both decoupled ball-row sets
        sb.append("-- goal-approach rows --\n");
        sb.append(dumpLine("WP_GOAL_ROW_START", WP_BALL_ROW_START));
        sb.append(dumpLine("WP_GOAL_ROW_END", WP_BALL_ROW_END));

        return sb.toString();
    }

    private static String dumpLine(String label, Waypoint w) {
        return String.format(
                Locale.US, "new Waypoint(%.4f, %.4f, %.4f);  // %s%n", w.x, w.y, w.heading, label);
    }

    /**
     * Write the current waypoint dump to /FIRST/waypoint_dump.txt (overwrites each time, so the
     * file always holds the latest values). Pull it off the robot like the CSV logs.
     */
    public static void writeDumpToFile() {
        String path = Environment.getExternalStorageDirectory() + "/FIRST/waypoint_dump.txt";
        try (FileWriter fw = new FileWriter(new File(path), false)) {
            fw.write(dumpWaypoints());
            System.out.println("Waypoint dump written to " + path);
        } catch (IOException e) {
            e.printStackTrace();
        }
    }

    // ==================== WAYPOINT NAME CONSTANTS ====================
    // Use these to avoid typos

    public static final String START_AUDIENCE = "START_AUDIENCE";
    public static final String LEAVE_WALL = "LEAVE_WALL";

    public static final String INTAKE_GARDEN = "INTAKE_GARDEN";
    public static final String LAUNCH_MIDPOINT = "LAUNCH_MIDPOINT";

    public static final String FIRE_1 = "FIRE_1";
    public static final String FIRE_2 = "FIRE_2";

    public static final String BALL_ROW_START = "BALL_ROW_START";
    public static final String BALL_ROW_END = "BALL_ROW_END";

    public static final String FLOWER_1 = "FLOWER_1";
    public static final String FLOWER_2 = "FLOWER_2";

    // ==================== VISUALIZATION ====================

    /**
     * Draw all waypoints on the field overlay. Red alliance waypoints drawn in red, blue alliance
     * in blue. Each waypoint is drawn as an 8" diameter circle.
     *
     * @param canvas The FTC Dashboard field overlay canvas
     */
    public static void drawWaypoints(Canvas canvas) {
        // One-shot: dump current waypoints to /FIRST/waypoint_dump.txt when toggled on Dashboard
        if (DUMP_WAYPOINTS) {
            writeDumpToFile();
            DUMP_WAYPOINTS = false;
        }

        if (!DRAW_WAYPOINTS || canvas == null) {
            return;
        }

        canvas.setStrokeWidth(1);

        for (String name : getWaypointNames()) {
            // Check base waypoint to skip unmeasured ones (at origin)
            Waypoint baseWp = RED_WAYPOINTS.get(name);
            if (baseWp.x == 0 && baseWp.y == 0 && baseWp.heading == 0) {
                continue;
            }

            // Get waypoints with all dynamic offsets applied
            Waypoint redWp = get(name, true); // Red alliance with offsets
            Waypoint blueWp = get(name, false); // Blue alliance with offsets + reflection

            // Draw red alliance waypoint
            canvas.setStroke("#FF0000"); // Red
            canvas.strokeCircle(redWp.x, redWp.y, WAYPOINT_RADIUS);

            // Draw blue alliance waypoint
            canvas.setStroke("#0000FF"); // Blue
            canvas.strokeCircle(blueWp.x, blueWp.y, WAYPOINT_RADIUS);
        }
    }
}
