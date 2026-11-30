package org.firstinspires.ftc.teamcode.testing;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.TeleOp;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.junit.After;
import org.junit.Test;

/** Teleop-2027-Intel's one-press left bumper: aim at the tag, then shoot. */
public class AutoShootTest {

    private static final double DT = 0.02;

    private final DriverStation ds = new DriverStation();
    private final DesktopRobot robot = new DesktopRobot();
    private final RobotSim sim = new RobotSim();
    private final OpModeRunner runner = new OpModeRunner(TeleOp.class, robot, ds);
    private boolean tracking; // whether the camera follows the simulated robot

    @After
    public void close() {
        runner.close();
    }

    private void cycle() {
        runner.cycle(DT);
        sim.step(robot.frontLeft.power, robot.frontRight.power,
                robot.rearLeft.power, robot.rearRight.power, DT);
        robot.updateOdometry(sim);
        if (tracking) robot.vision.update(sim, null);
    }

    private void run(double seconds) {
        for (long i = Math.round(seconds / DT); i > 0; i--) cycle();
    }

    private void start() {
        cycle();
        runner.start();
        cycle();
    }

    private void pressLeftBumper() {
        ds.held1.left_bumper = true;
        cycle();
        ds.held1.left_bumper = false;
        cycle();
    }

    /** Whether the ramp feeds at any point in the next {@code seconds}. */
    private boolean fedWithin(double seconds) {
        boolean fed = false;
        for (long i = Math.round(seconds / DT); i > 0; i--) {
            cycle();
            fed |= feeding();
        }
        return fed;
    }

    private boolean feeding() {
        return robot.rampWheel.power != 0;
    }

    private boolean driving() {
        for (FakeHardware.Motor m : robot.driveMotors()) if (m.power != 0) return true;
        return false;
    }

    private boolean shows(String text) {
        for (String line : robot.telemetry.visible()) if (line.contains(text)) return true;
        return false;
    }

    @Test
    public void withNoTagInViewOnePressStillShoots() {
        start();
        assertTrue(robot.vision.detections().isEmpty());
        pressLeftBumper();

        // Spins up and feeds without moving and without the button held.
        boolean fed = false;
        for (int i = 0; i < 100 && !fed; i++) {
            cycle();
            fed = feeding();
            assertTrue("it should not drive without a tag", !driving());
        }
        assertTrue("it should feed within 2 s", fed);
        run(0.5);
        assertTrue(shows("no blue tag - shooting without aiming"));

        // Then stops on its own.
        run(3.5);
        assertTrue(!feeding());
        assertTrue(shows("done"));
        assertNull(runner.failure());
    }

    @Test
    public void aSecondPressCancelsIt() {
        start();
        pressLeftBumper();
        assertTrue("it should feed within 1 s", fedWithin(1.0));
        pressLeftBumper();
        assertTrue("nothing feeds after cancelling", !fedWithin(1.0));
        assertTrue(shows("cancelled"));
        assertNull(runner.failure());
    }

    @Test
    public void pushingAStickCancelsIt() {
        start();
        pressLeftBumper();
        assertTrue("it should feed within 1 s", fedWithin(1.0));
        ds.held1.left_stick_y = -1f;
        run(0.1);
        ds.held1.left_stick_y = 0f;
        assertTrue("nothing feeds after cancelling", !fedWithin(1.0));
        assertTrue(shows("cancelled"));
    }

    private static String alliance(AprilTagDetection d) {
        return ((AprilTagClusterDetection) d).metadata.name.split(" ")[0]; // "RED" or "BLUE"
    }

    /** The closest tag of an alliance in view, or null. */
    private AprilTagDetection closest(String alliance) {
        AprilTagDetection best = null;
        for (AprilTagDetection d : robot.vision.detections()) {
            if (!alliance(d).equals(alliance)) continue;
            if (best == null || d.ftcPose.range < best.ftcPose.range) best = d;
        }
        return best;
    }

    private static boolean offCenter(AprilTagDetection d) {
        return Math.abs(d.ftcPose.bearing) > 6 && Math.abs(d.ftcPose.bearing) < 20 && d.ftcPose.range < 60;
    }

    /**
     * Points the simulated camera forward, level, 14 in up. TeleOp's own
     * setCameraPose (pitch +45) means tilted up and backwards in the SDK's
     * convention (pitch -90 is forward), which would mirror every turn here.
     * On the robot it only feeds robotPose, which nothing uses; ftcPose is
     * always measured from the camera itself.
     */
    private void mountCameraForward() {
        robot.vision.setMount(new Position(DistanceUnit.INCH, 0, 5, 14, 0),
                new YawPitchRollAngles(AngleUnit.DEGREES, 0, -90, 0, 0));
    }

    /**
     * Puts the robot where {@code ours}' closest tag is off to one side and
     * turned; with {@code alsoTheirs}, where the other alliance's tag is in view too.
     */
    private AprilTagDetection placeOffCenterOf(String ours, boolean alsoTheirs) {
        String theirs = ours.equals("RED") ? "BLUE" : "RED";
        for (double h = 0; h < 360; h += 5) {
            for (double x = 12; x <= 132; x += 4) {
                for (double y = 12; y <= 132; y += 4) {
                    sim.setStartingPose(x, y, h);
                    robot.vision.update(sim, null);
                    AprilTagDetection target = closest(ours);
                    if (target == null) continue;
                    AprilTagDetection other = closest(theirs);
                    boolean wanted = alsoTheirs
                            // Pointed between the two: ours 6-30 deg to one side,
                            // theirs in view on the other side.
                            ? other != null
                                && Math.abs(target.ftcPose.bearing) > 6 && Math.abs(target.ftcPose.bearing) < 30
                                && target.ftcPose.range < 80
                                && Math.signum(other.ftcPose.bearing) != Math.signum(target.ftcPose.bearing)
                            : other == null && offCenter(target);
                    if (!wanted) continue;
                    robot.resetOdometryOrigin(sim);
                    return target;
                }
            }
        }
        return null;
    }

    /** Lets it run until the ramp first feeds; returns our tag as it was then. */
    private AprilTagDetection runUntilItFeeds(String ours) {
        boolean fed = false;
        for (int i = 0; i < 200 && !fed; i++) {
            cycle();
            fed = feeding();
        }
        assertTrue("it should feed within 4 s", fed);
        AprilTagDetection when = closest(ours);
        run(0.3); // the Driver Station shows telemetry up to 250 ms late
        assertTrue("it should say it lined up: " + robot.telemetry.visible(), shows("aimed - shooting"));
        assertNotNull("our tag should still be in view", when);
        return when;
    }

    private static void assertLinedUp(AprilTagDetection before, AprilTagDetection after) {
        assertTrue("bearing " + before.ftcPose.bearing + " -> " + after.ftcPose.bearing,
                Math.abs(after.ftcPose.bearing) <= 2.0);
    }

    @Test
    public void withATagInViewItLinesUpBeforeFeeding() {
        cycle(); // init; blue is the default
        mountCameraForward();
        AprilTagDetection before = placeOffCenterOf("BLUE", false);
        assertNotNull("no pose found with a blue tag off to one side", before);
        tracking = true;
        runner.start();
        cycle();
        pressLeftBumper();
        assertLinedUp(before, runUntilItFeeds("BLUE"));
        assertNull(runner.failure());
    }

    @Test
    public void onRedItAimsAtRedEvenWithBlueInView() {
        cycle(); // init
        mountCameraForward();
        ds.held1.b = true; // B in INIT picks red
        cycle();
        ds.held1.b = false;
        cycle();
        AprilTagDetection before = placeOffCenterOf("RED", true);
        assertNotNull("no pose found with red off to one side and blue in view", before);
        tracking = true;
        runner.start();
        cycle();
        assertNotNull("blue should be in view when the bumper is pressed", closest("BLUE"));
        pressLeftBumper();
        assertLinedUp(before, runUntilItFeeds("RED"));
        assertNull(runner.failure());
    }

    /** Puts the robot far from our closest tag, pointed just a little off it. */
    private AprilTagDetection placeFarAndSlightlyOff(String ours) {
        for (double h = 0; h < 360; h += 1) {
            for (double x = 12; x <= 132; x += 4) {
                for (double y = 12; y <= 132; y += 4) {
                    sim.setStartingPose(x, y, h);
                    robot.vision.update(sim, null);
                    AprilTagDetection target = closest(ours);
                    if (target == null || target.ftcPose.range < 90) continue;
                    double off = Math.abs(target.ftcPose.bearing);
                    if (off < 1.2 || off > 2.0) continue; // what used to count as aimed
                    robot.resetOdometryOrigin(sim);
                    return target;
                }
            }
        }
        return null;
    }

    @Test
    public void farAwayItStillCorrectsASmallAngle() {
        cycle(); // init; blue is the default
        mountCameraForward();
        AprilTagDetection before = placeFarAndSlightlyOff("BLUE");
        assertNotNull("no pose found far from a blue tag and slightly off it", before);
        double h = sim.headingDeg;
        tracking = true;
        runner.start();
        cycle();
        pressLeftBumper();
        AprilTagDetection after = runUntilItFeeds("BLUE");
        assertTrue("it should have turned", Math.abs(sim.headingDeg - h) > 0.3);
        // 1.5 in sideways at this range is under 1 degree.
        double allowed = Math.toDegrees(Math.atan2(1.5, after.ftcPose.range));
        assertTrue("bearing " + before.ftcPose.bearing + " -> " + after.ftcPose.bearing
                        + " at " + after.ftcPose.range + " in",
                Math.abs(after.ftcPose.bearing) <= Math.max(0.5, allowed));
        assertNull(runner.failure());
    }

    @Test
    public void onRedItIgnoresBlueTagsAndShootsWithoutAiming() {
        cycle();
        mountCameraForward();
        ds.held1.b = true;
        cycle();
        ds.held1.b = false;
        cycle();
        AprilTagDetection blue = placeOffCenterOf("BLUE", false);
        assertNotNull(blue);
        assertNull("only blue should be in view", closest("RED"));
        tracking = true;
        runner.start();
        cycle();
        double x = sim.xInches, y = sim.yInches, h = sim.headingDeg;
        pressLeftBumper();
        assertTrue("it should feed within 2 s", fedWithin(2.0));
        assertTrue(shows("no red tag - shooting without aiming"));
        assertEquals("it should not strafe towards blue", x, sim.xInches, 0.1);
        assertEquals("or drive", y, sim.yInches, 0.1);
        assertEquals("or turn", h, sim.headingDeg, 0.5);
        assertNull(runner.failure());
    }
}
