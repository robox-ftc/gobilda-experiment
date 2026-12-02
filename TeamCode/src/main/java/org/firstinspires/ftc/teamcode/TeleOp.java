
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.devices.Drivetrain;
import org.firstinspires.ftc.teamcode.devices.DrivetrainControls;
import org.firstinspires.ftc.teamcode.devices.GamePadReadings;
import org.firstinspires.ftc.teamcode.devices.Intake;
import org.firstinspires.ftc.teamcode.devices.Launcher;
import org.firstinspires.ftc.teamcode.devices.LauncherControls;
import org.firstinspires.ftc.teamcode.devices.Ramp;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.*;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "Teleop-2027-Intel", group = "StarterBot")
public class TeleOp extends OpMode {
    private final Set<Integer> redID = new HashSet<>();
    private final Set<Integer> blueID = new HashSet<>();
    private GamePadReadings gamePadReading;
    private Launcher launcher;
    private Drivetrain drivetrain;
    private Intake intake;
    private Ramp ramp;
    private GoBildaPinpointDriver pinpoint;
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;
    private final double TOLERANCE = 0.05;
    private final double SHOOTING_FRACTION = 0.5; // a bit lower
    private boolean color = true; // true: blue, false: red
    private int padOneDirection = 1;
    private int padTwoDirection = 1;

    // One press of the left bumper: aim at the tag, then shoot.
    // AIM turns until our alliance's tag is dead ahead (its bearing is 0) while
    // the wheels spin up. With none of our tags in view it skips straight to
    // FIRE, so it still shoots without the camera.
    private enum ShotStage { IDLE, AIM, FIRE }
    private ShotStage shotStage = ShotStage.IDLE;
    private ElapsedTime shotTimer;
    private boolean firing; // the ramp has started feeding in this FIRE
    private boolean lastLeftBumper;
    private double onTargetSinceMs = -1; // when AIM last came within tolerance, or -1
    private String shotStatus = "ready";
    private static final double AIM_TIMEOUT_MS = 2000;    // shoot anyway if not lined up by then
    // Close enough to dead ahead: the shot may miss the tag sideways by at most
    // AIM_MISS_TOLERANCE_IN. A fixed angle would not do - the same 2 degrees is
    // 1.4 in off at 40 in but 4.2 in off at 120 in - so the farther the goal,
    // the smaller the angle it accepts, between these two limits.
    private static final double AIM_MISS_TOLERANCE_IN = 1.5;
    private static final double AIM_MAX_TOLERANCE_DEG = 2.0; // up close
    private static final double AIM_MIN_TOLERANCE_DEG = 0.5; // far away; below this the camera's own jitter is bigger
    private static final double AIM_SETTLE_MS = 200;      // and stayed there this long, so it has stopped turning
    private static final double AIM_MIN_TURN = 0.12;      // weakest turn: below about 0.08 the robot doesn't move (VenusAuto)
    private static final double AIM_MAX_TURN = 0.5;       // strongest turn, so it doesn't fly past the tag
    private static final double FIRE_MS = 3000;           // how long to feed once up to speed
    private static final double SPIN_UP_TIMEOUT_MS = 3000; // give up if the wheels never get there
    private static final double CANCEL_STICK = 0.5;       // a stick pushed this far cancels it
    /*
     * Code to run ONCE when the driver hits INIT
     */
    @Override
    public void init() {
        for (int i = 0; i < 8; i++) {
            redID.add(i + 30);
            blueID.add(i + 38);
        }
        gamePadReading = new GamePadReadings();
        shotTimer = new ElapsedTime();
        drivetrain = new Drivetrain(hardwareMap, telemetry, false);
        try {
            launcher = new Launcher(hardwareMap, telemetry);
            intake = new Intake(hardwareMap, telemetry);
            ramp = new Ramp(hardwareMap, telemetry);
            telemetry.addData("Status: ", "Motors Initialized");
        } catch (Exception e) {
            telemetry.addData("Error: ", e.toString());
            telemetry.addLine("Drivetrain-Only Started");
        }
        try {
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
            pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD); // Not necessarily correct
            pinpoint.setOffsets(0, 7.5, DistanceUnit.INCH);
            pinpoint.resetPosAndIMU();
            telemetry.addData("Status: ", "Odometry Initialized");
        } catch (Exception e) {
            telemetry.addData("Error: ", e.toString());
            telemetry.addLine("Odometry failed to initialize");
        }
        try {
            // Pasted
            long time = System.nanoTime();
            aprilTag = new AprilTagProcessor.Builder()
                    .setDrawAxes(true)
                    .setDrawCubeProjection(true)
                    .setDrawTagOutline(true)
                    .setCameraPose(
                            new Position(DistanceUnit.INCH, 0, 5, 14, time),
                            new YawPitchRollAngles(AngleUnit.DEGREES, 0, 45, 0, time))
                    .build();
            visionPortal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                    .addProcessor(aprilTag)
                    .build();
        } catch (Exception e) {
            telemetry.addData("Error: ", e.toString());
            telemetry.addLine("Camera failed to initialize");
        }
        telemetry.update();
    }

    /*
     * Code to run REPEATEDLY after the driver hits INIT, but before they hit START
     */
    @Override
    public void init_loop() {
        // choose color and location, can be changed if misclicked, default blue near
        if (gamepad1.xWasPressed() || gamepad2.xWasPressed()) {
            color = true;
            telemetry.addLine("Team BLUE is selected");
        }
        if (gamepad1.bWasPressed() || gamepad2.bWasPressed()){
            color = false;
            telemetry.addLine("Team RED is selected.");
        }
        telemetry.update();
    }

    /*
     * Code to run ONCE when the driver hits START
     */
    @Override
    public void start() {
    }

    /*
     * Code to run REPEATEDLY after the driver hits START but before they hit STOP
     */
    @Override
    public void loop() {
        // Sensing
        // This is the global readings.
        double heading = 0;
        try {
            gamePadReading.update(gamepad1, gamepad2);
            heading = pinpoint.getHeading(AngleUnit.DEGREES);
            pinpoint.update();
        } catch (Exception ignored) {}
        // Sideways offset and yaw of our alliance's closest tag, both from that
        // one tag; 0 when none is in view, so A, Y and the left bumper hold still.
        AprilTagDetection target = allianceTag();
        double d = target != null ? target.ftcPose.x : 0;
        double a = target != null ? target.ftcPose.yaw : 0;
        double bearing = target != null ? target.ftcPose.bearing : 0; // degrees, + when the tag is to the left
        DrivetrainControls driveControls = DrivetrainControls.readControls(gamePadReading);
        LauncherControls launcherControls = LauncherControls.readControls(gamePadReading);
        double intakePower = gamePadReading.bButton ? -0.5 : gamePadReading.rightTrigger;
        if (gamePadReading.backWasPressed) {
            try {
                pinpoint.resetPosAndIMU();
            } catch (Exception ignored) {}
        }
        if (gamePadReading.yButton) {
            try {
                driveControls.translationXPower = clamp(d * TOLERANCE);
            } catch (Exception ignored) {}
        }
        if (gamePadReading.aButton) {
            try {
                driveControls.rotationPower = -clamp(a * TOLERANCE);
            } catch (Exception ignored) {}
        }
        if (gamePadReading.dPadUp) {
            try {
                driveControls.rotationPower = -clamp(angle(heading) * TOLERANCE);
            } catch (Exception ignored) {}
        }
        if (gamePadReading.dPadRight) {
            try {
                driveControls.rotationPower = clamp(angle(90 - heading) * TOLERANCE);
            } catch (Exception ignored) {}
        }
        if (gamePadReading.dPadDown) {
            try {
                driveControls.rotationPower = clamp(angle(180 - heading) * TOLERANCE);
            } catch (Exception ignored) {}
        }
        if (gamePadReading.dPadLeft) {
            try {
                driveControls.rotationPower = clamp(angle(270 - heading) * TOLERANCE);
            } catch (Exception ignored) {}
        }
        // Left bumper: one press aims and shoots; a second press, or pushing a
        // stick, cancels it.
        boolean leftBumperPressed = gamePadReading.leftBumper && !lastLeftBumper;
        lastLeftBumper = gamePadReading.leftBumper;
        if (shotStage == ShotStage.IDLE) {
            if (leftBumperPressed && launcher != null) {
                shotStage = ShotStage.AIM;
                shotTimer.reset();
                onTargetSinceMs = -1;
                shotStatus = "aiming";
            }
        } else if (leftBumperPressed || driverIsSteering()) {
            shotStage = ShotStage.IDLE;
            shotStatus = "cancelled";
        }
        if (shotStage != ShotStage.IDLE) {
            boolean tagSeen = target != null;
            // The sequence owns the robot: nothing moves unless it says so.
            driveControls.translationXPower = 0;
            driveControls.translationYPower = 0;
            driveControls.rotationPower = 0;
            launcherControls.wheelPower = 1; // spin up while aiming
            launcherControls.rampPower = 0;
            launcherControls.intake = 0;
            intakePower = 0;

            if (shotStage == ShotStage.AIM) {
                // Aimed once the tag has stayed dead ahead for AIM_SETTLE_MS:
                // firing the moment it first lines up would let the robot's
                // momentum carry it past.
                boolean onTarget = tagSeen && Math.abs(bearing) <= aimToleranceDeg(target.ftcPose.range);
                if (!onTarget) {
                    onTargetSinceMs = -1;
                } else if (onTargetSinceMs < 0) {
                    onTargetSinceMs = shotTimer.milliseconds();
                }
                boolean aimed = onTarget && shotTimer.milliseconds() - onTargetSinceMs >= AIM_SETTLE_MS;
                if (!tagSeen || aimed || shotTimer.milliseconds() > AIM_TIMEOUT_MS) {
                    shotStatus = !tagSeen ? "no " + (color ? "blue" : "red") + " tag - shooting without aiming"
                            : aimed ? "aimed - shooting" : "aim timed out - shooting";
                    shotStage = ShotStage.FIRE;
                    shotTimer.reset();
                    firing = false;
                } else {
                    // Turn towards the tag: clockwise (+) when it is to the right
                    // (bearing < 0). Bearing, not the tag's yaw: the goal tags sit
                    // on tilting HIVEs, so how a tag is angled says little about
                    // which way the robot points.
                    driveControls.rotationPower = aimTurnPower(bearing, target.ftcPose.range);
                }
            }
            if (shotStage == ShotStage.FIRE) {
                // Feed only while the wheels are fast enough, as before.
                if (launcher.getLeftWheelRPM() / Launcher.LAUNCHER_MAX_VELOCITY_RPM > SHOOTING_FRACTION) {
                    if (!firing) {
                        firing = true;
                        shotTimer.reset(); // FIRE_MS counts from the first feed
                    }
                    launcherControls.wheelPower = SHOOTING_FRACTION;
                    launcherControls.rampPower = 1;
                    intakePower = 1;
                }
                if (firing && shotTimer.milliseconds() > FIRE_MS) {
                    shotStage = ShotStage.IDLE;
                    shotStatus = "done";
                } else if (!firing && shotTimer.milliseconds() > SPIN_UP_TIMEOUT_MS) {
                    shotStage = ShotStage.IDLE;
                    shotStatus = "launcher never got up to speed";
                }
            }
            telemetry.addData("Tag seen", tagSeen ? tagName(target) : "none");
            if (tagSeen) {
                telemetry.addData("Aim bearing (deg)", "%.1f", bearing);
                telemetry.addData("Aim distance (in)", "%.0f", target.ftcPose.range);
                telemetry.addData("Aim tolerance (deg)", "%.1f", aimToleranceDeg(target.ftcPose.range));
                telemetry.addData("Aim turn power", "%.2f", driveControls.rotationPower);
            }
        }
        telemetry.addData("Auto shoot (LB)", shotStatus);
        launcher.run(launcherControls);
        ramp.run(launcherControls);
        intake.run(Math.max(intakePower, launcherControls.intake));
        drivetrain.run(driveControls);
        if (pinpoint != null) {
            telemetry.addData("X", pinpoint.getPosX(DistanceUnit.INCH));
            telemetry.addData("Y", pinpoint.getPosY(DistanceUnit.INCH));
            telemetry.addData("Heading", heading);
        }
        telemetry.update();
    }

    /**
     * Turn power that brings the tag's bearing to zero: clockwise (+) when the
     * tag is to the right (bearing < 0). Never weaker than AIM_MIN_TURN, so a
     * small angle - the usual case from far away - still moves the robot.
     */
    private double aimTurnPower(double bearing, double range) {
        if (Math.abs(bearing) <= aimToleranceDeg(range)) return 0;
        double power = Math.min(AIM_MAX_TURN, Math.max(AIM_MIN_TURN, Math.abs(bearing) * TOLERANCE));
        return -Math.copySign(power, bearing);
    }

    /**
     * How many degrees off dead ahead still counts as aimed at a tag
     * {@code range} inches away: the angle that misses it sideways by
     * AIM_MISS_TOLERANCE_IN, kept between AIM_MIN_ and AIM_MAX_TOLERANCE_DEG.
     * About 2.0 deg at 43 in, 1.0 at 86 in, 0.7 at 120 in.
     */
    private static double aimToleranceDeg(double range) {
        double deg = Math.toDegrees(Math.atan2(AIM_MISS_TOLERANCE_IN, Math.max(range, 1)));
        return Math.max(AIM_MIN_TOLERANCE_DEG, Math.min(AIM_MAX_TOLERANCE_DEG, deg));
    }

    /** "RED SCORING" for a cluster, "tag 34" for a single tag. */
    private static String tagName(AprilTagDetection detection) {
        if (detection instanceof AprilTagClusterDetection) {
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            if (cluster.metadata != null && cluster.metadata.name != null) return cluster.metadata.name;
        }
        if (detection instanceof AprilTagSingleDetection) return "tag " + ((AprilTagSingleDetection) detection).id;
        return "tag";
    }

    /** The driver taking over: either stick pushed well off center. */
    private boolean driverIsSteering() {
        return Math.abs(gamePadReading.leftStickX) > CANCEL_STICK
                || Math.abs(gamePadReading.leftStickY) > CANCEL_STICK
                || Math.abs(gamePadReading.rightStickX) > CANCEL_STICK;
    }

    private double angle(double heading) {
        while (heading >= 180) {
            heading -= 360;
        }
        while (heading < -180) {
            heading += 360;
        }
        return heading;
    }

    /**
     * The closest tag of the alliance picked in INIT, or null if none is in
     * view (or there is no camera). The other alliance's tags are ignored, so
     * aiming never pulls towards their goal.
     */
    private AprilTagDetection allianceTag() {
        AprilTagDetection best = null;
        try {
            for (AprilTagDetection detection : aprilTag.getDetections()) {
                if (detection.ftcPose == null || !isOurs(detection)) continue;
                if (best == null || detection.ftcPose.range < best.ftcPose.range) best = detection;
            }
        } catch (Exception ignored) {}
        return best;
    }

    /** Whether a detection is one of our alliance's tags: blue 38-45, red 30-37. */
    private boolean isOurs(AprilTagDetection detection) {
        if (detection instanceof AprilTagSingleDetection) {
            int id = ((AprilTagSingleDetection) detection).id;
            return color ? blueID.contains(id) : redID.contains(id);
        }
        if (detection instanceof AprilTagClusterDetection) {
            // A cluster has no single id; its name is "RED SCORING", "BLUE AUDIENCE", ...
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            return cluster.metadata != null && cluster.metadata.name != null
                    && cluster.metadata.name.startsWith(color ? "BLUE" : "RED");
        }
        return false;
    }

    public double clamp(double x) {
        if (Math.abs(x) < TOLERANCE) {
            return 0;
        }
        return Math.max(Math.min(x, 1), -1);
    }
}