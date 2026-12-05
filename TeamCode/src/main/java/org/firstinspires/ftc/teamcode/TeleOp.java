
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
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
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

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
    private boolean isRobot2 = false;
    private final double TOLERANCE = 0.1;
    private final double DISTANCE = 50.0;
    private final double DISTANCE_TOLERANCE = 1.0 / 30;
    private double SHOOTING_FRACTION = 0.5; // a bit lower
    private boolean color = true; // true: blue, false: red
    private int padOneDirection = 1;
    private int padTwoDirection = 1;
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
        drivetrain = new Drivetrain(hardwareMap, telemetry, false);
        try {
            launcher = new Launcher(hardwareMap, telemetry);
            intake = new Intake(hardwareMap, telemetry);
            ramp = new Ramp(hardwareMap, telemetry);
            if (isRobot2) {
                intake.reverse();
                drivetrain.reverse();
            }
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
                            new YawPitchRollAngles(AngleUnit.DEGREES, 0, 50, 0, time))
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
        if (gamepad1.dpadUpWasPressed() || gamepad2.dpadUpWasPressed()) {
            SHOOTING_FRACTION *= 1.02;
            telemetry.addLine("Power increased by 2%, is currently: " + SHOOTING_FRACTION);
        }
        if (gamepad1.dpadDownWasPressed() || gamepad2.dpadDownWasPressed()) {
            SHOOTING_FRACTION /= 1.02;
            telemetry.addLine("Power decreased by 2%, is currently: " + SHOOTING_FRACTION);
        }
        if (gamepad1.backWasPressed() || gamepad2.backWasPressed()){
            isRobot2 = !isRobot2;
            intake.reverse();
            drivetrain.reverse();
            if (isRobot2) {
                SHOOTING_FRACTION = 0.27;
                telemetry.addLine("Robot is: Robot 2");
            } else {
                SHOOTING_FRACTION = 0.5;
                telemetry.addLine("Robot is: Robot 1");
            }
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
            if (gamePadReading.backWasPressed){
                isRobot2 = !isRobot2;
                intake.reverse();
                drivetrain.reverse();
                if (isRobot2) {
                    SHOOTING_FRACTION = 0.27;
                    telemetry.addLine("Robot is: Robot 2");
                } else {
                    SHOOTING_FRACTION = 0.5;
                    telemetry.addLine("Robot is: Robot 1");
                }
            }
        } catch (Exception ignored) {
            telemetry.addLine("Robot Swapping Failed");
        }
        try {
            gamePadReading.update(gamepad1, gamepad2);
            heading = pinpoint.getHeading(AngleUnit.DEGREES);
            pinpoint.update();
        } catch (Exception ignored) {}
        double y = Double.MAX_VALUE;
        double d = Double.MAX_VALUE;
        double a = Double.MAX_VALUE;
        try {
            ArrayList<AprilTagDetection> currentDetections = aprilTag.getDetections();
            for (AprilTagDetection detection : currentDetections) {
                if (detection.ftcPose != null) {
                    d = Math.min(d, detection.ftcPose.x);
                    y = Math.min(y, detection.ftcPose.y);
                    a = Math.min(a, detection.ftcPose.x);
                }
            }
        } catch (Exception ignored) {
            d = 0;
            a = 0;
            y = 0;
        }
        if (d == Double.MAX_VALUE) {
            d = 0;
            a = 0;
            y = 0;
        }
        DrivetrainControls driveControls = DrivetrainControls.readControls(gamePadReading);
        LauncherControls launcherControls = LauncherControls.readControls(gamePadReading);
        double intakePower = gamePadReading.rightBumper ? 1 : gamePadReading.rightTrigger;
        if (gamePadReading.bButton) {
            intakePower = -1;
        }
        if (gamePadReading.xWasPressed) {
            try {
                pinpoint.setHeading(0, AngleUnit.DEGREES);
                pinpoint.setPosX(0, DistanceUnit.INCH);
                pinpoint.setPosY(0, DistanceUnit.INCH);
            } catch (Exception ignored) {}
        }
        if (gamePadReading.yButton) {
            try {
                driveControls.translationXPower = clamp(d * TOLERANCE);
                driveControls.translationYPower = clamp((y - DISTANCE) * DISTANCE_TOLERANCE);
            } catch (Exception ignored) {}
        }
        if (gamePadReading.aButton) {
            try {
                if (isRobot2) {
                    driveControls.rotationPower = clamp(a * TOLERANCE);
                } else {
                    driveControls.rotationPower = -clamp(a * TOLERANCE);
                }
            } catch (Exception ignored) {}
        }
        if (gamePadReading.dPadRight) {
            try {
                driveControls.rotationPower = clamp(angle(0 - heading) * TOLERANCE);
            } catch (Exception ignored) {}
        }
        if (gamepad1.dpadUpWasPressed() || gamepad2.dpadUpWasPressed()) {
            SHOOTING_FRACTION *= 1.02;
            telemetry.addLine("Power increased by 2%, is currently: " + SHOOTING_FRACTION);
        }
        if (gamepad1.dpadDownWasPressed() || gamepad2.dpadDownWasPressed()) {
            SHOOTING_FRACTION /= 1.02;
            telemetry.addLine("Power decreased by 2%, is currently: " + SHOOTING_FRACTION);
        }
        if (gamePadReading.leftBumper) {
            launcherControls.wheelPower = SHOOTING_FRACTION * 1.5;
            if (launcher.getLeftWheelRPM() / Launcher.LAUNCHER_MAX_VELOCITY_RPM > SHOOTING_FRACTION) {
                launcherControls.wheelPower = SHOOTING_FRACTION;
                launcherControls.rampPower = 1;
                intakePower = 1;
            } else {
                driveControls.translationXPower = Math.abs(clamp(d * TOLERANCE)) > TOLERANCE ? clamp(d * TOLERANCE) : driveControls.translationXPower;
            }
            telemetry.addData("RPM: ", launcher.getLeftWheelRPM());
            telemetry.addData("Power: ", launcherControls.wheelPower);
            ramp.run(launcherControls);
            launcher.run(launcherControls);
        } else {
            launcher.run(launcherControls);
            ramp.run(launcherControls);
        }
        intake.run(intakePower);
        drivetrain.run(driveControls);
        if (pinpoint != null) {
            telemetry.addData("X", pinpoint.getPosX(DistanceUnit.INCH));
            telemetry.addData("Y", pinpoint.getPosY(DistanceUnit.INCH));
            telemetry.addData("Heading", heading);
        }
        telemetry.update();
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

    public double clamp(double x) {
        if (Math.abs(x) < TOLERANCE) {
            return 0;
        }
        return Math.max(Math.min(x, 1), -1);
    }
}