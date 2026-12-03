package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.devices.Drivetrain;
import org.firstinspires.ftc.teamcode.devices.DrivetrainControls;
import org.firstinspires.ftc.teamcode.devices.Intake;
import org.firstinspires.ftc.teamcode.devices.Launcher;
import org.firstinspires.ftc.teamcode.devices.LauncherControls;
import org.firstinspires.ftc.teamcode.devices.Ramp;
import org.firstinspires.ftc.teamcode.devices.Task;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.*;

@Autonomous(name = "Auto-2027", group = "Robot")
public class NewAuto extends OpMode {

    public enum Mode {
        LEAVE,
        PARK,
        SHOOT,
        INTAKE
    }
    private static final double TOLERANCE = 3; // Arbitrary
    private static final double MAGNITUDE = 0.15;
    private static final int THRESHOLD = 10000; // Milliseconds before it checks the camera
    private static final double RTOLERANCE = 5; // Arbitrary
    private boolean isRobot2 = false;

    // Tunable P
    private final double P = 1.0 / 100.0; // tuned so 100 inches away would lead to 100 percent power
    // Rotation Factor
    private final double R = 2 / 360.0;
    private boolean color = true; // default blue

    private Mode mode;
    private GoBildaPinpointDriver pinpoint;
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;
    private Drivetrain drivetrain;
    private Intake intake;
    private Ramp ramp;
    private Launcher launcher;
    private DrivetrainControls dControls;
    private LauncherControls lControls;
    private Queue<Task> queue;
    private ElapsedTime timer;

    @Override
    public void init() {
        drivetrain = new Drivetrain(hardwareMap, telemetry, false);
        dControls = new DrivetrainControls();
        lControls = new LauncherControls();
        telemetry.addLine("Drivetrain initialized");
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.REVERSED);
        pinpoint.setOffsets(5, 5, DistanceUnit.INCH);
        pinpoint.resetPosAndIMU();
        try {
            launcher = new Launcher(hardwareMap, telemetry);
            telemetry.addLine("Launcher initialized");
            intake = new Intake(hardwareMap, telemetry);
            ramp = new Ramp(hardwareMap, telemetry);
            telemetry.addLine("Intake initialized");
        } catch (Exception e) {
            launcher = null;
            intake = null;
            ramp = null;
            telemetry.addLine("Drivetrain-only started");
        }
        try {
            // Pasted
            long time = System.nanoTime();
            aprilTag = new AprilTagProcessor.Builder()
                    .setDrawAxes(true)
                    .setDrawCubeProjection(true)
                    .setDrawTagOutline(true)
                    .setCameraPose(
                            new Position(DistanceUnit.INCH, 0, 4, 7, time),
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
        mode = Mode.PARK;
        queue = new LinkedList<>();
        timer = new ElapsedTime();
        telemetry.addLine("Y for shooting auto, A for parking auto");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed() || gamepad2.xWasPressed()) {
            color = true;
            telemetry.addLine("Team BLUE is selected");
        }
        if (gamepad1.bWasPressed() || gamepad2.bWasPressed()) {
            color = false;
            telemetry.addLine("Team RED is selected");
        }
        if (gamepad1.yWasPressed() || gamepad2.yWasPressed()) {
            telemetry.addLine("Shooting Auto is selected");
            mode = Mode.SHOOT;
        }
        if (gamepad1.aWasPressed() || gamepad2.aWasPressed()) {
            telemetry.addLine("Parking Auto is selected");
            mode = Mode.PARK;
        }
        // Toggle auto
        if (gamepad1.startWasPressed() || gamepad2.startWasPressed()) {
            switch (mode) {
                case PARK:
                    mode = Mode.LEAVE;
                    telemetry.addLine("Leave Auto is selected");
                    break;
                case LEAVE:
                    mode = Mode.SHOOT;
                    telemetry.addLine("Parking Auto is selected");
                    break;
                case SHOOT:
                    mode = Mode.INTAKE;
                    telemetry.addLine("Shoot-Intake Auto is selected");
                    break;
                case INTAKE:
                    mode = Mode.PARK;
                    telemetry.addLine("Shooting Auto is selected");
                    break;
            }
        }
        if (gamepad1.backWasPressed() || gamepad2.backWasPressed()){
            isRobot2 = !isRobot2;
            intake.reverse();
            drivetrain.reverse();
            if (isRobot2) {
                telemetry.addLine("Robot is: Robot 2");
            } else {
                telemetry.addLine("Robot is: Robot 1");
            }
        }
        telemetry.update();
    }

    @Override
    public void start() {
        switch (mode) {
            case LEAVE:
                queue.add(new Task(1000, 2500, Task.Type.TRANSLATE, 0, 10)); // 7 inches to go forward
                break;
            case PARK:
                queue.add(new Task(1000, 2500, Task.Type.TRANSLATE, 0, 10));
                queue.add(new Task(11000, 12000, Task.Type.TRANSLATE, 0, -10));
                break;
            case SHOOT:
                queue.add(new Task(0, 5000, Task.Type.LAUNCH, 0.8, 2));
                queue.add(new Task(5000, 6000, Task.Type.TRANSLATE, 0, 10));
                queue.add(new Task(6500, 9000, Task.Type.TRANSLATE, -30, 10));
                queue.add(new Task(9500, 11000, Task.Type.TRANSLATE, -30, 0));
                queue.add(new Task(11500, 12500, Task.Type.TRANSLATE, -20, 0));
                queue.add(new Task(13000, 15000, Task.Type.TRANSLATE, -20, 35));
                queue.add(new Task(15000, 17000, Task.Type.TRANSLATE, -20, 70));
                queue.add(new Task(17500, 18500, Task.Type.TRANSLATE, -35, 70));
                queue.add(new Task(19500, 20000, Task.Type.TRANSLATE, -25, 70));

                queue.add(new Task(0, 1000, Task.Type.TRANSLATE, 0, 10)); // 7 inches forward
                queue.add(new Task(1000, 6000, Task.Type.LAUNCH, 0.8, 2));
                queue.add(new Task(6000, 7500, Task.Type.TRANSLATE, -25, 10)); // -20, 15 is 25 inches left and 15 inches forward
                queue.add(new Task(7500, 8000, Task.Type.TRANSLATE, -20, 0)); // -30, 70 is 35 inches left and 70 inches forward
                queue.add(new Task(8000, 8500, Task.Type.TRANSLATE, -40, 10)); // -35, 70 is 45 inches left and 70 inches forward
                queue.add(new Task(8500, 10000, Task.Type.TRANSLATE, -30, 10)); // -35, 70 is 45 inches left and 70 inches forward
                queue.add(new Task(10000, 12500, Task.Type.TRANSLATE, -40, 70)); // -40, 70 is 50 inches left and 70 inches forward
                queue.add(new Task(13000, 13750, Task.Type.TRANSLATE, -30, 80)); // -40, 70 is 50 inches left and 70 inches forward
                break;
            case INTAKE:
                queue.add(new Task(0, 1000, Task.Type.TRANSLATE, 0, 10)); // 7 inches forward
                queue.add(new Task(1000, 6000, Task.Type.LAUNCH, 0.8, 2));
                queue.add(new Task(6000, 7500, Task.Type.TRANSLATE, -40, 10)); // -20, 15 is 25 inches left and 15 inches forward
                queue.add(new Task(7500, 8000, Task.Type.TRANSLATE, -40, 0)); // -30, 70 is 35 inches left and 70 inches forward
                queue.add(new Task(8000, 8500, Task.Type.TRANSLATE, -40, 10)); // -35, 70 is 45 inches left and 70 inches forward
                queue.add(new Task(8500, 10000, Task.Type.TRANSLATE, 0, 10)); // -35, 70 is 45 inches left and 70 inches forward
                queue.add(new Task(10000, 11000, Task.Type.LAUNCH, 0.8, 2));
                queue.add(new Task(11000, 12000, Task.Type.TRANSLATE, -25, 10)); // -35, 70 is 45 inches left and 70 inches forward
                queue.add(new Task(12000, 13500, Task.Type.TRANSLATE, -25, 70)); // -40, 70 is 50 inches left and 70 inches forward
                queue.add(new Task(13500, 14000, Task.Type.TRANSLATE, -40, 70)); // -40, 70 is 50 inches left and 70 inches forward
                queue.add(new Task(14000, 14500, Task.Type.TRANSLATE, -30, 80)); // -40, 70 is 50 inches left and 70 inches forward
                break;
        }
        timer.reset();
        pinpoint.resetPosAndIMU();
    }

    @Override
    public void loop() {
        dControls.translationXPower = 0;
        dControls.translationYPower = 0;
        dControls.rotationPower = 0;

        pinpoint.update();
        double x = pinpoint.getPosX(DistanceUnit.INCH);
        double y = pinpoint.getPosY(DistanceUnit.INCH);
        double heading = pinpoint.getHeading(AngleUnit.DEGREES);

        if (!queue.isEmpty()) {
            Task task = queue.peek();
            if (timer.milliseconds() >= task.begin) {
                switch (task.type) {
                    case TRANSLATE:
                        double errorX = task.target - x; // Corrected logic
                        double errorY = task.target2 - y;
                        // square distance, unlikely it'll reach the end of the task
                        if (Math.hypot(errorX, errorY) <= TOLERANCE || timer.milliseconds() > task.end) {
                            dControls.translationXPower = 0;
                            dControls.translationYPower = 0;
                            queue.remove();
                        } else {
                            dControls.translationXPower = Math.copySign(MAGNITUDE, errorX);
                            dControls.translationYPower = Math.copySign(MAGNITUDE, errorY);
                        }
                        if (intake != null) {
                            intake.spin(1);
                        }
                        break;
                    case ROTATE:
                        double error = task.target + heading;
                        // Try to avoid the robot turning more than 360
                        if (Math.abs(error) <= RTOLERANCE || timer.milliseconds() > task.end) {
                            dControls.rotationPower = 0;
                            queue.remove();
                        } else {
                            dControls.rotationPower = clamp(error * R);
                        }
                        if (intake != null) {
                            intake.spin(0);
                        }
                        break;
                    case LAUNCH:
                        if (timer.milliseconds() > task.end) {
                            ramp.spin(0);
                            launcher.abort();
                            queue.remove();
                            break;
                        }
                        double d = Double.MAX_VALUE;
                        try {
                            ArrayList<AprilTagDetection> currentDetections = aprilTag.getDetections();
                            for (AprilTagDetection detection : currentDetections) {
                                if (detection.ftcPose != null) {
                                    d = Math.min(d, detection.ftcPose.x);
                                }
                            }
                        } catch (Exception ignored) {
//                            d = 0;
                        }
                        if (intake != null && launcher != null && timer.milliseconds() > THRESHOLD && aprilTag != null) {
                            lControls.wheelPower = 1;
                            if (launcher.getLeftWheelRPM() / Launcher.LAUNCHER_MAX_VELOCITY_RPM > task.target) {
                                lControls.wheelPower = task.target;
                                lControls.rampPower = 1;
                                intake.run(1);
                            } else {
//                                dControls.translationXPower = clamp(d * TOLERANCE);
                            }
                            launcher.run(lControls);
                            ramp.run(lControls);
                        }
                    default:
                        dControls.translationXPower = 0;
                        dControls.translationYPower = 0;
                        dControls.rotationPower = 0;
                        ramp.spin(0);
                        launcher.abort();
                        break;
                }
            }
        } else {
            dControls.translationXPower = 0;
            dControls.translationYPower = 0;
            dControls.rotationPower = 0;
            if (intake != null) {
                intake.spin(0);
            }
            if (launcher != null) {
                launcher.abort();
            }
        }
        if (drivetrain != null) drivetrain.run(dControls);

        telemetry.addData("Current X", x);
        telemetry.addData("Current Y", y);
        telemetry.addData("Current Heading", heading);
        telemetry.addData("Remaining Tasks", queue.size());
        telemetry.update();
    }

    private double clamp(double error) {
        if (error > 180) error -= 360;
        if (error < -180) error += 360;
        return Math.min(Math.max(error * P, -MAGNITUDE), MAGNITUDE);
    }
}