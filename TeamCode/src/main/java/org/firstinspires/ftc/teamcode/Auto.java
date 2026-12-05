package org.firstinspires.ftc.teamcode;

import android.graphics.Path;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.devices.Drivetrain;
import org.firstinspires.ftc.teamcode.devices.DrivetrainControls;
import org.firstinspires.ftc.teamcode.devices.Intake;
import org.firstinspires.ftc.teamcode.devices.Launcher;
import org.firstinspires.ftc.teamcode.devices.Ramp;
import org.firstinspires.ftc.teamcode.devices.Task;

import java.util.LinkedList;
import java.util.Queue;

@Autonomous(name = "Auto-2027NoOdo", group = "Robot")
public class Auto extends OpMode {

    public enum Mode {
        LEAVE,
        PARK,
        SHOOT,
        INTAKE
    }
    private static final double TOLERANCE = 1; // Arbitrary
    private static final double RTOLERANCE = 5; // Arbitrary

    // Tunable P
    private double P = 1.0;
    // Rotation Factor
    private double R = 1.0;
    private final double DIFFERENCE = 435.0 / 312.0;
    private boolean isRobot2 = false;
    private Mode mode;
    private Drivetrain drivetrain;
    private Intake intake;
    private Ramp ramp;
    private Launcher launcher;
    private DrivetrainControls controls;
    private Queue<Task> queue;
    private ElapsedTime timer;

    @Override
    public void init() {
        drivetrain = new Drivetrain(hardwareMap, telemetry, false);
        controls = new DrivetrainControls();
        telemetry.addLine("Drivetrain initialized");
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
        mode = Mode.PARK;
        queue = new LinkedList<>();
        timer = new ElapsedTime();
        telemetry.update();
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed() || gamepad2.xWasPressed()) {
            telemetry.addLine("Team BLUE is selected");
        }
        if (gamepad1.bWasPressed() || gamepad2.bWasPressed()) {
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
        if (gamepad1.backWasPressed() || gamepad2.backWasPressed()){
            isRobot2 = !isRobot2;
            intake.reverse();
            drivetrain.reverse();
            if (isRobot2) {
                P = DIFFERENCE;
                R = DIFFERENCE;
                telemetry.addLine("Robot is: Robot 2");
            } else {
                P = 1.0;
                R = 1.0;
                telemetry.addLine("Robot is: Robot 1");
            }
        }
        if (gamepad1.dpadUpWasPressed() || gamepad2.dpadUpWasPressed()) {
            P *= 1.1;
            R *= 1.1;
            telemetry.addLine("Power increased by 10%, is currently: " + P);
        }
        if (gamepad1.dpadDownWasPressed() || gamepad2.dpadDownWasPressed()) {
            P /= 1.1;
            R /= 1.1;
            telemetry.addLine("Power decreased by 10%, is currently: " + P);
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
        telemetry.update();
    }

    @Override
    public void start() {
        switch (mode) {
            case LEAVE:
                queue.add(new Task(1000, 1500, Task.Type.TRANSLATE, 0, 0.1));
                break;
            case PARK:
                queue.add(new Task(1000, 2000, Task.Type.TRANSLATE, 0, 0.07));
                queue.add(new Task(11000, 12000, Task.Type.TRANSLATE, 0, -0.05));
                break;
            case SHOOT:
                queue.add(new Task(0, 5000, Task.Type.LAUNCH, 0.7/P/P+0.15, 2));
                queue.add(new Task(5000, 5500, Task.Type.TRANSLATE, 0, 0.1));
                queue.add(new Task(6000, 8000, Task.Type.TRANSLATE, -0.1, 0));
                queue.add(new Task(8500, 9000, Task.Type.TRANSLATE, 0, -0.1));
                queue.add(new Task(10000, 11000, Task.Type.TRANSLATE, 0.1, 0.1));
                queue.add(new Task(11500, 13000, Task.Type.TRANSLATE, 0, 0.17));
                queue.add(new Task(13250, 14000, Task.Type.TRANSLATE, -0.1, 0.1));
                queue.add(new Task(14500, 15000, Task.Type.TRANSLATE, 0.1, 0));
                break;
            case INTAKE:
                queue.add(new Task(0, 5000, Task.Type.LAUNCH, 0.75/P/P+0.1, 2));
                queue.add(new Task(5500, 6000, Task.Type.ROTATE, 0.1, 0));
                queue.add(new Task(5500, 7000, Task.Type.TRANSLATE, -0.75, -0.2));
                queue.add(new Task(7500, 8000, Task.Type.ROTATE, -0.1, 0));
                queue.add(new Task(8500, 9000, Task.Type.TRANSLATE, 0.75, 0.2));
                queue.add(new Task(9250, 9750, Task.Type.TRANSLATE, 0, -0.3));
                queue.add(new Task(10000, 15000, Task.Type.LAUNCH, 0.8, 2));
                queue.add(new Task(15500, 16500, Task.Type.TRANSLATE, -1, 0.75));
                queue.add(new Task(17000, 18500, Task.Type.TRANSLATE, 0, 1));
                break;
        }
        timer.reset();
    }

    @Override
    public void loop() {
        controls.translationXPower = 0;
        controls.translationYPower = 0;
        controls.rotationPower = 0;

        if (!queue.isEmpty()) {
            Task task = queue.peek();
            if (task == null || timer.milliseconds() < task.begin) {
                controls.translationXPower = 0;
                controls.translationYPower = 0;
                controls.rotationPower = 0;
            } else {
                switch (task.type) {
                    case TRANSLATE:
                        double x = task.target;
                        double y = task.target2;
                        if (timer.milliseconds() > task.end) {
                            queue.remove();
                        } else {
                            controls.translationXPower = clamp(x);
                            controls.translationYPower = clamp(y);
                        }
                        if (intake != null) {
                            intake.spin(1);
                        }
                        break;
                    case ROTATE:
                        double error = task.target;
                        if (error > 180) error -= 360;
                        if (error < -180) error += 360;
                        if (timer.milliseconds() > task.end) {
                            queue.remove();
                        } else {
                            controls.rotationPower = clamp(error * R);
                        }
                        break;
                    case LAUNCH:
                        if (intake != null && launcher != null) {
                            int phase = launcherPhase(task, timer.milliseconds());
                            if (phase == 0) {
                                launcher.spin(task.target);
                            } else if (phase <= task.target2) {
                                launcher.spin(task.target);
                                ramp.spin(1);
                            } else {
                                launcher.abort();
                                queue.remove();
                            }
                        }
                        break;
                    default:
                        controls.translationXPower = 0;
                        controls.translationYPower = 0;
                        controls.rotationPower = 0;
                        break;
                }
            }
        } else {
            if (intake != null) {
                intake.spin(0);
            }
            if (launcher != null) {
                launcher.abort();
            }
        }
        if (drivetrain != null) drivetrain.run(controls);

        telemetry.addData("Remaining Tasks", queue.size());
        telemetry.update();
    }

    private int launcherPhase(Task task, double time) {
        try {
            int begin = task.begin;
            int end = task.end;
            int shots = (int) (task.target2) + 1; // +1 because of time needed to spin up, could be an int also
            return Math.min(shots, (int) ((time - begin) * shots / (end - begin)));
        } catch (Exception e) {
            return (int) (task.target2 + 1); // end
        }
    }

    private double clamp(double error) {
        return Math.min(Math.max(error * P, -1), 1);
    }
}