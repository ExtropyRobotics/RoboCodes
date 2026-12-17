package org.firstinspires.ftc.teamcode.Autons;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.*;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class autotest extends OpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose startPose = poseFactory.of(58, 71, 90);
    private final Pose point1 = poseFactory.of(82, 71, -90);
    private final Pose point1Control1 = poseFactory.of(58, 88, 0);
    private final Pose point1Control2 = poseFactory.of(82, 88, 0);
    private final Pose point2 = poseFactory.of(58, 71, 90);
    private final Pose point2Control1 = poseFactory.of(82, 55, 0);
    private final Pose point2Control2 = poseFactory.of(58, 55, 0);

    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                waitMs(500),
                race(
                        hold(follower, poseFactory.of(95, 70, 90)),
                        waitMs(500)
                ),
                race(
                        hold(follower, poseFactory.of(95, 70, -90)),
                        waitMs(10000)
                ),
                follow(follower, path2())
        );
    }

    private final ElapsedTime timer = new ElapsedTime();
    private DcMotorEx arm = null;
    private DcMotorEx spin = null;
    private Servo wrist = null;

    private int targetPos = 0;

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        arm = hardwareMap.get(DcMotorEx.class, "arm");
        wrist = hardwareMap.get(Servo.class, "wrist");
        spin = hardwareMap.get(DcMotorEx.class, "spin");

        arm.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        arm.setTargetPosition(targetPos);
        arm.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        arm.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    @Override
    public void start() {
        schedule(autoRoutine());
        timer.reset();
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        telemetry.addData("x", follower.pose().x());
        telemetry.addData("y", follower.pose().y());
        telemetry.addData("heading", follower.pose().heading());

        if (follower.currentPath() != null) {
            telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
            telemetry.addData("Path number", follower.pathIndex());
        }

        telemetry.update();

        spinFunc();
        armFunc();
        wristFunc();
    }

    public Path path1() {
        return Paths.curve(startPose, point1Control1, point1Control2, point1).tangent()
                .with(Constants.foresightConfig.maxPathSpeed.at(0.1));
    }

    public Path path2() {
        return Paths.curve(point1, point2Control1, point2Control2, point2).tangent()
                .with(Constants.foresightConfig.maxPathSpeed.at(0.1));
    }

    public void spinFunc() {
        if (timer.seconds() >= 0 && timer.seconds() < 5) {
            spin.setPower(1);
        } else if (timer.seconds() >= 5 && timer.seconds() < 10) {
            spin.setPower(0.8);
        } else if (timer.seconds() >= 10 && timer.seconds() < 15) {
            spin.setPower(0.6);
        } else if (timer.seconds() >= 15 && timer.seconds() < 20) {
            spin.setPower(0.4);
        } else if (timer.seconds() >= 20 && timer.seconds() < 25) {
            spin.setPower(0.2);
        } else if (timer.seconds() >= 25) {
            spin.setPower(0);
        }
    }

    public void armFunc() {
        arm.setPower(1);
        arm.setTargetPosition(targetPos);
        arm.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        if(timer.seconds() >= 5 && timer.seconds() < 10){
            targetPos = 670;
        } else targetPos = 10;
    }

    public void wristFunc(){
        double idleWrist = 0.3094, wristWaveRight = 0.00215, wristWaveLeft = 0.6076;

        if(timer.seconds() >= 5.5 && timer.seconds() < 5.8){
            wrist.setPosition(wristWaveLeft);
        } else if (timer.seconds() >= 5.8 && timer.seconds() < 6.1) {
            wrist.setPosition(wristWaveRight);
        } else if(timer.seconds() >= 6.1 && timer.seconds() < 6.4){
            wrist.setPosition(wristWaveLeft);
        } else if(timer.seconds() >= 6.4 && timer.seconds() < 6.7){
            wrist.setPosition(wristWaveRight);
        } else wrist.setPosition(idleWrist);
    }
}
