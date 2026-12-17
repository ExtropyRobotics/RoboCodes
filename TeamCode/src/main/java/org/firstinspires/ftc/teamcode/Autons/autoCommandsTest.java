package org.firstinspires.ftc.teamcode.Autons;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.repeat;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "autoCmdsTest", group = "Autos")
public class autoCommandsTest extends OpMode {

    Follower follower;
    final PoseFactory poseFactory = PoseFactory.degrees();

    final Pose startPose = poseFactory.of(58, 71, 90);
    final Pose FirstHalf = poseFactory.of(82, 71, -90);
    final Pose FirstHalfC1 = poseFactory.of(58, 88, 0);
    final Pose FirstHalfC2 = poseFactory.of(82, 88, 0);
    final Pose SecondHalf = poseFactory.of(58, 71, 90);
    final Pose SecondHalfC1 = poseFactory.of(82, 55, 0);
    final Pose SecondHalfC2 = poseFactory.of(58, 55, 0);

    Servo wrist = null;
    DcMotorEx arm = null;
    DcMotorEx spin = null;

    int armTarget = 0;
    final int armTolerance = 10;

    final double idleWrist = 0.3094;
    final double wristWaveRight = 0.00215;
    final double wristWaveLeft = 0.6076;

    Command raiseArm = Command.build()
            .setStart(() -> {
                armTarget = 670;
                arm.setTargetPosition(armTarget);
                arm.setPower(1.0);
            })
            .setDone(() -> Math.abs(arm.getCurrentPosition() - armTarget) <= armTolerance);

    Command lowerArm = Command.build()
            .setStart(() -> {
                armTarget = 15;
                arm.setTargetPosition(armTarget);
                arm.setPower(1.0);
            })
            .setDone(() -> Math.abs(arm.getCurrentPosition() - armTarget) <= armTolerance)
            .setEnd(interrupted -> arm.setPower(0.0));

    Command waveOnce = sequential(
            Command.build()
                    .setStart(() -> wrist.setPosition(wristWaveLeft))
                    .setDone(() -> true),
            waitMs(300),
            Command.build()
                    .setStart(() -> wrist.setPosition(wristWaveRight))
                    .setDone(() -> true),
            waitMs(300),
            Command.build()
                    .setStart(() -> wrist.setPosition(idleWrist))
                    .setDone(() -> true)
    );

    Command spinStart = Command.build()
            .setStart(() -> spin.setPower(1))
            .setDone(()-> true);
    Command spinStop = Command.build()
            .setStart(() -> spin.setPower(0))
            .setDone(()-> true);

    Command wave = repeat(waveOnce, 2);

    Command autoRoutine;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        arm = hardwareMap.get(DcMotorEx.class, "arm");
        spin = hardwareMap.get(DcMotorEx.class, "spin");
        wrist = hardwareMap.get(Servo.class, "wrist");

        arm.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        arm.setTargetPosition(armTarget);
        arm.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        arm.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        wrist.setPosition(idleWrist);

        autoRoutine = sequential(
                spinStart,
                follow(follower, firstHalf()),
                raiseArm,
                waitMs(500),
                wave,
                waitMs(500),
                lowerArm,
                waitMs(500),
                spinStop,
                follow(follower, secondHalf())
        );

        Scheduler.reset();
    }

    @Override
    public void start() {
        schedule(autoRoutine);
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        telemetry.addData("current X coordinate", follower.pose().x());
        telemetry.addData("current Y coordinate", follower.pose().y());
        telemetry.addData("current heading", follower.pose().heading());
    }
    public Path firstHalf() {
        return Paths.curve(startPose, FirstHalfC1, FirstHalfC2, FirstHalf).tangent()
                .with(Constants.foresightConfig.maxPathSpeed.at(0.2));
    }

    public Path secondHalf() {
        return Paths.curve(FirstHalf, SecondHalfC1, SecondHalfC2, SecondHalf).tangent()
                .with(Constants.foresightConfig.maxPathSpeed.at(0.2));
    }
}
