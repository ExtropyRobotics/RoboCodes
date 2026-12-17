package org.firstinspires.ftc.teamcode.TeleOPs.Testers;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "movement")
public class movement extends OpMode {
    // testing auto paths through buttons in teleOp
    // testing if push works after messing up git
    Follower follower;
    PoseFactory poseFactory = PoseFactory.degrees();
    Pose startPose = new Pose(0.01, 0, 0);
    Pose currentPose;

    Pose startPath;
    Command goBack;


    @Override
    public void init(){
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        goBack = follow(follower, begin());
        startPath = poseFactory.of(0, 0, 0);
        currentPose = new Pose(follower.pose().x(), follower.pose().y(), follower.pose().heading());

        Scheduler.reset();
    }

    @Override
    public void start(){
        follower.update();
    }

    @Override
    public void loop(){
        currentPose = new Pose(follower.pose().x(), follower.pose().y(), follower.pose().heading());

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                follower.pose().heading()
        );

        ManualDrive.driveOrHold(follower, powers);
        follower.update();

        if(gamepad1.y){
            schedule(goBack);
        }

        telemetry.addData("X coordinate", follower.pose().x());
        telemetry.addData("Y coordinate", follower.pose().y());
        telemetry.addData("Heading", follower.pose().heading());
        telemetry.update();
    }

    public Path begin() {
        return Paths.line(currentPose, startPath).constant(0.0);
    }
}

