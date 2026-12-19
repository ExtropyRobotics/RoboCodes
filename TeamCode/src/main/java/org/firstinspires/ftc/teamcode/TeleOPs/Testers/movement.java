package org.firstinspires.ftc.teamcode.TeleOPs.Testers;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import android.annotation.SuppressLint;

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
    Follower follower;
    PoseFactory poseFactory = PoseFactory.degrees();
    Pose startPose = new Pose(0, 0, 0);
    Pose savedCoordinates;
    Command goBack;
    boolean isAutoActive;
    double distanceToTarget;

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        // targetPose remains starting pose at the start
        savedCoordinates = poseFactory.of(0, 0, 0);
    }

    @Override
    public void start() {
        follower.update();
    }

    // idk what this does but telemetry won't work without it
    @SuppressLint("DefaultLocale")

    @Override
    public void loop() {
        // calculates the distance between the current position and the target position
        // (it only works if distance >= 0.1, so we don't get driver hub error)
        distanceToTarget = Math.hypot(
                savedCoordinates.x() - follower.pose().x(),
                savedCoordinates.y() - follower.pose().y()
        );

        // checks if the auto-drive is active
        isAutoActive = goBack != null && Scheduler.isRunning(goBack);

        // update targetPose on button press
        if(gamepad1.aWasPressed()) savedCoordinates = follower.pose();

        // trigger path generation dynamically when Y is pressed
        if (gamepad1.yWasPressed() && (goBack == null || !isAutoActive) && distanceToTarget >= 0.1) {
            goBack = follow(follower, createReturnPath());
            schedule(goBack);
        }

        // check if the driver is touching the joysticks
        boolean driverInput = Math.abs(gamepad1.left_stick_y) > 0.05
                || Math.abs(gamepad1.left_stick_x) > 0.05
                || Math.abs(gamepad1.right_stick_x) > 0.05;

        // cancel auto-drive if the driver moves the sticks
        if (driverInput && goBack != null && isAutoActive) {
            goBack.cancel();
        }

        // only run manual drive when the auto command is not active
        if (goBack == null || !isAutoActive) {
            DrivePowers powers = ManualDrive.fieldCentric(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x,
                    follower.pose().heading()
            );
            ManualDrive.driveOrHold(follower, powers);
        }

        if (gamepad1.startWasPressed()) {
            Pose currentPose = follower.pose();
            // resets heading to 0 radians (facing away from driver, depending on setup) while keeping X and Y
            // this is in case robot starts in an awkward position and field-centric positions are way off
            follower.setPose(new Pose(currentPose.x(), currentPose.y(), 0));
        }

        Scheduler.execute();
        follower.update();

        telemetry.addData("X coordinate", follower.pose().x());
        telemetry.addData("Y coordinate", follower.pose().y());
        telemetry.addData("Heading", follower.pose().heading());
        telemetry.addData("Auto Running", goBack != null && isAutoActive);

        telemetry.addData("Saved Position", String.format("(%.1f, %.1f) %.1f°",
                savedCoordinates.x(),
                savedCoordinates.y(),
                Math.toDegrees(savedCoordinates.heading())
        ));

        telemetry.update();
    }

    // Creates path to saved position
    public Path createReturnPath() {
        return Paths.line(follower.pose(), savedCoordinates)
                .linear(follower.pose().heading(), savedCoordinates.heading());
    }
}
