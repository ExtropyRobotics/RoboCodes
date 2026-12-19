package org.firstinspires.ftc.teamcode.TeleOPs;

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
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Robot Prezentari 2")
public class robotPrezentari_Improved extends OpMode {

    // === Hardware ===
    DcMotorEx arm;
    DcMotorEx spin;
    Servo wrist;

    // === Movement ===
    Follower follower;
    Pose startPose = new Pose(0, 0, 0);
    PoseFactory poseFactory = PoseFactory.degrees();
    Command goBack;
    Pose savedCoordinates;
    boolean isAutoActive;
    double distanceToTarget;

    // === Positions ===
    int armTargetPose = 0;

    double wristIdle = 0.3094;          // Position in middle
    double wristWaveRight = 0.00215;    // Position in far right
    double wristWaveLeft = 0.6076;      // Position in far left
    double wristPosition = wristIdle;   // Current wrist pose

    double spinPower = 0;

    // === State machine logic ===
    public enum stateList{
        Idle,
        Wave
    }
    robotPrezentari.stateList state = robotPrezentari.stateList.Idle;
    ElapsedTime waveTimer = new ElapsedTime();

    ElapsedTime telemetryTimer = new ElapsedTime();

    @Override
    public void init() {

        // === Hardware maps ===
        arm = hardwareMap.get(DcMotorEx.class, "arm");
        spin = hardwareMap.get(DcMotorEx.class, "spin");
        wrist = hardwareMap.get(Servo.class, "wrist");

        // === Run arm using encoders ===
        initializeMotorEncoders(arm);

        // === Movement ===
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        // TargetPose remains starting pose at the start
        savedCoordinates = poseFactory.of(0, 0, 0);
    }

    @Override
    public void start() {
        follower.update();
        waveTimer.reset();
        telemetryTimer.reset();
    }

    @Override
    public void loop() {

        // === Movement ===

        // Calculates the distance between the current position and the target position
        // (It only works if distance >= 0.1, so we don't get driver hub error)
        distanceToTarget = Math.hypot(
                savedCoordinates.x() - follower.pose().x(),
                savedCoordinates.y() - follower.pose().y()
        );

        // Checks if the auto-drive is active
        isAutoActive = goBack != null && Scheduler.isRunning(goBack);

        // Update targetPose on button press
        if(gamepad1.aWasPressed()) savedCoordinates = follower.pose();

        // Trigger path generation dynamically when Y is pressed
        if (gamepad1.yWasPressed() && (goBack == null || !isAutoActive) && distanceToTarget >= 0.1) {
            goBack = follow(follower, pathToSavedPose());
            schedule(goBack);
        }

        // Check if the driver is touching the joysticks
        boolean driverInput = Math.abs(gamepad1.left_stick_y) > 0.05
                || Math.abs(gamepad1.left_stick_x) > 0.05
                || Math.abs(gamepad1.right_stick_x) > 0.05;

        // Cancel auto-drive if the driver moves the sticks
        if (driverInput && goBack != null && isAutoActive) {
            goBack.cancel();
        }

        // Only run manual drive when the auto command is not active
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
            // Resets heading to 0 radians (facing away from driver, depending on setup) while keeping X and Y
            // This is in case robot starts in an awkward position and field-centric positions are way off
            follower.setPose(new Pose(currentPose.x(), currentPose.y(), 0));
        }

        Scheduler.execute();
        follower.update();

        // === Arm ===

        // Change values that don't match initializeMotorEncoder function
        arm.setTargetPosition(armTargetPose);
        arm.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        // Controls arm with limits using gamepad1
        if(gamepad1.dpad_up && armTargetPose <= 671) armTargetPose += 3;
        if(gamepad1.dpad_down && armTargetPose >= 15) armTargetPose -= 3;

        // === Wrist ===


        // Waving state machine
        switch (state){

            case Idle:

                wrist.setPosition(wristPosition);
                waveTimer.reset();

                break;

            case Wave:

                // There is definitely a better way to write this but I won't bother
                if(waveTimer.seconds() >= 0 && waveTimer.seconds() < 0.3) wrist.setPosition(wristWaveLeft);
                if(waveTimer.seconds() >= 0.3 && waveTimer.seconds() < 0.6) wrist.setPosition(wristWaveRight);
                if(waveTimer.seconds() >= 0.6 && waveTimer.seconds() < 0.9) wrist.setPosition(wristWaveLeft);
                if(waveTimer.seconds() >= 0.9 && waveTimer.seconds() < 1.2) wrist.setPosition(wristWaveRight);
                if(waveTimer.seconds() >= 1.2 && waveTimer.seconds() < 1.5){
                    state = robotPrezentari.stateList.Idle;
                    wrist.setPosition(wristIdle);
                }
                break;
        }

        if(gamepad1.rightBumperWasPressed()) state = robotPrezentari.stateList.Wave;

        // Manual controls for wrist
        if(gamepad1.x) wristPosition = wristWaveLeft;
        if(gamepad1.b) wristPosition = wristWaveRight;

        // === Spin ===

        spin.setPower(spinPower);

        if(gamepad1.leftBumperWasPressed()) spinPower += 0.1;
        if(gamepad1.leftTriggerWasPressed()) spinPower -= 0.1;

        // === Telemetry ===

        //  Telemetry updates once every 0.5s instead of once every loop sequence, helps reduce lag
        if(telemetryTimer.seconds() >= 0.5) {

            telemetry.addData("X coordinate", follower.pose().x());
            telemetry.addData("Y coordinate", follower.pose().y());
            telemetry.addData("Heading", follower.pose().heading());
            telemetry.addData("Auto Running", goBack != null && isAutoActive);

            telemetry.addData("Saved Position", String.format("(%.1f, %.1f) %.1f°",
                    savedCoordinates.x(),
                    savedCoordinates.y(),
                    Math.toDegrees(savedCoordinates.heading())
            ));

            telemetry.addLine(" ");
            telemetry.addData("Target arm position", armTargetPose);
            telemetry.addData("State", state);


            telemetry.addLine(" ");
            telemetry.addLine("Joysticks to move");
            telemetry.addLine("x to save robot position");
            telemetry.addLine("△ to auto-drive to saved position");
            telemetry.addLine("Options to reset centric pose");


            telemetry.addLine(" ");
            telemetry.addLine("dpad up/down to raise/lower arm");
            telemetry.addLine("rightBumper to wave");
            telemetry.addLine("□/◯ to manually move wrist");
            telemetry.addLine("leftBumper/leftTrigger to raise/lower spin power");

            telemetry.update();
            telemetryTimer.reset();
        }
    }

    //  Creates path to saved position
    public Path pathToSavedPose() {
        return Paths.line(follower.pose(), savedCoordinates)
                .linear(follower.pose().heading(), savedCoordinates.heading());
    }

    public void initializeMotorEncoders(DcMotorEx motor){
    ///  Don't forget to change any values that don't match your current motor
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setTargetPosition(0);
        motor.setPower(1);
    }
}
