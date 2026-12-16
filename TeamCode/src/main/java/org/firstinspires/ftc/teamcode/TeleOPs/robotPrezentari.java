package org.firstinspires.ftc.teamcode.TeleOPs;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.drive.SampleMecanumDrive;

@TeleOp (name = "robotPrezentari")
public class robotPrezentari extends LinearOpMode {

    public enum stateList{
        Idle,
        Wave
    }
    stateList state = stateList.Idle;
    ElapsedTime timer = new ElapsedTime();

    SampleMecanumDrive drive;

    DcMotorEx arm = null;
    Servo wrist = null;

    boolean waveToggle = false;

    int targetPos = 15;
    double idleWrist = 0.3094;
    double wristWaveRight = 0.00215;
    double wristWaveLeft = 0.6076;


    @Override
    public void runOpMode() throws InterruptedException {

        drive = new SampleMecanumDrive(hardwareMap);

        arm = hardwareMap.get(DcMotorEx.class, "arm");
        wrist = hardwareMap.get(Servo.class, "wrist");

        arm.setDirection(DcMotorSimple.Direction.REVERSE);
        arm.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        arm.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        arm.setTargetPosition(targetPos);

        timer.reset();

        waitForStart();

        while(opModeIsActive() && !isStopRequested()){

            drive.setWeightedDrivePower(
                    new Pose2d(
                            gamepad1.left_stick_y,
                            -gamepad1.left_stick_x,
                            -gamepad1.right_stick_x
                    )
            );

            switch (state){
                case Idle:

                    wrist.setPosition(idleWrist);
                    timer.reset();

                    break;


                case Wave:

                    if(timer.seconds() >= 0 && timer.seconds() < 0.3) wrist.setPosition(wristWaveLeft);
                    if(timer.seconds() >= 0.3 && timer.seconds() < 0.6) wrist.setPosition(wristWaveRight);
                    if(timer.seconds() >= 0.6 && timer.seconds() < 0.9) wrist.setPosition(wristWaveLeft);
                    if(timer.seconds() >= 0.9 && timer.seconds() < 1.2) wrist.setPosition(wristWaveRight);
                    if(timer.seconds() >= 1.2 && timer.seconds() < 1.5) state = stateList.Idle;
                    break;
            }

            if(gamepad1.dpad_up && targetPos <= 433) targetPos += 1;
            if(gamepad1.dpad_down && targetPos >= 15) targetPos -= 1;

            if(gamepad1.a){
                if(!waveToggle){
                    state = stateList.Wave;
                }
            } else waveToggle = false;

            arm.setPower(1);
            arm.setTargetPosition(targetPos);
            arm.setMode(DcMotor.RunMode.RUN_TO_POSITION);

            telemetry.addLine("dpad - arm up/down");
            telemetry.addLine("X - wave");
            telemetry.addLine(" ");
            telemetry.addData("state", state);
            telemetry.addData("pose", targetPos);

            telemetry.update();
        }
    }
}