package org.firstinspires.ftc.teamcode.TeleOPs.Testers;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "stopperTester", group = "Tester")
public class stopperTester extends OpMode {

    Servo servoLeft = null;
    Servo servoRight = null;
    DcMotorEx storage = null;
    double servoLeftPos = 0.5;
    double servoRightPos = 0.5;

    @Override
    public void init(){
        servoLeft = hardwareMap.get(Servo.class, "servoLeft");
        servoRight = hardwareMap.get(Servo.class, "servoRight");
        storage = hardwareMap.get(DcMotorEx.class, "storage");
        storage.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    @Override
    public void loop(){
        servoLeft.setPosition(servoLeftPos);
        servoRight.setPosition(servoRightPos);

        if(gamepad1.y){
            servoLeftPos = 0.5;
            servoRightPos = 0.5;
        }

        if(gamepad1.a){
            servoLeftPos = 1;
            servoRightPos = 0;
        }

        if(gamepad1.dpad_up) storage.setPower(1);
        if(gamepad1.dpad_down) storage.setPower(0);

        telemetry.addData("servoLeft", servoLeftPos);
        telemetry.addData("servoRight", servoRightPos);
        telemetry.update();
    }
}
