package org.firstinspires.ftc.teamcode.TeleOPs.Testers;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp (name = "encoderTester", group = "Tester")
public class encoderTester extends OpMode {
    DcMotorEx motor;
    int targetPoz = 0;

    @Override
    public void init(){
        motor = hardwareMap.get(DcMotorEx.class, "motor");

        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setTargetPosition(targetPoz);
    }
    @Override
    public void loop() {
        motor.setPower(1);
        motor.setTargetPosition(targetPoz);

        if (gamepad1.dpad_up) targetPoz += 1;
        if (gamepad1.dpad_down) targetPoz -= 1;

        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        telemetry.addLine("dpad up to increase position");
        telemetry.addLine("dpad down to decrease position");
        telemetry.addLine(" ");
        telemetry.addData("ticks:", targetPoz);
        telemetry.update();
    }
}
