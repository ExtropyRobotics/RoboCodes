package org.firstinspires.ftc.teamcode.TeleOPs.Testers;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp (name = "servoTester", group = "Tester")
public class servoTester extends OpMode {
    Servo servo = null;
    double servoPoz = 0.5;

    @Override
    public void init(){
        servo = hardwareMap.get(Servo.class, "servo");
    }

    @Override
    public void loop(){
        if(gamepad2.dpad_up) servoPoz += 0.0001;
        if(gamepad2.dpad_down) servoPoz -= 0.0001;

        if(gamepad1.x) servoPoz = 0;
        if(gamepad1.y) servoPoz = 0.5;
        if(gamepad1.b) servoPoz = 1;

        servo.setPosition(servoPoz);

        telemetry.addLine("dpad up to increase position");
        telemetry.addLine("dpad down to decrease position");
        telemetry.addLine("□ to set pose to 0");
        telemetry.addLine("△ to set pose to 0.5");
        telemetry.addLine("◯ to set pose to 1");
        telemetry.addLine(" ");
        telemetry.addData("servo: ", servoPoz);
        telemetry.update();
    }
}

