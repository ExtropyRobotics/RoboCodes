package org.firstinspires.ftc.teamcode.TeleOPs.Testers;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "All motors test", group = "Tester")
public class allMotorsTest extends OpMode {

    DcMotorEx motor1 = null;
    DcMotorEx motor2 = null;
    DcMotorEx motor3 = null;
    DcMotorEx motor4 = null;
    DcMotorEx motor5 = null;

    @Override
    public void init(){
        motor1 = hardwareMap.get(DcMotorEx.class, "motor1");
        motor2 = hardwareMap.get(DcMotorEx.class, "motor2");
        motor3 = hardwareMap.get(DcMotorEx.class, "motor3");
        motor4 = hardwareMap.get(DcMotorEx.class, "motor4");
        motor5 = hardwareMap.get(DcMotorEx.class, "motor5");
    }

    @Override
    public void loop(){
        motor1.setPower(1);
        motor2.setPower(1);
        motor3.setPower(1);
        motor4.setPower(1);
        motor5.setPower(-1);
    }
}
