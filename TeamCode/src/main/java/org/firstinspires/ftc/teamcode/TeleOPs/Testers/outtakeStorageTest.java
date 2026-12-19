package org.firstinspires.ftc.teamcode.TeleOPs.Testers;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "storage + outtatke", group = "Tester")
public class outtakeStorageTest extends OpMode {

    DcMotorEx storage = null;
    DcMotorEx outtake = null;
    boolean powerUp = false;
    boolean powerDown = false;
    double power = 1;


    @Override
    public void init() {
        storage = hardwareMap.get(DcMotorEx.class, "storage");
        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
    }

    @Override
    public void loop() {
        outtake.setPower(power);
        storage.setPower(-1);

        if(gamepad1.dpad_up){
            if(!powerUp){
                power += 0.1;
                powerUp = true;
            }
        } else powerUp = false;

        if(gamepad1.dpad_down){
            if(!powerDown){
                power -= 0.1;
                powerDown = true;
            }
        } else powerDown = false;

        telemetry.addData("power", power);
    }
}
