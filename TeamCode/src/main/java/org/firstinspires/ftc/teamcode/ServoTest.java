package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.robowolves.wolfkit.WolfKit;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

@TeleOp(name="Servo Test")
public class ServoTest extends OpMode {
    private ServoEx servo;
    @Override
    public void init() {
        servo = new ServoEx(hardwareMap, "SPAT");
    }

    @Override
    public void loop() {
        double setpoint = WolfKit.tunable("TestServoPos", 0.5);
        servo.set(setpoint);
        // 0.68 upper gate open
        // 0.60 upper gate closed
        // 0.65 Lower gate closed
        // 0.87 lower gate open
    }
}
