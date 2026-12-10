package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

public class Arm extends SubsystemBase {
    private final ServoEx servoLeft;
    private final ServoEx servoRight;
    private double closedPos = 0.05;
    private double openPos = 0.48;

    private boolean close = true;
    private boolean open = false;
    public static boolean rightInverted = true;
    public Arm(HardwareMap hardwareMap){
        servoLeft = new ServoEx(hardwareMap, "colibriLeft");
        servoRight = new ServoEx(hardwareMap, "colibriRight");
        servoRight.setInverted(rightInverted);
    }

    @Override
    public void periodic(){
        if(open){
            servoLeft.set(openPos);
            servoRight.set(openPos);
        } else if(close){
            servoLeft.set(closedPos);
            servoRight.set(closedPos);
        }
    }

    public Command toggleColibri(){
        return new InstantCommand(() -> {
            if(!close && open){
                close = true;
                open = false;
            } else if (close && !open){
                close = false;
                open = true;
            }
        });
    }

}
