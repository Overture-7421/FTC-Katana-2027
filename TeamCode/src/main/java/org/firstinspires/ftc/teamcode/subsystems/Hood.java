package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

public class Hood extends SubsystemBase {
    private final ServoEx hood;
    private double position = 1.0;
    public Hood(HardwareMap hardwareMap){
        hood = new ServoEx(hardwareMap, "hoodLeft");
    }

    @Override
    public void periodic(){

    }

    public void setPosition(double position) {
        this.position = Math.max(-1.0, Math.min(1.0, position));
        hood.set((this.position + 1.0) / 2.0);
    }

    public double returnPosition(){
        return position;
    }

}
