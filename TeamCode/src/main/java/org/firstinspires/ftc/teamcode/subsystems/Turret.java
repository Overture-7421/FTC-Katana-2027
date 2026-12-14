package org.firstinspires.ftc.teamcode.subsystems;

import com.seattlesolvers.solverslib.hardware.motors.CRServo;
import com.seattlesolvers.solverslib.hardware.motors.CRServoEx;

import android.os.SystemClock;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.hardware.HardwareMap;

@Configurable
public class Turret extends SubsystemBase{
    public static final String SERVO_NAME_LEFT = "turretLeft";
    public static final String SERVO_NAME_RIGHT = "turretRight";
    public static final String OCTOQUAD_NAME = "octoquad";
    public static final int ENCODER1_CHANNEL = 4;
	public static final int ENCODER2_CHANNEL = 5;

    public static int encoder1MinUs = 1;
	public static int encoder1MaxUs = 1024;
	public static int encoder2MinUs = 1;
	public static int encoder2MaxUs = 1024;
    private final CRServoEx turretLeft;
    private final CRServoEx turretRight;
    private final OctoQuad octoQuad;

    
    
    public Turret(HardwareMap hardwareMap){
        octoQuad = hardwareMap.get(OctoQuad.class, OCTOQUAD_NAME);
        turretLeft = new CRServoEx(hardwareMap, SERVO_NAME_LEFT);
        turretRight = new CRServoEx(hardwareMap, SERVO_NAME_RIGHT);
    }

    public static void configureOctoQuad(OctoQuad oq) {
		oq.setChannelBankConfig(OctoQuad.ChannelBankConfig.BANK1_QUADRATURE_BANK2_PULSE_WIDTH);
		oq.setI2cRecoveryMode(OctoQuad.I2cRecoveryMode.MODE_1_PERIPH_RST_ON_FRAME_ERR);
		oq.setSingleChannelPulseWidthParams(ENCODER1_CHANNEL,
				new OctoQuad.ChannelPulseWidthParams(encoder1MinUs, encoder1MaxUs));
		oq.setSingleChannelPulseWidthParams(ENCODER2_CHANNEL,
				new OctoQuad.ChannelPulseWidthParams(encoder2MinUs, encoder2MaxUs));
		oq.setSingleChannelPulseWidthTracksWrap(ENCODER1_CHANNEL, false);
		oq.setSingleChannelPulseWidthTracksWrap(ENCODER2_CHANNEL, false);
		SystemClock.sleep(50);
	}

    @Override
    public void periodic(){
        
    }

  
    
}
