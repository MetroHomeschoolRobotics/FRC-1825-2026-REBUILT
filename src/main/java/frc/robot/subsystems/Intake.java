package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class Intake extends SubsystemBase {
    
    private TalonFX intake = new TalonFX(Constants.MotorIDs.intakeID,"*");
    private TalonFX intakeRetractor = new TalonFX(Constants.MotorIDs.intakeRetractorID,"*");
    //private CANcoder angle = new CANcoder(Constants.MotorIDs.intakeCANcoderID);
    private TalonFXConfiguration config = new TalonFXConfiguration();

    // private double defaultCANcoderAngle = 0; //add this to the angle to make 0 intake down
    // I'm leaving the code for the cancoder because the cancoder is on the robot, even though we never used it

    public Intake(){
        setConfigs();
        intake.getConfigurator().apply(config);
    }
    public void setIntakeSpeed(double speed){
        intake.set(speed);
        
    }
    private void setConfigs(){
        config.CurrentLimits.StatorCurrentLimit = 80;
        //config.MotorOutput.Inverted =InvertedValue.CounterClockwise_Positive;
    }
    public void stopIntake(){
       intake.set(0);
    }
    public void setRetractorSpeed(double speed){
        intakeRetractor.set(speed);
    }
    public void stopIntakeRetractor(){
       intakeRetractor.set(0);
    }
    public double getIntakeAngle(){
        return 0; //(angle.getAbsolutePosition().getValueAsDouble()*360)+defaultCANcoderAngle;
        // We don't actually use this encoder
        // So it always returns 0
    }
    public void periodic(){
        SmartDashboard.putNumber("intakeAngle", getIntakeAngle());
    }
    public void simulationPeriodic(){
        
    }
}
