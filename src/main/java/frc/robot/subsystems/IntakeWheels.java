// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class IntakeWheels extends SubsystemBase {
  /** Creates a new IntakeWheels. */
  private TalonFX intake = new TalonFX(Constants.MotorIDs.intakeID,"*");
  private TalonFXConfiguration config = new TalonFXConfiguration();

  public IntakeWheels() {
    config.CurrentLimits.StatorCurrentLimit = 80;
    //config.MotorOutput.Inverted =InvertedValue.CounterClockwise_Positive;
    intake.getConfigurator().apply(config);

  }

  public void setIntakeSpeed(double speed){
    intake.set(speed);
  }

  public void stopIntake(){
      intake.set(0);
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
  
  public void simulationPeriodic(){
        
  }
}
