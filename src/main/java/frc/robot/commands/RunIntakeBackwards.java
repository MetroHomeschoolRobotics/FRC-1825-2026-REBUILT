package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.IntakeWheels;
import frc.robot.Constants;

public class RunIntakeBackwards extends Command {
    private IntakeWheels intakeWheels;
    public 
    RunIntakeBackwards(IntakeWheels _intakeWheels){
       addRequirements(_intakeWheels);
        intakeWheels = _intakeWheels;
    }
    public void initialize(){}
    public void execute(){
        intakeWheels.setIntakeSpeed(-Constants.Setpoints.intakeSpeed);
    }
    public boolean isFinished(){return false;}
    public void end(boolean interrupted){
        intakeWheels.stopIntake();
    }
}
