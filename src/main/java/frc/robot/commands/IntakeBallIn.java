package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.IntakeBall;

public class IntakeBallIn extends Command {
    private final IntakeBall intakeball;
    public IntakeBallIn(IntakeBall intakeball) {
        this.intakeball = intakeball;     
        addRequirements(intakeball);
    }

    @Override
    public void execute() {
        intakeball.intakeBallIn();
    }

    @Override
    public void end(boolean interrupted) {
        intakeball.stopIntake();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
    
}
