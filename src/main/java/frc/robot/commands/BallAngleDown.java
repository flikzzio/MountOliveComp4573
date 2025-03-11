package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.BallAngle;

public class BallAngleDown extends Command {
    private final BallAngle ballAngle;
    public BallAngleDown(BallAngle ballAngle) { 
        this.ballAngle = ballAngle;     
        addRequirements(ballAngle);
    }

    @Override
    public void execute() {
        ballAngle.BallAngleDown();
    }

    @Override
    public void end(boolean interrupted) {
        ballAngle.stopAngle();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
    
}
