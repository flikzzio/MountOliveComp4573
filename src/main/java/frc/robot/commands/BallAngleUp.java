package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.BallAngle;

public class BallAngleUp extends Command {
    private final BallAngle ballAngle;
    private double setpoint = 0.0;
    
    public BallAngleUp(BallAngle ballAngle) {
        this.ballAngle = ballAngle;     
        this.setpoint = 100.0;
        addRequirements(ballAngle);
    }
    public BallAngleUp(BallAngle ballAngle, double setpoint) {
        this.ballAngle = ballAngle;
        this.setpoint = setpoint;
        addRequirements(ballAngle);
    }

    @Override
    public void execute() {
        if(setpoint == 100.0) {
            ballAngle.BallAngleUp();
        } else if(setpoint > ballAngle.getAngleHeight()) {
            ballAngle.BallAngleUp();
        }
        else {
            end(true);
        }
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
