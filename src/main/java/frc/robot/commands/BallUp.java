package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Ball;

public class BallUp extends Command {
    private final Ball ball;
    private double setpoint = 0.0;
    
    public BallUp(Ball ball) {
        this.ball = ball;     
        this.setpoint = 100.0;
        addRequirements(ball);
    }
    public BallUp(Ball ball, double setpoint) {
        this.ball = ball;
        this.setpoint = setpoint;
        addRequirements(ball);
        }

    @Override
    public void execute() {
        if(setpoint == 100.0) {
            ball.moveBallUp();
        } else if(setpoint > ball.getBallHeight()) {
            ball.moveBallUp();
        }
        else {
            end(true);
        }
    }

    @Override
    public void end(boolean interrupted) {
        ball.stopBall();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
    
}
