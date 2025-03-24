package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Ball;

public class BallDown extends Command {
    private final Ball ball;
    public BallDown(Ball ball) {
        this.ball = ball;     
        addRequirements(ball);
    }

    @Override
    public void execute() {
        ball.moveBallDown();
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
