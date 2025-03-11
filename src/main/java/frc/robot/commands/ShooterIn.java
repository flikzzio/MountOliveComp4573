package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter;

public class ShooterIn extends Command {
    private final Shooter shooter;
    public ShooterIn(Shooter shooter) {
        this.shooter = shooter;     
        addRequirements(shooter);
    }

    @Override
    public void execute() {
        shooter.shooterIn();
    }

    @Override
    public void end(boolean interrupted) {
        shooter.stopShooter();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
    
}
