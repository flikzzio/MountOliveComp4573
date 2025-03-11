package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter;

public class TroughShot extends Command {
    private final Shooter shooter;
    public TroughShot(Shooter shooter) {
        this.shooter = shooter;     
        addRequirements(shooter);
    }

    @Override
    public void execute() {
        shooter.troughShot();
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
