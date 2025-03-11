package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.LaserCANSubsystem;
import frc.robot.subsystems.Shooter;

public class ReverseIntakeSequence extends Command {
    private final Intake intake;
    private final Shooter shooter;
    private final LaserCANSubsystem laserCANSubsystem;
    
    public ReverseIntakeSequence(Intake intake, Shooter shooter, LaserCANSubsystem laserCANSubsystem) {
        this.intake = intake;     
        this.shooter = shooter;
        this.laserCANSubsystem = laserCANSubsystem;
        addRequirements(intake, shooter, laserCANSubsystem);
    }

    @Override
    public void execute() {
        intake.intakeOut();
        shooter.shooterOut();
    }

    @Override
    public void end(boolean interrupted) {
        intake.stopIntake();
        shooter.stopShooter();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
