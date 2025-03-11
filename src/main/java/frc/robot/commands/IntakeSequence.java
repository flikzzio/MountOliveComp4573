package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.LaserCANSubsystem;
import frc.robot.subsystems.Shooter;

public class IntakeSequence extends Command {
    private final Intake intake;
    private final Shooter shooter;
    private final LaserCANSubsystem laserCANSubsystem;
    
    public IntakeSequence(Intake intake, Shooter shooter, LaserCANSubsystem laserCANSubsystem) {
        this.intake = intake;     
        this.shooter = shooter;
        this.laserCANSubsystem = laserCANSubsystem;
        addRequirements(intake, shooter, laserCANSubsystem);
    }

    @Override
    public void execute() {
        System.out.println(laserCANSubsystem.getDistance());
        if (laserCANSubsystem.getDistance() > 40 ) {
            intake.intakeIn();
            shooter.shooterIn();
        } else {
            intake.stopIntake();
            shooter.stopShooter();
        }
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
