package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.LaserCANSubsystem;
import frc.robot.subsystems.Shooter;

public class OuttakeSequence extends Command {
    private final Shooter shooter;
    private final LaserCANSubsystem laserCANSubsystem;
    
    public OuttakeSequence(Intake intake, Shooter shooter, LaserCANSubsystem laserCANSubsystem) {
        this.shooter = shooter;
        this.laserCANSubsystem = laserCANSubsystem;
        addRequirements(intake, shooter, laserCANSubsystem);
    }
    
    @Override
    public void execute() {
        System.out.println(laserCANSubsystem.getDistance());
        if (laserCANSubsystem.getDistance() < 50 ) { //assumed distance that will constitute as out of shooter
            shooter.shooterIn(); // change from shooterOut to shooterIn
        } else {
            shooter.stopShooter();
        }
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
