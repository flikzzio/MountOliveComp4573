package frc.robot.commands;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;

/**
 * A command that sets the gyroscope yaw based on alliance color.
 * For RED alliance, it sets to 0 degrees.
 * For BLUE alliance, it sets to 180 degrees.
 */
public class GyroSet extends Command {
    private final SwerveSubsystem m_swerveDrive;
    
    /**
     * Creates a new SetGyroYawCommand.
     * 
     * @param swerveDrive The swerve drive subsystem
     */
    public GyroSet(SwerveSubsystem swerveDrive) {
        m_swerveDrive = swerveDrive;
        
        // This command requires the swerve drive subsystem
        addRequirements(swerveDrive);
    }
    
    @Override
    public void initialize() {
        // Default target yaw
        Rotation2d targetRotation = Rotation2d.fromDegrees(0);
        
        // Get alliance color from DriverStation
        if (DriverStation.getAlliance().isPresent()) {
            Alliance alliance = DriverStation.getAlliance().get();
            
            //.Set yaw based on alliance color
            if (alliance == Alliance.Red) {
                // m_swerveDrive.zeroGyro();
                // m_swerveDrive.resetOdometry(new Pose2d(m_swerveDrive.getPose().getTranslation(), Rotation2d.fromDegrees(180)));
            } else {
                // m_swerveDrive.zeroGyro();
                // m_swerveDrive.resetOdometry(new Pose2d(m_swerveDrive.getPose().getTranslation(), Rotation2d.fromDegrees(0)));
            }
            
            // Reset odometry with current pose but new rotation 
            // Pose2d currentPose = m_swerveDrive.getPose();
            // m_swerveDrive.resetOdometry(new Pose2d(currentPose.getTranslation(), targetRotation));

        } else {
            // If alliance information is not available, use zero as default
            // m_swerveDrive.zeroGyro();
        }
    }
    
    @Override
    public boolean isFinished() {
        // This command finishes immediately after setting the yaw
        return true;
    }
}