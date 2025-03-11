package frc.robot.commands;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.AprilTagLogger;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;

public class AlignToAprilTagCommand extends Command {
    private final SwerveSubsystem swerveSubsystem;
    private final AprilTagLogger aprilTagLogger;
    private final PIDController rotationPID;
        // Minimum rotation speed to overcome friction
    private final double MIN_ROTATION_SPEED = 0.2;
    private final PIDController distancePID;
    
    private int targetTagId; // Modified: removed final to allow finding closest tag
    private final double alignmentTolerance = 1.0; // Degrees
    private final boolean controlDistance; // Whether to control distance to tag
    private final double targetArea = 11.5; // Target area when close to the tag - adjust based on your camera and desired distance
    private final boolean findClosestTag; // Added: flag to find closest tag
    
    public AlignToAprilTagCommand(SwerveSubsystem swerveSubsystem, AprilTagLogger aprilTagLogger) {
        this(swerveSubsystem, aprilTagLogger, -1, true); // Changed default to true for controlDistance
    } 
    
    public AlignToAprilTagCommand(SwerveSubsystem swerveSubsystem, AprilTagLogger aprilTagLogger, 
                                  int targetTagId, boolean controlDistance) {
        this.swerveSubsystem = swerveSubsystem;
        this.aprilTagLogger = aprilTagLogger;
        this.targetTagId = targetTagId;
        this.controlDistance = controlDistance;
        this.findClosestTag = (targetTagId == -1); // If targetTagId is -1, find closest tag
        
        // Tune these PID values for your robot
        rotationPID = new PIDController(0.03, 0.0, 0.001);
        rotationPID.setTolerance(alignmentTolerance);
        
        // For distance control using area
        distancePID = new PIDController(0.1, 0.0, 0.0);
        distancePID.setSetpoint(targetArea); // Target area - we want to approach the tag until area reaches this value
        
        addRequirements(swerveSubsystem);
    }
    
    @Override
    public void initialize() {
        rotationPID.reset();
        distancePID.reset();
        
        // Added: Find closest tag if needed
        if (findClosestTag) {
            findClosestAprilTag();
        }
    }
    
    // Added: Method to find the closest visible AprilTag
    private void findClosestAprilTag() {
        double tagId = aprilTagLogger.getAprilTagID();
        if (tagId != -1) {
            targetTagId = (int)tagId;
        }
    }
    
    @Override
    public void execute() {
        // If we're set to find closest tag, check again in case a new tag becomes visible
        if (findClosestTag) {
            findClosestAprilTag();
        }
        
        double tagId = aprilTagLogger.getAprilTagID();
        
        // Only proceed if we detect a tag (and it matches our target if specified)
        if (tagId == -1 || (targetTagId != -1 && tagId != targetTagId)) {
            swerveSubsystem.drive(new ChassisSpeeds(0, 0, 0));
            return;
        }
        
        // Get horizontal offset
        double x = aprilTagLogger.getAprilTagX();
        
        // Calculate rotation speed (negative because positive tx means tag is to the right)
        double rotationSpeed = -rotationPID.calculate(x, 0);

        // Apply minimum rotation speed if not aligned
        if (Math.abs(x) > alignmentTolerance && Math.abs(rotationSpeed) < MIN_ROTATION_SPEED) {
            rotationSpeed = rotationSpeed > 0 ? MIN_ROTATION_SPEED : -MIN_ROTATION_SPEED;
        }
        
        // Scale up rotation for larger offsets to align faster
        if (Math.abs(x) > 5.0) {
            rotationSpeed *= 1.5;
        }
        
        // Only strafe if we're not well-aligned
        double strafeSpeed = 0.0;
        if (Math.abs(x) > alignmentTolerance) {
            strafeSpeed = x > 0 ? -0.3 : 0.3; // Strafe opposite to the tag's x position
        }
        
        double forwardSpeed = 0.3; // Constant forward speed to approach the tag
        
        // If distance control is enabled, adjust forward speed based on area
        if (controlDistance) {
            double area = aprilTagLogger.getAprilTagArea();
            System.out.println("area: " + area + "t arget area: " + targetArea);
            // If we're getting close to the target area, slow down
            if (area > targetArea * 0.7) {
                System.out.println("targetareaIF" + targetArea * 0.7);
                forwardSpeed = 0.2;
            }
            
            // If we're very close to the target, slow down more
            if (area > targetArea * 0.9) {
                System.out.println("targetareaIF2" + targetArea * 0.9);
                forwardSpeed = 0.1;
            }
            
            // If we've reached or exceeded the target area, stop moving forward
            if (area >= targetArea) {
                System.out.println("targetareaIF3" + targetArea);
                forwardSpeed = 0.0;
            }
        }
        
        System.out.println("forwardSpeed: " + forwardSpeed + " ,strafeSpeed: " + strafeSpeed + " ,rotationSpeed: " + rotationSpeed + " apriltagarea: " + aprilTagLogger.getAprilTagArea());
        
        // Create chassis speeds
        ChassisSpeeds speeds = new ChassisSpeeds(-forwardSpeed, -strafeSpeed, rotationSpeed);
        
        // Drive the robot
        swerveSubsystem.drive(speeds);
    }
    
    @Override
    public boolean isFinished() {
        // Command finishes when we're aligned within tolerance and at correct distance if enabled
        double tagId = aprilTagLogger.getAprilTagID();
        if (tagId == -1 || (targetTagId != -1 && tagId != targetTagId)) {
            return false;
        }
        
        boolean rotationAligned = Math.abs(aprilTagLogger.getAprilTagX()) < alignmentTolerance;
        
        boolean distanceAligned = false;
        if (controlDistance) {
            double area = aprilTagLogger.getAprilTagArea();
            distanceAligned = Math.abs(area - targetArea) < 0.5; // 0.5 is the tolerance for area
        } else {
            distanceAligned = true;
        }
        
        return rotationAligned && distanceAligned;
    }
    
    @Override
    public void end(boolean interrupted) {
        swerveSubsystem.drive(new ChassisSpeeds(0, 0, 0)); // Stop the robot
    }
}