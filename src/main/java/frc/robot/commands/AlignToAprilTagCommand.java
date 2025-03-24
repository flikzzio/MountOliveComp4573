package frc.robot.commands;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.AprilTagLogger;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;

public class AlignToAprilTagCommand extends Command {
    private final SwerveSubsystem swerveSubsystem;
    private final AprilTagLogger aprilTagLogger;
    
    // PID controllers with significantly increased gains
    private final PIDController rotationPID;
    private final PIDController strafePID;
    private final PIDController distancePID;
    
    // Strict alignment params - RELAXED for testing
    private final double ROTATION_TOLERANCE = 1.5; // Increased from 0.8
    private final double STRICT_MODE_DISTANCE = 2.0; // Distance threshold for strict alignment
    private final double MIN_ROTATION_SPEED = 0.4; // Significantly increased for stiction
    private final double MIN_STRAFE_SPEED = 0.3; // Increased for stiction
    
    private int targetTagId;
    private final boolean controlDistance;
    private final double targetArea = 25; // REDUCED from 45 to stop closer to the tag
    private final boolean findClosestTag;
    
    // Timeout parameters
    private final double maxAlignmentTime = 10.0;
    private final Timer alignmentTimer = new Timer();
    private boolean hasAligned = false;
    
    // Alignment state tracking
    private int alignedCounter = 0;
    private final int REQUIRED_ALIGNED_CYCLES = 3; // Reduced from 5 for faster progression
    private boolean haveSeenTag = false;
    
    // Only using COARSE_ROTATE state as requested
    private Timer stateTimer = new Timer();
    private double lastValidYaw = 0;
    private double lastValidX = 0; // Track last X position
    
    // Additional state variables for rightward movement
    private boolean targetAreaReached = false;
    private boolean rightwardMoveCompleted = false;
    private Timer rightwardMoveTimer = new Timer();
    private final double RIGHTWARD_MOVE_TIME = 1.5; // Time to move right (adjust as needed)
    private final double RIGHTWARD_MOVE_SPEED = 0.3; // Speed for rightward movement
    private final double RIGHT_MOVE_TARGET_AREA = 23.0; // Target area threshold for starting rightward movement
    
    public AlignToAprilTagCommand(SwerveSubsystem swerveSubsystem, AprilTagLogger aprilTagLogger) {
        this(swerveSubsystem, aprilTagLogger, -1, true);
    } 
    
    public AlignToAprilTagCommand(SwerveSubsystem swerveSubsystem, AprilTagLogger aprilTagLogger, 
                                  int targetTagId, boolean controlDistance) {
        this.swerveSubsystem = swerveSubsystem;
        this.aprilTagLogger = aprilTagLogger;
        this.targetTagId = targetTagId;
        this.controlDistance = controlDistance;
        this.findClosestTag = (targetTagId == -1);
        
        // Significantly stronger PID values with derivative term to dampen oscillations
        rotationPID = new PIDController(0.05, 0.0005, 0.01);
        rotationPID.setTolerance(ROTATION_TOLERANCE);
        
        strafePID = new PIDController(0.04, 0.0005, 0.01);
        strafePID.setTolerance(0.8);
        
        distancePID = new PIDController(0.03, 0.0, 0.003);
        distancePID.setSetpoint(targetArea);
        distancePID.setTolerance(3.0);
        
        addRequirements(swerveSubsystem);
    }
    
    @Override
    public void initialize() {
        // Reset all controllers and timers
        rotationPID.reset();
        strafePID.reset();
        distancePID.reset();
        
        alignmentTimer.reset();
        alignmentTimer.start();
        
        stateTimer.reset();
        stateTimer.start();
        
        // Reset state tracking
        hasAligned = false;
        alignedCounter = 0;
        haveSeenTag = false;
        lastValidYaw = 0;
        lastValidX = 0;
        
        // Reset rightward movement state
        targetAreaReached = false;
        rightwardMoveCompleted = false;
        rightwardMoveTimer.reset();
        
        if (findClosestTag) {
            findClosestAprilTag();
        }
        
        // Initialize SmartDashboard
        SmartDashboard.putString("Alignment State", "COARSE_ROTATE");
        System.out.println("INITIALIZED AlignToAprilTagCommand");
    }
    
    private void findClosestAprilTag() {
        double tagId = aprilTagLogger.getAprilTagID();
        if (tagId != -1) {
            targetTagId = (int)tagId;
            System.out.println("Found closest tag: " + targetTagId);
        }
    }
    
    @Override
    public void execute() {
        // Find closest tag if needed
        if (findClosestTag && targetTagId == -1) {
            findClosestAprilTag();
        }
        
        // Get tag data
        double tagId = aprilTagLogger.getAprilTagID();
        double area = aprilTagLogger.getAprilTagArea();
        
        // Get the yaw from targetpose_cameraspace
        double yaw = aprilTagLogger.getTargetYaw();
        double x = aprilTagLogger.getAprilTagX(); // X for strafe alignment
        
        // Log the full targetpose data for debugging
        double[] targetPose = aprilTagLogger.getTargetPoseCameraSpace();
        if (targetPose != null && targetPose.length >= 6) {
            System.out.println("TargetPose: [" + 
                              "X=" + targetPose[0] + ", " +
                              "Y=" + targetPose[1] + ", " +
                              "Z=" + targetPose[2] + ", " +
                              "Roll=" + targetPose[3] + ", " +
                              "Pitch=" + targetPose[4] + ", " +
                              "Yaw=" + targetPose[5] + "]");
        }
        
        // Default speeds (stopped)
        double rotationSpeed = 0;
        double strafeSpeed = 0;
        double forwardSpeed = 0;
        
        // Check if area threshold for rightward movement has been reached
        if (area >= RIGHT_MOVE_TARGET_AREA && !targetAreaReached) {
            targetAreaReached = true;
            rightwardMoveTimer.reset();
            rightwardMoveTimer.start();
            System.out.println("TARGET AREA " + RIGHT_MOVE_TARGET_AREA + " REACHED: Starting rightward movement");
        }
        
        // Execute the rightward movement if area threshold has been reached
        if (targetAreaReached && !rightwardMoveCompleted) {
            // Stop any other movement and focus on moving right
            rotationSpeed = 0;
            forwardSpeed = 0;
            strafeSpeed = RIGHTWARD_MOVE_SPEED; // Positive value moves right
            
            // Track movement completion
            if (rightwardMoveTimer.hasElapsed(RIGHTWARD_MOVE_TIME)) {
                rightwardMoveCompleted = true;
                System.out.println("RIGHTWARD MOVEMENT COMPLETED");
            }
            
            // Update dashboard
            SmartDashboard.putString("Alignment State", "MOVING_RIGHT");
            
            // Send movement to the robot
            ChassisSpeeds speeds = new ChassisSpeeds(-forwardSpeed, strafeSpeed, rotationSpeed);
            swerveSubsystem.drive(speeds);
            return; // Skip regular alignment while doing rightward movement
        }
        
        // Handle tag detection for normal alignment
        boolean tagVisible = (tagId != -1) && (targetTagId == -1 || tagId == targetTagId);
        
        if (tagVisible) {
            // Record that we've seen a tag at some point
            haveSeenTag = true;
            lastValidYaw = yaw;
            lastValidX = x;
            
            // Calculate rotation with constant aggression, regardless of side
            double rotationAggression = 1.0; // Constant value for all sides
            rotationSpeed = calculateRotationSpeed(yaw, rotationAggression);
            
            // Significantly increased strafe to help with alignment
            strafeSpeed = calculateStrafeSpeed(x, 1.0);
            
            // Significantly increased forward motion to power through alignment from distance
            forwardSpeed = 0.5;
            
            // Debug logs
            System.out.println("COARSE_ROTATE: Yaw=" + yaw + 
                              ", X=" + x +
                              ", rotation=" + rotationSpeed + 
                              ", strafe=" + strafeSpeed +
                              ", forward=" + forwardSpeed);
            
            // Check if approaching target area
            double distancePercent = area / targetArea;
            if (distancePercent >= 1.0) {
                System.out.println("TARGET REACHED! Area: " + area + " Target: " + targetArea);
                
                // Stop the robot when target reached
                rotationSpeed = 0;
                strafeSpeed = 0;
                forwardSpeed = 0;
                hasAligned = true;
            }
        } else {
            // Handle case where tag is not visible
            if (haveSeenTag) {
                // We've seen a tag before but lost it - use last known position
                rotationSpeed = (lastValidYaw > 0) ? -0.2 : 0.2;
                
                // Add forward momentum to help recover tag visibility
                forwardSpeed = 0.2;
                
                System.out.println("Tag lost, using rotation to find it");
            } else {
                // Never seen a tag - rotate to search
                rotationSpeed = 0.2;
            }
        }
        
        // Send final speeds to robot
        ChassisSpeeds speeds = new ChassisSpeeds(-forwardSpeed, strafeSpeed, rotationSpeed);
        swerveSubsystem.drive(speeds);
        
        // Update SmartDashboard
        SmartDashboard.putString("Alignment State", "COARSE_ROTATE");
        SmartDashboard.putNumber("Tag X Offset", x);
        SmartDashboard.putNumber("Tag Yaw", yaw);
        SmartDashboard.putNumber("Tag Area", area);
        SmartDashboard.putNumber("Rot Speed", rotationSpeed);
        SmartDashboard.putNumber("Strafe Speed", strafeSpeed);
        SmartDashboard.putNumber("Forward Speed", forwardSpeed);
        
        // Debug output
        System.out.println("State: COARSE_ROTATE" + 
                         ", Tag Yaw: " + yaw + 
                         ", Tag X: " + x +
                         ", Rot: " + rotationSpeed + 
                         ", Strafe: " + strafeSpeed + 
                         ", Forward: " + forwardSpeed);
    }
    
    /**
     * Calculate rotation speed with constant scaling and minimum speed
     */
    private double calculateRotationSpeed(double yaw, double aggressionFactor) {
        // Get base value from PID controller
        double baseSpeed = -rotationPID.calculate(yaw, 0);
        
        // Apply aggression factor (consistent value for both sides)
        baseSpeed *= aggressionFactor;
        
        // Apply minimum speed when not well aligned
        if (Math.abs(yaw) > ROTATION_TOLERANCE) {
            // Use consistent minimum rotation speed
            double adjustedMinSpeed = MIN_ROTATION_SPEED * 0.8;
            
            // Ensure minimum power level to overcome stiction
            if (Math.abs(baseSpeed) < adjustedMinSpeed) {
                baseSpeed = Math.signum(baseSpeed) * adjustedMinSpeed;
            }
            
            // Increase rotation response when significantly off-center
            if (Math.abs(yaw) > 10.0) {
                baseSpeed *= 1.2;
            } else if (Math.abs(yaw) > 5.0) {
                baseSpeed *= 0.9;
            }
        } else {
            // For small offsets, use proportionally smaller rotation to prevent oscillation
            double scaleFactor = Math.abs(yaw) / ROTATION_TOLERANCE;
            double minPower = MIN_ROTATION_SPEED * 0.4 * scaleFactor;
            
            if (Math.abs(baseSpeed) < minPower) {
                baseSpeed = Math.signum(baseSpeed) * minPower;
            }
        }
        
        // For very small offsets (< 0.5 degrees), use very gentle correction
        if (Math.abs(yaw) < 0.5) {
            baseSpeed *= 0.3;
            
            // Use extremely small minimum for tiny errors to prevent "hunting"
            if (Math.abs(baseSpeed) < 0.05) {
                baseSpeed = 0; // Zero out tiny corrections to prevent hunting
            }
        }
        
        // Cap max rotation speed - consistent value for all sides
        double maxRotation = 0.5;
        
        return Math.max(-maxRotation, Math.min(maxRotation, baseSpeed));
    }
    
    /**
     * Calculate strafe speed with proper scaling and minimum speed
     */
    private double calculateStrafeSpeed(double xOffset, double aggressionFactor) {
        // Get target pose data to determine lateral position more robustly
        double[] targetPose = aprilTagLogger.getTargetPoseCameraSpace();
        double lateralPosition = 0;
        
        // Use the targetpose x value (index 0) if available for better strafe direction
        if (targetPose != null && targetPose.length >= 6) {
            lateralPosition = targetPose[0]; // X position in camera space
        } else {
            lateralPosition = xOffset; // Fall back to tx if targetpose not available
        }
        
        double baseSpeed;
        
        // Special case for angles around ±45 degrees where standard tx value might be unreliable
        if (Math.abs(xOffset) > 40 && Math.abs(xOffset) < 50) {
            // Force minimum strafe based on the sign of the lateral position
            baseSpeed = Math.signum(lateralPosition) * -0.35;
            System.out.println("SPECIAL CASE: Forcing strafe direction at difficult angle");
        } else {
            // Only limit strafe for extreme angles
            if (Math.abs(xOffset) > 30) {
                // Instead of returning 0, use a small value based on direction
                return Math.signum(xOffset) * -0.15;
            }
            
            // Get base strafe from PID
            baseSpeed = -strafePID.calculate(xOffset, 0);
            baseSpeed *= aggressionFactor;
            
            // Apply minimum strafe threshold for moderate offsets
            if (Math.abs(xOffset) > 2.0 && Math.abs(baseSpeed) < MIN_STRAFE_SPEED) {
                baseSpeed = Math.signum(baseSpeed) * MIN_STRAFE_SPEED * 1.2;
            }
            
            // For small offsets, use proportionally smaller strafe to prevent oscillation
            if (Math.abs(xOffset) <= 2.0) {
                double scaleFactor = Math.abs(xOffset) / 2.0; // 0-1 scaling based on offset
                
                // Apply smoothly scaled minimum power
                double minPower = MIN_STRAFE_SPEED * scaleFactor;
                
                if (Math.abs(baseSpeed) < minPower) {
                    baseSpeed = Math.signum(baseSpeed) * minPower;
                }
                
                // Further reduction for very small errors to prevent waddling
                if (Math.abs(xOffset) < 0.5) {
                    baseSpeed *= 0.5;
                    
                    // For extremely small errors, zero out to prevent hunting
                    if (Math.abs(baseSpeed) < 0.05) {
                        baseSpeed = 0;
                    }
                }
            }
        }
        
        // Cap strafe speed
        double maxStrafe = 0.6;
        return Math.max(-maxStrafe, Math.min(maxStrafe, baseSpeed));
    }
    
    /**
     * Calculate forward speed based on distance and alignment
     */
    private double calculateForwardSpeed(double area, double yaw) {
        if (!controlDistance) {
            // Even if not controlling distance, still move forward at a faster pace
            return 0.6;
        }
        
        // Calculate base speed based on distance
        double distancePercent = area / targetArea;
        double baseSpeed;
        
        // Add complete stop when target area is reached or exceeded
        if (distancePercent >= 1.0) {
            System.out.println("TARGET AREA REACHED - STOPPING: " + area + " >= " + targetArea);
            return 0.0; // Stop when target area reached
        }
        
        if (distancePercent < 0.3) {
            baseSpeed = 0.9; // Far away - faster approach
        } else if (distancePercent < 0.7) {
            baseSpeed = 0.75; // Medium distance
        } else if (distancePercent < 0.9) {
            baseSpeed = 0.6; // Getting close
        } else {
            baseSpeed = 0.4; // Very close or at target
        }
        
        // Scale based on alignment quality
        double alignmentFactor;
        if (Math.abs(yaw) < ROTATION_TOLERANCE) {
            alignmentFactor = 1.0; // Full speed when well aligned
        } else if (Math.abs(yaw) < 2.0) {
            alignmentFactor = 0.95; // 95% when mostly aligned
        } else if (Math.abs(yaw) < 4.0) {
            alignmentFactor = 0.85; // 85% when poorly aligned
        } else if (Math.abs(yaw) < 8.0) {
            alignmentFactor = 0.7; // 70% when very poorly aligned
        } else {
            alignmentFactor = 0.5; // Minimum forward factor
        }
        
        double result = baseSpeed * alignmentFactor;
        
        // Minimum forward speed to ensure movement
        if (result < 0.5 && distancePercent < 0.95) {
            result = 0.5;
        }
        
        // Slow down when very close to target
        if (distancePercent > 0.95) {
            result = Math.min(result, 0.25);
        }
        
        return result;
    }
    
    @Override
    public boolean isFinished() {
        // Only finish on timeout or when tag is completely lost for an extended period
        
        // Also finish when rightward movement is complete
        if (targetAreaReached && rightwardMoveCompleted) {
            System.out.println("Command finishing after completing rightward movement");
            return true;
        }
        
        // Timeout condition
        if (alignmentTimer.hasElapsed(maxAlignmentTime)) {
            System.out.println("Alignment timed out");
            return true;
        }
        
        // Extended tag loss condition
        if (!haveSeenTag) {
            // Give time to search for a tag initially
            if (alignmentTimer.hasElapsed(3.0)) {
                System.out.println("No tag found, finishing command");
                return true;
            }
        } else if (aprilTagLogger.getAprilTagID() == -1) {
            // Once seen but now lost for extended period
            if (stateTimer.hasElapsed(3.0)) {
                System.out.println("Tag lost for too long, finishing command");
                return true;
            }
        }
        
        // Otherwise, don't finish (will be interrupted when button released)
        return false;
    }
    
    @Override
    public void end(boolean interrupted) {
        alignmentTimer.stop();
        stateTimer.stop();
        rightwardMoveTimer.stop();
        swerveSubsystem.drive(new ChassisSpeeds(0, 0, 0)); // Stop the robot
        System.out.println("Alignment command ended, interrupted: " + interrupted);
    }
}