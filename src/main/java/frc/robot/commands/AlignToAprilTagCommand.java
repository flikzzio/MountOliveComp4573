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
    
    // Add a completely separate state machine with clear stages
    private enum AlignmentState {
        SEARCHING,      // Initial state, looking for tag
        COARSE_ROTATE,  // First get roughly facing the tag (within ~5 degrees)
        FINE_ALIGN,     // Get precisely aligned rotationally and laterally
        APPROACH,       // Move forward while maintaining alignment
        FINAL_STRAFE    // Final strafe to the right after alignment complete
    }
    
    private AlignmentState currentState = AlignmentState.SEARCHING;
    private Timer stateTimer = new Timer();
    private double lastValidX = 0;
    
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
        lastValidX = 0;
        
        // Force start directly in FINE_ALIGN state to bypass early stages
        currentState = AlignmentState.FINE_ALIGN;
        
        if (findClosestTag) {
            findClosestAprilTag();
        }
        
        // Initialize SmartDashboard
        SmartDashboard.putString("Alignment State", currentState.toString());
        System.out.println("INITIALIZED AlignToAprilTagCommand - Starting in FINE_ALIGN state");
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
        double x = aprilTagLogger.getAprilTagX();
        double area = aprilTagLogger.getAprilTagArea();
        
        // Default speeds (stopped)
        double rotationSpeed = 0;
        double strafeSpeed = 0;
        double forwardSpeed = 0;
        
        // Handle tag detection
        boolean tagVisible = (tagId != -1) && (targetTagId == -1 || tagId == targetTagId);
        
        if (tagVisible) {
            // Record that we've seen a tag at some point
            haveSeenTag = true;
            lastValidX = x;
            
            // State machine logic
            switch (currentState) {
                case SEARCHING:
                    // When we find a tag, move to coarse rotation state
                    currentState = AlignmentState.COARSE_ROTATE;
                    stateTimer.reset();
                    System.out.println("Tag found, moving to COARSE_ROTATE");
                    break;
                    
                case COARSE_ROTATE:
                    // Aggressive rotation to get roughly aligned
                    rotationSpeed = calculateRotationSpeed(x, 2.0);  // Much higher aggression factor
                    
                    // Very minimal strafe to help with alignment 
                    strafeSpeed = calculateStrafeSpeed(x, 0.5); 
                    
                    // Add minimal forward motion even during initial rotation to help overcome stiction
                    forwardSpeed = 0.15;
                    
                    // Debug logs
                    System.out.println("COARSE_ROTATE: X offset = " + x + 
                                      ", rotation = " + rotationSpeed + 
                                      ", abs(x) = " + Math.abs(x) + 
                                      ", threshold = " + 3.0);
                    
                    // State transition logic - require good alignment for a bit of time
                    if (Math.abs(x) < 3.0) {
                        System.out.println("Alignment good, counter = " + stateTimer.get());
                        if (stateTimer.hasElapsed(0.2)) { // Reduced from 0.3
                            currentState = AlignmentState.FINE_ALIGN;
                            stateTimer.reset();
                            System.out.println("Roughly aligned, moving to FINE_ALIGN");
                        }
                    } else {
                        stateTimer.reset(); // Reset timer if alignment lost
                    }
                    
                    // Add timeout to prevent getting stuck in COARSE_ROTATE state
                    if (alignmentTimer.hasElapsed(3.0)) {
                        System.out.println("COARSE_ROTATE timeout, forcing to FINE_ALIGN");
                        currentState = AlignmentState.FINE_ALIGN;
                        stateTimer.reset();
                    }
                    break;
                    
                case FINE_ALIGN:
                    // Precise rotation with higher aggression
                    rotationSpeed = calculateRotationSpeed(x, 2.0);  // Increased from 1.5
                    
                    // Strong strafe correction
                    strafeSpeed = calculateStrafeSpeed(x, 1.5);
                    
                    // Reduce forward speed with poor alignment
                    forwardSpeed = Math.abs(x) > 4.0 ? 0.15 : 0.35; // Prioritize rotation when misaligned
                    
                    // Debug output
                    System.out.println("FINE_ALIGN: X offset = " + x + 
                                      ", rotation = " + rotationSpeed + 
                                      ", strafe = " + strafeSpeed + 
                                      ", counter = " + alignedCounter +
                                      ", timer = " + stateTimer.get());
                    
                    // State transition - require very good alignment for a period
                    if (Math.abs(x) < ROTATION_TOLERANCE) {
                        alignedCounter++;
                        System.out.println("Alignment counter: " + alignedCounter + "/" + REQUIRED_ALIGNED_CYCLES);
                        if (alignedCounter >= REQUIRED_ALIGNED_CYCLES) {
                            currentState = AlignmentState.APPROACH;
                            System.out.println("Finely aligned, moving to APPROACH");
                            alignedCounter = 0;
                            stateTimer.reset(); // Reset timer for approach phase
                        }
                    } else {
                        alignedCounter = 0;
                    }
                    
                    // Alternative transition - timeout if taking too long
                    // Only transition if reasonably aligned (don't proceed with very poor alignment)
                    if (stateTimer.hasElapsed(1.2) && Math.abs(x) < 4.0) {
                        currentState = AlignmentState.APPROACH;
                        System.out.println("Alignment timeout, proceeding to APPROACH anyway");
                        stateTimer.reset(); // Reset timer for approach phase
                    }
                    break;
                    
                case APPROACH:
                    // Reduce rotation and strafe correction when close to target
                    double distancePercent = area / targetArea;
                    
                    // More aggressive reduction in correction speeds when close
                    double closeRangeFactor;
                    if (distancePercent > 0.9) {
                        closeRangeFactor = 0.3; // Very close - very gentle corrections
                    } else if (distancePercent > 0.7) {
                        closeRangeFactor = 0.5; // Moderately close - gentle corrections
                    } else {
                        closeRangeFactor = 1.0; // Far - full corrections
                    }
                    
                    // Gentler rotation when close to target to prevent oscillation
                    rotationSpeed = calculateRotationSpeed(x, 0.8 * closeRangeFactor);
                    
                    // Gentler strafe when close to target
                    strafeSpeed = calculateStrafeSpeed(x, 0.8 * closeRangeFactor);
                    
                    // Forward speed based on area/distance - always ensure some forward movement
                    forwardSpeed = calculateForwardSpeed(area, x);
                    
                    // Check if target area reached
                    if (distancePercent >= 1.0) {
                        System.out.println("TARGET REACHED! Area: " + area + " Target: " + targetArea);
                        
                        // Transition to final strafe state
                        currentState = AlignmentState.FINAL_STRAFE;
                        stateTimer.reset();
                        System.out.println("Transitioning to FINAL_STRAFE phase");
                        
                        // Set all speeds to zero to stop the robot before final strafe
                        rotationSpeed = 0;
                        strafeSpeed = 0;
                        forwardSpeed = 0;
                    }
                    
                    // Log that we're approaching
                    if (stateTimer.hasElapsed(0.5)) {
                        System.out.println("APPROACH phase - Forward speed: " + forwardSpeed + 
                                          ", Area: " + area + ", Target: " + targetArea +
                                          ", DistancePercent: " + distancePercent +
                                          ", CloseRangeFactor: " + closeRangeFactor);
                        stateTimer.reset();
                    }
                    
                    // Force minimum forward speed to ensure movement - scaled by distance
                    // Only apply if we haven't reached the target yet
                    if (forwardSpeed < 0.35 && distancePercent < 0.95) {
                        // Scale minimum forward speed based on distance
                        double minSpeed = 0.45;
                        if (distancePercent > 0.8) {
                            minSpeed = 0.35; // Lower minimum when close
                        }
                        
                        forwardSpeed = minSpeed;
                        System.out.println("Enforcing minimum forward speed: " + minSpeed);
                    }
                    
                    // When close to target, be less sensitive to alignment errors to prevent "waddling"
                    // Only revert if seriously misaligned and not too close to target
                    if (distancePercent < 0.7 && Math.abs(x) > 6.0) {
                        alignedCounter++;
                        // Require multiple bad readings to avoid oscillation
                        if (alignedCounter > 5) {
                            currentState = AlignmentState.FINE_ALIGN;
                            stateTimer.reset();
                            alignedCounter = 0;
                            System.out.println("Lost alignment, returning to FINE_ALIGN");
                        }
                    } else {
                        alignedCounter = 0;
                    }
                    break;
                    
                case FINAL_STRAFE:
                    // In this state, we strafe to the right for a fixed duration
                    
                    // Set speeds for right strafe
                    rotationSpeed = 0;  // No rotation
                    strafeSpeed = 0.4;  // Strafe right at moderate speed
                    forwardSpeed = 0;   // No forward movement
                    
                    // Log the strafe operation
                    if (stateTimer.hasElapsed(0.2)) {
                        System.out.println("FINAL_STRAFE: Time elapsed: " + stateTimer.get());
                        stateTimer.reset();
                    }
                    
                    // After 1.5 seconds (approx 6 inches at moderate speed), stop
                    if (stateTimer.hasElapsed(1.5)) {
                        rotationSpeed = 0;
                        strafeSpeed = 0;
                        forwardSpeed = 0;
                        hasAligned = true; // Mark as aligned to prevent finishing command
                        System.out.println("Completed final strafe right, stopping robot");
                    }
                    break;
            }
            
        } else {
            // Handle case where tag is not visible
            if (haveSeenTag) {
                // We've seen a tag before but lost it - use last known position
                // and focus on rotation to try to find it again
                rotationSpeed = (lastValidX > 0) ? -0.2 : 0.2;
                
                // Go to searching state if tag lost for too long
                if (stateTimer.hasElapsed(1.0)) {
                    currentState = AlignmentState.SEARCHING;
                    System.out.println("Tag lost, returning to SEARCHING");
                }
            } else {
                // Never seen a tag - rotate to search
                rotationSpeed = 0.2;
            }
        }
        
        // Update state timer for each cycle
        if (currentState != AlignmentState.SEARCHING) {
            stateTimer.reset();
        }
        
        // Send final speeds to robot
        ChassisSpeeds speeds = new ChassisSpeeds(-forwardSpeed, strafeSpeed, rotationSpeed);
        swerveSubsystem.drive(speeds);
        
        // Update SmartDashboard
        SmartDashboard.putString("Alignment State", currentState.toString());
        SmartDashboard.putNumber("Tag X Offset", x);
        SmartDashboard.putNumber("Tag Area", area);
        SmartDashboard.putNumber("Rot Speed", rotationSpeed);
        SmartDashboard.putNumber("Strafe Speed", strafeSpeed);
        SmartDashboard.putNumber("Forward Speed", forwardSpeed);
        
        // Debug output
        System.out.println("State: " + currentState + 
                         ", Tag X: " + x + 
                         ", Rot: " + rotationSpeed + 
                         ", Strafe: " + strafeSpeed + 
                         ", Forward: " + forwardSpeed);
    }
    
    /**
     * Calculate rotation speed with proper scaling and minimum speed
     */
    private double calculateRotationSpeed(double xOffset, double aggressionFactor) {
        // Get base value from PID controller
        double baseSpeed = -rotationPID.calculate(xOffset, 0);
        
        // Apply aggression factor (higher = more aggressive rotation)
        baseSpeed *= aggressionFactor;
        
        // More aggressive rotation correction for larger offsets
        if (Math.abs(xOffset) > 10.0) {
            // For very large offsets, use a much higher minimum and amplify the response
            baseSpeed *= 2.5;  // Increased from 2.0
            if (Math.abs(baseSpeed) < MIN_ROTATION_SPEED * 1.5) {
                baseSpeed = Math.signum(baseSpeed) * MIN_ROTATION_SPEED * 1.5;
            }
        } else if (Math.abs(xOffset) > 5.0) {
            // For medium offsets, use a higher minimum and amplify
            baseSpeed *= 2.0;  // Increased from 1.6
            if (Math.abs(baseSpeed) < MIN_ROTATION_SPEED * 1.2) {
                baseSpeed = Math.signum(baseSpeed) * MIN_ROTATION_SPEED * 1.2;
            }
        } else if (Math.abs(xOffset) > ROTATION_TOLERANCE) {
            // For small but above-tolerance offsets
            if (Math.abs(baseSpeed) < MIN_ROTATION_SPEED) {
                baseSpeed = Math.signum(baseSpeed) * MIN_ROTATION_SPEED;
            }
        } else {
            // For small offsets, use proportionally smaller rotation to prevent oscillation
            double scaleFactor = Math.abs(xOffset) / ROTATION_TOLERANCE;
            double minPower = MIN_ROTATION_SPEED * 0.6 * scaleFactor; // Proportional minimum
            
            if (Math.abs(baseSpeed) < minPower) {
                baseSpeed = Math.signum(baseSpeed) * minPower;
            }
        }
        
        // For very small offsets (< 0.5 degrees), use very gentle correction to prevent oscillation
        if (Math.abs(xOffset) < 0.5) {
            baseSpeed *= 0.5; // Strong reduction for very small errors
            
            // Use extremely small minimum for tiny errors to prevent "hunting"
            if (Math.abs(baseSpeed) < 0.05) {
                baseSpeed = 0; // Zero out tiny corrections to prevent hunting
            }
        }
        
        // Cap max rotation speed
        double maxRotation = 0.9; // Increased from 0.8
        return Math.max(-maxRotation, Math.min(maxRotation, baseSpeed));
    }
    
    /**
     * Calculate strafe speed with proper scaling and minimum speed
     */
    private double calculateStrafeSpeed(double xOffset, double aggressionFactor) {
        // Only apply strong strafe when somewhat aligned
        if (Math.abs(xOffset) > 20) {
            return 0; // Don't strafe when very far off angle
        }
        
        // Get base strafe from PID
        double baseSpeed = -strafePID.calculate(xOffset, 0);
        baseSpeed *= aggressionFactor;
        
        // Apply minimum strafe threshold for moderate offsets
        if (Math.abs(xOffset) > 2.0 && Math.abs(baseSpeed) < MIN_STRAFE_SPEED) {
            baseSpeed = Math.signum(baseSpeed) * MIN_STRAFE_SPEED;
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
        
        // Cap strafe speed
        double maxStrafe = 0.5;
        return Math.max(-maxStrafe, Math.min(maxStrafe, baseSpeed));
    }
    
    /**
     * Calculate forward speed based on distance and alignment
     */
    private double calculateForwardSpeed(double area, double xOffset) {
        if (!controlDistance) {
            // Even if not controlling distance, still move forward at a faster pace
            return 0.5; // Increased from 0.4
        }
        
        // Calculate base speed based on distance - ALL VALUES INCREASED
        double distancePercent = area / targetArea;
        double baseSpeed;
        
        // Add complete stop when target area is reached or exceeded
        if (distancePercent >= 1.0) {
            System.out.println("TARGET AREA REACHED - STOPPING: " + area + " >= " + targetArea);
            return 0.0; // Stop when target area reached
        }
        
        // More aggressive alignment prioritization - significantly reduce speed for poor alignment
        if (Math.abs(xOffset) > 8.0) {
            // If significantly misaligned, heavily reduce forward speed to prioritize rotation
            return 0.1; // Very slow when badly misaligned
        } else if (Math.abs(xOffset) > 4.0) {
            // Moderately misaligned, reduce forward speed
            return 0.2; // Slow down to focus on alignment
        }
        
        // Progressive slowing as we approach the target
        if (distancePercent < 0.3) {
            baseSpeed = 0.85; // Far away - faster approach (increased)
        } else if (distancePercent < 0.6) {
            baseSpeed = 0.7; // Medium distance - increased
        } else if (distancePercent < 0.8) {
            baseSpeed = 0.5; // Getting close - increased
        } else if (distancePercent < 0.9) {
            baseSpeed = 0.35; // Very close - reduced from 0.4
        } else {
            // Progressive speed reduction for final approach
            // This creates a smooth deceleration curve as we get closer to the target
            baseSpeed = 0.35 - ((distancePercent - 0.9) * 1.5); // Gradually decrease from 0.35 to 0.2
            baseSpeed = Math.max(0.2, baseSpeed); // Don't go below 0.2
        }
        
        // Scale based on alignment quality - More aggressive scaling to prioritize alignment
        double alignmentFactor;
        if (Math.abs(xOffset) < ROTATION_TOLERANCE) {
            alignmentFactor = 1.0; // Full speed when well aligned
        } else if (Math.abs(xOffset) < 2.0) {
            alignmentFactor = 0.8; // 80% when mostly aligned (decreased from 0.9)
        } else if (Math.abs(xOffset) < 4.0) {
            alignmentFactor = 0.6; // 60% when poorly aligned (decreased from 0.8)
        } else {
            alignmentFactor = 0.4; // 40% when very poorly aligned
        }
        
        // Ensure a minimum forward speed in APPROACH state to prevent getting stuck
        double result = baseSpeed * alignmentFactor;
        
        // Minimum forward speed when in approach phase to ensure movement
        // Scale the minimum speed based on distance - lower minimum when close
        if (currentState == AlignmentState.APPROACH && distancePercent < 0.95) {
            double minSpeed = 0.45;
            
            // Reduce the minimum speed as we get closer to target
            if (distancePercent > 0.8) {
                minSpeed = 0.35; // Lower minimum when close
            }
            
            // Only apply minimum speed when reasonably aligned
            if (Math.abs(xOffset) < 5.0 && result < minSpeed) {
                result = minSpeed;
                System.out.println("Enforcing minimum forward speed: " + minSpeed);
            }
        }
        
        // Slow down when very close to target
        if (distancePercent > 0.95) {
            result = Math.min(result, 0.2); // Cap speed when very close to target
        }
        
        return result;
    }
    
    @Override
    public boolean isFinished() {
        // Only finish on timeout or when tag is completely lost for an extended period
        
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
        swerveSubsystem.drive(new ChassisSpeeds(0, 0, 0)); // Stop the robot
        System.out.println("Alignment command ended, interrupted: " + interrupted);
    }
}