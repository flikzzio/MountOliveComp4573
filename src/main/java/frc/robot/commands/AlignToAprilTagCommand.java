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
    
    // Alignment parameters with increased speeds and aggressiveness
    private final double ROTATION_TOLERANCE = 2.0; // Degrees
    private final double STRICT_MODE_DISTANCE = 2.0; // Distance threshold for strict alignment
    private final double MIN_ROTATION_SPEED = 0.4; // Increased minimum rotation speed
    private final double MIN_STRAFE_SPEED = 0.3; // Increased minimum strafe speed
    
    private int targetTagId;
    private final boolean controlDistance;
    private final double targetArea = 25; // Target area for distance control
    private final boolean findClosestTag;
    
    // Timeout parameters
    private final double maxAlignmentTime = 10.0;
    private final Timer alignmentTimer = new Timer();
    private boolean hasAligned = false;
    
    // Alignment state tracking
    private int alignedCounter = 0;
    private final int REQUIRED_ALIGNED_CYCLES = 3;
    private boolean haveSeenTag = false;
    
    // Use a skew PID controller to square up with the tag
    private final PIDController skewPID;
    private final double SKEW_TOLERANCE = 2.0; // Tighter tolerance for better perpendicular alignment
    private double lastValidSkew = 0;
    
    // Speed ramping to prevent sudden movements
    private double lastRotationSpeed = 0;
    private double lastStrafeSpeed = 0;
    private final double MAX_SPEED_CHANGE = 0.15; // Increased max change for faster response
    
    // New alignment state machine that includes squaring up with the tag
    private enum AlignmentState {
        SEARCHING,      // Initial state, looking for tag
        COARSE_ROTATE,  // First get roughly facing the tag (within ~5 degrees)
        SQUARE_UP,      // New state: Rotate to be perpendicular to the tag (skew near 0)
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
        
        // More responsive PID controllers for better alignment
        rotationPID = new PIDController(0.05, 0.0, 0.008);  // Increased P gain
        rotationPID.setTolerance(ROTATION_TOLERANCE);
        
        strafePID = new PIDController(0.04, 0.0, 0.01);  // Increased P gain
        strafePID.setTolerance(0.8);
        
        distancePID = new PIDController(0.04, 0.0, 0.008);  // Increased P gain
        distancePID.setSetpoint(targetArea);
        distancePID.setTolerance(3.0);
        
        // Aggressive skew PID controller for squaring up with the tag
        skewPID = new PIDController(0.05, 0.0, 0.01);  // Significantly increased P gain
        skewPID.setTolerance(SKEW_TOLERANCE);
        skewPID.setSetpoint(0.0); // We want skew to be 0 (perpendicular to tag)
        
        addRequirements(swerveSubsystem);
    }
    
    public void initialize() {
        // Reset all controllers and timers
        rotationPID.reset();
        strafePID.reset();
        distancePID.reset();
        skewPID.reset();
        
        alignmentTimer.reset();
        alignmentTimer.start();
        
        stateTimer.reset();
        stateTimer.start();
        
        // Reset state tracking
        hasAligned = false;
        alignedCounter = 0;
        haveSeenTag = false;
        lastValidX = 0;
        lastValidSkew = 0;
        lastRotationSpeed = 0;
        lastStrafeSpeed = 0;
        
        // Start in SEARCHING state
        currentState = AlignmentState.SEARCHING;
        
        if (findClosestTag) {
            findClosestAprilTag();
        }
        
        // Initialize SmartDashboard
        SmartDashboard.putString("Alignment State", currentState.toString());
        System.out.println("INITIALIZED AlignToAprilTagCommand - Starting in SEARCHING state");
    }
    
    private void findClosestAprilTag() {
        double tagId = aprilTagLogger.getAprilTagID();
        if (tagId != -1) {
            targetTagId = (int)tagId;
            System.out.println("Found closest tag: " + targetTagId);
        }
    }
    
    public void execute() {
        // Find closest tag if needed
        if (findClosestTag && targetTagId == -1) {
            findClosestAprilTag();
        }
        
        // Get tag data
        double tagId = aprilTagLogger.getAprilTagID();
        double x = aprilTagLogger.getAprilTagX();
        double area = aprilTagLogger.getAprilTagArea();
        double skew = aprilTagLogger.getAprilTagSkew();
        
        // Default speeds (stopped)
        double rotationSpeed = 0;
        double strafeSpeed = 0;
        double forwardSpeed = 0;
        
        // Log tag area to SmartDashboard for debugging
        SmartDashboard.putNumber("Align/Tag Area", area);
        SmartDashboard.putNumber("Align/Tag X", x);
        SmartDashboard.putNumber("Align/Tag Skew", skew);
        
        // Handle tag detection
        boolean tagVisible = (tagId != -1) && (targetTagId == -1 || tagId == targetTagId);
        
        if (tagVisible) {
            // Record that we've seen a tag
            haveSeenTag = true;
            lastValidX = x;
            lastValidSkew = skew;
            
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
                    rotationSpeed = calculateRotationSpeed(x, 2.0);  // More aggressive rotation
                    
                    // Minimal strafe to help with alignment 
                    strafeSpeed = calculateStrafeSpeed(x, 0.5); // Moderate strafe
                    
                    // Minimal forward motion
                    forwardSpeed = 0.2; // Increased forward speed
                    
                    System.out.println("COARSE_ROTATE: X offset = " + x + 
                                      ", rotation = " + rotationSpeed + 
                                      ", abs(x) = " + Math.abs(x));
                    
                    // State transition - require the tag to be roughly centered
                    if (Math.abs(x) < 3.0) {
                        if (stateTimer.hasElapsed(0.2)) {
                            // Move to square up state once roughly centered
                            currentState = AlignmentState.SQUARE_UP;
                            stateTimer.reset();
                            System.out.println("Roughly aligned, moving to SQUARE_UP");
                        }
                    } else {
                        stateTimer.reset();
                    }
                    
                    // Timeout to prevent getting stuck
                    if (alignmentTimer.hasElapsed(3.0)) {
                        System.out.println("COARSE_ROTATE timeout, forcing to SQUARE_UP");
                        currentState = AlignmentState.SQUARE_UP;
                        stateTimer.reset();
                    }
                    break;
                    
                case SQUARE_UP:
                    // In this state, we focus on getting the skew near zero (perpendicular to tag)
                    // Calculate rotation to square up with the tag (make skew = 0)
                    rotationSpeed = calculateSkewCorrectionSpeed(skew, 2.5); // Much more aggressive skew correction
                    
                    // Maintain centering with minimal strafe
                    strafeSpeed = calculateStrafeSpeed(x, 0.5); // Increased strafe
                    
                    // Allow minimal forward motion during square up
                    forwardSpeed = 0.15; // Increased forward speed
                    
                    System.out.println("SQUARE_UP: Skew = " + skew + 
                                     ", rotation = " + rotationSpeed + 
                                     ", X offset = " + x);
                    
                    // State transition - require the skew to be near zero
                    if (Math.abs(skew) < SKEW_TOLERANCE) {
                        alignedCounter++;
                        if (alignedCounter >= REQUIRED_ALIGNED_CYCLES) {
                            currentState = AlignmentState.FINE_ALIGN;
                            System.out.println("Squared up with tag, moving to FINE_ALIGN");
                            alignedCounter = 0;
                            stateTimer.reset();
                        }
                    } else {
                        alignedCounter = 0;
                    }
                    
                    // Timeout to prevent getting stuck
                    if (stateTimer.hasElapsed(2.0)) {
                        System.out.println("SQUARE_UP timeout, forcing to FINE_ALIGN");
                        currentState = AlignmentState.FINE_ALIGN;
                        stateTimer.reset();
                    }
                    break;
                    
                case FINE_ALIGN:
                    // Precise rotation with increased aggression
                    rotationSpeed = calculateRotationSpeed(x, 1.5); // Increased aggression
                    
                    // More aggressive strafe correction
                    strafeSpeed = calculateStrafeSpeed(x, 1.5); // Increased strafe factor
                    
                    // Maintain proper skew to stay perpendicular to tag
                    // Blend with normal rotation with emphasis on skew correction
                    double skewCorrection = calculateSkewCorrectionSpeed(skew, 1.8); // Significantly increased aggression
                    
                    // Give much higher weight to skew correction to ensure perpendicular alignment
                    rotationSpeed = rotationSpeed * 0.3 + skewCorrection * 0.7; // Heavy weight on skew correction
                    
                    // Higher forward motion during fine alignment
                    forwardSpeed = 0.35; // Increased forward speed
                    
                    System.out.println("FINE_ALIGN: X offset = " + x + 
                                      ", Skew = " + skew +
                                      ", rotation = " + rotationSpeed + 
                                      ", counter = " + alignedCounter);
                    
                    // Force state transition if the robot hasn't achieved target skew
                    // even if the X positioning is good
                    if (Math.abs(skew) > SKEW_TOLERANCE * 1.5) {
                        alignedCounter = 0;
                        // If badly skewed for too long, force a return to SQUARE_UP
                        if (stateTimer.hasElapsed(1.0)) {
                            currentState = AlignmentState.SQUARE_UP;
                            System.out.println("Bad skew detected, returning to SQUARE_UP");
                            stateTimer.reset();
                        }
                    }
                    
                    // State transition - require very good alignment
                    if (Math.abs(x) < ROTATION_TOLERANCE && Math.abs(skew) < SKEW_TOLERANCE * 1.2) {
                        alignedCounter++;
                        System.out.println("Alignment counter: " + alignedCounter + "/" + REQUIRED_ALIGNED_CYCLES);
                        if (alignedCounter >= REQUIRED_ALIGNED_CYCLES) {
                            currentState = AlignmentState.APPROACH;
                            System.out.println("Finely aligned, moving to APPROACH");
                            alignedCounter = 0;
                            stateTimer.reset();
                        }
                    } else {
                        alignedCounter = 0;
                    }
                    
                    // Alternative transition - timeout if taking too long
                    if (stateTimer.hasElapsed(1.2)) {
                        currentState = AlignmentState.APPROACH;
                        System.out.println("Fine alignment timeout, proceeding to APPROACH anyway");
                        stateTimer.reset();
                    }
                    break;
                    
                case APPROACH:
                    // Calculate how close we are to target distance
                    double distancePercent = area / targetArea;
                    
                    // STRICT APPROACH: When area >= 20, drastically reduce all rotation
                    if (area >= 20) {
                        // Almost completely eliminate rotation corrections
                        rotationSpeed = 0.0;
                        
                        // Only apply minimal rotation if severely misaligned
                        if (Math.abs(x) > 5.0) {
                            rotationSpeed = Math.signum(x) * -0.1; // Very minimal fixed correction
                            System.out.println("APPROACH: Minimal rotation correction for severe misalignment");
                        }
                        
                        // Minimal strafe to maintain centering
                        strafeSpeed = calculateStrafeSpeed(x, 0.3);
                        
                        // Cap maximum strafe to prevent losing sight of tag
                        if (Math.abs(strafeSpeed) > 0.15) {
                            strafeSpeed = Math.signum(strafeSpeed) * 0.15;
                        }
                        
                        System.out.println("APPROACH: STRICT MODE - Rotation disabled, area = " + area);
                    } else {
                        // Regular approach behavior when not close
                        // Use lower aggression factors
                        rotationSpeed = calculateRotationSpeed(x, 0.7); 
                        strafeSpeed = calculateStrafeSpeed(x, 0.8);
                        
                        // Apply blended skew correction only when not close
                        double approachSkewCorrection = calculateSkewCorrectionSpeed(skew, 0.7);
                        
                        // Lower weight on skew correction to reduce rightward drift tendency
                        double skewWeight = Math.min(0.4, distancePercent * 0.5);
                        rotationSpeed = rotationSpeed * (1.0 - skewWeight) + approachSkewCorrection * skewWeight;
                    }
                    
                    // Forward speed based on distance
                    forwardSpeed = calculateForwardSpeed(area, x);
                    
                    // Check if we've moved past the desired pose - if so, strafe back 
                    // This helps correct any overshoot in the approach
                    if (Math.abs(skew) > 30 && stateTimer.hasElapsed(0.5)) {
                        System.out.println("CORRECTING OVERSHOOT - Large skew detected: " + skew);
                        // We've likely moved past or to the side of the tag
                        currentState = AlignmentState.SQUARE_UP;
                        stateTimer.reset();
                    }
                    
                    // Check if target area reached
                    if (distancePercent >= 1.0) {
                        System.out.println("TARGET REACHED! Area: " + area + " Target: " + targetArea);
                        
                        // Transition to final strafe state
                        currentState = AlignmentState.FINAL_STRAFE;
                        stateTimer.reset();
                        System.out.println("Transitioning to FINAL_STRAFE phase");
                        
                        // Stop robot before final strafe
                        rotationSpeed = 0;
                        strafeSpeed = 0;
                        forwardSpeed = 0;
                    }
                    
                    // Logging
                    if (stateTimer.hasElapsed(0.5)) {
                        System.out.println("APPROACH phase - Forward speed: " + forwardSpeed + 
                                          ", Area: " + area + ", Target: " + targetArea +
                                          ", Skew: " + skew);
                        stateTimer.reset();
                    }
                    
                    // Revert to FINE_ALIGN if seriously misaligned
                    if (distancePercent < 0.7 && 
                        (Math.abs(x) > 6.0 || Math.abs(skew) > SKEW_TOLERANCE * 2)) {
                        alignedCounter++;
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
                    // In this state, strafe right for a fixed duration with NO rotation
                    rotationSpeed = 0; // Strictly enforce zero rotation
                    strafeSpeed = 0.4;
                    forwardSpeed = 0;
                    
                    // Log strafe operation
                    if (stateTimer.hasElapsed(0.2)) {
                        System.out.println("FINAL_STRAFE: Time elapsed: " + stateTimer.get());
                        stateTimer.reset();
                    }
                    
                    // Stop after 1.5 seconds
                    if (stateTimer.hasElapsed(1.5)) {
                        rotationSpeed = 0;
                        strafeSpeed = 0;
                        forwardSpeed = 0;
                        hasAligned = true;
                        System.out.println("Completed final strafe right, stopping robot");
                    }
                    break;
            }
            
        } else {
            // Handle case where tag is not visible - more gentle recovery
            if (haveSeenTag) {
                // We've seen a tag before but lost it - use last known position
                // Use more gentle rotation to recover the tag
                rotationSpeed = (lastValidX > 0) ? -0.15 : 0.15; // Reduced from 0.2
                
                // Add some strafe based on last known position if we were close to alignment
                if (Math.abs(lastValidX) < 10) {
                    strafeSpeed = (lastValidX > 0) ? -0.1 : 0.1; // Add gentle strafe to help recovery
                }
                
                // Go to searching state if tag lost for too long - extended timeout
                if (stateTimer.hasElapsed(1.5)) { // Increased from 1.0
                    currentState = AlignmentState.SEARCHING;
                    System.out.println("Tag lost, returning to SEARCHING");
                }
            } else {
                // Never seen a tag - rotate to search more gently
                rotationSpeed = 0.15; // Reduced from 0.2
            }
        }
        
        // Update state timer for each cycle
        if (currentState != AlignmentState.SEARCHING) {
            stateTimer.reset();
        }
        
        // Apply speed ramping to prevent sudden movements
        rotationSpeed = applySpeedRamping(rotationSpeed, lastRotationSpeed, MAX_SPEED_CHANGE);
        strafeSpeed = applySpeedRamping(strafeSpeed, lastStrafeSpeed, MAX_SPEED_CHANGE);
        
        // Store current speeds for next cycle
        lastRotationSpeed = rotationSpeed;
        lastStrafeSpeed = strafeSpeed;
        
        // Send final speeds to robot
        ChassisSpeeds speeds = new ChassisSpeeds(-forwardSpeed, strafeSpeed, rotationSpeed);
        swerveSubsystem.drive(speeds);
        
        // Update SmartDashboard
        SmartDashboard.putString("Alignment State", currentState.toString());
        SmartDashboard.putNumber("Tag X Offset", x);
        SmartDashboard.putNumber("Tag Area", area);
        SmartDashboard.putNumber("Tag Skew", skew);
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
        
        // When approaching with area > 20, use fixed minimal rotation or zero
        if (currentState == AlignmentState.APPROACH && aprilTagLogger.getAprilTagArea() >= 20) {
            // Only apply minimal fixed rotation if significantly off-center
            if (Math.abs(xOffset) > 5.0) {
                return Math.signum(xOffset) * -0.1; // Minimal fixed rotation
            } else {
                return 0.0; // No rotation when reasonably centered
            }
        }
        
        // Apply aggression factor
        baseSpeed *= aggressionFactor;
        
        // Apply minimum speed when not well aligned
        if (Math.abs(xOffset) > ROTATION_TOLERANCE) {
            // Lower minimum power to prevent excessive rotation
            double minPowerFactor = 0.6; // Reduced factor
            if (Math.abs(baseSpeed) < MIN_ROTATION_SPEED * minPowerFactor) {
                baseSpeed = Math.signum(baseSpeed) * MIN_ROTATION_SPEED * minPowerFactor;
            }
            
            // More moderate scaling for off-center conditions
            if (Math.abs(xOffset) > 15.0) {
                baseSpeed *= 1.6; // Reduced from 2.0
            } else if (Math.abs(xOffset) > 10.0) {
                baseSpeed *= 1.4; // Reduced from 1.8
            } else if (Math.abs(xOffset) > 5.0) {
                baseSpeed *= 1.2; // Reduced from 1.5
            }
        } else {
            // For small offsets, use even smaller rotation
            double scaleFactor = Math.abs(xOffset) / ROTATION_TOLERANCE;
            double minPower = MIN_ROTATION_SPEED * 0.4 * scaleFactor; // Reduced factor
            
            if (Math.abs(baseSpeed) < minPower) {
                baseSpeed = Math.signum(baseSpeed) * minPower;
            }
        }
        
        // For very small offsets, use minimal correction to prevent hunting
        if (Math.abs(xOffset) < 1.0) {
            baseSpeed *= 0.3; // Stronger reduction
            
            // Zero out tiny corrections
            if (Math.abs(baseSpeed) < 0.05) {
                baseSpeed = 0;
            }
        }
        
        // Lower cap for max rotation speed
        double maxRotation = 0.5; // Reduced from 0.8
        return Math.max(-maxRotation, Math.min(maxRotation, baseSpeed));
    }
    
    /**
     * Calculate skew correction speed to square up with the tag
     */
    private double calculateSkewCorrectionSpeed(double skewAngle, double aggressionFactor) {
        // Get base value from skew PID controller
        double baseSpeed = -skewPID.calculate(skewAngle, 0);
        
        // Apply aggression factor - higher in caller
        baseSpeed *= aggressionFactor;
        
        // When approaching with area > 20, drastically reduce skew correction
        if (currentState == AlignmentState.APPROACH && aprilTagLogger.getAprilTagArea() >= 20) {
            return 0.0; // No skew correction when close to target
        }
        
        // Apply minimum speed when not well aligned
        if (Math.abs(skewAngle) > SKEW_TOLERANCE) {
            // Lower minimum power to avoid over-rotation
            double minPowerFactor = 0.6; // Further reduced
            if (Math.abs(baseSpeed) < MIN_ROTATION_SPEED * minPowerFactor) {
                baseSpeed = Math.signum(baseSpeed) * MIN_ROTATION_SPEED * minPowerFactor;
            }
            
            // Moderate response for significant skew
            if (Math.abs(skewAngle) > 20.0) {
                baseSpeed *= 1.5; // Reduced scaling
            } else if (Math.abs(skewAngle) > 10.0) {
                baseSpeed *= 1.3;
            } else if (Math.abs(skewAngle) > 5.0) {
                baseSpeed *= 1.1;
            }
        } else {
            // For very small skew, use minimal correction
            double scaleFactor = Math.abs(skewAngle) / SKEW_TOLERANCE;
            double minPower = MIN_ROTATION_SPEED * 0.3 * scaleFactor; // Further reduced
            
            if (Math.abs(baseSpeed) < minPower) {
                baseSpeed = Math.signum(baseSpeed) * minPower;
            }
        }
        
        // Aggressively reduce power for small skew
        if (Math.abs(skewAngle) < 1.5) { // Increased threshold
            baseSpeed *= 0.2; // Strong reduction
            
            // Zero out small corrections
            if (Math.abs(baseSpeed) < 0.05) {
                baseSpeed = 0;
            }
        }
        
        // Cap max rotation speed to prevent overshoot
        double maxRotation = 0.5; // Further reduced
        return Math.max(-maxRotation, Math.min(maxRotation, baseSpeed));
    }
    
    /**
     * Calculate strafe speed with proper scaling and minimum speed
     */
    private double calculateStrafeSpeed(double xOffset, double aggressionFactor) {
        // Only apply strafe when somewhat aligned
        if (Math.abs(xOffset) > 20) {
            return 0; // Don't strafe when very far off angle
        }
        
        // Get base strafe from PID
        double baseSpeed = -strafePID.calculate(xOffset, 0);
        baseSpeed *= aggressionFactor;
        
        // Apply minimum strafe threshold
        if (Math.abs(xOffset) > 2.0 && Math.abs(baseSpeed) < MIN_STRAFE_SPEED) {
            baseSpeed = Math.signum(baseSpeed) * MIN_STRAFE_SPEED;
        }
        
        // For small offsets, use proportionally smaller strafe
        if (Math.abs(xOffset) <= 2.0) {
            double scaleFactor = Math.abs(xOffset) / 2.0;
            
            // Apply smoothly scaled minimum power
            double minPower = MIN_STRAFE_SPEED * scaleFactor;
            
            if (Math.abs(baseSpeed) < minPower) {
                baseSpeed = Math.signum(baseSpeed) * minPower;
            }
            
            // Further reduction for very small errors
            if (Math.abs(xOffset) < 0.5) {
                baseSpeed *= 0.5;
                
                // For extremely small errors, zero out
                if (Math.abs(baseSpeed) < 0.05) {
                    baseSpeed = 0;
                }
            }
        }
        
        // Cap strafe speed
        double maxStrafe = 0.6; // Increased cap for faster strafe
        return Math.max(-maxStrafe, Math.min(maxStrafe, baseSpeed));
    }
    
    /**
     * Calculate forward speed based on distance and alignment
     */
    private double calculateForwardSpeed(double area, double xOffset) {
        if (!controlDistance) {
            // Even if not controlling distance, use a more aggressive speed
            return 0.5; // Increased speed
        }
        
        // Stop when target area is reached or exceeded
        double distancePercent = area / targetArea;
        if (distancePercent >= 1.0) {
            System.out.println("TARGET AREA REACHED - STOPPING: " + area + " >= " + targetArea);
            return 0.0;
        }
        
        // Calculate base speed based on distance - taper off speed as approaching
        double baseSpeed;
        if (distancePercent < 0.3) {
            baseSpeed = 0.85; // Far away - faster approach
        } else if (distancePercent < 0.7) {
            baseSpeed = 0.7; // Medium distance
        } else if (distancePercent < 0.85) {
            baseSpeed = 0.5; // Getting close
        } else if (distancePercent < 0.95) {
            baseSpeed = 0.3; // Very close - reduce speed significantly
        } else {
            baseSpeed = 0.2; // Extremely close - crawl speed only
        }
        
        // Scale based on alignment quality - be more strict when close
        double alignmentFactor;
        // Use stricter x-tolerance when close
        double effectiveXTolerance = (distancePercent > 0.8) ? ROTATION_TOLERANCE * 0.7 : ROTATION_TOLERANCE;
        
        if (Math.abs(xOffset) < effectiveXTolerance) {
            alignmentFactor = 1.0; // Full speed when well aligned
        } else if (Math.abs(xOffset) < 3.0) {
            alignmentFactor = 0.9; // 90% when mostly aligned
        } else if (Math.abs(xOffset) < 6.0) {
            alignmentFactor = 0.8; // 80% when poorly aligned
        } else if (Math.abs(xOffset) < 10.0) {
            alignmentFactor = 0.7; // 70% when very poorly aligned
        } else {
            alignmentFactor = 0.5; // 50% minimum forward factor
        }
        
        // Resulting speed
        double result = baseSpeed * alignmentFactor;
        
        // Lower minimum forward speed to prevent overshooting
        if (currentState == AlignmentState.APPROACH && result < 0.3 && distancePercent < 0.9) {
            result = 0.3; // Reduced from 0.45
        }
        
        // Extra speed reduction when very close to target to ensure precise positioning
        if (distancePercent > 0.95) {
            result = Math.min(result, 0.2); // Very slow when extremely close
        } else if (distancePercent > 0.9) {
            result = Math.min(result, 0.25); // Slow when very close
        }
        
        return result;
    }
    
    /**
     * Limits the rate of change of speed values to prevent jerky movements
     */
    private double applySpeedRamping(double targetSpeed, double currentSpeed, double maxChange) {
        // Apply extra damping to rotation changes
        double effectiveMaxChange = maxChange;
        if (currentState == AlignmentState.APPROACH && Math.abs(currentSpeed) > 0.1) {
            // Make rotation changes even more gradual in approach phase
            effectiveMaxChange = maxChange * 0.7;
        }
        
        double change = targetSpeed - currentSpeed;
        
        if (Math.abs(change) > effectiveMaxChange) {
            return currentSpeed + Math.signum(change) * effectiveMaxChange;
        } else {
            return targetSpeed;
        }
    }
    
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
    
    public void end(boolean interrupted) {
        alignmentTimer.stop();
        stateTimer.stop();
        swerveSubsystem.drive(new ChassisSpeeds(0, 0, 0)); // Stop the robot
        System.out.println("Alignment command ended, interrupted: " + interrupted);
    }
}