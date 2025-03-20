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
    
    // PID controllers
    private final PIDController rotationPID;
    private final PIDController strafePID;
    
    // Alignment params
    private final double ROTATION_TOLERANCE = 3.0; // degrees
    private final double POSITION_TOLERANCE = 0.1; // meters
    private final double MIN_ROTATION_SPEED = 0.5; 
    private final double MIN_STRAFE_SPEED = 0.4;
    
    private int targetTagId;
    private final boolean controlDistance;
    private final double targetArea = 25;
    private final boolean findClosestTag;
    
    // Timeout parameters
    private final double maxAlignmentTime = 10.0;
    private final Timer alignmentTimer = new Timer();
    private boolean hasAligned = false;
    
    // Alignment state tracking
    private int alignedCounter = 0;
    private final int REQUIRED_ALIGNED_CYCLES = 3;
    private boolean haveSeenTag = false;
    
    // Clearly separated state machine
    private enum AlignmentState {
        SEARCHING,          // Initial state, looking for tag
        BOTPOSE_ALIGNMENT,  // Using botpose to get in position
        APPROACH,           // Move forward to the tag
        FINAL_STRAFE        // Final strafe to the right after alignment complete
    }
    
    private AlignmentState currentState = AlignmentState.SEARCHING;
    private Timer stateTimer = new Timer();
    
    // 3D position data
    private double lastX = 0; // lateral position in meters (+ is right of tag)
    private double lastZ = 0; // distance from tag in meters (+ is away from tag)
    private double lastYaw = 0; // yaw relative to tag in degrees
    
    // 2D camera view tracking
    private double lastTxDeg = 0; // Camera view X offset
    private double lastArea = 0;
    
    // Flag to track if we're using 3D data
    private boolean using3D = false;
    
    // Movement tracking for transition detection
    private double lastStrafeSpeed = 0;
    private double lastRotationSpeed = 0;
    private double prevX = 0;
    private double prevYaw = 0;
    
    // Visual indicators for alignment state
    private boolean botposeComplete = false;
    private boolean readyToApproach = false;
    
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
        
        // PID controllers with increased gains
        rotationPID = new PIDController(0.10, 0.001, 0.02);
        rotationPID.setTolerance(ROTATION_TOLERANCE);
        
        strafePID = new PIDController(1.0, 0.0, 0.05);
        strafePID.setTolerance(POSITION_TOLERANCE);
        
        addRequirements(swerveSubsystem);
    }
    
    @Override
    public void initialize() {
        // Reset controllers and timers
        rotationPID.reset();
        strafePID.reset();
        
        alignmentTimer.reset();
        alignmentTimer.start();
        
        stateTimer.reset();
        stateTimer.start();
        
        // Reset state tracking
        hasAligned = false;
        alignedCounter = 0;
        haveSeenTag = false;
        lastX = 0;
        lastZ = 0;
        lastYaw = 0;
        lastTxDeg = 0;
        lastArea = 0;
        using3D = false;
        
        lastStrafeSpeed = 0;
        lastRotationSpeed = 0;
        prevX = 0;
        prevYaw = 0;
        
        botposeComplete = false;
        readyToApproach = false;
        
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
    
    /**
     * Update position data - try to use 3D botpose, fall back to 2D if needed
     */
    private void updatePositionData() {
        double tagId = aprilTagLogger.getAprilTagID();
        boolean validTag = (tagId != -1) && (targetTagId == -1 || tagId == targetTagId);
        
        if (!validTag) {
            return;
        }
        
        // Save previous position for movement detection
        prevX = lastX;
        prevYaw = lastYaw;
        
        // Always record 2D data
        lastTxDeg = aprilTagLogger.getAprilTagX();
        lastArea = aprilTagLogger.getAprilTagArea();
        
        // Try to get 3D botpose data from target space
        double[] botpose = aprilTagLogger.getBotposeTargetSpace();
        
        if (botpose != null) {
            // We have 3D data! Format: [x, y, z, roll, pitch, yaw]
            lastX = botpose[0]; // Horizontal position relative to tag
            lastZ = botpose[2]; // Distance from tag
            lastYaw = botpose[5]; // Yaw (rotation) relative to tag
            
            // Log 3D data
            System.out.println("3D DATA: X=" + lastX + "m, Z=" + lastZ + "m, Yaw=" + lastYaw + "deg");
            SmartDashboard.putNumber("3D X", lastX);
            SmartDashboard.putNumber("3D Z", lastZ);
            SmartDashboard.putNumber("3D Yaw", lastYaw);
            
            using3D = true;
            haveSeenTag = true;
        } else {
            // Fall back to 2D data
            System.out.println("Using 2D fallback: TX=" + lastTxDeg + ", Area=" + lastArea);
            SmartDashboard.putNumber("2D TX", lastTxDeg);
            SmartDashboard.putNumber("2D Area", lastArea);
            
            // Convert 2D data to approximate 3D
            lastYaw = lastTxDeg; // Yaw is approximately the x-offset in degrees
            
            // Roughly estimate distance from area
            double estDistance = 30.0 / Math.sqrt(lastArea);
            lastZ = estDistance;
            
            // Estimate X position using trigonometry
            double angleRad = Math.toRadians(lastTxDeg);
            lastX = Math.sin(angleRad) * estDistance;
            
            using3D = false;
            haveSeenTag = true;
        }
        
        SmartDashboard.putBoolean("Using 3D", using3D);
    }
    
    /**
     * Determine if botpose alignment is complete based on multiple criteria
     */
    private boolean isBotposeAlignmentComplete() {
        // 1. Position quality check
        boolean goodHorizontalPosition = Math.abs(lastX) < POSITION_TOLERANCE;
        boolean goodRotation = Math.abs(lastTxDeg) < ROTATION_TOLERANCE;
        boolean positionQualityGood = goodHorizontalPosition && goodRotation;
        
        // 2. Speed check - detect if we're applying minimal corrections
        boolean lowStrafeSpeed = Math.abs(lastStrafeSpeed) < 0.15;
        boolean lowRotationSpeed = Math.abs(lastRotationSpeed) < 0.15;
        boolean speedsAreLow = lowStrafeSpeed && lowRotationSpeed;
        
        // 3. Time in state check - ensure we've spent minimum time trying to align
        boolean minTimeElapsed = stateTimer.hasElapsed(1.0);
        
        // 4. Position change check - detect if position is still changing significantly
        double xChange = Math.abs(lastX - prevX);
        double yawChange = Math.abs(lastYaw - prevYaw);
        boolean smallPositionChange = (xChange < 0.02) && (yawChange < 0.5);
        
        // Log all conditions
        SmartDashboard.putBoolean("Good Position", goodHorizontalPosition);
        SmartDashboard.putBoolean("Good Rotation", goodRotation);
        SmartDashboard.putBoolean("Low Speeds", speedsAreLow);
        SmartDashboard.putBoolean("Min Time Elapsed", minTimeElapsed);
        SmartDashboard.putBoolean("Small Position Change", smallPositionChange);
        
        // Make transition decision based on combined criteria:
        // Either position quality is good for multiple cycles,
        // OR we have low speeds and position is not changing much
        botposeComplete = positionQualityGood;
        
        readyToApproach = 
            (positionQualityGood && alignedCounter >= REQUIRED_ALIGNED_CYCLES) ||
            (speedsAreLow && smallPositionChange && minTimeElapsed);
        
        // Display state for debugging
        SmartDashboard.putBoolean("Botpose Complete", botposeComplete);
        SmartDashboard.putBoolean("Ready To Approach", readyToApproach);
        
        if (readyToApproach && !readyToApproach) {
            System.out.println("✓✓✓ BOTPOSE ALIGNMENT COMPLETE ✓✓✓");
            System.out.println("BEGINNING FORWARD APPROACH TO TAG");
        }
        
        return readyToApproach;
    }
    
    @Override
    public void execute() {
        // Find closest tag if needed
        if (findClosestTag && targetTagId == -1) {
            findClosestAprilTag();
        }
        
        // Update position data
        updatePositionData();
        
        // Default speeds (stopped)
        double rotationSpeed = 0;
        double strafeSpeed = 0;
        double forwardSpeed = 0;
        
        // Only proceed if we have tag data
        if (haveSeenTag) {
            // State machine logic with strict separation of phases
            switch (currentState) {
                case SEARCHING:
                    // When we find a tag, move to botpose alignment
                    currentState = AlignmentState.BOTPOSE_ALIGNMENT;
                    stateTimer.reset();
                    alignedCounter = 0;
                    botposeComplete = false;
                    readyToApproach = false;
                    System.out.println("Tag found, moving to BOTPOSE_ALIGNMENT state");
                    break;
                    
                case BOTPOSE_ALIGNMENT:
                    // PHASE 1: Use botpose to get into position
                    // Focus purely on positioning, no forward movement
                    
                    // Apply rotation to keep tag in view
                    rotationSpeed = calculateViewRotationSpeed(lastTxDeg);
                    
                    // Calculate strafe based on X position in botpose
                    strafeSpeed = calculateStrafeSpeed(lastX);
                    
                    // No forward movement during botpose alignment
                    forwardSpeed = 0.0;
                    
                    // Debug output
                    System.out.println("BOTPOSE_ALIGNMENT: X=" + lastX + "m, Yaw=" + lastYaw + 
                                     ", Rot=" + rotationSpeed + ", Strafe=" + strafeSpeed);
                    
                    // Update aligned counter if position is good
                    if (Math.abs(lastX) < POSITION_TOLERANCE && Math.abs(lastTxDeg) < ROTATION_TOLERANCE) {
                        alignedCounter++;
                    } else {
                        alignedCounter = 0;
                    }
                    
                    // Check if botpose alignment is complete using the improved method
                    boolean alignmentComplete = isBotposeAlignmentComplete();
                    
                    // Transition when alignment is complete
                    if (alignmentComplete) {
                        currentState = AlignmentState.APPROACH;
                        stateTimer.reset();
                        alignedCounter = 0;
                        System.out.println("✓✓✓ BOTPOSE ALIGNMENT COMPLETE ✓✓✓");
                        System.out.println("BEGINNING FORWARD APPROACH TO TAG");
                    }
                    
                    // Save last speeds for movement tracking
                    lastRotationSpeed = rotationSpeed;
                    lastStrafeSpeed = strafeSpeed;
                    
                    // Timeout to prevent getting stuck
                    if (stateTimer.hasElapsed(4.0)) {
                        currentState = AlignmentState.APPROACH;
                        System.out.println("Botpose alignment timeout, moving to APPROACH");
                        stateTimer.reset();
                    }
                    break;
                    
                case APPROACH:
                    // PHASE 2: Approach the target after positioning
                    // Maintain alignment while moving forward
                    
                    // Apply gentle rotation to keep tag in view
                    rotationSpeed = calculateViewRotationSpeed(lastTxDeg) * 0.8;
                    
                    // Apply gentle strafe to maintain position
                    strafeSpeed = calculateStrafeSpeed(lastX) * 0.6;
                    
                    // FIXED forward speed based on distance
                    if (lastZ > 2.0) {
                        forwardSpeed = 0.6; // Far away - faster
                    } else if (lastZ > 1.0) {
                        forwardSpeed = 0.5; // Medium distance
                    } else {
                        forwardSpeed = 0.4; // Close to target - slower
                    }
                    
                    // Debug output
                    System.out.println("APPROACH: X=" + lastX + "m, Z=" + lastZ + "m, TX=" + lastTxDeg + 
                                     ", Forward=" + forwardSpeed);
                    
                    // Check if target area reached
                    double areaRatio = lastArea / targetArea;
                    if (areaRatio >= 1.0 || lastZ <= 0.7) {
                        System.out.println("TARGET REACHED! Area: " + lastArea + 
                                         ", Target: " + targetArea + ", Z: " + lastZ + "m");
                        
                        // Continue to final strafe once at target
                        currentState = AlignmentState.FINAL_STRAFE;
                        stateTimer.reset();
                        System.out.println("Target reached, moving to FINAL_STRAFE");
                        
                        rotationSpeed = 0;
                        strafeSpeed = 0;
                        forwardSpeed = 0;
                    }
                    break;
                    
                case FINAL_STRAFE:
                    // Final strafe to the right
                    rotationSpeed = 0;
                    strafeSpeed = 0.4;
                    forwardSpeed = 0;
                    
                    if (stateTimer.hasElapsed(1.5)) {
                        rotationSpeed = 0;
                        strafeSpeed = 0;
                        forwardSpeed = 0;
                        hasAligned = true;
                        System.out.println("Final strafe complete");
                    }
                    break;
            }
        } else {
            // No tag seen yet - rotate to search
            rotationSpeed = 0.3;
        }
        
        // Send speeds to robot
        ChassisSpeeds speeds = new ChassisSpeeds(-forwardSpeed, strafeSpeed, rotationSpeed);
        swerveSubsystem.drive(speeds);
        
        // Update SmartDashboard
        SmartDashboard.putString("Alignment State", currentState.toString());
        SmartDashboard.putNumber("Rot Speed", rotationSpeed);
        SmartDashboard.putNumber("Strafe Speed", strafeSpeed);
        SmartDashboard.putNumber("Forward Speed", forwardSpeed);
        SmartDashboard.putNumber("Position Change", Math.abs(lastX - prevX));
        SmartDashboard.putNumber("Yaw Change", Math.abs(lastYaw - prevYaw));
        SmartDashboard.putNumber("Aligned Counter", alignedCounter);
    }
    
    /**
     * Calculate rotation speed to keep tag in camera view using tx
     */
    private double calculateViewRotationSpeed(double txDeg) {
        // Only apply rotation if the tag is getting off-center
        if (Math.abs(txDeg) < 3.0) {
            return 0.0; // No rotation needed if tag is centered
        }
        
        // Calculate rotation speed - more aggressive rotation (1.2 factor)
        double speed = -rotationPID.calculate(txDeg, 0) * 1.2;
        
        // Apply minimum speed for larger offsets
        if (Math.abs(txDeg) > 5.0 && Math.abs(speed) < MIN_ROTATION_SPEED) {
            speed = Math.signum(speed) * MIN_ROTATION_SPEED;
        }
        
        // Increase rotation for large offsets
        if (Math.abs(txDeg) > 10.0) {
            speed *= 1.5; // Even more aggressive for large offsets
        }
        
        // Cap rotation speed
        double maxRotation = 0.9;
        return Math.max(-maxRotation, Math.min(maxRotation, speed));
    }
    
    /**
     * Calculate strafe speed based on X position error (in meters)
     */
    private double calculateStrafeSpeed(double xError) {
        // X is positive when robot is to the right of the tag, so it needs to strafe left (negative)
        // X is negative when robot is to the left of the tag, so it needs to strafe right (positive)
        
        // For larger offsets, use fixed speed for smoother motion
        if (Math.abs(xError) > 0.2) {
            return xError > 0 ? -0.6 : 0.6; // Strong fixed strafe
        }
        
        // For moderate offsets, ensure minimum speed
        if (Math.abs(xError) > 0.1) {
            double speed = -strafePID.calculate(xError, 0);
            
            // Ensure minimum speed
            if (Math.abs(speed) < MIN_STRAFE_SPEED) {
                speed = Math.signum(speed) * MIN_STRAFE_SPEED;
            }
            
            return speed;
        }
        
        // For smaller offsets, use PID with proportional scaling
        double speed = -strafePID.calculate(xError, 0);
        double scaleFactor = Math.abs(xError) / 0.1;
        double minPower = MIN_STRAFE_SPEED * scaleFactor;
        
        if (Math.abs(speed) < minPower) {
            speed = Math.signum(speed) * minPower;
        }
        
        // For very small errors, reduce or zero out
        if (Math.abs(xError) < 0.02) {
            speed *= 0.5;
            if (Math.abs(speed) < 0.05) {
                speed = 0;
            }
        }
        
        // Cap strafe speed
        double maxStrafe = 0.7;
        return Math.max(-maxStrafe, Math.min(maxStrafe, speed));
    }
    
    @Override
    public boolean isFinished() {
        // Finish when aligned
        if (hasAligned) {
            return true;
        }
        
        // Timeout
        if (alignmentTimer.hasElapsed(maxAlignmentTime)) {
            System.out.println("Alignment timed out");
            return true;
        }
        
        // Tag lost for extended period
        if (haveSeenTag && aprilTagLogger.getAprilTagID() == -1) {
            if (stateTimer.hasElapsed(3.0)) {
                System.out.println("Tag lost for too long");
                return true;
            }
        }


        
        return false;
    }
    
    @Override
    public void end(boolean interrupted) {
        // Stop all motion
        //hdfjgk 
        swerveSubsystem.drive(new ChassisSpeeds(0, 0, 0));
        System.out.println("Alignment command ended, interrupted: " + interrupted);
    }
}