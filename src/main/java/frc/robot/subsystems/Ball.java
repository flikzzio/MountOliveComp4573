package frc.robot.subsystems;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Ball extends SubsystemBase {
    private final SparkMax ballMotor1;
    private final SparkMax ballMotor2;
    private final RelativeEncoder ballEncoder;
    
    // Controllers
    private final PIDController pidController;
    private final ArmFeedforward feedforward;
    
    // Safety limits
    private final double MIN_HEIGHT = 0.0;
    private final double MAX_HEIGHT = 40.0;
    private final double MIN_OUTPUT = -0.7;  // Allow more power for upward movement
    private final double MAX_OUTPUT = 0.5;
    
    // PID values
    private final double kP = 0.1;
    private final double kI = 0.0;  // Start with no I term - feedforward will handle steady-state
    private final double kD = 0.0;  // Start with no D term and add if needed
    
    // Feedforward values - these will need tuning
    private final double kS = 0.0;    // Static friction - minimal for NEOs
    private final double kG = 0.05;   // Reduced gravity compensation to prevent unwanted upward motion
    private final double kV = 0.0;    // Velocity-based feedforward - not critical for holding position
    private final double kA = 0.0;    // Acceleration-based feedforward - not used for now
    
    // Control state
    private double targetPosition = 0.0;
    private boolean positionControlEnabled = false;

    public Ball() {
        // Initialize motors
        ballMotor1 = new SparkMax(5, MotorType.kBrushless);
        ballMotor2 = new SparkMax(6, MotorType.kBrushless);
        
        // Get encoder
        ballEncoder = ballMotor1.getEncoder();
        
        // Reset encoder position
        ballEncoder.setPosition(0);
        
        // Initialize controllers
        pidController = new PIDController(kP, kI, kD);
        feedforward = new ArmFeedforward(kS, kG, kV, kA);
        
        // Create SmartDashboard entries for tuning
        SmartDashboard.putNumber("Ball P", kP);
        SmartDashboard.putNumber("Ball kG", kG);
        
        // Initialize target position
        targetPosition = getBallHeight();
    }
    
    @Override
    public void periodic() {
        // Update controller parameters if changed in SmartDashboard
        double newP = SmartDashboard.getNumber("Ball P", kP);
        if (newP != pidController.getP()) {
            pidController.setP(newP);
        }
        
        // Control elevator position if enabled
        if (positionControlEnabled) {
            holdPosition();
        }
        
        // Update dashboard with status
        SmartDashboard.putNumber("Ball Position", getBallHeight());
        SmartDashboard.putNumber("Ball Target", targetPosition);
        SmartDashboard.putNumber("Ball Output", ballMotor1.get());
        SmartDashboard.putBoolean("Position Control", positionControlEnabled);
    }
    
    /**
     * Get the elevator height in encoder units.
     * Inverted due to motor wiring.
     */
    public double getBallHeight() {
        return -ballEncoder.getPosition();
    }
    
    /**
     * Directly set motor power.
     */
    public void moveBall(double speed) {
        // Disable position control when manually controlling
        positionControlEnabled = false;
        
        // Apply safety limits
        if (speed > MAX_OUTPUT) speed = MAX_OUTPUT;
        if (speed < MIN_OUTPUT) speed = MIN_OUTPUT;
        
        // Set both motors - inverted due to wiring
        ballMotor1.set(speed);
        ballMotor2.set(speed);
        
        // Update target based on current position
        targetPosition = getBallHeight();
    }
    
    /**
     * Use feed-forward and PID to maintain a target position.
     */
    private void holdPosition() {
        // Get current position
        double currentPosition = getBallHeight();
        
        // Calculate PID term
        double pidOutput = pidController.calculate(currentPosition, targetPosition);
        
        // Calculate feed-forward term with variable compensation based on height
        double adjustedKG = kG;
        
        // Reduce feed-forward when near bottom position
        if (currentPosition < 3.0) {
            // Linear reduction: at position 0, use 30% of kG; at position 3, use 100% of kG
            adjustedKG = kG * (0.3 + 0.7 * (currentPosition / 3.0));
        }
        
        // Calculate feed-forward with adjusted kG
        double ffOutput = new ArmFeedforward(kS, adjustedKG, kV, kA).calculate(0, 0);
        
        // Combine outputs - negate because positive motor output moves elevator down
        double output = -(pidOutput + ffOutput);
        
        // Apply safety limits
        if (output > MAX_OUTPUT) output = MAX_OUTPUT;
        if (output < MIN_OUTPUT) output = MIN_OUTPUT;
        
        // Apply output to motors
        ballMotor1.set(output);
        ballMotor2.set(output);
        
        // Log the adjusted values
        SmartDashboard.putNumber("Adjusted kG", adjustedKG);
    }
    
    /**
     * Move elevator to a specific height and hold it there.
     */
    public void moveToPosition(double position) {
        // Apply safety limits
        if (position < MIN_HEIGHT) position = MIN_HEIGHT;
        if (position > MAX_HEIGHT) position = MAX_HEIGHT;
        
        // Set target position
        targetPosition = position;
        
        // Reset PID to avoid integral windup
        pidController.reset();
        
        // Enable position control
        positionControlEnabled = true;
    }
    
    /**
     * Hold current position.
     */
    public void stopBall() {
        // Get current position
        targetPosition = getBallHeight();
        
        // Reset PID
        pidController.reset();
        
        // Enable position control
        positionControlEnabled = true;
    }
    
    /**
     * Move elevator up with manual control.
     */
    public void moveBallUp() {
        moveBall(-0.4);  // Negative value moves elevator up
    }
    
    /**
     * Move elevator down with manual control.
     */
    public void moveBallDown() {
        moveBall(0.3);  // Positive value moves elevator down
    }
    
    /**
     * Set elevator to a specific height and hold it there.
     */
    public void setBallHeight(double height) {
        moveToPosition(height);
    }
    
    /**
     * Reset encoder position.
     */
    public void resetEncoder() {
        ballEncoder.setPosition(0);
        targetPosition = 0.0;
    }
}