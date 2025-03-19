package frc.robot.subsystems;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Elevator extends SubsystemBase {
    private final SparkMax elevatorMotor1;
    private final SparkMax elevatorMotor2;
    private final RelativeEncoder elevatorEncoder;
    
    // Controllers
    private final PIDController pidController;
    private final ElevatorFeedforward feedforward;
    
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

    public Elevator() {
        // Initialize motors
        elevatorMotor1 = new SparkMax(5, MotorType.kBrushless);
        elevatorMotor2 = new SparkMax(6, MotorType.kBrushless);
        
        // Get encoder
        elevatorEncoder = elevatorMotor1.getEncoder();
        
        // Reset encoder position
        elevatorEncoder.setPosition(0);
        
        // Initialize controllers
        pidController = new PIDController(kP, kI, kD);
        feedforward = new ElevatorFeedforward(kS, kG, kV, kA);
        
        // Create SmartDashboard entries for tuning
        SmartDashboard.putNumber("Elevator P", kP);
        SmartDashboard.putNumber("Elevator kG", kG);
        
        // Initialize target position
        targetPosition = getElevatorHeight();
    }
    
    @Override
    public void periodic() {
        // Update controller parameters if changed in SmartDashboard
        double newP = SmartDashboard.getNumber("Elevator P", kP);
        if (newP != pidController.getP()) {
            pidController.setP(newP);
        }
        
        // Control elevator position if enabled
        if (positionControlEnabled) {
            holdPosition();
        }
        
        // Update dashboard with status
        SmartDashboard.putNumber("Elevator Position", getElevatorHeight());
        SmartDashboard.putNumber("Elevator Target", targetPosition);
        SmartDashboard.putNumber("Elevator Output", elevatorMotor1.get());
        SmartDashboard.putBoolean("Position Control", positionControlEnabled);
    }
    
    /**
     * Get the elevator height in encoder units.
     * Inverted due to motor wiring.
     */
    public double getElevatorHeight() {
        return -elevatorEncoder.getPosition();
    }
    
    /**
     * Directly set motor power.
     */
    public void moveElevator(double speed) {
        // Disable position control when manually controlling
        positionControlEnabled = false;
        
        // Apply safety limits
        if (speed > MAX_OUTPUT) speed = MAX_OUTPUT;
        if (speed < MIN_OUTPUT) speed = MIN_OUTPUT;
        
        // Set both motors - inverted due to wiring
        elevatorMotor1.set(speed);
        elevatorMotor2.set(speed);
        
        // Update target based on current position
        targetPosition = getElevatorHeight();
    }
    
    /**
     * Use feed-forward and PID to maintain a target position.
     */
    private void holdPosition() {
        // Get current position
        double currentPosition = getElevatorHeight();
        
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
        double ffOutput = new ElevatorFeedforward(kS, adjustedKG, kV, kA).calculate(0, 0);
        
        // Combine outputs - negate because positive motor output moves elevator down
        double output = -(pidOutput + ffOutput);
        
        // Apply safety limits
        if (output > MAX_OUTPUT) output = MAX_OUTPUT;
        if (output < MIN_OUTPUT) output = MIN_OUTPUT;
        
        // Apply output to motors
        elevatorMotor1.set(output);
        elevatorMotor2.set(output);
        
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
    public void stopElevator() {
        // Get current position
        targetPosition = getElevatorHeight();
        
        // Reset PID
        pidController.reset();
        
        // Enable position control
        positionControlEnabled = true;
    }
    
    /**
     * Move elevator up with manual control.
     */
    public void moveElevatorUp() {
        moveElevator(-0.4);  // Negative value moves elevator up
    }
    
    /**
     * Move elevator down with manual control.
     */
    public void moveElevatorDown() {
        moveElevator(0.3);  // Positive value moves elevator down
    }
    
    /**
     * Set elevator to a specific height and hold it there.
     */
    public void setElevatorHeight(double height) {
        moveToPosition(height);
    }
    
    /**
     * Reset encoder position.
     */
    public void resetEncoder() {
        elevatorEncoder.setPosition(0);
        targetPosition = 0.0;
    }
}