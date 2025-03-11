package frc.robot.subsystems;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;


public class ElevatorSubsystem extends SubsystemBase {
    // Constants for the elevator
    private static final int LEFT_MOTOR_ID = 5;  // CAN ID for left Spark MAX
    private static final int RIGHT_MOTOR_ID = 6; // CAN ID for right Spark MAX
    
    // Setpoint positions in encoder counts
    private static final double SETPOINT_BOTTOM = 0;
    private static final double SETPOINT_LOW = 5;
    private static final double SETPOINT_MIDDLE = 17;
    private static final double SETPOINT_TOP = 38;
    
    // PID coefficients
    private static final double kP = 0.1;
    private static final double kI = 1e-4;
    private static final double kD = 1.0;
    private static final double kMaxOutput = 1.0;
    private static final double kMinOutput = -1.0;
    
    // Motor controllers and encoders
    private final SparkMax leftMotor;
    private final SparkMax rightMotor;
    private final RelativeEncoder leftEncoder;
    private final RelativeEncoder rightEncoder;
    
    // WPILib PID controller
    private final PIDController pidController;
    
    // Current setpoint
    private double currentSetpoint = SETPOINT_BOTTOM;
    
    /**
     * Creates a new ElevatorSubsystem.
     */
    public ElevatorSubsystem() {
        // Initialize Spark MAX controllers with NEO motor type
        leftMotor = new SparkMax(LEFT_MOTOR_ID, MotorType.kBrushless);
        rightMotor = new SparkMax(RIGHT_MOTOR_ID,   MotorType.kBrushless);
        
        
        // Get encoders from the motors
        leftEncoder = leftMotor.getEncoder();
        rightEncoder = rightMotor.getEncoder();
        
        // Create WPILib PID controller
        pidController = new PIDController(kP, kI, kD);
        pidController.setTolerance(1.0); // Set position tolerance
        
        

        // Send setpoints to dashboard
        SmartDashboard.putNumber("Elevator Bottom Setpoint", SETPOINT_BOTTOM);
        SmartDashboard.putNumber("Elevator Low Setpoint", SETPOINT_LOW);
        SmartDashboard.putNumber("Elevator Middle Setpoint", SETPOINT_MIDDLE);
        SmartDashboard.putNumber("Elevator Top Setpoint", SETPOINT_TOP);
    }
    
    @Override
    public void periodic() {
        // This method will be called once per scheduler run
        
        // Calculate PID output based on encoder position
        double currentPosition = leftEncoder.getPosition();
        double pidOutput = pidController.calculate(currentPosition, currentSetpoint);
        
        // Clamp output to min/max values
        pidOutput = Math.max(kMinOutput, Math.min(kMaxOutput, pidOutput));
        
        // Set motor outputs
        leftMotor.set(pidOutput);
        rightMotor.set(pidOutput);
        
        // Update dashboard with current position and setpoint
        SmartDashboard.putNumber("Elevator Position", currentPosition);
        SmartDashboard.putNumber("Elevator Current Setpoint", currentSetpoint);
        SmartDashboard.putNumber("Elevator PID Output", pidOutput);
    }
    
    /**
     * Set the elevator to the bottom position.
     */
    public void setBottom() {
        setElevatorPosition(SETPOINT_BOTTOM);
    }
     /* Set the elevator to the low position.
     */
    public void setLow() {
        setElevatorPosition(SETPOINT_LOW);
    }
    /**
     * Set the elevator to the middle position.
     */
    public void setMiddle() {
        setElevatorPosition(SETPOINT_MIDDLE);
    }
    
    /**
     * Set the elevator to the top position.
     */
    public void setTop() {
        setElevatorPosition(SETPOINT_TOP);
    }
    
    /**
     * Set the elevator to a specific position.
     * 
     * @param position The target position in encoder units
     */
    public void setElevatorPosition(double position) {
        currentSetpoint = position;
        pidController.setSetpoint(position);
    }
    
    /**
     * Reset the encoders to zero.
     */
    public void resetEncoders() {
        leftEncoder.setPosition(0);
        rightEncoder.setPosition(0);
        pidController.reset();
    }
    
    /**
     * Manual control of the elevator - useful for homing.
     * 
     * @param speed The speed to set (-1.0 to 1.0)
     */
    public void manualControl(double speed) {
        leftMotor.set(speed);
        rightMotor.set(speed);
    }
    
    /**
     * Check if the elevator is at the target position.
     * 
     * @return true if the elevator is at the target position
     */
    public boolean isAtSetpoint() {
        return pidController.atSetpoint();
    }
    
    /**
     * Updates PID values from the dashboard for tuning
     */
    public void updatePIDFromDashboard() {
        double p = SmartDashboard.getNumber("Elevator P", kP);
        double i = SmartDashboard.getNumber("Elevator I", kI);
        double d = SmartDashboard.getNumber("Elevator D", kD);
        
        pidController.setPID(p, i, d);
    }
}