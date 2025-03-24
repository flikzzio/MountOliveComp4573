package frc.robot.subsystems;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.DutyCycleEncoder;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.IntakeConstants;

public class IntakeSubsystem extends SubsystemBase {
    // Motor controllers
    private final SparkMax intakeMotor;
    private final SparkMax pivotMotor;
    
    // Encoders
    private final RelativeEncoder pivotEncoder;
    private final DutyCycleEncoder absoluteEncoder; // For absolute position reference
    
    // PID Controller for pivot position
    private final PIDController pivotPIDController;
    
    // Current target angle
    private double targetAngle = IntakeConstants.STOWED_ANGLE;
    
    // Control states
    private boolean positionControlEnabled = false;
    
    /**
     * Creates a new IntakeSubsystem.
     */
    public IntakeSubsystem() {
        // Initialize motors
        intakeMotor = new SparkMax(IntakeConstants.INTAKE_MOTOR_ID, MotorType.kBrushless);
        pivotMotor = new SparkMax(IntakeConstants.PIVOT_MOTOR_ID, MotorType.kBrushless);
        

        
        // Get encoders - explicitly specify the encoder type for a NEO motor

        
        pivotEncoder = pivotMotor.getEncoder();
        absoluteEncoder = new DutyCycleEncoder(IntakeConstants.ABSOLUTE_ENCODER_PORT);
        
        
        // Initialize PID controller
        pivotPIDController = new PIDController(
            IntakeConstants.PIVOT_P, 
            IntakeConstants.PIVOT_I, 
            IntakeConstants.PIVOT_D
        );
        
        // Configure PID controller
        pivotPIDController.setTolerance(IntakeConstants.POSITION_TOLERANCE);
        
        // Reset pivot encoder using absolute encoder
        resetPivotEncoder();
        
        // Add dashboard values for tuning
        SmartDashboard.putNumber("Intake/Pivot P", IntakeConstants.PIVOT_P);
        SmartDashboard.putNumber("Intake/Pivot I", IntakeConstants.PIVOT_I);
        SmartDashboard.putNumber("Intake/Pivot D", IntakeConstants.PIVOT_D);
    }
    
    @Override
    public void periodic() {
        // Update PID values from dashboard (for tuning)
        double p = SmartDashboard.getNumber("Intake/Pivot P", IntakeConstants.PIVOT_P);
        double i = SmartDashboard.getNumber("Intake/Pivot I", IntakeConstants.PIVOT_I);
        double d = SmartDashboard.getNumber("Intake/Pivot D", IntakeConstants.PIVOT_D);
        
        // Check if PID values changed
        if (p != pivotPIDController.getP() || 
            i != pivotPIDController.getI() || 
            d != pivotPIDController.getD()) {
            pivotPIDController.setPID(p, i, d);
        }
        
        // Control pivot position if enabled
        if (positionControlEnabled) {
            double output = pivotPIDController.calculate(getPivotAngle(), targetAngle);
            
            // Apply output limits
            if (output > IntakeConstants.MAX_PIVOT_OUTPUT) {
                output = IntakeConstants.MAX_PIVOT_OUTPUT;
            } else if (output < -IntakeConstants.MAX_PIVOT_OUTPUT) {
                output = -IntakeConstants.MAX_PIVOT_OUTPUT;
            }
            
            pivotMotor.set(output);
        }
        
        // Update dashboard with current values
        SmartDashboard.putNumber("Intake/Current Angle", getPivotAngle());
        SmartDashboard.putNumber("Intake/Target Angle", targetAngle);
        SmartDashboard.putNumber("Intake/Absolute Encoder", getAbsoluteEncoderAngle());
        SmartDashboard.putBoolean("Intake/At Target Position", atTargetPosition());
        SmartDashboard.putBoolean("Intake/Position Control", positionControlEnabled);
    }
    
    /**
     * Get the current angle of the pivot.
     * @return The pivot angle in degrees
     */
    public double getPivotAngle() {
        return pivotEncoder.getPosition();
    }
    
    /**
     * Get the absolute encoder angle.
     * @return The absolute encoder angle in degrees
     */
    public double getAbsoluteEncoderAngle() {
        // Convert from rotations (0-1) to degrees (0-360)
        double angle = absoluteEncoder.get() * 360.0;
        // Apply offset to match robot orientation
        angle = (angle + IntakeConstants.ABSOLUTE_ENCODER_OFFSET) % 360.0;
        return angle;
    }
    
    /**
     * Reset the pivot encoder based on the absolute encoder.
     */
    public void resetPivotEncoder() {
        // Set the pivot encoder position based on the absolute encoder
        pivotEncoder.setPosition(getAbsoluteEncoderAngle());
    }
    
    /**
     * Set the intake pivot to a specific angle.
     * @param angle The target angle in degrees
     */
    public void setTargetAngle(double angle) {
        // Constrain to valid range
        if (angle < IntakeConstants.MIN_ANGLE) {
            angle = IntakeConstants.MIN_ANGLE;
        } else if (angle > IntakeConstants.MAX_ANGLE) {
            angle = IntakeConstants.MAX_ANGLE;
        }
        
        targetAngle = angle;
        
        // Reset PID controller to avoid integral windup
        pivotPIDController.reset();
        
        // Enable position control
        positionControlEnabled = true;
    }
    
    /**
     * Check if the intake is at the target position.
     * @return True if at target position, false otherwise
     */
    public boolean atTargetPosition() {
        return pivotPIDController.atSetpoint();
    }
    
    /**
     * Directly set the pivot motor power.
     * @param power The motor power (-1.0 to 1.0)
     */
    public void setPivotPower(double power) {
        // Disable position control when manually controlling
        positionControlEnabled = false;
        
        // Limit power
        if (power > IntakeConstants.MAX_PIVOT_OUTPUT) {
            power = IntakeConstants.MAX_PIVOT_OUTPUT;
        } else if (power < -IntakeConstants.MAX_PIVOT_OUTPUT) {
            power = -IntakeConstants.MAX_PIVOT_OUTPUT;
        }
        
        pivotMotor.set(power);
    }
    
    /**
     * Set the intake motor to collect.
     * @param speed The speed to run the intake (-1.0 to 1.0)
     */
    public void setIntakeSpeed(double speed) {
        // Limit speed
        if (speed > 1.0) {
            speed = 1.0;
        } else if (speed < -1.0) {
            speed = -1.0;
        }
        
        intakeMotor.set(speed);
    }
    
    /**
     * Stop the intake motor.
     */
    public void stopIntake() {
        intakeMotor.set(0);
    }
    
    /**
     * Stop the pivot motor and disable position control.
     */
    public void stopPivot() {
        positionControlEnabled = false;
        pivotMotor.set(0);
    }
    
    /**
     * Move the intake to the ground pickup position.
     */
    public void setToGroundPickup() {
        setTargetAngle(IntakeConstants.GROUND_PICKUP_ANGLE);
    }
    
    /**
     * Move the intake to the stowed position.
     */
    public void setToStowed() {
        setTargetAngle(IntakeConstants.STOWED_ANGLE);
    }
    
    /**
     * Move the intake to the human player station position.
     */
    public void setToHumanPlayerStation() {
        setTargetAngle(IntakeConstants.HUMAN_PLAYER_ANGLE);
    }
    
    /**
     * Move the intake to the scoring position.
     */
    public void setToScoring() {
        setTargetAngle(IntakeConstants.SCORING_ANGLE);
    }
}