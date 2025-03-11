package frc.robot.subsystems;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class BallAngle extends SubsystemBase {
    private final SparkMax AngleMotor1;
    private final RelativeEncoder AngleEncoder;
    private final PIDController pidController = new PIDController(0.1, 0, 0);
    private static final double MAX_HEIGHT = 38.0; 
    private static final double MIN_HEIGHT = 0.0;
    private static final double MAX_OUTPUT = 1.0;
    private static final double MIN_OUTPUT = -1.0;


    public BallAngle() {
    AngleMotor1 = new SparkMax(9, MotorType.kBrushless);
    AngleEncoder = AngleMotor1.getEncoder();
    //limitSwitch = new DigitalInput(7);
    //SmartDashboard.putBoolean("Limit Switch", limitSwitch.get());
    pidController.setTolerance(0.5);

    }       

    public double getAngleHeight() {
        return AngleEncoder.getPosition();
    }

    public void moveAngle(double speed) {
        AngleMotor1.set(speed);
        System.out.println("Climb height: " + getAngleHeight());
    }
    public void stopAngle() {
        AngleMotor1.set(0);
    }
    public void BallAngleUp() {
        moveAngle(-0.2);
    }
    public void BallAngleDown() {
        moveAngle(0.2);
    }
    /* public double getElevatorEncoder() {
        return elevatorEncoder;
    }
    public void setElevatorPosition(double setpoint) {
        setpoint = Math.max(MIN_HEIGHT, Math.min(MAX_HEIGHT, setpoint));
        double output = pidController.calculate(elevatorEncoder, setpoint);
        output = Math.max(MIN_OUTPUT, Math.min(MAX_OUTPUT, output));
        
        elevatorMotor1.set(output);
        elevatorMotor2.set(output); 
        
    
        SmartDashboard.putNumber("Elevator Setpoint", setpoint);
        SmartDashboard.putNumber("Elevator Position", elevatorEncoder);
        SmartDashboard.putNumber("Elevator Output", output);
    }
        */
   /*  public void resetEncoder() {
        if (!limitSwitch.get()) { // If switch is pressed
            elevatorMotor1.getEncoder().setPosition(0);
            SmartDashboard.putString("Encoder Reset", "Limit switch activated");
        }
    }*/
}
    


