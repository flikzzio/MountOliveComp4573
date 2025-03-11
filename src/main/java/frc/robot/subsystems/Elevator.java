package frc.robot.subsystems;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Elevator extends SubsystemBase {
    private final SparkMax elevatorMotor1;
    private final SparkMax elevatorMotor2;
    private final RelativeEncoder elevatorEncoder;
    


    public Elevator() {
    elevatorMotor1 = new SparkMax(5, MotorType.kBrushless);
    elevatorEncoder = elevatorMotor1.getEncoder();
    elevatorMotor2 = new SparkMax(6, MotorType.kBrushless);

    }       

    public double getElevatorHeight() {
        return -elevatorEncoder.getPosition();
    }

    public void moveElevator(double speed) {
        elevatorMotor1.set(speed);
        elevatorMotor2.set(speed);
        System.out.println("Elevator height: " + getElevatorHeight());
    }
    public void stopElevator() {
        elevatorMotor1.set(0);
        elevatorMotor2.set(0);
    }
    public void moveElevatorUp() {
        moveElevator(-0.3);
    }
    public void moveElevatorDown() {
        moveElevator(0.2);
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
    


