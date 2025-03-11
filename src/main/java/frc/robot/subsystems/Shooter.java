package frc.robot.subsystems;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Shooter extends SubsystemBase {
    private final SparkMax shooterMotor1;
    private final SparkMax shooterMotor2;  
    public Shooter() {
        shooterMotor1 = new SparkMax(2, MotorType.kBrushless);
        shooterMotor2 = new SparkMax(3, MotorType.kBrushless);
    }
    public void moveShooter(double speed, double multiplier) {
        shooterMotor1.set(speed);
        shooterMotor2.set(-speed*multiplier);
    }

    public void stopShooter() {
        shooterMotor1.set(0);
        shooterMotor2.set(0);
    }
    public void shooterIn() {
        moveShooter(0.125,1);
    }
    public void shooterOut() {
        moveShooter(-0.25,1);
    }
    public void troughShot(){
        moveShooter(0.25,0.2);
    }
    
}
