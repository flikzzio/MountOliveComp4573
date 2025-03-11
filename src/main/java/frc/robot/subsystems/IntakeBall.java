package frc.robot.subsystems;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class IntakeBall extends SubsystemBase {
    private final SparkMax intakeBallMotor1;
    public IntakeBall() {
        intakeBallMotor1 = new SparkMax(55, MotorType.kBrushless);
    }
    public void moveIntake(double speed) {
        intakeBallMotor1.set(speed);
    }
    public void stopIntake() {
        intakeBallMotor1.set(0);
    }
    public void intakeBallIn() {
        moveIntake(-0.25);
    }
    public void intakeBallOut() {
        moveIntake(0.25);
    }
}
