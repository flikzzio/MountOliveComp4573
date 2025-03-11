package frc.robot.subsystems;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Intake extends SubsystemBase {
    private final SparkMax intakeMotor1;
    public Intake() {
        intakeMotor1 = new SparkMax(1, MotorType.kBrushless);
    }
    public void moveIntake(double speed) {
        intakeMotor1.set(speed);
    }
    public void stopIntake() {
        intakeMotor1.set(0);
    }
    public void intakeIn() {
        moveIntake(-0.25);
    }
    public void intakeOut() {
        moveIntake(0.15);
    }
}
