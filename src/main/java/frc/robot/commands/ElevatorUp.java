package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Elevator;

public class ElevatorUp extends Command {
    private final Elevator elevator;
    private double setpoint = 0.0;
    
    public ElevatorUp(Elevator elevator) {
        this.elevator = elevator;     
        this.setpoint = 100.0;
        addRequirements(elevator);
    }
    public ElevatorUp(Elevator elevator, double setpoint) {
        this.elevator = elevator;
        this.setpoint = setpoint;
        addRequirements(elevator);
        }

    @Override
    public void execute() {
        if(setpoint == 100.0) {
            elevator.moveElevatorUp();
        } else if(setpoint > elevator.getElevatorHeight()) {
            elevator.moveElevatorUp();
        }
        else {
            end(true);
        }
    }

    @Override
    public void end(boolean interrupted) {
        elevator.stopElevator();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
    
}
