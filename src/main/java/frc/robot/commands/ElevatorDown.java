package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Elevator;

public class ElevatorDown extends Command {
    private final Elevator elevator;
    public ElevatorDown(Elevator elevator) {
        this.elevator = elevator;     
        addRequirements(elevator);
    }

    @Override
    public void execute() {
        elevator.moveElevatorDown();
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
