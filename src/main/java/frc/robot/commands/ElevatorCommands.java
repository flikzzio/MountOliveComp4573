package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.subsystems.ElevatorSubsystem;

public class ElevatorCommands {
    
    /**
     * Command to move the elevator to the bottom position
     * 
     * @param elevator The elevator subsystem
     * @return A command that moves the elevator to the bottom position
     */
    public static Command moveToBottom(ElevatorSubsystem elevator) {
        return new InstantCommand(() -> elevator.setBottom(), elevator)
               .andThen(new WaitUntilCommand(elevator::isAtSetpoint))
               .withName("MoveElevatorToBottom");
    }
    
    /**
     * Command to move the elevator to the low position
     * 
     * @param elevator The elevator subsystem
     * @return A command that moves the elevator to the low position
     */
    public static Command moveToLow(ElevatorSubsystem elevator) {
        return new InstantCommand(() -> elevator.setLow(), elevator)
               .andThen(new WaitUntilCommand(elevator::isAtSetpoint))
               .withName("MoveElevatorToLow");
    }
    
    /**
     * Command to move the elevator to the middle position
     * 
     * @param elevator The elevator subsystem
     * @return A command that moves the elevator to the middle position
     */
    public static Command moveToMiddle(ElevatorSubsystem elevator) {
        return new InstantCommand(() -> elevator.setMiddle(), elevator)
               .andThen(new WaitUntilCommand(elevator::isAtSetpoint))
               .withName("MoveElevatorToMiddle");
    }
    
    /**
     * Command to move the elevator to the top position
     * 
     * @param elevator The elevator subsystem
     * @return A command that moves the elevator to the top position
     */
    public static Command moveToTop(ElevatorSubsystem elevator) {
        return new InstantCommand(() -> elevator.setTop(), elevator)
               .andThen(new WaitUntilCommand(elevator::isAtSetpoint))
               .withName("MoveElevatorToTop");
    }
    
    /**
     * Command to move the elevator to a custom position
     * 
     * @param elevator The elevator subsystem
     * @param position The position setpoint
     * @return A command that moves the elevator to the specified position
     */
    public static Command moveToPosition(ElevatorSubsystem elevator, double position) {
        return new InstantCommand(() -> elevator.setElevatorPosition(position), elevator)
               .andThen(new WaitUntilCommand(elevator::isAtSetpoint))
               .withName("MoveElevatorToPosition");
    }
    
    /**
     * Command for manually controlling the elevator with a joystick
     * 
     * @param elevator The elevator subsystem
     * @param speedSupplier A supplier function that returns the speed value
     * @return A command for manual control
     */
    public static Command manualControl(ElevatorSubsystem elevator, java.util.function.DoubleSupplier speedSupplier) {
        return new RunCommand(
            () -> elevator.manualControl(speedSupplier.getAsDouble()),
            elevator
        ).withName("ManualElevatorControl");
    }
    
    /**
     * Command to home the elevator (reset to zero position)
     * 
     * @param elevator The elevator subsystem
     * @return A command that homes the elevator
     */
    public static Command homeElevator(ElevatorSubsystem elevator) {
        return new InstantCommand(elevator::resetEncoders, elevator)
               .withName("HomeElevator");
    }
}