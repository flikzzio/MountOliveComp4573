package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.subsystems.Elevator;
import frc.robot.subsystems.IntakeSubsystem;

public class IntakeCommands {
    
    /**
     * Command to set the intake motor to collect.
     */
    public static class RunIntake extends Command {
        private final IntakeSubsystem intake;
        private final double speed;
        
        public RunIntake(IntakeSubsystem intake) {
            this(intake, IntakeConstants.INTAKE_SPEED);
        }
        
        public RunIntake(IntakeSubsystem intake, double speed) {
            this.intake = intake;
            this.speed = speed;
            addRequirements(intake);
        }
        
        @Override
        public void initialize() {
            intake.setIntakeSpeed(speed);
        }
        
        @Override
        public void end(boolean interrupted) {
            intake.stopIntake();
        }
        
        @Override
        public boolean isFinished() {
            return false; // Run until interrupted
        }
    }
    
    /**
     * Command to set the intake motor to eject.
     */
    public static class EjectIntake extends RunIntake {
        public EjectIntake(IntakeSubsystem intake) {
            super(intake, IntakeConstants.EJECT_SPEED);
        }
    }
    
    /**
     * Command to pivot the intake to a specific angle.
     */
    public static class PivotToAngle extends Command {
        private final IntakeSubsystem intake;
        private final double targetAngle;
        
        public PivotToAngle(IntakeSubsystem intake, double targetAngle) {
            this.intake = intake;
            this.targetAngle = targetAngle;
            addRequirements(intake);
        }
        
        @Override
        public void initialize() {
            intake.setTargetAngle(targetAngle);
        }
        
        @Override
        public boolean isFinished() {
            return intake.atTargetPosition();
        }
    }
    
    /**
     * Command to move the intake to the ground pickup position.
     */
    public static class PivotToGroundPickup extends PivotToAngle {
        public PivotToGroundPickup(IntakeSubsystem intake) {
            super(intake, IntakeConstants.GROUND_PICKUP_ANGLE);
        }
    }
    
    /**
     * Command to move the intake to the stowed position.
     */
    public static class PivotToStowed extends PivotToAngle {
        public PivotToStowed(IntakeSubsystem intake) {
            super(intake, IntakeConstants.STOWED_ANGLE);
        }
    }
    
    /**
     * Command to move the intake to the human player station position.
     */
    public static class PivotToHumanPlayerStation extends PivotToAngle {
        public PivotToHumanPlayerStation(IntakeSubsystem intake) {
            super(intake, IntakeConstants.HUMAN_PLAYER_ANGLE);
        }
    }
    
    /**
     * Command to move the intake to the scoring position.
     */
    public static class PivotToScoring extends PivotToAngle {
        public PivotToScoring(IntakeSubsystem intake) {
            super(intake, IntakeConstants.SCORING_ANGLE);
        }
    }
    
    /**
     * Command for ground intake sequence.
     */
    public static Command groundIntakeSequence(IntakeSubsystem intake) {
        return Commands.sequence(
            new PivotToGroundPickup(intake),
            new RunIntake(intake).withTimeout(2.0),
            new PivotToStowed(intake)
        );
    }
    
    /**
     * Command for human player station intake sequence.
     */
    public static Command humanPlayerIntakeSequence(IntakeSubsystem intake) {
        return Commands.sequence(
            new PivotToHumanPlayerStation(intake),
            new RunIntake(intake).withTimeout(2.0),
            new PivotToStowed(intake)
        );
    }
    
    /**
     * Command for scoring sequence.
     */
    public static Command scoreSequence(IntakeSubsystem intake) {
        return Commands.sequence(
            new PivotToScoring(intake),
            new EjectIntake(intake).withTimeout(1.0),
            new PivotToStowed(intake)
        );
    }
    
    /**
     * Command for coordinated intake and elevator movement.
     */
    public static Command coordinatedIntakeAndElevator(
            IntakeSubsystem intake, 
            Elevator elevator, 
            double intakeAngle, 
            double elevatorSetpoint) {
        
        return new ParallelCommandGroup(
            new PivotToAngle(intake, intakeAngle),
            Commands.run(() -> elevator.setElevatorHeight(elevatorSetpoint), elevator)
                .until(() -> Math.abs(elevator.getElevatorHeight() - elevatorSetpoint) < 1.0)
        );
    }
    
    /**
     * Command for high goal scoring sequence.
     */
    public static Command highGoalSequence(IntakeSubsystem intake, Elevator elevator) {
        return new SequentialCommandGroup(
            // Move elevator up and pivot intake to scoring position
            coordinatedIntakeAndElevator(
                intake, 
                elevator, 
                IntakeConstants.SCORING_ANGLE, 
                ElevatorConstants.HIGH_SETPOINT
            ),
            // Wait until both subsystems reach their targets
            new WaitUntilCommand(() -> 
                intake.atTargetPosition() && 
                Math.abs(elevator.getElevatorHeight() - ElevatorConstants.HIGH_SETPOINT) < 1.0
            ),
            // Eject the game piece
            new EjectIntake(intake).withTimeout(1.0),
            // Return to stowed position
            new ParallelCommandGroup(
                new PivotToStowed(intake),
                Commands.runOnce(() -> elevator.setElevatorHeight(ElevatorConstants.LOW_SETPOINT), elevator)
            )
        );
    }
    
    /**
     * Command for mid goal scoring sequence.
     */
    public static Command midGoalSequence(IntakeSubsystem intake, Elevator elevator) {
        return new SequentialCommandGroup(
            // Move elevator to mid position and pivot intake
            coordinatedIntakeAndElevator(
                intake, 
                elevator, 
                IntakeConstants.SCORING_ANGLE, 
                ElevatorConstants.MID_SETPOINT
            ),
            // Wait until both subsystems reach their targets
            new WaitUntilCommand(() -> 
                intake.atTargetPosition() && 
                Math.abs(elevator.getElevatorHeight() - ElevatorConstants.MID_SETPOINT) < 1.0
            ),
            // Eject the game piece
            new EjectIntake(intake).withTimeout(1.0),
            // Return to stowed position
            new ParallelCommandGroup(
                new PivotToStowed(intake),
                Commands.runOnce(() -> elevator.setElevatorHeight(ElevatorConstants.LOW_SETPOINT), elevator)
            )
        );
    }
    
    /**
     * Command for low goal scoring sequence.
     */
    public static Command lowGoalSequence(IntakeSubsystem intake, Elevator elevator) {
        return new SequentialCommandGroup(
            // Keep elevator low and pivot intake
            coordinatedIntakeAndElevator(
                intake, 
                elevator, 
                IntakeConstants.SCORING_ANGLE, 
                ElevatorConstants.LOW_SETPOINT
            ),
            // Eject the game piece
            new EjectIntake(intake).withTimeout(1.0),
            // Return to stowed position
            new PivotToStowed(intake)
        );
    }
}