// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.io.File;
import java.util.List;
import java.util.Stack;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.motorcontrol.Spark;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ParallelRaceGroup;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.AlignToAprilTagCommand;
import frc.robot.commands.ElevatorDown;
import frc.robot.commands.ElevatorUp;
import frc.robot.commands.IntakeBallIn;
import frc.robot.commands.IntakeBallOut;
import frc.robot.commands.IntakeIn;
import frc.robot.commands.IntakeSequence;
import frc.robot.commands.OuttakeSequence;
import frc.robot.commands.ReverseIntakeSequence;
import frc.robot.commands.ShooterIn;
import frc.robot.commands.ShooterOut;
import frc.robot.commands.TroughShot;
import frc.robot.subsystems.AprilTagLogger;
import frc.robot.subsystems.BallAngle;
import frc.robot.subsystems.Elevator;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.IntakeBall;
import frc.robot.subsystems.LaserCANSubsystem;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;
import swervelib.SwerveInputStream;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a "declarative" paradigm, very
 * little robot logic should actually be handled in the {@link Robot} periodic methods (other than the scheduler calls).
 * Instead, the structure of the robot (including subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer
{

    // Enhanced BlinkinSubsystem
    public class BlinkinSubsystem extends SubsystemBase {
      // The REV Blinkin is controlled using a Spark PWM output
      private final Spark m_blinkin;
      
      // PWM port the Blinkin is connected to
      private static final int BLINKIN_PORT = 0;
      
      // Stack to track pattern history for nested commands
      private final Stack<Double> patternStack = new Stack<>();
      
      // Current pattern
      private double currentPattern = SOLID_RED;
      
      // Pattern values for the Blinkin
      // Source: http://www.revrobotics.com/content/docs/REV-11-1105-UM.pdf
      
      // Solid colors
      public static final double SOLID_RED = 0.61;
      public static final double SOLID_GREEN = 0.77;
      public static final double SOLID_BLUE = 0.87;
      public static final double SOLID_YELLOW = 0.69;
      public static final double SOLID_VIOLET = 0.91;
      public static final double SOLID_WHITE = 0.93;
      
      // Flashing patterns
      public static final double FLASHING_RED = -0.11;     // Strobe Red
      public static final double FLASHING_BLUE = -0.09;    // Strobe Blue
      public static final double FLASHING_GOLD = -0.07;    // Strobe Gold
      public static final double FLASHING_WHITE = -0.05;   // Strobe White
      
      // Breathing patterns
      public static final double BREATH_RED = -0.17;       // Breath Red
      public static final double BREATH_BLUE = -0.15;      // Breath Blue
      public static final double BREATH_GRAY = -0.13;      // Breath Gray
      
      // Heartbeat patterns
      public static final double HEARTBEAT_RED = -0.25;    // Heartbeat Red
      public static final double HEARTBEAT_BLUE = -0.23;   // Heartbeat Blue
      public static final double HEARTBEAT_WHITE = -0.21;  // Heartbeat White
      public static final double HEARTBEAT_GRAY = -0.19;   // Heartbeat Gray
      
      // Special patterns
      public static final double RAINBOW = -0.99;          // Rainbow with Glitter
      public static final double COLOR_WAVES = -0.41;      // Color Waves
      public static final double CONFETTI = -0.87;         // Confetti
      public static final double TWINKLES = -0.51;         // Twinkles
      public static final double FIRE = -0.59;             // Fire
      
      // Function-specific colors (for subsystem states)
      public static final double ELEVATOR_COLOR = SOLID_VIOLET;
      public static final double SHOOTER_IN_COLOR = SOLID_GREEN;
      public static final double SHOOTER_OUT_COLOR = FLASHING_RED;
      public static final double INTAKE_COLOR = SOLID_BLUE;
      public static final double ALIGNMENT_COLOR = FLASHING_BLUE;
      public static final double TROUGH_SHOT_COLOR = HEARTBEAT_RED;
      public static final double INTAKE_SEQUENCE_COLOR = COLOR_WAVES;
      public static final double REVERSE_INTAKE_COLOR = BREATH_RED;
      public static final double OUTTAKE_COLOR = FLASHING_GOLD;
      
      /**
       * Creates a new BlinkinSubsystem.
       */
      public BlinkinSubsystem() {
        m_blinkin = new Spark(BLINKIN_PORT);
        // Initialize with solid red
        setPattern(SOLID_RED);
      }
      
      /**
       * Set LED pattern based on preset values
       * @param pattern The pattern value to set
       */
      public void setPattern(double pattern) {
        currentPattern = pattern;
        m_blinkin.set(pattern);
      }
      
      /**
       * Get the current LED pattern value
       * @return The current pattern value
       */
      public double getCurrentPattern() {
        return currentPattern;
      }
      
      /**
       * Save the current pattern to the stack
       */
      public void savePreviousPattern() {
        patternStack.push(currentPattern);
      }
      
      /**
       * Restore the previous pattern from the stack
       */
      public void restorePreviousPattern() {
        if (!patternStack.isEmpty()) {
          setPattern(patternStack.pop());
        } else {
          // Default to solid red if stack is empty
          setPattern(SOLID_RED);
        }
      }
      
      /**
       * Set LEDs to flashing red
       */
      public void setFlashingRed() {
        setPattern(FLASHING_RED);
      }
      
      /**
       * Set LEDs to solid red
       */
      public void setSolidRed() {
        setPattern(SOLID_RED);
      }
      
      /**
       * Set LEDs to heartbeat red
       */
      public void setHeartbeatRed() {
        setPattern(HEARTBEAT_RED);
      }
      
      /**
       * Set LEDs to rainbow pattern
       */
      public void setRainbow() {
        setPattern(RAINBOW);
      }
    
      @Override
      public void periodic() {
        // This method will be called once per scheduler run
      }
    }
    
    // BlinkinCommands utility class
    public class BlinkinCommands {
        /**
         * Creates a command that sets an LED pattern and restores previous pattern when done
         * 
         * @param blinkin The Blinkin subsystem
         * @param pattern The pattern value to set
         * @return A command that manages LED patterns
         */
        public static Command setTemporaryPattern(BlinkinSubsystem blinkin, double pattern) {
            return Commands.runOnce(() -> blinkin.setPattern(pattern), blinkin)
                    .finallyDo((interrupted) -> blinkin.restorePreviousPattern());
        }
        
        /**
         * Creates a command that sets an LED pattern for the duration of another command
         * 
         * @param command The command to run
         * @param blinkin The Blinkin subsystem
         * @param pattern The pattern value to set while the command runs
         * @return A combined command that handles both the original command and LED pattern
         */
        public static Command withLEDPattern(Command command, BlinkinSubsystem blinkin, double pattern) {
            return Commands.parallel(
                command,
                Commands.sequence(
                    Commands.runOnce(() -> {
                        blinkin.savePreviousPattern();
                        blinkin.setPattern(pattern);
                    }),
                    Commands.waitUntil(() -> command.isFinished()),
                    Commands.runOnce(() -> blinkin.restorePreviousPattern())
                )
            );
        }
    }

    private final Elevator elevator;
    private final BlinkinSubsystem m_blinkin;
    private final Shooter shooter;
    private final Intake intake;
    private final AprilTagLogger apriltaglogger;
    private final LaserCANSubsystem laserCANSubsystem;
    private final BallAngle ballAngle;
    private final SendableChooser<Command> autoChooser;
    private final TroughShot troughShot;
    private final IntakeBall intakeBall = new IntakeBall();

    
    Joystick controller2 = new Joystick(1);
    private final CommandXboxController commandController = new CommandXboxController(1);
   
    final CommandXboxController driverXbox = new CommandXboxController(0);
    // The robot's subsystems and commands are defined here...
    private final SwerveSubsystem drivebase = new SwerveSubsystem(new File(Filesystem.getDeployDirectory(), "swerve"));

    /**
     * Converts driver input into a field-relative ChassisSpeeds that is controlled by angular velocity.
     */
    SwerveInputStream driveAngularVelocity = SwerveInputStream.of(drivebase.getSwerveDrive(),
                                                                () -> driverXbox.getLeftY() * -1,
                                                                () -> driverXbox.getLeftX() * -1)
                                                            .withControllerRotationAxis(driverXbox::getRightX)
                                                            .deadband(OperatorConstants.DEADBAND)
                                                            .scaleTranslation(0.8)
                                                            .allianceRelativeControl(true);

    /**
     * Clone's the angular velocity input stream and converts it to a fieldRelative input stream.
     */
    SwerveInputStream driveDirectAngle = driveAngularVelocity.copy().withControllerHeadingAxis(driverXbox::getRightX,
                                                                                             driverXbox::getRightY)
                                                           .headingWhile(true);

    /**
     * Clone's the angular velocity input stream and converts it to a robotRelative input stream.
     */
    SwerveInputStream driveRobotOriented = driveAngularVelocity.copy().robotRelative(true)
                                                             .allianceRelativeControl(false);

    SwerveInputStream driveAngularVelocityKeyboard = SwerveInputStream.of(drivebase.getSwerveDrive(),
                                                                        () -> -driverXbox.getLeftY(),
                                                                        () -> -driverXbox.getLeftX())
                                                                    .withControllerRotationAxis(() -> driverXbox.getRawAxis(
                                                                        2))
                                                                    .deadband(OperatorConstants.DEADBAND)
                                                                    .scaleTranslation(0.8)
                                                                    .allianceRelativeControl(true);
    // Derive the heading axis with math!
    SwerveInputStream driveDirectAngleKeyboard     = driveAngularVelocityKeyboard.copy()
                                                                               .withControllerHeadingAxis(() ->
                                                                                                              Math.sin(
                                                                                                                  driverXbox.getRawAxis(
                                                                                                                      2) *
                                                                                                                  Math.PI) *
                                                                                                              (Math.PI *
                                                                                                               2),
                                                                                                          () ->
                                                                                                              Math.cos(
                                                                                                                  driverXbox.getRawAxis(
                                                                                                                      2) *
                                                                                                                  Math.PI) *
                                                                                                              (Math.PI *
                                                                                                               2))
                                                                               .headingWhile(true);

    /**
     * The container for the robot. Contains subsystems, OI devices, and commands.
     */
    public RobotContainer()
    {
        elevator = new Elevator();
        m_blinkin = new BlinkinSubsystem();
        shooter = new Shooter();
        intake = new Intake();
        apriltaglogger = new AprilTagLogger();
        laserCANSubsystem = new LaserCANSubsystem();
        ballAngle = new BallAngle();
        autoChooser = new SendableChooser<>();
        troughShot = new TroughShot(shooter);
        
        // Register named commands for PathPlanner
        registerNamedCommands();
        
        // Configure auto chooser after named commands are registered
        configureAutoChooser();
        m_blinkin.setFlashingRed();
        configureBindings();
        DriverStation.silenceJoystickConnectionWarning(true);

        CameraServer.startAutomaticCapture();
    }
    
    /**
     * Register named commands that can be used in PathPlanner
     */
    private void registerNamedCommands() {
        NamedCommands.registerCommand("PickUp", new ParallelRaceGroup(new IntakeSequence(intake, shooter, laserCANSubsystem),
         new WaitCommand(1.5)));
        NamedCommands.registerCommand("ScoreHigh", new ParallelRaceGroup(new ElevatorUp(elevator, 38),
        new WaitCommand(1.87)).andThen(new OuttakeSequence(intake, shooter, laserCANSubsystem).andThen(new ElevatorDown(elevator))));
        // NamedCommands.registerCommand("GyroSet", new GyroSet(drivebase));
        NamedCommands.registerCommand(("AlignRight"), new AlignToAprilTagCommand(drivebase, apriltaglogger, -1, true));
        NamedCommands.registerCommand(("AlignLeft"), new AlignToAprilTagCommand(drivebase, apriltaglogger, -1, false));
    }
    
    /**
     * Configure the autonomous command chooser with all available autos from PathPlanner
     */
    private void configureAutoChooser() {
        // Get all autonomous routines from PathPlanner
        List<String> autoNames = AutoBuilder.getAllAutoNames();
        
        if (!autoNames.isEmpty()) {
            boolean defaultSet = false;
            
            for (String autoName : autoNames) {
                // Use the SwerveSubsystem's getAutonomousCommand method to create the command
                Command autoCommand = drivebase.getAutonomousCommand(autoName);
                
                // Set the first auto as default, or specifically "New Auto" if it exists
                if (!defaultSet || autoName.equals("New Auto")) {
                    autoChooser.setDefaultOption(autoName, autoCommand);
                    defaultSet = true;
                } else {
                    autoChooser.addOption(autoName, autoCommand);
                }
            }
        } else {
            // If no autos are found, add a default "do nothing" command
            autoChooser.setDefaultOption("No Auto Available", Commands.none());
        }
        
        // Put the chooser on the dashboard
        SmartDashboard.putData("Auto Chooser", autoChooser);
    }

    /**
     * Use this method to define your trigger->command mappings with integrated LED effects
     */
    private void configureBindings()
    {
        // Operator Controls with LED integration
        
        // Button 1 - Elevator Up with purple color
        new JoystickButton(controller2, 1).whileTrue(
            Commands.parallel(
                new ElevatorUp(elevator),
                Commands.sequence(
                    Commands.runOnce(() -> {
                        m_blinkin.savePreviousPattern();
                        m_blinkin.setPattern(BlinkinSubsystem.ELEVATOR_COLOR);
                    }),
                    Commands.waitUntil(() -> false), // Keep pattern until command ends
                    Commands.runOnce(() -> m_blinkin.restorePreviousPattern())
                )
            )
        );
        
        // Button 5 - Shooter In with green color
        new JoystickButton(controller2, 5).whileTrue(
            Commands.parallel(
                new ShooterIn(shooter),
                Commands.sequence(
                    Commands.runOnce(() -> {
                        m_blinkin.savePreviousPattern();
                        m_blinkin.setPattern(BlinkinSubsystem.SHOOTER_IN_COLOR);
                    }),
                    Commands.waitUntil(() -> false), // Keep pattern until command ends
                    Commands.runOnce(() -> m_blinkin.restorePreviousPattern())
                )
            )
        );
        
        // Button 6 - Shooter Out with flashing red
        new JoystickButton(controller2, 6).whileTrue(
            Commands.parallel(
                new ShooterOut(shooter),
                Commands.sequence(
                    Commands.runOnce(() -> {
                        m_blinkin.savePreviousPattern();
                        m_blinkin.setPattern(BlinkinSubsystem.SHOOTER_OUT_COLOR);
                    }),
                    Commands.waitUntil(() -> false), // Keep pattern until command ends
                    Commands.runOnce(() -> m_blinkin.restorePreviousPattern())
                )
            )
        );
        
        // Button 4 - Intake In with blue color
        new JoystickButton(controller2, 4).whileTrue(
            Commands.parallel(
                new IntakeIn(intake),
                Commands.sequence(
                    Commands.runOnce(() -> {
                        m_blinkin.savePreviousPattern();
                        m_blinkin.setPattern(BlinkinSubsystem.INTAKE_COLOR);
                    }),
                    Commands.waitUntil(() -> false), // Keep pattern until command ends
                    Commands.runOnce(() -> m_blinkin.restorePreviousPattern())
                )
            )
        );
        
        // Button 3 - Trough Shot with heartbeat red
        new JoystickButton(controller2, 3).whileTrue(
            Commands.parallel(
                new TroughShot(shooter),
                Commands.sequence(
                    Commands.runOnce(() -> {
                        m_blinkin.savePreviousPattern();
                        m_blinkin.setPattern(BlinkinSubsystem.TROUGH_SHOT_COLOR);
                    }),
                    Commands.waitUntil(() -> false), // Keep pattern until command ends
                    Commands.runOnce(() -> m_blinkin.restorePreviousPattern())
                )
            )
        );
        // Button 7 - AprilTag Alignment with flashing blue
new JoystickButton(controller2, 7).whileTrue(
    Commands.parallel(
        new AlignToAprilTagCommand(drivebase, apriltaglogger, -1, true), // -1 indicates to find closest tag
        Commands.sequence(
            Commands.runOnce(() -> {
                m_blinkin.savePreviousPattern();
                m_blinkin.setPattern(BlinkinSubsystem.ALIGNMENT_COLOR);
            }),
            Commands.waitUntil(() -> false), // Keep pattern until command ends
            Commands.runOnce(() -> m_blinkin.restorePreviousPattern())
        )
    )
 ); 
 // Button 1 - Intake Ball In with flashing red pattern
commandController.button(3).whileTrue(
    Commands.parallel(
        new IntakeBallIn(intakeBall),
        Commands.sequence(
            Commands.runOnce(() -> {
                m_blinkin.savePreviousPattern();
                m_blinkin.setPattern(BlinkinSubsystem.OUTTAKE_COLOR);
            }),
            Commands.waitUntil(() -> false), // Keep pattern until command ends
            Commands.runOnce(() -> m_blinkin.restorePreviousPattern())
        )
    )
 );
 
 // Button 2 - Intake Ball Out with rainbow pattern
 commandController.button(2).whileTrue(
    Commands.parallel(
        new IntakeBallOut(intakeBall),
        Commands.sequence(
            Commands.runOnce(() -> {
                m_blinkin.savePreviousPattern();
                m_blinkin.setPattern(BlinkinSubsystem.RAINBOW);
            }),
            Commands.waitUntil(() -> false), // Keep pattern until command ends
            Commands.runOnce(() -> m_blinkin.restorePreviousPattern())
        )
    )
 );

        // POV Down - Elevator Down with purple color (same as elevator up)
        commandController.povDown().whileTrue(
            Commands.parallel(
                new ElevatorDown(elevator),
                Commands.sequence(
                    Commands.runOnce(() -> {
                        m_blinkin.savePreviousPattern();
                        m_blinkin.setPattern(BlinkinSubsystem.ELEVATOR_COLOR);
                    }),
                    Commands.waitUntil(() -> false), // Keep pattern until command ends
                    Commands.runOnce(() -> m_blinkin.restorePreviousPattern())
                )
            )
        );
            
        // Left Trigger - Reverse Intake Sequence with breathing red
        commandController.leftTrigger(0.25).whileTrue(
            Commands.parallel(
                new ReverseIntakeSequence(intake, shooter, laserCANSubsystem),
                Commands.sequence(
                    Commands.runOnce(() -> {
                        m_blinkin.savePreviousPattern();
                        m_blinkin.setPattern(BlinkinSubsystem.REVERSE_INTAKE_COLOR);
                    }),
                    Commands.waitUntil(() -> false), // Keep pattern until command ends
                    Commands.runOnce(() -> m_blinkin.restorePreviousPattern())
                )
            )
        );

        // Right Trigger -  Intake Sequence with breathing red
            commandController.rightTrigger(0.25).whileTrue(
                Commands.parallel(
                new IntakeSequence(intake, shooter, laserCANSubsystem),
                    Commands.sequence(
                        Commands.runOnce(() -> {
                            m_blinkin.savePreviousPattern();
                            m_blinkin.setPattern(BlinkinSubsystem.REVERSE_INTAKE_COLOR);
                            }),
                        Commands.waitUntil(() -> false), // Keep pattern until command ends
                        Commands.runOnce(() -> m_blinkin.restorePreviousPattern())
                        )
                    )
                );

        // POV Up - ElevatorUp to 38 with outtake sequence, using gold flashing
        commandController.povUp().whileTrue(
            Commands.parallel(
                new ParallelRaceGroup(new ElevatorUp(elevator, 38),
                new WaitCommand(1.80)).andThen(new OuttakeSequence(intake, shooter, laserCANSubsystem)),
                Commands.sequence(
                    Commands.runOnce(() -> {
                        m_blinkin.savePreviousPattern();
                        m_blinkin.setPattern(BlinkinSubsystem.OUTTAKE_COLOR);
                    }),
                    Commands.waitUntil(() -> false), // Keep pattern until command ends
                    Commands.runOnce(() -> m_blinkin.restorePreviousPattern())
                )
            )
        );

        // POV Left - ElevatorUp to 18 with outtake sequence, using gold flashing
        commandController.povLeft().whileTrue(
            Commands.parallel(
                new ParallelRaceGroup(new ElevatorUp(elevator, 18),
                new WaitCommand(.7)).andThen(new OuttakeSequence(intake, shooter, laserCANSubsystem)),
                Commands.sequence(
                    Commands.runOnce(() -> {
                        m_blinkin.savePreviousPattern();
                        m_blinkin.setPattern(BlinkinSubsystem.OUTTAKE_COLOR);
                    }),
                    Commands.waitUntil(() -> false), // Keep pattern until command ends
                    Commands.runOnce(() -> m_blinkin.restorePreviousPattern())
                )
            )
        );
      
        // POV Right - ElevatorUp to 5 with outtake sequence, using gold flashing
        commandController.povRight().whileTrue(
            Commands.parallel(
                new ParallelRaceGroup(new ElevatorUp(elevator, 5),
                new WaitCommand(.3)).andThen(new OuttakeSequence(intake, shooter, laserCANSubsystem)),
                Commands.sequence(
                    Commands.runOnce(() -> {
                        m_blinkin.savePreviousPattern();
                        m_blinkin.setPattern(BlinkinSubsystem.OUTTAKE_COLOR);
                    }),
                    Commands.waitUntil(() -> false), // Keep pattern until command ends
                    Commands.runOnce(() -> m_blinkin.restorePreviousPattern())
                )
            )
        );

        // Driver Controls - Only integrate LEDs for significant actions
        
        // A button - Zero gyro with a quick rainbow pattern
        driverXbox.a().onTrue(
            Commands.sequence(
                Commands.runOnce(() -> {
                    m_blinkin.savePreviousPattern();
                    m_blinkin.setPattern(BlinkinSubsystem.RAINBOW);
                }),
                Commands.runOnce(drivebase::zeroGyro),
                Commands.waitSeconds(0.5),  // Show rainbow briefly
                Commands.runOnce(() -> m_blinkin.restorePreviousPattern())
            )
        );
        
        // Left Bumper - Lock with twinkles pattern
        driverXbox.leftBumper().whileTrue(
            Commands.parallel(
                Commands.runOnce(drivebase::lock, drivebase).repeatedly(),
                Commands.sequence(
                    Commands.runOnce(() -> {
                        m_blinkin.savePreviousPattern();
                        m_blinkin.setPattern(BlinkinSubsystem.TWINKLES);
                    }),
                    Commands.waitUntil(() -> false), // Keep pattern until command ends
                    Commands.runOnce(() -> m_blinkin.restorePreviousPattern())
                )
            )
        );
        
        // Start button - reset to default drive mode
        driverXbox.start().onTrue(
            Commands.sequence(
                Commands.runOnce(() -> {
                    m_blinkin.savePreviousPattern();
                    m_blinkin.setPattern(BlinkinSubsystem.CONFETTI);
                }),
                drivebase.driveFieldOriented(driveAngularVelocity),
                Commands.waitSeconds(0.5),
                Commands.runOnce(() -> m_blinkin.restorePreviousPattern())
            )
        );

        // Remaining driver controls kept as in original code
        Command driveFieldOrientedDirectAngle      = drivebase.driveFieldOriented(driveDirectAngle);
        Command driveFieldOrientedAnglularVelocity = drivebase.driveFieldOriented(driveAngularVelocity);
        Command driveRobotOrientedAngularVelocity  = drivebase.driveFieldOriented(driveRobotOriented);
        Command driveSetpointGen = drivebase.driveWithSetpointGeneratorFieldRelative(
            driveDirectAngle);
        Command driveFieldOrientedDirectAngleKeyboard      = drivebase.driveFieldOriented(driveDirectAngleKeyboard);
        Command driveFieldOrientedAnglularVelocityKeyboard = drivebase.driveFieldOriented(driveAngularVelocityKeyboard);
        Command driveSetpointGenKeyboard = drivebase.driveWithSetpointGeneratorFieldRelative(
            driveDirectAngleKeyboard);

        if (RobotBase.isSimulation())
        {
          drivebase.setDefaultCommand(driveFieldOrientedDirectAngleKeyboard);
        } else
        {
          drivebase.setDefaultCommand(driveFieldOrientedAnglularVelocity);
        }

        if (Robot.isSimulation())
        {
          driveDirectAngleKeyboard.driveToPose(() -> new Pose2d(new Translation2d(9, 3),
                                                                Rotation2d.fromDegrees(90)),
                                               new ProfiledPIDController(5,
                                                                         0,
                                                                         0,
                                                                         new Constraints(5,
                                                                                         3)),
                                               new ProfiledPIDController(5,
                                                                         0,
                                                                         0,
                                                                         new Constraints(
                                                                             Math.toRadians(
                                                                                 360),
                                                                             Math.toRadians(
                                                                                 90))));
          driverXbox.start().onTrue(Commands.runOnce(() -> drivebase.resetOdometry(new Pose2d(3, 3, new Rotation2d()))));
          driverXbox.button(1).whileTrue(drivebase.sysIdDriveMotorCommand());
          driverXbox.button(2).whileTrue(Commands.runEnd(() -> driveDirectAngleKeyboard.driveToPoseEnabled(true),
                                                         () -> driveDirectAngleKeyboard.driveToPoseEnabled(false)));

        }
        if (DriverStation.isTest())
        {
          drivebase.setDefaultCommand(driveFieldOrientedAnglularVelocity); // Overrides drive command above!

          driverXbox.x().whileTrue(Commands.runOnce(drivebase::lock, drivebase).repeatedly());
          driverXbox.y().whileTrue(drivebase.driveToDistanceCommand(1.0, 0.2));
          driverXbox.start().onTrue((Commands.runOnce(drivebase::zeroGyro)));
          driverXbox.back().whileTrue(drivebase.centerModulesCommand());
        }
    }

    /**
     * Use this to pass the autonomous command to the main {@link Robot} class.
     *
     * @return the command to run in autonomous
     */
    public Command getAutonomousCommand()
    {
        // Return the selected command from the chooser
        return autoChooser.getSelected();
        // return new AlignToAprilTagCommand(drivebase, apriltaglogger);
    }

    public void setMotorBrake(boolean brake)
    {
        drivebase.setMotorBrake(brake);
    }
    
    public void setLEDsBasedOnState(boolean isLowBattery, boolean hasError) {
        if (hasError) {
            // Flash red if there's an error
            m_blinkin.setPattern(BlinkinSubsystem.FLASHING_RED);
        } else if (isLowBattery) {
            // Heartbeat red for low battery
            m_blinkin.setPattern(BlinkinSubsystem.HEARTBEAT_RED);
        } else {
            // Otherwise, show solid red
            m_blinkin.setPattern(BlinkinSubsystem.SOLID_RED);
        }
    }
}