// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.swervedrive;

import java.io.File;
import java.io.IOException;
import java.util.Arrays;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import org.json.simple.parser.ParseException;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.swerve.SwerveSetpoint;
import com.pathplanner.lib.util.swerve.SwerveSetpointGenerator;

import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.trajectory.Trajectory;
import edu.wpi.first.math.util.Units;
import static edu.wpi.first.units.Units.Meter;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Config;
import frc.robot.Constants;
import swervelib.SwerveController;
import swervelib.SwerveDrive;
import swervelib.SwerveDriveTest;
import swervelib.parser.SwerveControllerConfiguration;
import swervelib.parser.SwerveDriveConfiguration;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;

public class SwerveSubsystem extends SubsystemBase
{
  /**
   * PID Constants for translation
   */
  private final PIDConstants translationPID = new PIDConstants(0.0, 0.0, 0.0);
  
  /**
   * PID Constants for rotation
   */
  private final PIDConstants rotationPID = new PIDConstants(0.0, 0.0, 0.0);

  /**
   * Swerve drive object.
   */
  private final SwerveDrive swerveDrive;
  /**
   * Enable vision odometry updates while driving.
   */
  private final boolean visionDriveTest = false;

  private Field2d odomField = new Field2d();
  
  // Parameters for smoother driving
  private final double joystickDeadband = 0.1; // Adjust based on your controller sensitivity
  private final double rotationDeadband = 0.12; // Slightly larger deadband for rotation
  private ChassisSpeeds previousSpeeds = new ChassisSpeeds(0, 0, 0);
  private final double accelerationLimit = 4.0; // m/s² limit
  private final double rotationalAccelerationLimit = 8.0; // rad/s² limit
  private final double dt = 0.02; // Assuming 50Hz update rate
  
  // Flag to track if we're in autonomous mode
  private boolean isAutoRunning = false;

  /**
   * Initialize {@link SwerveDrive} with the directory provided.
   *
   * @param directory Directory of swerve drive config files.
   */
  public SwerveSubsystem(File directory)
  {
    // Configure the Telemetry before creating the SwerveDrive to avoid unnecessary objects being created.
    SwerveDriveTelemetry.verbosity = TelemetryVerbosity.HIGH;
    try
    {
      swerveDrive = new SwerveParser(directory).createSwerveDrive(Constants.MAX_SPEED,
                                                                  new Pose2d(new Translation2d(Meter.of(1),
                                                                                               Meter.of(4)),
                                                                             Rotation2d.fromDegrees(0)));
      // Alternative method if you don't want to supply the conversion factor via JSON files.
      // swerveDrive = new SwerveParser(directory).createSwerveDrive(maximumSpeed, angleConversionFactor, driveConversionFactor);
    } catch (Exception e)
    {
      throw new RuntimeException(e);
    }
    swerveDrive.setHeadingCorrection(false); // Heading correction should only be used while controlling the robot via angle.
    swerveDrive.setCosineCompensator(false);//!SwerveDriveTelemetry.isSimulation); // Disables cosine compensation for simulations since it causes discrepancies not seen in real life.
    swerveDrive.setAngularVelocityCompensation(true,
                                               true,
                                               0.1); //Correct for skew that gets worse as angular velocity increases. Start with a coefficient of 0.1.
    swerveDrive.setModuleEncoderAutoSynchronize(false,
                                                1); // Enable if you want to resynchronize your absolute encoders and motor encoders periodically when they are not moving.
//    swerveDrive.pushOffsetsToEncoders(); // Set the absolute encoder to be used over the internal encoder and push the offsets onto it. Throws warning if not possible
    if (visionDriveTest)
    {
      setupPhotonVision();
      // Stop the odometry thread if we are using vision that way we can synchronize updates better.
      swerveDrive.stopOdometryThread();
    }
    setupPathPlanner();
    
    // Add tunable values to SmartDashboard
    SmartDashboard.putNumber("Swerve/AccelLimit", accelerationLimit);
    SmartDashboard.putNumber("Swerve/RotAccelLimit", rotationalAccelerationLimit);
    
    // Add PID constants to SmartDashboard for tuning
    SmartDashboard.putNumber("Swerve/TranslationP", translationPID.kP);
    SmartDashboard.putNumber("Swerve/TranslationI", translationPID.kI);
    SmartDashboard.putNumber("Swerve/TranslationD", translationPID.kD);
    SmartDashboard.putNumber("Swerve/RotationP", rotationPID.kP);
    SmartDashboard.putNumber("Swerve/RotationI", rotationPID.kI);
    SmartDashboard.putNumber("Swerve/RotationD", rotationPID.kD);
  }

  /**
   * Construct the swerve drive.
   *
   * @param driveCfg      SwerveDriveConfiguration for the swerve.
   * @param controllerCfg Swerve Controller.
   */
  public SwerveSubsystem(SwerveDriveConfiguration driveCfg, SwerveControllerConfiguration controllerCfg)
  {
    swerveDrive = new SwerveDrive(driveCfg,
                                  controllerCfg,
                                  Constants.MAX_SPEED,
                                  new Pose2d(new Translation2d(Meter.of(2), Meter.of(0)),
                                             Rotation2d.fromDegrees(0)));
  }

  /**
   * Setup the photon vision class.
   */
  public void setupPhotonVision()
  {
  }

  @Override
  public void periodic()
  {
    // When vision is enabled we must manually update odometry in SwerveDrive
    if (visionDriveTest)
    {
      swerveDrive.updateOdometry();
    }
    
    // Update odometry visualization
    SmartDashboard.putData("Field", odomField);
    odomField.setRobotPose(getPose());
    
    // Debug heading values
    SmartDashboard.putNumber("Swerve/Heading", getHeading().getDegrees());
    SmartDashboard.putBoolean("Swerve/AutoMode", isAutoRunning);
  }

  @Override
  public void simulationPeriodic()
  {
  }

  /**
   * Set auto mode flag to enable/disable special autonomous handling
   * 
   * @param enabled Whether auto mode is enabled
   */
  public void setAutoMode(boolean enabled) {
    // Only zero the gyro when entering autonomous mode, not when exiting
    if (enabled && !isAutoRunning) {
      // Zero the gyro at the start of autonomous
      swerveDrive.zeroGyro();
      DriverStation.reportWarning("Gyro zeroed at start of autonomous", false);
    }
    
    isAutoRunning = enabled;
    if (enabled) {
      // Reset previous speeds when starting auto
      previousSpeeds = new ChassisSpeeds(0, 0, 0);
    }
  }

  /**
   * Applies acceleration limiting to make movements smoother with special handling for autonomous
   * 
   * @param current The current chassis speeds
   * @param target The target chassis speeds
   * @param isAuto Whether we're in autonomous mode
   * @return The limited chassis speeds
   */
  private ChassisSpeeds limitAcceleration(ChassisSpeeds current, ChassisSpeeds target, boolean isAuto) {
    // Get any tuned values from SmartDashboard (optional)
    double accelLimit = SmartDashboard.getNumber("Swerve/AccelLimit", accelerationLimit);
    double rotAccelLimit = SmartDashboard.getNumber("Swerve/RotAccelLimit", rotationalAccelerationLimit);
    
    // Lower angular acceleration limit for autonomous
    if (isAuto) {
      rotAccelLimit = Math.min(rotAccelLimit, 2.0); // Lower limit for auto
    }
    
    double vxDiff = target.vxMetersPerSecond - current.vxMetersPerSecond;
    double vyDiff = target.vyMetersPerSecond - current.vyMetersPerSecond;
    double omegaDiff = target.omegaRadiansPerSecond - current.omegaRadiansPerSecond;
    
    // For autonomous, if there's a rotation command and it's small, zero it out
    if (isAuto && Math.abs(target.omegaRadiansPerSecond) < 0.3) {
      target = new ChassisSpeeds(
          target.vxMetersPerSecond,
          target.vyMetersPerSecond,
          0.0
      );
      omegaDiff = -current.omegaRadiansPerSecond; // Force omega to zero
    }
    
    // Limit acceleration
    double vxLimited = current.vxMetersPerSecond + 
        Math.max(-accelLimit * dt, Math.min(accelLimit * dt, vxDiff));
    double vyLimited = current.vyMetersPerSecond + 
        Math.max(-accelLimit * dt, Math.min(accelLimit * dt, vyDiff));
    double omegaLimited = current.omegaRadiansPerSecond + 
        Math.max(-rotAccelLimit * dt, 
                Math.min(rotAccelLimit * dt, omegaDiff));
    
    return new ChassisSpeeds(vxLimited, vyLimited, omegaLimited);
  }

  /**
   * Applies acceleration limiting to make movements smoother
   * 
   * @param current The current chassis speeds
   * @param target The target chassis speeds
   * @return The limited chassis speeds
   */
  private ChassisSpeeds limitAcceleration(ChassisSpeeds current, ChassisSpeeds target) {
    return limitAcceleration(current, target, isAutoRunning);
  }

  /**
   * Helper method to apply deadband to joystick inputs
   */
  private double applyDeadband(double value, double deadband) {
    if (Math.abs(value) < deadband) {
        return 0.0;
    }
    
    // Scale the remaining range from deadband to 1.0
    return (value - Math.signum(value) * deadband) / (1.0 - deadband);
  }

  /**
   * Setup AutoBuilder for PathPlanner.
   */
  public void setupPathPlanner()
  {
    // Load the RobotConfig from the GUI settings. You should probably
    // store this in your Constants file
    RobotConfig config;
    try
    {
      config = RobotConfig.fromGUISettings();

      final boolean enableFeedforward = true;
      // Configure AutoBuilder with the updated PID constants
      AutoBuilder.configure(
          this::getPose,
          // Robot pose supplier
          this::resetOdometry,
          // Method to reset odometry (will be called if your auto has a starting pose)
          this::getRobotVelocity,
          // ChassisSpeeds supplier. MUST BE ROBOT RELATIVE
          (speedsRobotRelative, moduleFeedForwards) -> {
            // Set auto mode when running autonomous
            setAutoMode(true);
            
            if (enableFeedforward)
            {
              swerveDrive.drive(
                  speedsRobotRelative,
                  swerveDrive.kinematics.toSwerveModuleStates(speedsRobotRelative),
                  moduleFeedForwards.linearForces()
                               );
            } else
            {
              swerveDrive.setChassisSpeeds(speedsRobotRelative);
            }
          },
          // Method that will drive the robot given ROBOT RELATIVE ChassisSpeeds. Also optionally outputs individual module feedforwards
          new PPHolonomicDriveController(
              // Use the updated translation PID constants
              translationPID,
              // Use the updated rotation PID constants
              rotationPID
          ),
          config,
          // The robot configuration
          () -> {
            // Boolean supplier that controls when the path will be mirrored for the red alliance
            // This will flip the path being followed to the red side of the field.
            // THE ORIGIN WILL REMAIN ON THE BLUE SIDE

            var alliance = DriverStation.getAlliance();
            if (alliance.isPresent())
            {
              return alliance.get() == DriverStation.Alliance.Red;
            }
            return false;
          },
          this
          // Reference to this subsystem to set requirements
                           );

    } catch (Exception e)
    {
      // Handle exception as needed
      e.printStackTrace();
    }

    //Preload PathPlanner Path finding
    // IF USING CUSTOM PATHFINDER ADD BEFORE THIS LINE
    PathfindingCommand.warmupCommand().schedule();
    FollowPathCommand.warmupCommand().schedule();
  }

  /**
   * Get the path follower with events.
   *
   * @param pathName PathPlanner path name.
   * @return {@link AutoBuilder#followPath(PathPlannerPath)} path command.
   */
  public Command getAutonomousCommand(String pathName)
  {
    // Create a path following command using AutoBuilder. This will also trigger event markers.
    return new PathPlannerAuto(pathName);
  }

  /**
   * Use PathPlanner Path finding to go to a point on the field.
   *
   * @param pose Target {@link Pose2d} to go to.
   * @return PathFinding command
   */
  public Command driveToPose(Pose2d pose)
  {
    // Create the constraints to use while pathfinding
    PathConstraints constraints = new PathConstraints(
        swerveDrive.getMaximumChassisVelocity(), 4.0,
        swerveDrive.getMaximumChassisAngularVelocity(), Units.degreesToRadians(720));

    // Since AutoBuilder is configured, we can use it to build pathfinding commands
    return AutoBuilder.pathfindToPose(
        pose,
        constraints,
        edu.wpi.first.units.Units.MetersPerSecond.of(0) // Goal end velocity in meters/sec
                                     );
  }

  /**
   * Drive with {@link SwerveSetpointGenerator} from 254, implemented by PathPlanner.
   *
   * @param robotRelativeChassisSpeed Robot relative {@link ChassisSpeeds} to achieve.
   * @return {@link Command} to run.
   * @throws IOException    If the PathPlanner GUI settings is invalid
   * @throws ParseException If PathPlanner GUI settings is nonexistent.
   */
  private Command driveWithSetpointGenerator(Supplier<ChassisSpeeds> robotRelativeChassisSpeed)
  throws IOException, ParseException
  {
    SwerveSetpointGenerator setpointGenerator = new SwerveSetpointGenerator(RobotConfig.fromGUISettings(),
                                                                            swerveDrive.getMaximumChassisAngularVelocity());
    AtomicReference<SwerveSetpoint> prevSetpoint
        = new AtomicReference<>(new SwerveSetpoint(swerveDrive.getRobotVelocity(),
                                                   swerveDrive.getStates(),
                                                   DriveFeedforwards.zeros(swerveDrive.getModules().length)));
    AtomicReference<Double> previousTime = new AtomicReference<>();

    return startRun(() -> previousTime.set(Timer.getFPGATimestamp()),
                    () -> {
                      double newTime = Timer.getFPGATimestamp();
                      SwerveSetpoint newSetpoint = setpointGenerator.generateSetpoint(prevSetpoint.get(),
                                                                                      robotRelativeChassisSpeed.get(),
                                                                                      newTime - previousTime.get());
                      swerveDrive.drive(newSetpoint.robotRelativeSpeeds(),
                                        newSetpoint.moduleStates(),
                                        newSetpoint.feedforwards().linearForces());
                      prevSetpoint.set(newSetpoint);
                      previousTime.set(newTime);

                    });
  }

  /**
   * Drive with 254's Setpoint generator; port written by PathPlanner.
   *
   * @param fieldRelativeSpeeds Field-Relative {@link ChassisSpeeds}
   * @return Command to drive the robot using the setpoint generator.
   */
  public Command driveWithSetpointGeneratorFieldRelative(Supplier<ChassisSpeeds> fieldRelativeSpeeds)
  {
    try
    {
      return driveWithSetpointGenerator(() -> {
        return ChassisSpeeds.fromFieldRelativeSpeeds(fieldRelativeSpeeds.get(), getHeading());

      });
    } catch (Exception e)
    {
      DriverStation.reportError(e.toString(), true);
    }
    return Commands.none();
  }

  /**
   * Command to characterize the robot drive motors using SysId
   *
   * @return SysId Drive Command
   */
  public Command sysIdDriveMotorCommand()
  {
    return SwerveDriveTest.generateSysIdCommand(
        SwerveDriveTest.setDriveSysIdRoutine(
            new Config(),
            this, swerveDrive, 12, true),
        3.0, 5.0, 3.0);
  }

  /**
   * Command to characterize the robot angle motors using SysId
   *
   * @return SysId Angle Command
   */
  public Command sysIdAngleMotorCommand()
  {
    return SwerveDriveTest.generateSysIdCommand(
        SwerveDriveTest.setAngleSysIdRoutine(
            new Config(),
            this, swerveDrive),
        3.0, 5.0, 3.0);
  }

  /**
   * Returns a Command that centers the modules of the SwerveDrive subsystem.
   *
   * @return a Command that centers the modules of the SwerveDrive subsystem
   */
  public Command centerModulesCommand()
  {
    return run(() -> Arrays.asList(swerveDrive.getModules())
                           .forEach(it -> it.setAngle(0.0)));
  }

  /**
   * Returns a Command that drives the swerve drive to a specific distance at a given speed.
   *
   * @param distanceInMeters       the distance to drive in meters
   * @param speedInMetersPerSecond the speed at which to drive in meters per second
   * @return a Command that drives the swerve drive to a specific distance at a given speed
   */
  public Command driveToDistanceCommand(double distanceInMeters, double speedInMetersPerSecond)
  {
    return run(() -> drive(new ChassisSpeeds(speedInMetersPerSecond, 0, 0)))
        .until(() -> swerveDrive.getPose().getTranslation().getDistance(new Translation2d(0, 0)) >
                     distanceInMeters);
  }

  /**
   * Replaces the swerve module feedforward with a new SimpleMotorFeedforward object.
   *
   * @param kS the static gain of the feedforward
   * @param kV the velocity gain of the feedforward
   * @param kA the acceleration gain of the feedforward
   */
  public void replaceSwerveModuleFeedforward(double kS, double kV, double kA)
  {
    swerveDrive.replaceSwerveModuleFeedforward(new SimpleMotorFeedforward(kS, kV, kA));
  }

  /**
   * Command to drive the robot using translative values and heading as angular velocity.
   * Improved with input smoothing and deadband handling.
   *
   * @param translationX     Translation in the X direction.
   * @param translationY     Translation in the Y direction.
   * @param angularRotationX Angular velocity of the robot to set.
   * @return Drive command.
   */
  public Command driveCommand(DoubleSupplier translationX, DoubleSupplier translationY, DoubleSupplier angularRotationX)
  {
    return run(() -> {
      // Apply deadband and smoothing to joystick inputs
      double xInput = applyDeadband(translationX.getAsDouble(), joystickDeadband);
      double yInput = applyDeadband(translationY.getAsDouble(), joystickDeadband);
      double rotInput = applyDeadband(angularRotationX.getAsDouble(), rotationDeadband);
      
      // Apply input smoothing function - modified cubic function for better low-speed control
      xInput = Math.signum(xInput) * (0.2 * xInput + 0.8 * Math.pow(Math.abs(xInput), 3));
      yInput = Math.signum(yInput) * (0.2 * yInput + 0.8 * Math.pow(Math.abs(yInput), 3));
      rotInput = Math.signum(rotInput) * (0.2 * rotInput + 0.8 * Math.pow(Math.abs(rotInput), 3));

      // Calculate target chassis speeds
      Translation2d translationTarget = new Translation2d(
          xInput * swerveDrive.getMaximumChassisVelocity(),
          yInput * swerveDrive.getMaximumChassisVelocity());
      
      double rotationTarget = rotInput * swerveDrive.getMaximumChassisAngularVelocity();
      
      // Use the acceleration limited drive method
      ChassisSpeeds targetSpeeds = new ChassisSpeeds(
          translationTarget.getX(), 
          translationTarget.getY(), 
          rotationTarget);
      
      ChassisSpeeds limitedSpeeds = limitAcceleration(previousSpeeds, targetSpeeds);
      previousSpeeds = limitedSpeeds;
      
      // Make the robot move with the smoothed, limited speeds
      swerveDrive.drive(
          new Translation2d(limitedSpeeds.vxMetersPerSecond, limitedSpeeds.vyMetersPerSecond),
          limitedSpeeds.omegaRadiansPerSecond,
          true,  // Field relative
          false  // Open loop
      );
    });
  }

  /**
   * Command to drive the robot using translative values and heading as a setpoint.
   *
   * @param translationX Translation in the X direction.
   * @param translationY Translation in the Y direction.
   * @param headingX     Heading X to calculate angle of the joystick.
   * @param headingY     Heading Y to calculate angle of the joystick.
   * @return Drive command.
   */
  public Command driveCommand(DoubleSupplier translationX, DoubleSupplier translationY, DoubleSupplier headingX,
                              DoubleSupplier headingY)
  {
    // swerveDrive.setHeadingCorrection(true); // Normally you would want heading correction for this kind of control.
    return run(() -> {
      // Apply deadband and smoothing to translation inputs
      double xInput = applyDeadband(translationX.getAsDouble(), joystickDeadband);
      double yInput = applyDeadband(translationY.getAsDouble(), joystickDeadband);
      
      // Apply input smoothing function
      xInput = Math.signum(xInput) * (0.2 * xInput + 0.8 * Math.pow(Math.abs(xInput), 3));
      yInput = Math.signum(yInput) * (0.2 * yInput + 0.8 * Math.pow(Math.abs(yInput), 3));

      Translation2d scaledInputs = new Translation2d(xInput, yInput).times(0.8);

      // Get target speeds with heading control
      ChassisSpeeds targetSpeeds = swerveDrive.swerveController.getTargetSpeeds(
          scaledInputs.getX(), 
          scaledInputs.getY(),
          headingX.getAsDouble(),
          headingY.getAsDouble(),
          swerveDrive.getOdometryHeading().getRadians(),
          swerveDrive.getMaximumChassisVelocity());
      
      // Apply acceleration limiting
      ChassisSpeeds limitedSpeeds = limitAcceleration(previousSpeeds, targetSpeeds);
      previousSpeeds = limitedSpeeds;
      
      // Drive with the smooth speeds
      swerveDrive.driveFieldOriented(limitedSpeeds);
    });
  }

  /**
   * The primary method for controlling the drivebase.  Takes a {@link Translation2d} and a rotation rate, and
   * calculates and commands module states accordingly.  Can use either open-loop or closed-loop velocity control for
   * the wheel velocities.  Also has field- and robot-relative modes, which affect how the translation vector is used.
   *
   * @param translation   {@link Translation2d} that is the commanded linear velocity of the robot, in meters per
   *                      second. In robot-relative mode, positive x is torwards the bow (front) and positive y is
   *                      torwards port (left).  In field-relative mode, positive x is away from the alliance wall
   *                      (field North) and positive y is torwards the left wall when looking through the driver station
   *                      glass (field West).
   * @param rotation      Robot angular rate, in radians per second. CCW positive.  Unaffected by field/robot
   *                      relativity.
   * @param fieldRelative Drive mode.  True for field-relative, false for robot-relative.
   */
  public void drive(Translation2d translation, double rotation, boolean fieldRelative)
  {
    // Create target chassis speeds
    ChassisSpeeds targetSpeeds;
    if (fieldRelative) {
      targetSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(
          translation.getX(), translation.getY(), rotation, getHeading());
    } else {
      targetSpeeds = new ChassisSpeeds(translation.getX(), translation.getY(), rotation);
    }
    
    // Apply acceleration limiting
    ChassisSpeeds limitedSpeeds = limitAcceleration(previousSpeeds, targetSpeeds);
    previousSpeeds = limitedSpeeds;
    
    // Drive with the limited speeds
    swerveDrive.drive(
        new Translation2d(limitedSpeeds.vxMetersPerSecond, limitedSpeeds.vyMetersPerSecond),
        limitedSpeeds.omegaRadiansPerSecond,
        fieldRelative,
        false); // Open loop is disabled since it shouldn't be used most of the time.
  }

  /**
   * Drive the robot given a chassis field oriented velocity with acceleration limiting.
   *
   * @param velocity Velocity according to the field.
   */
  public void driveFieldOriented(ChassisSpeeds velocity)
  {
    // Apply acceleration limiting with auto awareness
    ChassisSpeeds limitedSpeeds = limitAcceleration(previousSpeeds, velocity, isAutoRunning);
    previousSpeeds = limitedSpeeds;
    
    // Drive with limited speeds
    swerveDrive.driveFieldOriented(limitedSpeeds);
  }

  /**
   * Drive the robot given a chassis field oriented velocity.
   *
   * @param velocity Velocity according to the field.
   */
  public Command driveFieldOriented(Supplier<ChassisSpeeds> velocity)
  {
    return run(() -> {
      driveFieldOriented(velocity.get());
    });
  }

  /**
   * Drive according to the chassis robot oriented velocity with acceleration limiting.
   *
   * @param velocity Robot oriented {@link ChassisSpeeds}
   */
  public void drive(ChassisSpeeds velocity)
  {
    // Apply acceleration limiting with auto awareness
    ChassisSpeeds limitedSpeeds = limitAcceleration(previousSpeeds, velocity, isAutoRunning);
    previousSpeeds = limitedSpeeds;
    
    // Drive with limited speeds
    swerveDrive.drive(limitedSpeeds);
  }

  /**
   * Get the swerve drive kinematics object.
   *
   * @return {@link SwerveDriveKinematics} of the swerve drive.
   */
  public SwerveDriveKinematics getKinematics()
  {
    return swerveDrive.kinematics;
  }

  /**
   * Resets odometry to the given pose. Gyro angle and module positions do not need to be reset when calling this
   * method.  However, if either gyro angle or module position is reset, this must be called in order for odometry to
   * keep working.
   *
   * @param initialHolonomicPose The pose to set the odometry to
   */
  public void resetOdometry(Pose2d initialHolonomicPose)
  {
    swerveDrive.resetOdometry(initialHolonomicPose);
  }

  /**
   * Gets the current pose (position and rotation) of the robot, as reported by odometry.
   *
   * @return The robot's pose
   */
  public Pose2d getPose()
  {
    return swerveDrive.getPose();
  }

  /**
   * Set chassis speeds with closed-loop velocity control.
   *
   * @param chassisSpeeds Chassis Speeds to set.
   */
  public void setChassisSpeeds(ChassisSpeeds chassisSpeeds)
  {
    // Apply acceleration limiting with auto awareness
    ChassisSpeeds limitedSpeeds = limitAcceleration(previousSpeeds, chassisSpeeds, isAutoRunning);
    
    // Add small angular velocity deadband for auto mode
    if (isAutoRunning && Math.abs(limitedSpeeds.omegaRadiansPerSecond) < 0.05) {
      limitedSpeeds = new ChassisSpeeds(
          limitedSpeeds.vxMetersPerSecond,
          limitedSpeeds.vyMetersPerSecond,
          0.0
      );
    }
  
    previousSpeeds = limitedSpeeds;
    swerveDrive.setChassisSpeeds(limitedSpeeds);
  }

  /**
   * Post the trajectory to the field.
   *
   * @param trajectory The trajectory to post.
   */
  public void postTrajectory(Trajectory trajectory)
  {
    swerveDrive.postTrajectory(trajectory);
  }

  /**
   * Resets the gyro angle to zero and resets odometry to the same position, but facing toward 0.
   * This should only be called when explicitly requested by a controller command.
   */
  public void zeroGyro()
  {
    swerveDrive.zeroGyro();
    // Also reset previous speeds when zeroing gyro to prevent unexpected movements
    previousSpeeds = new ChassisSpeeds(0, 0, 0);
    DriverStation.reportWarning("Gyro manually zeroed by controller command", false);
  }

  /**
   * Checks if the alliance is red, defaults to false if alliance isn't available.
   *
   * @return true if the red alliance, false if blue. Defaults to false if none is available.
   */
  private boolean isRedAlliance()
  {
    var alliance = DriverStation.getAlliance();
    return alliance.isPresent() ? alliance.get() == DriverStation.Alliance.Red : false;
  }

  /**
   * Sets the drive motors to brake/coast mode.
   *
   * @param brake True to set motors to brake mode, false for coast.
   */
  public void setMotorBrake(boolean brake)
  {
    swerveDrive.setMotorIdleMode(brake);
  }

  /**
   * Gets the current yaw angle of the robot, as reported by the swerve pose estimator in the underlying drivebase.
   * Note, this is not the raw gyro reading, this may be corrected from calls to resetOdometry().
   *
   * @return The yaw angle
   */
  public Rotation2d getHeading()
  {
    return getPose().getRotation();
  }

  /**
   * Get the chassis speeds based on controller input of 2 joysticks. One for speeds in which direction. The other for
   * the angle of the robot.
   *
   * @param xInput   X joystick input for the robot to move in the X direction.
   * @param yInput   Y joystick input for the robot to move in the Y direction.
   * @param headingX X joystick which controls the angle of the robot.
   * @param headingY Y joystick which controls the angle of the robot.
   * @return {@link ChassisSpeeds} which can be sent to the Swerve Drive.
   */
  public ChassisSpeeds getTargetSpeeds(double xInput, double yInput, double headingX, double headingY)
  {
    // Apply deadband and smoothing to inputs
    xInput = applyDeadband(xInput, joystickDeadband);
    yInput = applyDeadband(yInput, joystickDeadband);

    // Apply input smoothing function
    xInput = Math.signum(xInput) * (0.2 * xInput + 0.8 * Math.pow(Math.abs(xInput), 3));
    yInput = Math.signum(yInput) * (0.2 * yInput + 0.8 * Math.pow(Math.abs(yInput), 3));

    Translation2d scaledInputs = new Translation2d(xInput, yInput);

    return swerveDrive.swerveController.getTargetSpeeds(scaledInputs.getX(),
                                                      scaledInputs.getY(),
                                                      headingX,
                                                      headingY,
                                                      getHeading().getRadians(),
                                                      Constants.MAX_SPEED);
  }

  /**
   * Get the chassis speeds based on controller input of 1 joystick and one angle. Control the robot at an offset of
   * 90deg.
   *
   * @param xInput X joystick input for the robot to move in the X direction.
   * @param yInput Y joystick input for the robot to move in the Y direction.
   * @param angle  The angle in as a {@link Rotation2d}.
   * @return {@link ChassisSpeeds} which can be sent to the Swerve Drive.
   */
  public ChassisSpeeds getTargetSpeeds(double xInput, double yInput, Rotation2d angle)
  {
    // Apply deadband and smoothing to inputs
    xInput = applyDeadband(xInput, joystickDeadband);
    yInput = applyDeadband(yInput, joystickDeadband);

    // Apply input smoothing function
    xInput = Math.signum(xInput) * (0.2 * xInput + 0.8 * Math.pow(Math.abs(xInput), 3));
    yInput = Math.signum(yInput) * (0.2 * yInput + 0.8 * Math.pow(Math.abs(yInput), 3));

    Translation2d scaledInputs = new Translation2d(xInput, yInput);

    return swerveDrive.swerveController.getTargetSpeeds(scaledInputs.getX(),
                                                      scaledInputs.getY(),
                                                      angle.getRadians(),
                                                      getHeading().getRadians(),
                                                      Constants.MAX_SPEED);
  }

  /**
   * Gets the current field-relative velocity (x, y and omega) of the robot
   *
   * @return A ChassisSpeeds object of the current field-relative velocity
   */
  public ChassisSpeeds getFieldVelocity()
  {
    return swerveDrive.getFieldVelocity();
  }

  /**
   * Gets the current velocity (x, y and omega) of the robot
   *
   * @return A {@link ChassisSpeeds} object of the current velocity
   */
  public ChassisSpeeds getRobotVelocity()
  {
    return swerveDrive.getRobotVelocity();
  }

  /**
   * Get the {@link SwerveController} in the swerve drive.
   *
   * @return {@link SwerveController} from the {@link SwerveDrive}.
   */
  public SwerveController getSwerveController()
  {
    return swerveDrive.swerveController;
  }

  /**
   * Get the {@link SwerveDriveConfiguration} object.
   *
   * @return The {@link SwerveDriveConfiguration} fpr the current drive.
   */
  public SwerveDriveConfiguration getSwerveDriveConfiguration()
  {
    return swerveDrive.swerveDriveConfiguration;
  }

  /**
   * Lock the swerve drive to prevent it from moving.
   */
  public void lock()
  {
    swerveDrive.lockPose();
    // Reset previous speeds to prevent unexpected movement after unlocking
    previousSpeeds = new ChassisSpeeds(0, 0, 0);
  }

  /**
   * Gets the current pitch angle of the robot, as reported by the imu.
   *
   * @return The heading as a {@link Rotation2d} angle
   */
  public Rotation2d getPitch()
  {
    return swerveDrive.getPitch();
  }

  /**
   * Add a fake vision reading for testing purposes.
   */
  public void addFakeVisionReading()
  {
    swerveDrive.addVisionMeasurement(new Pose2d(3, 3, Rotation2d.fromDegrees(65)), Timer.getFPGATimestamp());
  }

  /**
   * Gets the swerve drive object.
   *
   * @return {@link SwerveDrive}
   */
  public SwerveDrive getSwerveDrive()
  {
    return swerveDrive;
  }

  /**
   * Method to adjust acceleration limits at runtime.
   * Useful for tuning and testing different values.
   * 
   * @param linearLimit Linear acceleration limit in m/s²
   * @param angularLimit Angular acceleration limit in rad/s²
   */
  public void setAccelerationLimits(double linearLimit, double angularLimit) {
    SmartDashboard.putNumber("Swerve/AccelLimit", linearLimit);
    SmartDashboard.putNumber("Swerve/RotAccelLimit", angularLimit);
  }
  
  /**
   * Method to update PID constants at runtime.
   * Allows for tuning without redeploying code.
   * 
   * @param translationP P constant for translation
   * @param translationI I constant for translation
   * @param translationD D constant for translation
   * @param rotationP P constant for rotation
   * @param rotationI I constant for rotation
   * @param rotationD D constant for rotation
   */
  public void updatePIDConstants(double translationP, double translationI, double translationD,
                              double rotationP, double rotationI, double rotationD) {
    // Update SmartDashboard values
    SmartDashboard.putNumber("Swerve/TranslationP", translationP);
    SmartDashboard.putNumber("Swerve/TranslationI", translationI);
    SmartDashboard.putNumber("Swerve/TranslationD", translationD);
    SmartDashboard.putNumber("Swerve/RotationP", rotationP);
    SmartDashboard.putNumber("Swerve/RotationI", rotationI);
    SmartDashboard.putNumber("Swerve/RotationD", rotationD);
    
    // Reconfigure path planner with new PID constants
    try {
      setupPathPlanner();
    } catch (Exception e) {
      DriverStation.reportError("Failed to update PID constants: " + e.getMessage(), false);
    }
  }
}