// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.pathplanner.lib.config.PIDConstants;

import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import swervelib.math.Matter;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean constants. This
 * class should not be used for any other purpose. All constants should be declared globally (i.e. public static). Do
 * not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants
{

  public static final double ROBOT_MASS = (148 - 20.3) * 0.453592; // 32lbs * kg per pound
  public static final Matter CHASSIS    = new Matter(new Translation3d(0, 0, Units.inchesToMeters(8)), ROBOT_MASS);
  public static final double LOOP_TIME  = 0.13; //s, 20ms + 110ms sprk max velocity lag
  public static final double MAX_SPEED  = Units.feetToMeters(14);
  // Maximum speed of the robot in meters per second, used to limit acceleration.

  public static final class AutonConstants
  {

   public static final PIDConstants TRANSLATION_PID = new PIDConstants(0.4, 0, 0);
   public static final PIDConstants ANGLE_PID       = new PIDConstants(0.4, 0, 0.05);
  }
public static final class ElevatorConstants {
  // CAN IDs for the SPARK MAX controllers
  
  // Whether to invert the follower motor
  public static final boolean INVERT_FOLLOWER = false;
  
  // PID gains
  public static final double kP = 0.1;
  public static final double kI = 0.0;
  public static final double kD = 0.0;
  
  // Current limit for the motors (amps)
  public static final int CURRENT_LIMIT = 30;

  public static final double LOW_SETPOINT = 5.0;
    public static final double MID_SETPOINT = 20.0;
    public static final double HIGH_SETPOINT = 38.0;
}
  public static final class DrivebaseConstants
  {

    // Hold time on motor brakes when disabled
    public static final double WHEEL_LOCK_TIME = 10; // seconds
  }
  public static final class IntakeConstants {
    // Motor IDs
    public static final int INTAKE_MOTOR_ID = 10;
    public static final int PIVOT_MOTOR_ID = 11;
    
    // Encoder configuration
    public static final int ABSOLUTE_ENCODER_PORT = 0;
    public static final double ABSOLUTE_ENCODER_OFFSET = 0.0; // Adjust based on actual zero position
    public static final double PIVOT_GEAR_RATIO = 100.0; // Example gear ratio (adjust accordingly)
    
    // Current limits
    public static final int INTAKE_CURRENT_LIMIT = 30;
    public static final int PIVOT_CURRENT_LIMIT = 20;
    
    // PID values
    public static final double PIVOT_P = 0.05;
    public static final double PIVOT_I = 0.0;
    public static final double PIVOT_D = 0.0;
    public static final double POSITION_TOLERANCE = 2.0; // Degrees
    
    // Motor output limits
    public static final double MAX_PIVOT_OUTPUT = 0.7;
    
    // Angle limits and presets
    public static final double MIN_ANGLE = 0.0;   // Minimum allowed angle
    public static final double MAX_ANGLE = 120.0; // Maximum allowed angle
    
    // Preset positions (in degrees)
    public static final double STOWED_ANGLE = 0;
    public static final double GROUND_PICKUP_ANGLE = 110.0;
    public static final double HUMAN_PLAYER_ANGLE = 45.0;
    public static final double SCORING_ANGLE = 90.0;
    
    // Intake speeds
    public static final double INTAKE_SPEED = 0.8;
    public static final double EJECT_SPEED = -0.6;

   
  }
 

  public static class OperatorConstants
  {

    // Joystick Deadband
  public static final double DEADBAND        = 0.1;
  public static final double LEFT_Y_DEADBAND = 0.1;
  public static final double RIGHT_X_DEADBAND = 0.1;
  public static final double TURN_CONSTANT    = 6;

  
  }
  public static final double X_REEF_ALIGNMENT_P = 2.5;
	public static final double Y_REEF_ALIGNMENT_P = 4.5;
	public static final double ROT_REEF_ALIGNMENT_P = 0.058;

	public static final double ROT_SETPOINT_REEF_ALIGNMENT = 0;  // Rotation
	public static final double ROT_TOLERANCE_REEF_ALIGNMENT = 0.5;
	public static final double X_SETPOINT_REEF_ALIGNMENT = -0.5;  // Vertical pose
	public static final double X_TOLERANCE_REEF_ALIGNMENT = 0.005;
	public static final double Y_SETPOINT_REEF_ALIGNMENT = 0.19;  // Horizontal pose
	public static final double Y_TOLERANCE_REEF_ALIGNMENT = 0.005;

	public static final double DONT_SEE_TAG_WAIT_TIME = 1;
	public static final double POSE_VALIDATION_TIME = 0.3;
} 
