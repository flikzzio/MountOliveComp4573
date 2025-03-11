package frc.robot.subsystems;

import edu.wpi.first.wpilibj.motorcontrol.Spark;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class BlinkinSubsystem extends SubsystemBase {
  // The REV Blinkin is controlled using a Spark PWM output
  private final Spark m_blinkin;
  
  // PWM port the Blinkin is connected to
  private static final int BLINKIN_PORT = 0;
  
  // Pattern values for the Blinkin
  // Source: http://www.revrobotics.com/content/docs/REV-11-1105-UM.pdf
  public static final double SOLID_RED = 0.61;
  public static final double SOLID_GREEN = 0.77;
  public static final double SOLID_BLUE = 0.87;
  public static final double FLASHING_RED = -0.11;  // Strobe Red
  public static final double HEARTBEAT_RED = -0.25; // Heartbeat Red
  public static final double BREATH_RED = -0.17;    // Breath Red
  public static final double RAINBOW = -0.99;       // Rainbow with Glitter
  
  /**
   * Creates a new BlinkinSubsystem.
   */
  public BlinkinSubsystem() {
    m_blinkin = new Spark(BLINKIN_PORT);
  }
  
  /**
   * Set LED pattern based on preset values
   * @param pattern The pattern value to set
   */
  public void setPattern(double pattern) {
    m_blinkin.set(pattern);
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