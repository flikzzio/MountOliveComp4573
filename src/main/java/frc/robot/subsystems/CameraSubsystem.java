package frc.robot.subsystems;

import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.cscore.UsbCamera;
import edu.wpi.first.util.PixelFormat;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/**
 * Subsystem for handling USB camera connected to the RoboRIO
 */
public class CameraSubsystem extends SubsystemBase {
  // The USB camera instance
  private final UsbCamera camera;
  
  // Resolution and FPS settings
  private static final int CAMERA_WIDTH = 320;
  private static final int CAMERA_HEIGHT = 240;
  private static final int CAMERA_FPS = 30;
  
  // Camera device number (typically 0 for the first camera)
  private static final int CAMERA_DEV = 0;
  
  // Flag to track camera status
  private boolean cameraConnected = false;

  /**
   * Creates a new CameraSubsystem.
   */
  public CameraSubsystem() {
    // Initialize camera through CameraServer
    camera = CameraServer.startAutomaticCapture(CAMERA_DEV);
    
    try {
      // Configure camera settings
      camera.setResolution(CAMERA_WIDTH, CAMERA_HEIGHT);
      camera.setFPS(CAMERA_FPS);
      camera.setPixelFormat(PixelFormat.kMJPEG); // Use MJPEG for better performance
      
      // Set camera connection status
      cameraConnected = true;
      
      // Broadcast camera status to dashboard
      SmartDashboard.putBoolean("Camera Connected", true);
      SmartDashboard.putString("Camera Resolution", 
          CAMERA_WIDTH + "x" + CAMERA_HEIGHT + " @ " + CAMERA_FPS + "FPS");
      
    } catch (Exception e) {
      // Handle camera initialization failure
      cameraConnected = false;
      SmartDashboard.putBoolean("Camera Connected", false);
      SmartDashboard.putString("Camera Error", e.getMessage());
    }
  }
  
  /**
   * Checks if the camera is connected and working
   * @return true if camera is connected
   */
  public boolean isCameraConnected() {
    return cameraConnected;
  }
  
  /**
   * Optional method to change brightness if supported by camera
   * @param brightness value from 0-100
   */
  public void setBrightness(int brightness) {
    if (cameraConnected) {
      try {
        camera.setBrightness(brightness);
      } catch (Exception e) {
        // Some cameras don't support brightness adjustment
        SmartDashboard.putString("Camera Warning", "Brightness adjustment not supported");
      }
    }
  }
  
  /**
   * Optional method to change exposure if supported by camera
   * @param exposure Auto (-1) or value in ms
   */
  public void setExposure(int exposure) {
    if (cameraConnected) {
      try {
        camera.setExposureAuto(); // For auto exposure
        // Or use camera.setExposureManual(exposure) for manual
      } catch (Exception e) {
        // Some cameras don't support exposure adjustment
        SmartDashboard.putString("Camera Warning", "Exposure adjustment not supported");
      }
    }
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    // Could implement connection monitoring here if needed
  }
}