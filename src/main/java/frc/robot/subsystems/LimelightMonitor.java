package frc.robot.subsystems;

import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class LimelightMonitor extends SubsystemBase {
    private final NetworkTable limelightTable;
    private final AprilTagLogger aprilTagLogger;
    private double[] t2dArray = new double[0];

    public LimelightMonitor() {
        limelightTable = NetworkTableInstance.getDefault().getTable("limelight");
        aprilTagLogger = new AprilTagLogger(); // Create an instance to use its methods
    }

    @Override
    public void periodic() {
        // Call the AprilTagLogger's log method to ensure data is being posted
        aprilTagLogger.logAprilTagData();
        
        // Get all important Limelight values directly and log them with unique names
        boolean hasTarget = limelightTable.getEntry("tv").getDouble(0) == 1.0;
        double tx = limelightTable.getEntry("tx").getDouble(0.0);
        double ty = limelightTable.getEntry("ty").getDouble(0.0);
        double ta = limelightTable.getEntry("ta").getDouble(0.0);
        double tid = limelightTable.getEntry("tid").getDouble(-1);
        
        // Get skew value from t2d array, which contains the targetSkewDegrees at index 16
        t2dArray = limelightTable.getEntry("t2d").getDoubleArray(new double[0]);
        double skew = 0.0;
        if (t2dArray.length >= 17) {
            skew = t2dArray[16]; // targetSkewDegrees is at index 16
        }
        
        // Log values to SmartDashboard with clear naming to avoid conflicts
        SmartDashboard.putBoolean("LimelightMonitor/Has Target", hasTarget);
        SmartDashboard.putNumber("LimelightMonitor/X Offset", tx);
        SmartDashboard.putNumber("LimelightMonitor/Y Offset", ty);
        SmartDashboard.putNumber("LimelightMonitor/Target Area", ta);
        SmartDashboard.putNumber("LimelightMonitor/Tag ID", tid);
        SmartDashboard.putNumber("LimelightMonitor/Skew Angle", skew);
        
        // Log t2d array length for debugging
        SmartDashboard.putNumber("LimelightMonitor/t2d Length", t2dArray.length);
        
        // Log the current pipeline to help with debugging
        double pipeline = limelightTable.getEntry("getpipe").getDouble(0);
        SmartDashboard.putNumber("LimelightMonitor/Current Pipeline", pipeline);
        
        // Add raw values with different prefix to help diagnose issues
        SmartDashboard.putNumber("LimelightRaw/tx", tx);
        SmartDashboard.putNumber("LimelightRaw/ty", ty);
        SmartDashboard.putNumber("LimelightRaw/ta", ta);
        SmartDashboard.putNumber("LimelightRaw/tid", tid);
        SmartDashboard.putNumber("LimelightRaw/skew", skew);
        SmartDashboard.putNumber("LimelightRaw/t2d_length", t2dArray.length);
    }
    
    /**
     * Gets the skew angle of the current target in degrees.
     * This value is extracted from the t2d array which contains targetSkewDegrees at index 16.
     * 
     * @return Skew angle in degrees, or 0.0 if no target or data not available
     */
    public double getSkewAngle() {
        if (t2dArray.length >= 17) {
            return t2dArray[16];
        }
        return 0.0;
    }
    
    /**
     * Forces the Limelight to use a specific pipeline.
     * This can be useful for debugging or alternating between different detection types.
     * 
     * @param pipeline Pipeline index (0-9)
     */
    public void setPipeline(int pipeline) {
        limelightTable.getEntry("pipeline").setNumber(pipeline);
        System.out.println("LimelightMonitor: Set pipeline to " + pipeline);
    }
    
    /**
     * Set the Limelight's LED mode.
     * 
     * @param mode 0=use pipeline setting, 1=force off, 2=force blink, 3=force on
     */
    public void setLedMode(int mode) {
        limelightTable.getEntry("ledMode").setNumber(mode);
    }
    
    /**
     * Set the camera mode (vision processor or driver camera).
     * 
     * @param mode 0=Vision Processor, 1=Driver Camera
     */
    public void setCameraMode(int mode) {
        limelightTable.getEntry("camMode").setNumber(mode);
    }
    
    /**
     * Force a snapshot to be taken.
     */
    public void takeSnapshot() {
        limelightTable.getEntry("snapshot").setNumber(1);
        // Reset after 0.5 seconds
        new Thread(() -> {
            try {
                Thread.sleep(500);
                limelightTable.getEntry("snapshot").setNumber(0);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        }).start();
    }
    
    /**
     * Directly read a value from the Limelight NetworkTables.
     * Useful for debugging or accessing values not exposed through other methods.
     * 
     * @param key The key to read
     * @return The value as a double, or 0.0 if not found
     */
    public double getLimelightValue(String key) {
        return limelightTable.getEntry(key).getDouble(0.0);
    }
    
    /**
     * Directly read an array from the Limelight NetworkTables.
     * 
     * @param key The key to read
     * @return The array of values, or an empty array if not found
     */
    public double[] getLimelightArray(String key) {
        return limelightTable.getEntry(key).getDoubleArray(new double[0]);
    }
    
    /**
     * Force a complete refresh of all Limelight data in SmartDashboard.
     * This logs both AprilTagLogger data and additional diagnostic data.
     */
    public void forceDataRefresh() {
        aprilTagLogger.logAprilTagData();
        this.periodic();
        System.out.println("LimelightMonitor: Forced data refresh");
    }
}