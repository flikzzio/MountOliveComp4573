package frc.robot.subsystems;

import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class AprilTagLogger {
    private final NetworkTable limelightTable;

    public AprilTagLogger() {
        limelightTable = NetworkTableInstance.getDefault().getTable("limelight");
    }

    /**
     * Get the horizontal offset from the crosshair to the target in degrees
     */
    public double getAprilTagX() {
        return limelightTable.getEntry("tx").getDouble(0.0);
    }
    
    /**
     * Get the vertical offset from the crosshair to the target in degrees
     */
    public double getAprilTagY() {
        return limelightTable.getEntry("ty").getDouble(0.0);
    }
    
    /**
     * Get the percentage of the image that the target occupies (0-100%)
     */
    public double getAprilTagArea() {
        return limelightTable.getEntry("ta").getDouble(0.0);
    }
    
    /**
     * Get the ID of the detected AprilTag
     */
    public double getAprilTagID() {
        return limelightTable.getEntry("tid").getDouble(-1);
    }
    
    /**
     * Get the skew or rotation of the target in degrees from t2d array
     * Index 16 contains targetSkewDegrees
     */
    public double getAprilTagSkew() {
        double[] t2d = limelightTable.getEntry("t2d").getDoubleArray(new double[0]);
        if (t2d.length >= 17) { // Check if array has enough elements
            return t2d[16]; // targetSkewDegrees is at index 16
        }
        return 0.0; // Return 0 if data not available
    }

    /**
     * Get raw array data from a NetworkTable entry
     * @param key The NetworkTable entry key
     * @return The double array data, or empty array if not found
     */
    public double[] getLimelightArray(String key) {
        return limelightTable.getEntry(key).getDoubleArray(new double[0]);
    }
    
    /**
     * Get raw double value from a NetworkTable entry
     * @param key The NetworkTable entry key
     * @return The double value, or 0.0 if not found
     */
    public double getLimelightValue(String key) {
        return limelightTable.getEntry(key).getDouble(0.0);
    }
    
    /**
     * Set a value in the Limelight NetworkTable
     * @param key The entry key
     * @param value The value to set
     */
    public void setLimelightValue(String key, double value) {
        limelightTable.getEntry(key).setNumber(value);
    }
    
    /**
     * Get botpose data (position of robot relative to field)
     * @return double array with [x, y, z, roll, pitch, yaw] or null if not available
     */
    public double[] getBotpose() {
        double[] defaultValue = new double[0]; // Empty array as default
        double[] botpose = limelightTable.getEntry("botpose").getDoubleArray(defaultValue);
        
        if (botpose.length == 6) {
            return botpose;
        } else {
            return null;
        }
    }
    
    /**
     * Get botpose_targetspace data (position of robot relative to the target)
     * This gives the position in the coordinate system of the AprilTag
     * @return double array with [x, y, z, roll, pitch, yaw] or null if not available
     */
    public double[] getBotposeTargetSpace() {
        double[] defaultValue = new double[0]; // Empty array as default
        double[] botpose = limelightTable.getEntry("botpose_targetspace").getDoubleArray(defaultValue);
        
        if (botpose.length == 6) {
            return botpose;
        } else {
            return null;
        }
    }
    
    /**
     * Check if Limelight has any valid target
     */
    public boolean hasTarget() {
        return limelightTable.getEntry("tv").getDouble(0) == 1.0;
    }
    
    /**
     * Get the current pipeline number (0-9)
     */
    public int getPipeline() {
        return (int) limelightTable.getEntry("getpipe").getDouble(0);
    }
    
    /**
     * Set the pipeline number (0-9)
     */
    public void setPipeline(int pipeline) {
        limelightTable.getEntry("pipeline").setNumber(pipeline);
    }
    
    /**
     * Set the camera mode - vision processor or driver camera
     * @param mode 0 = Vision processor, 1 = Driver Camera
     */
    public void setCameraMode(int mode) {
        limelightTable.getEntry("camMode").setNumber(mode);
    }
    
    /**
     * Set the LED mode
     * @param mode 0 = use the LED Mode set in the current pipeline
     *             1 = force off
     *             2 = force blink
     *             3 = force on
     */
    public void setLedMode(int mode) {
        limelightTable.getEntry("ledMode").setNumber(mode);
    }

    /**
     * Log all AprilTag data to SmartDashboard
     */
    public void logAprilTagData() {
        // Check if target is detected
        boolean hasTarget = hasTarget();
        
        // Retrieve basic tag data
        double tagId = getAprilTagID();
        double x = getAprilTagX();
        double y = getAprilTagY();
        double area = getAprilTagArea();
        double skew = getAprilTagSkew();

        // Get t2d array and its length
        double[] t2d = getLimelightArray("t2d");
        int t2dLength = t2d.length;

        // Retrieve 3D pose data
        double[] botpose = getBotpose();
        double[] botposeTarget = getBotposeTargetSpace();

        // Post basic data to SmartDashboard
        SmartDashboard.putBoolean("Tag Detected", hasTarget);
        SmartDashboard.putNumber("AprilTag ID", tagId);
        SmartDashboard.putNumber("Limelight X", x);
        SmartDashboard.putNumber("Limelight Y", y);
        SmartDashboard.putNumber("Limelight Area", area);
        SmartDashboard.putNumber("Limelight Skew", skew);
        SmartDashboard.putNumber("Limelight t2d Length", t2dLength);
        SmartDashboard.putBoolean("Has 3D Data", botposeTarget != null);

        // Log field position if detected
        if (botpose != null) {
            SmartDashboard.putNumber("Field X", botpose[0]);
            SmartDashboard.putNumber("Field Y", botpose[1]);
            SmartDashboard.putNumber("Field Z", botpose[2]);
            SmartDashboard.putNumber("Field Roll", botpose[3]);
            SmartDashboard.putNumber("Field Pitch", botpose[4]);
            SmartDashboard.putNumber("Field Yaw", botpose[5]);
        }
        
        // Log target space position if detected
        if (botposeTarget != null) {
            SmartDashboard.putNumber("Target X", botposeTarget[0]);
            SmartDashboard.putNumber("Target Y", botposeTarget[1]);
            SmartDashboard.putNumber("Target Z", botposeTarget[2]);
            SmartDashboard.putNumber("Target Roll", botposeTarget[3]);
            SmartDashboard.putNumber("Target Pitch", botposeTarget[4]);
            SmartDashboard.putNumber("Target Yaw", botposeTarget[5]);
        }
    }
}