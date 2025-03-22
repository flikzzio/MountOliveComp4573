package frc.robot.subsystems;

import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;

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
     * Get target pose rotation (yaw) from the camera space
     * This replaces the skew function with a direct measurement of the robot's orientation relative to the tag
     * 
     * @return The angle in degrees that the robot is oriented from the AprilTag in the camera space
     */
    public double getTargetYaw() {
        double[] targetpose = limelightTable.getEntry("targetpose_cameraspace").getDoubleArray(new double[6]);
        if (targetpose.length >= 6) {
            System.out.println(targetpose[4]);
            return targetpose[4]; // The 5th value (index 5) is the yaw angle in degrees
        }
        return 0.0;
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
     * Get targetpose_cameraspace data (position of target relative to the camera)
     * This is a new method to get the full targetpose data
     * @return double array with [x, y, z, roll, pitch, yaw] or null if not available
     */
    public double[] getTargetPoseCameraSpace() {
        double[] defaultValue = new double[0]; // Empty array as default
        double[] targetpose = limelightTable.getEntry("targetpose_cameraspace").getDoubleArray(defaultValue);
        
        if (targetpose.length == 6) {
            return targetpose;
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
     * Log all AprilTag data to Shuffleboard
     */
    public void logAprilTagData() {
        // Check if target is detected
        boolean hasTarget = hasTarget();
        
        // Get target pose data
        double[] targetpose = getTargetPoseCameraSpace();

        // Retrieve 3D pose data
        double[] botpose = getBotpose();
        double[] botposeTarget = getBotposeTargetSpace();
    }
}