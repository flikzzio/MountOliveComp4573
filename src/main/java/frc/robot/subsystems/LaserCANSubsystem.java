package frc.robot.subsystems;

import au.grapplerobotics.ConfigurationFailedException;
import au.grapplerobotics.LaserCan;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class LaserCANSubsystem extends SubsystemBase {
    private final LaserCan laserCan;

    public LaserCANSubsystem() {
        this.laserCan = new LaserCan(0);
            try {
      laserCan.setRangingMode(LaserCan.RangingMode.SHORT);
      laserCan.setRegionOfInterest(new LaserCan.RegionOfInterest(8, 8, 16, 16));
      laserCan.setTimingBudget(LaserCan.TimingBudget.TIMING_BUDGET_33MS);
    } catch (ConfigurationFailedException e) {
      System.out.println("Configuration failed! " + e);
    }
        }

    public double getDistance() {
            LaserCan.Measurement measurement = laserCan.getMeasurement();
            if (measurement == null) {
              return 80;
            }
            return measurement.distance_mm;
          }        
          
}
