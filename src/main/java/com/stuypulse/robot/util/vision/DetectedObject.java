package com.stuypulse.robot.util.vision;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.units.measure.Angle;

public record DetectedObject(Angle yaw, Angle pitch, Double area, Pose3d position, double timestamp) {
    public boolean expired(double timestamp) {
        return this.timestamp + 1 <= timestamp;
    }
}
