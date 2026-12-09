package com.stuypulse.robot.util.vision;

import com.stuypulse.robot.constants.Cameras.LimelightCam;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.units.measure.Angle;

public record DetectedObject(Angle yaw, Angle pitch, Double area, Pose3d position) {}
