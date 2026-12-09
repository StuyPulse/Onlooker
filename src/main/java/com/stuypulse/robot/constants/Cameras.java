/************************ PROJECT ONLOOKER *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.constants;

import java.util.Optional;

import org.photonvision.PhotonCamera;

import com.stuypulse.robot.Robot;
import com.stuypulse.robot.RobotContainer;
import com.stuypulse.robot.util.vision.LimelightHelpers;
import com.stuypulse.robot.util.vision.LimelightHelpers.LimelightResults;
import com.stuypulse.robot.util.vision.LimelightHelpers.LimelightTarget_Detector;
import com.stuypulse.robot.util.vision.LimelightHelpers.RawFiducial;
import com.stuypulse.stuylib.network.SmartBoolean;

import dev.doglog.DogLog;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.util.Units;

/** This interface stores information about each camera. */
public interface Cameras {
    public LimelightCam[] LimelightCameras = {
            new LimelightCam("limelight",
                    new Pose3d(Units.inchesToMeters(12.547), Units.inchesToMeters(3.105), Units.inchesToMeters(6.338), 
                    new Rotation3d(Math.PI, 0, 0)),
                    RobotContainer.EnabledSubsystems.LIMELIGHT)
    };

    public PhotonCam[] photonCameras = {
        new PhotonCam(new PhotonCamera("Arducam-2MP-Global-Shutter-CAM"), 
            new Pose3d(Units.inchesToMeters(12.429933), Units.inchesToMeters(-3.613769), Units.inchesToMeters(6.134), 
            new Rotation3d(Math.PI, 0, 0)),
            RobotContainer.EnabledSubsystems.ARDUCAM2MP)
    };

    public static record PhotonCam(PhotonCamera camera, Pose3d location, SmartBoolean enabled) {
        public boolean isEnabled() {
            return enabled.get();
        }

        public void setEnabled(boolean enabled) {
            this.enabled.set(enabled);
        }
    };


    public static class LimelightCam {
        private String name;
        private Pose3d location;
        private SmartBoolean isEnabled;
        private String keyName;

        private double LLHeartbeat = -1;
        private double LLLatency = -1;

        private int rejectedCounterNotNull;
        private int rejectedCounterAngularVelocity;
        private int rejectedCounterInvalidPosition;
        private int rejectedCounterTargetArea;

        private LimelightResults result;

        private Pipeline currentPipeline;

        public LimelightCam(String name, Pose3d location, SmartBoolean isEnabled) {
            this.name = name;
            this.location = location;
            this.isEnabled = isEnabled;
            this.keyName = "Vision/" + name + "/";
            this.result = LimelightHelpers.getLatestResults(name);
        }

        public enum Pipeline {
            OBJ_DET
        }

        public boolean isObjectDetector() {
            return this.currentPipeline.equals(Pipeline.OBJ_DET);
        }
        
        public Optional<LimelightTarget_Detector[]> getLatestObjectDetections() {
            Optional<LimelightTarget_Detector[]> detections = Optional.empty();

            if(LimelightHelpers.getTV(this.getName())) {
                LimelightResults results = LimelightHelpers.getLatestResults(this.getName());
                DogLog.log("OBJDET/error", results.error);
                detections = Optional.of(results.targets_Detector);
            }

            return detections;
        }

        private int getCurrentPipelineID() {
            return switch(this.currentPipeline) {
                case OBJ_DET -> 0;
            };
        }

        public enum RejectionValue {
            NOT_NULL,
            ANGULAR_VELOCITY,
            INVALID_POSITION,
            TARGET_AREA
        };

        public void setPipeline(Pipeline pipeline) {
            this.currentPipeline = pipeline;
            LimelightHelpers.setPipelineIndex(name, getCurrentPipelineID());
        }

        public void incrementRejection(RejectionValue rejectionValue) {
            switch (rejectionValue) {
                case NOT_NULL:
                    rejectedCounterNotNull++;
                    break;
                case ANGULAR_VELOCITY:
                    rejectedCounterAngularVelocity++;
                    break;
                case INVALID_POSITION:
                    rejectedCounterInvalidPosition++;
                    break;
                case TARGET_AREA:
                    rejectedCounterTargetArea++;
                    break;
            }
        }

        public int getNumberOfTagsSeen() {
            return LimelightHelpers.getRawFiducials(this.getName()).length;
        }

        public void updateHeartBeat() {
            LLHeartbeat = LimelightHelpers.getHeartbeat(this.getName());
        }

        public void updateLatency() {
            LLLatency = LimelightHelpers.getLatency_Pipeline(this.name);
        }

        public boolean isAlive() {
            //latest - old heartbeat
                boolean isDeadLatency = (LLLatency == LimelightHelpers.getLatency_Pipeline(this.name) && LLLatency != -1); 
                DogLog.log(keyName + "isDeadLatency", isDeadLatency);
                //TODO: double check that latency cannot be negative
                boolean isDeadHeartbeat = LimelightHelpers.getHeartbeat(this.getName()) - LLHeartbeat < Settings.Vision.MIN_CYCLE_LL_HB && LLHeartbeat != -1;
                if (isDeadHeartbeat || isDeadLatency) {
                    return false;
                }
                else {
                    return true;
                }
            
        }

        public void log() {
            DogLog.log(keyName + "# Rejected Not Null", rejectedCounterNotNull);
            DogLog.log(keyName + "# Rejected Target Area", rejectedCounterTargetArea);
            DogLog.log(keyName + "# Rejected Angular Velocity", rejectedCounterAngularVelocity);
            DogLog.log(keyName + "# Rejected Invalid Position", rejectedCounterInvalidPosition);

            DogLog.log(keyName + "Heartbeat", LimelightHelpers.getHeartbeat(name));
            DogLog.log(keyName + "Temp", LimelightHelpers.getLimelightDoubleArrayEntry(name, "hw").get(), "Celsius");
            DogLog.log(keyName + "Cpu Usage", LimelightHelpers.getLimelightDoubleArrayEntry(name, "cpu").get(), "Percent");
            DogLog.log(keyName + "Pose MT1", (Robot.isBlue()
                                ? LimelightHelpers.getBotPoseEstimate_wpiBlue(name).pose
                                : LimelightHelpers.getBotPoseEstimate_wpiRed(name).pose));
            DogLog.log(keyName + "Pose MT2", (Robot.isBlue()
                                ? LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(name).pose
                                : LimelightHelpers.getBotPoseEstimate_wpiRed_MegaTag2(name).pose));
            DogLog.log(keyName + "Pipeline", LimelightHelpers.getCurrentPipelineIndex(name));

            // this yaw is seems to be the robot yaw passed into the LL
            DogLog.log(keyName + "Robot Yaw Passed In", LimelightHelpers.getIMUData(name).robotYaw);
            // this is just the yaw of the internal imu 
            DogLog.log(keyName + "IMU Yaw", LimelightHelpers.getIMUData(name).Yaw);
            DogLog.log(keyName + "Pipeline Latency", LimelightHelpers.getLatency_Pipeline(name));
    
            result = LimelightHelpers.getLatestResults(name);
            DogLog.log(keyName + "Time since last boot", result.timestamp_LIMELIGHT_publish / 1000.0, "Seconds");
            
            RawFiducial[] rawFiducials = LimelightHelpers.getRawFiducials(name);
            for(Integer i = 0; i < rawFiducials.length; i++) {
                DogLog.log(keyName + "Raw Fiducials[" + i.toString() + "]", rawFiducials[i].id);
            }
        }

        public String getName() {
            return name;
        }

        public Pose3d getLocation() {
            return location;
        }

        public boolean isEnabled() {
            return isEnabled.get();
        }

        public void setEnabled(boolean enabled) {
            this.isEnabled.set(enabled);
        }
    }
}