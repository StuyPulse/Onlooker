/** ********************** PROJECT TRIBECBOT ************************ */
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/** ************************************************************ */
package com.stuypulse.robot.subsystems.vision;

import static edu.wpi.first.units.Units.Degree;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;

import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

import com.stuypulse.robot.Robot;
import com.stuypulse.robot.constants.Cameras;
import com.stuypulse.robot.constants.Cameras.LimelightCam;
import com.stuypulse.robot.constants.Cameras.LimelightCam.Pipeline;
import com.stuypulse.robot.constants.Cameras.LimelightCam.RejectionValue;
import com.stuypulse.robot.constants.Cameras.PhotonCam;
import com.stuypulse.robot.constants.Settings;
import com.stuypulse.robot.subsystems.swerve.CommandSwerveDrivetrain;
import com.stuypulse.robot.util.vision.DetectedObject;
import com.stuypulse.robot.util.vision.LimelightHelpers;
import com.stuypulse.robot.util.vision.LimelightHelpers.IMUData;
import com.stuypulse.robot.util.vision.LimelightHelpers.LimelightTarget_Detector;
import com.stuypulse.robot.util.vision.LimelightHelpers.PoseEstimate;
import com.stuypulse.stuylib.network.SmartBoolean;
import com.stuypulse.stuylib.streams.booleans.BStream;
import com.stuypulse.stuylib.streams.booleans.filters.BDebounce;

import dev.doglog.DogLog;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class LimelightVision extends SubsystemBase {

    private static final LimelightVision instance;

    static {
        instance = new LimelightVision();
    }

    public static LimelightVision getInstance() {
        return instance;
    }

    private String[] names;
    private SmartBoolean enabled;
    private int maxTagCount;
    private MegaTagMode megaTagMode;

    private Pose2d[] limelightPoseArray;

    private boolean hasData;
    private BStream debouncedHasData;

    //todo remove optional
    private Optional<ArrayList<DetectedObject>> detectedObjects = Optional.empty();
    
    public enum MegaTagMode {
        MEGATAG1,
        MEGATAG2
    }

    public void setPipeline(Pipeline pipeline) {
        for (LimelightCam camera : Cameras.LimelightCameras) {
            camera.setPipeline(pipeline);
        }
    }

    public LimelightVision() {
        limelightPoseArray = new Pose2d[Cameras.LimelightCameras.length];

        names = new String[Cameras.LimelightCameras.length];

        maxTagCount = 0;

        for (int i = 0; i < Cameras.LimelightCameras.length; i++) {
            names[i] = Cameras.LimelightCameras[i].getName();
            Pose3d robotRelativePose = Cameras.LimelightCameras[i].getLocation();
            LimelightHelpers.setCameraPose_RobotSpace(
                    names[i],
                    robotRelativePose.getX(),
                    robotRelativePose.getY(),
                    robotRelativePose.getZ(),
                    Units.radiansToDegrees(robotRelativePose.getRotation().getX()),
                    Units.radiansToDegrees(robotRelativePose.getRotation().getY()),
                    Units.radiansToDegrees(robotRelativePose.getRotation().getZ()));

            limelightPoseArray[i] = new Pose2d();
        }

        enabled = new SmartBoolean("Vision/Is Enabled", true);
        megaTagMode = MegaTagMode.MEGATAG1;
        setIMUMode(1);

        debouncedHasData = BStream.create(
                () -> hasData)
                .filtered(new BDebounce.Both(Settings.Vision.BUZZ_DEBOUNCE));

        setPipeline(Pipeline.OBJ_DET);
    }

    public void setAllLTagWhitelist(int... ids) {
        for (String name : names) {
            LimelightHelpers.SetFiducialIDFiltersOverride(name, ids);
        }
    }

    public void enable() {
        enabled.set(true);
    }

    public void disable() {
        enabled.set(false);
    }

    public void setMegaTagMode(MegaTagMode mode) {
        this.megaTagMode = mode;
    }

    public int getMaxTagCount() {
        return this.maxTagCount;
    }

    public void setIMUMode(int mode) {
        for (String name : names) {
            LimelightHelpers.SetIMUMode(name, mode);
        }
    }

    /**
     * Allows you to set the convergence speed of the internal LL IMU and robot
     * gyro.
     *
     * @param assistValue, an double that sets the correction speed of the
     *                     complementary filter for the IMU. IMU Mode 4 uses the
     *                     fusing of the
     *                     internal IMU (1khz) with the external gyro reading as
     *                     well. Higher values
     *                     ranging towards 1 indicate a faster convergence of
     *                     internal IMU to the
     *                     robot IMU mode. Defaults to 0.001.
     */
    public void setIMUAssistValue(double assistValue) {
        for (String name : names) {
            LimelightHelpers.SetIMUAssistAlpha(name, assistValue);
        }
    }

    /**
     * Restricts detection to only the specified tags by passing them directly
     * as the whitelist.
     *
     * @param tagsToWhitelist array of tag IDs to allow for detection
     * @param limelight       the name of the Limelight camera to configure
     */
    public void setTagWhitelist(int[] tagsToWhitelist, String limelight) {
        LimelightHelpers.SetFiducialIDFiltersOverride(limelight, tagsToWhitelist);
    }

    public IMUData[] getIMUData() {
        IMUData[] data = new IMUData[Cameras.LimelightCameras.length];

        for (int i = 0; i < Cameras.LimelightCameras.length; i++) {
            data[i] = LimelightHelpers.getIMUData(Cameras.LimelightCameras[i].getName());
        }

        return data;
    }

    public boolean hasData() {
        return debouncedHasData.get();
    }

    private Optional<Pose3d> getObjectFieldPose(double distance, Pose3d currentRobotPose, Pose3d camPose, Translation3d rotatedUnitRay) {
        if (!Double.isFinite(rotatedUnitRay.getNorm()) || rotatedUnitRay.getNorm() == 0) {
            return Optional.empty();
        }

        DogLog.log("Vision/distance to obj", distance);

        // Finally get the actual vector relative to the camera
        final Translation3d camToPieceRay = rotatedUnitRay.times(distance / rotatedUnitRay.getNorm());

        // Obtain the field relative camera to object vector
        final Pose3d fieldRelObjPose = new Pose3d(camPose.getTranslation().plus(camToPieceRay), new Rotation3d());

        return Optional.of(fieldRelObjPose);
    }

    /**
     * Gets the field relative object pose.
     * 
     * @param currentRobotPose Current robot pose
     * @param robotToCamera    The camera's position relative to the robot's pose
     * @param yawRad           The yaw of the target object, check if this needs to
     *                         be negative
     * @param pitchRad         The pitch of the target object, check if this needs
     *                         to be negative
     * @param targetID         The class of object you are dealing with
     * @param targetHeight     The target's height, in meters
     * @return A field-relative object pose, if one can be calculated
     */
    @SuppressWarnings("unused")
    private Optional<Pose3d> getObjectFieldPose(
            Pose3d currentRobotPose, Transform3d robotToCamera, double yawRad, double pitchRad, double targetHeight,
            double targetID) {
        final Pose3d cameraPose = currentRobotPose.transformBy(robotToCamera);

        // Ray w/ horizontal length of 1, to be rotated and normalized later
        final Translation3d unrotatedURay = new Translation3d(1.0, -Math.tan(yawRad), -Math.tan(pitchRad));

        // Rotate the ray and obtain a ray that needs to be scaled but is proportional
        // to the actual one
        final Translation3d rotatedURay = unrotatedURay.rotateBy(cameraPose.getRotation());

        // Get how much you would drop if you traveled across the ray for 1 meter
        final double vertDropPerMeter = rotatedURay.getZ() / rotatedURay.getNorm();

        // Reject stupidly small vertical drops
        if (Math.abs(vertDropPerMeter) < 1e-6) {
            return Optional.empty();
        }

        // Therefore diff in height divided by this vertical drop gives you an accurate
        // representation of the distance:
        final double distance = Math.abs(targetHeight - cameraPose.getZ()) / vertDropPerMeter;

        if (distance <= 0 || !Double.isFinite(distance)) {
            return Optional.empty();
        }

        return getObjectFieldPose(distance, currentRobotPose, cameraPose, rotatedURay);
    }

    @SuppressWarnings("unused")
    private Optional<Pose3d> getObjectFieldPose(
            Pose3d currentRobotPose, Transform3d robotToCamera, double yawRad, double pitchRad, double targetHeight,
            double targetID, double targetAreaPercent) {

        if (!Double.isFinite(targetAreaPercent) || targetAreaPercent <= 0) {
            return Optional.empty();
        }
        final Pose3d cameraPose = currentRobotPose.transformBy(robotToCamera);

        // Ray w/ horizontal length of 1, to be rotated and normalized later
        final Translation3d unrotatedURay = new Translation3d(1.0, -Math.tan(yawRad), -Math.tan(pitchRad));

        // Rotate the ray and obtain a ray that needs to be scaled but is proportional
        // to the actual one
        final Translation3d rotatedURay = unrotatedURay.rotateBy(cameraPose.getRotation());

        final double distance = Settings.Vision.TARGETAREA_SCALAR / Math.sqrt(targetAreaPercent) + targetHeight;

        if (distance <= 0 || !Double.isFinite(distance)) {
            return Optional.empty();
        }

        return getObjectFieldPose(distance, currentRobotPose, cameraPose, rotatedURay);
    }

    public Optional<DetectedObject> getBestDetectedObject() {
        if(detectedObjects.isPresent() && !detectedObjects.get().isEmpty()) {
            return Optional.of(detectedObjects.get().get(0));
        }
        return Optional.empty();
    }

    private int timestamp = 0;

    public void periodicAfterScheduler() {
        if (!enabled.get()) return;

        hasData = false;
        this.maxTagCount = 0;
        timestamp++;

        if(detectedObjects.isPresent()) {
            for(int i=0; i<detectedObjects.get().size(); i++) {
                if(detectedObjects.get().get(i).expired(timestamp)) {
                    detectedObjects.get().remove(i);
                }
            }
        }

        detectedObjects = Optional.empty();
        
        Pose2d robotPose2d = CommandSwerveDrivetrain.getInstance().getPose();

        for (LimelightCam currentCam : Cameras.LimelightCameras) {
            currentCam.updateHeartBeat();
            currentCam.updateLatency();

            if (!currentCam.isEnabled()) {
                continue;
            }

            String limelightName = currentCam.getName();
            robotPose2d = CommandSwerveDrivetrain.getInstance().getPose();
            
            // Seed robot heading (used by MT2)
            LimelightHelpers.SetRobotOrientation(
                    limelightName,
                    (robotPose2d.getRotation().getDegrees()
                            + (Robot.isBlue() ? 0 : 180)) % 360,
                    0,
                    0,
                    0,
                    0,
                    0);
                    
            if (currentCam.isObjectDetector()) {
                Optional<LimelightTarget_Detector[]> cachedDetections = currentCam.getLatestObjectDetections();
                
                if(cachedDetections.isEmpty()) {
                    continue;
                }
                
                DogLog.log("Vision/Object Detection/Detections", Arrays.toString(cachedDetections.get()));
                
                for (int j = 0; j < cachedDetections.get().length; j++) {
                    if(cachedDetections.get()[j].classID != Settings.Vision.FUEL_CLASS_ID) {
                        continue;
                    }

                    hasData = true;

                    LimelightTarget_Detector obj = cachedDetections.get()[j];
                    Transform3d currentCamLocation = new Transform3d(currentCam.getLocation().getTranslation(),
                            currentCam.getLocation().getRotation());

                    Optional<Pose3d> fieldToObj = getObjectFieldPose(
                            new Pose3d(robotPose2d),
                            currentCamLocation,
                            Units.degreesToRadians(obj.tx),
                            Units.degreesToRadians(obj.ty),
                            Settings.Vision.FUEL_RADIUS_M,
                            obj.classID);

                    if (fieldToObj.isEmpty()) {
                        continue;
                    }
                    
                    // Only update the cached poses if a new pose was found so that you dont lose the old ones if you want them
                    if (detectedObjects.isEmpty()) {
                        detectedObjects = Optional.of(new ArrayList<DetectedObject>());
                    }
                    
                    detectedObjects.get().add(0, new DetectedObject(
                        Degree.of(obj.tx), 
                        Degree.of(obj.ty), 
                        obj.ta, 
                        fieldToObj.get(),
                        timestamp));
                }
            } else {
                PoseEstimate poseEstimate;
                // MegaTag switching
                if (megaTagMode == MegaTagMode.MEGATAG1) {
                    poseEstimate = Robot.isBlue()
                            ? LimelightHelpers.getBotPoseEstimate_wpiBlue(limelightName)
                            : LimelightHelpers.getBotPoseEstimate_wpiRed(limelightName);
                } else {
                    poseEstimate = Robot.isBlue()
                            ? LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(limelightName)
                            : LimelightHelpers.getBotPoseEstimate_wpiRed_MegaTag2(limelightName);
                }
                // Adding to pose estimator
                boolean notNull = false;
                boolean withinAngularVelocityTolerance = false;
                boolean withinInvalidPositionTolerance = false;

                if (poseEstimate != null && poseEstimate.tagCount > 0) {
                    notNull = true;
                    if (poseEstimate.pose.getTranslation().getDistance(Settings.Vision.INVALID_POSITION) < Settings.Vision.INVALID_POSITION_TOLERANCE_M) {
                        withinInvalidPositionTolerance = true;
                    } else {
                        currentCam.incrementRejection(RejectionValue.INVALID_POSITION);
                    }

                    if (CommandSwerveDrivetrain.getInstance().getChassisSpeeds().omegaRadiansPerSecond < Settings.Vision.MAX_ANGULAR_VELOCITY_RAD_SEC) {
                        withinAngularVelocityTolerance = true;
                    } else {
                        currentCam.incrementRejection(RejectionValue.ANGULAR_VELOCITY);
                    }

                    Pose2d robotPose = poseEstimate.pose;
                    double timestamp = poseEstimate.timestampSeconds;

                    boolean isAcceptablePose = notNull && withinAngularVelocityTolerance && !withinInvalidPositionTolerance;

                    if (megaTagMode == MegaTagMode.MEGATAG1 && isAcceptablePose) {
                        CommandSwerveDrivetrain.getInstance().addVisionMeasurement(robotPose, timestamp, Settings.Vision.MT1_STDEVS);
                        hasData = true;
                    } else if (megaTagMode == MegaTagMode.MEGATAG2 && isAcceptablePose) {
                        CommandSwerveDrivetrain.getInstance().addVisionMeasurement(robotPose, timestamp,
                                Settings.Vision.MT2_STDEVS);
                        hasData = true;
                    }
                    
                    DogLog.log("Vision/Within Invalid Position Tolerance", withinInvalidPositionTolerance);
                    DogLog.log("Vision/Within Angular Velocity Tolerance", withinAngularVelocityTolerance);
                    DogLog.log("Vision/Not Null", notNull);
                    DogLog.log("Vision/Pose", robotPose);
                    DogLog.log("Vision/Pose X Component", robotPose.getX(), "Meters");
                    DogLog.log("Vision/Pose Y Component", robotPose.getY(), "Meters");
                    DogLog.log("Vision/Pose Theta", robotPose.getRotation().getDegrees(), "Degrees");
                    DogLog.log("Vision/" + limelightName + " Has Data", true);

                } else {
                    DogLog.log("Vision/" + limelightName + " Has Data", false);
                    currentCam.incrementRejection(RejectionValue.NOT_NULL);
                }

                DogLog.log("Vision/MegaTag Mode", megaTagMode.toString());
            }
        }
        
        for(LimelightCam cam : Cameras.LimelightCameras) { cam.log(); } //Log outside the loop so that all are logged even if their loop ended early

        for(PhotonCam currentCamera : Cameras.photonCameras) {
            if(!currentCamera.isEnabled()) continue;
            final List<PhotonPipelineResult> results = currentCamera.camera().getAllUnreadResults();
            for (PhotonPipelineResult result : results) {
                if (!result.hasTargets()) {
                    continue;
                }

                if(result.getBestTarget() == null) continue;

                SmartDashboard.putNumber("Vision/photon last timestamp", result.getTimestampSeconds());

                detectedObjects = Optional.empty();

                for(PhotonTrackedTarget target : result.targets) {
                    hasData = true;

                    DogLog.log("Vision/photon/yaw", target.getYaw());
                    DogLog.log("Vision/photon/pitch", target.getPitch());

                    Optional<Pose3d> fieldToObj = getObjectFieldPose(
                            new Pose3d(robotPose2d),
                            new Transform3d(currentCamera.location().getTranslation(), Rotation3d.kZero),
                            Units.degreesToRadians(target.getYaw()),
                            Units.degreesToRadians(target.getPitch()),
                            Settings.Vision.FUEL_RADIUS_M,
                            target.objDetectId);

                    // if (fieldToObj.isEmpty()) {
                    //     continue;
                    // }

                    // DogLog.log("Vision/photon/field to obj", fieldToObj.get().getTranslation().getDistance(new Translation3d()));
                    
                    // // Only update the cached poses if a new pose was found so that you dont lose the old ones if you want them
                    if (detectedObjects.isEmpty()) {
                        detectedObjects = Optional.of(new ArrayList<DetectedObject>());
                    }
                    
                    detectedObjects.get().add(new DetectedObject(
                        Degree.of(-target.getYaw()), 
                        Degree.of(-target.getPitch()), 
                        target.area, 
                        new Pose3d(),
                        timestamp));
                }
            }
        }

        DogLog.log("Vision/Has Data", hasData);

        if(detectedObjects.isPresent()) {
            if(hasData) {
                for(int i=0; i<detectedObjects.get().size(); i++) {
                            if(detectedObjects.get().removeIf((obj) -> {
                                return obj.timestamp() < timestamp;
                            }));
                        }
            }
            DogLog.log("Vision/FUEL", detectedObjects.get().toArray(DetectedObject[]::new));
        } else {
            DogLog.log("Vision/FUEL", false);
        }
    }
}