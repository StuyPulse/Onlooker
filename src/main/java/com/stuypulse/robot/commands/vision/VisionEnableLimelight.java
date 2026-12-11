package com.stuypulse.robot.commands.vision;

import com.stuypulse.robot.constants.Cameras.LimelightCam;

import edu.wpi.first.wpilibj2.command.InstantCommand;

public class VisionEnableLimelight extends InstantCommand {
    
    private final LimelightCam cam;
    private final boolean enabled;

    public VisionEnableLimelight(LimelightCam cam, boolean enabled) {
        this.cam = cam;
        this.enabled = enabled;
    }

    @Override
    public void execute() {
        cam.setEnabled(enabled);
    }
}
