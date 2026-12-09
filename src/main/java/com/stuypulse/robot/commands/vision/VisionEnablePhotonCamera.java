package com.stuypulse.robot.commands.vision;

import com.stuypulse.robot.constants.Cameras.PhotonCam;

import edu.wpi.first.wpilibj2.command.InstantCommand;

public class VisionEnablePhotonCamera extends InstantCommand {
    
    private final PhotonCam cam;
    private final boolean enabled;

    public VisionEnablePhotonCamera(PhotonCam cam, boolean enabled) {
        this.cam = cam;
        this.enabled = enabled;
    }

    @Override
    public void execute() {
        cam.setEnabled(enabled);
    }
}
