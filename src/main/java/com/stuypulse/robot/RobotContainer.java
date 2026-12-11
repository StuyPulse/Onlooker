/************************ PROJECT PHIL ************************/
/* Copyright (c) 2024 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/

package com.stuypulse.robot;

import com.stuypulse.robot.commands.auton.DoNothingAuton;
import com.stuypulse.robot.commands.swerve.SwerveDriveLocked;
import com.stuypulse.robot.commands.swerve.SwerveResetHeading;
import com.stuypulse.robot.commands.swerve.SwerveServo;
import com.stuypulse.robot.commands.vision.VisionEnableLimelight;
import com.stuypulse.robot.commands.vision.VisionEnablePhotonCamera;
import com.stuypulse.robot.constants.Cameras;
import com.stuypulse.robot.constants.DriverConstants;
import com.stuypulse.robot.constants.Ports;
import com.stuypulse.robot.constants.Settings;
import com.stuypulse.robot.subsystems.swerve.CommandSwerveDrivetrain;
import com.stuypulse.robot.subsystems.vision.LimelightVision;
import com.stuypulse.stuylib.input.Gamepad;
import com.stuypulse.stuylib.input.gamepads.AutoGamepad;
import com.stuypulse.stuylib.network.SmartBoolean;

import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;

public class RobotContainer {
    public interface EnabledSubsystems {
        SmartBoolean SWERVE = new SmartBoolean("Enabled Subsystems/Swerve Is Enabled", true);
        SmartBoolean LIMELIGHT = new SmartBoolean("Enabled Subsystems/Limelight Is Enabled", false);
        SmartBoolean ARDUCAM2MP = new SmartBoolean("Enabled Subsystems/Arducam 2mp Is Enabled", true);
    }
    // Gamepads
    public static final Gamepad driver = new AutoGamepad(Ports.Gamepad.DRIVER);
    
    // Subsystem
    CommandSwerveDrivetrain swerve;
    LimelightVision vision;

    // Autons
    private static SendableChooser<Command> autonChooser = new SendableChooser<>();

    // Robot container

    public RobotContainer() {
        swerve = CommandSwerveDrivetrain.getInstance();
        vision = LimelightVision.getInstance();

        configureDefaultCommands();
        configureButtonBindings();
        configureAutons();
    }

    /****************/
    /*** DEFAULTS ***/
    /****************/

    private void configureDefaultCommands() {
        // swerve.setDefaultCommand(new SwerveDriveDrive(driver));
        // swerve.setDefaultCommand(new SwerveDriveLocked(driver, driver::getRawBottomButton, () -> vision.getBestDetectedObject()));
        swerve.setDefaultCommand(new SwerveDriveLocked(driver, () -> {
            return driver.getRightStick().magnitude() <= DriverConstants.Driver.Turn.DEADBAND;
        }, vision::getBestDetectedObject));
    }

    /***************/
    /*** BUTTONS ***/
    /***************/

    private void configureButtonBindings() {
        driver.getTopButton()
             .whileTrue(new SwerveServo(true, () -> vision.getBestDetectedObject()));
        driver.getLeftButton()
            .onTrue(new VisionEnableLimelight(Cameras.LimelightCameras[0], true))
            .onTrue(new VisionEnablePhotonCamera(Cameras.photonCameras[0], false));
        driver.getRightButton()
            .onTrue(new VisionEnableLimelight(Cameras.LimelightCameras[0], false))
            .onTrue(new VisionEnablePhotonCamera(Cameras.photonCameras[0], true));
        driver.getBottomButton()
            .onTrue(new VisionEnableLimelight(Cameras.LimelightCameras[0], false))
            .onTrue(new VisionEnablePhotonCamera(Cameras.photonCameras[0], false));

        driver.getDPadUp()
            .onTrue(new SwerveResetHeading());
    }

    /**************/
    /*** AUTONS ***/
    /**************/

    public void configureAutons() {
        autonChooser.setDefaultOption("Do Nothing", new DoNothingAuton());

        SmartDashboard.putData("Autonomous", autonChooser);
    }

    public Command getAutonomousCommand() {
        return autonChooser.getSelected();
    }

    public void perioidicAfterScheduler() {
        vision.periodicAfterScheduler();
    }
}
