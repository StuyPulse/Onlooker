/************************ PROJECT ONLOOKER *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.commands.swerve;

import static edu.wpi.first.units.Units.Rotation;

import java.util.Optional;
import java.util.function.Supplier;

import com.stuypulse.robot.subsystems.swerve.CommandSwerveDrivetrain;
import com.stuypulse.robot.util.vision.DetectedObject;
import com.stuypulse.stuylib.streams.numbers.IStream;

import dev.doglog.DogLog;
import edu.wpi.first.wpilibj2.command.Command;

public class SwerveServo extends Command {

    private final CommandSwerveDrivetrain swerve;

    private final IStream speed;
    private final IStream turn;

    public SwerveServo(boolean flip, Supplier<Optional<DetectedObject>> object) {
        swerve = CommandSwerveDrivetrain.getInstance();

        if(object.get().isEmpty()) {
            speed = IStream.create(() -> 0);
            turn = IStream.create(() -> 0);
        } else {
            speed = IStream.create(() -> 0.02 / object.get().get().area());
            turn = IStream.create(() -> object.get().get().yaw().in(Rotation) * (flip ? -1 : 1));
        }

        addRequirements(swerve);
    }

    @Override
    public void execute() {
        DogLog.log("Swerve/Servo Speed", speed.getAsDouble());
        DogLog.log("Swerve/Servo Turn", turn.getAsDouble());

        swerve.setControl(swerve.getRobotCentricSwerveRequest()
            .withVelocityX(speed.get())
            .withRotationalRate(-turn.get())
        );
    }
}