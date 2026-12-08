/************************ PROJECT ONLOOKER *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.commands.swerve;

import java.util.function.Supplier;

import com.stuypulse.robot.subsystems.swerve.CommandSwerveDrivetrain;
import com.stuypulse.stuylib.streams.numbers.IStream;

import dev.doglog.DogLog;
import edu.wpi.first.wpilibj2.command.Command;

public class SwerveServo extends Command {

    private final CommandSwerveDrivetrain swerve;

    private final IStream speed;
    private final IStream turn;

    public SwerveServo(boolean flip, Supplier<Double> tx, Supplier<Double> ta) {
        swerve = CommandSwerveDrivetrain.getInstance();

        speed = IStream.create(() -> 0.01 / ta.get());


        turn = IStream.create(() -> tx.get() * (flip ? -0.1 : 0.1));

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