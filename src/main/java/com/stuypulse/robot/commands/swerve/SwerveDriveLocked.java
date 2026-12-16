/************************ PROJECT ONLOOKER *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.commands.swerve;

import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Second;

import java.util.Optional;
import java.util.function.Supplier;

import com.stuypulse.robot.constants.Settings;
import com.stuypulse.robot.constants.DriverConstants.Driver.Drive;
import com.stuypulse.robot.constants.DriverConstants.Driver.Turn;
import com.stuypulse.robot.constants.Settings.Swerve;
import com.stuypulse.robot.subsystems.swerve.CommandSwerveDrivetrain;
import com.stuypulse.robot.util.vision.DetectedObject;
import com.stuypulse.stuylib.input.Gamepad;
import com.stuypulse.stuylib.math.SLMath;
import com.stuypulse.stuylib.math.Vector2D;
import com.stuypulse.stuylib.streams.numbers.IStream;
import com.stuypulse.stuylib.streams.numbers.filters.LowPassFilter;
import com.stuypulse.stuylib.streams.vectors.VStream;
import com.stuypulse.stuylib.streams.vectors.filters.VDeadZone;
import com.stuypulse.stuylib.streams.vectors.filters.VLowPassFilter;
import com.stuypulse.stuylib.streams.vectors.filters.VRateLimit;

import dev.doglog.DogLog;
import dev.doglog.internal.tunable.Tunable;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.IntegerSubscriber;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Command;

public class SwerveDriveLocked extends Command {

    private final CommandSwerveDrivetrain swerve;

    private final Gamepad driver;

    private final VStream speed;
    private final IStream turn;

    private final Supplier<Optional<DetectedObject>> object;
    private final Supplier<Boolean> trigger;

    private final DoubleSubscriber kP = DogLog.tunable("Swerve/Servo kP", 6.0);
    private final DoubleSubscriber kD = DogLog.tunable("Swerve/Servo kD", 0.0);
    private final PIDController turnController;

    public SwerveDriveLocked(Gamepad driver, Supplier<Boolean> trigger, Supplier<Optional<DetectedObject>> object) {
        swerve = CommandSwerveDrivetrain.getInstance();

        speed = VStream.create(this::getDriverInputAsVelocity)
        .filtered(
            new VDeadZone(Drive.DEADBAND), 
            x -> x.clamp(1),
            x -> x.pow(Drive.POWER),
            x -> x.mul(Swerve.Constraints.MAX_VELOCITY_M_PER_S),
            new VRateLimit(Swerve.Constraints.MAX_ACCEL_M_PER_S_SQUARED),
            new VLowPassFilter(Drive.RC)
        );

        this.object = object;
        this.trigger = trigger;

        turn = IStream.create(driver::getRightX)
        .filtered(
            x -> SLMath.deadband(x, Turn.DEADBAND),
            x -> SLMath.spow(x, Turn.POWER),
            x -> x * Swerve.Constraints.MAX_ANGULAR_VEL_RAD_PER_S,
            new LowPassFilter(Turn.RC)
        );

        this.driver = driver;

        turnController = new PIDController(kP.get(), 0, kD.get());

        turnController.setSetpoint(0);
        addRequirements(swerve);
    }

    private Vector2D getDriverInputAsVelocity() {
        return new Vector2D(driver.getLeftStick().y, -driver.getLeftStick().x);
    }

    @Override
    public void execute() {
        AngularVelocity radPerSec;
        
        if(trigger.get() && object.get().isPresent()) {
            turnController.setPID(kP.get(), 0, kD.get());
            AngularVelocity calculation = RadiansPerSecond.of(1.3*-turnController.calculate(object.get().get().yaw().in(Radians)));
            DogLog.log("Swerve/Servo Calc", calculation);
            DogLog.log("Swerve/Servo Yaw", object.get().get().yaw().in(Radians));
            radPerSec = calculation;
        } else {
            radPerSec = RadiansPerSecond.of(-turn.getAsDouble());
        }

        DogLog.log("Swerve/Servo Lock Turn", radPerSec.in(DegreesPerSecond));
        
        swerve.setControl(swerve.getFieldCentricSwerveRequest()
            .withVelocityX(speed.get().x)
            .withVelocityY(speed.get().y)
            .withRotationalRate(radPerSec.in(RadiansPerSecond))
        );
    }
}