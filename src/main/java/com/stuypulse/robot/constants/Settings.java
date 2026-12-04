/************************ PROJECT PHIL ************************/
/* Copyright (c) 2024 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/

package com.stuypulse.robot.constants;

import com.stuypulse.stuylib.network.SmartBoolean;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;

/*-
 * File containing tunable settings for every subsystem on the robot.
 *
 * We use DogLog's tunables in order to have tunable
 * values that we can edit on Shuffleboard.
 */
public interface Settings {
    public interface Swerve {
        public final double MODULE_VELOCITY_DEADBAND_M_PER_S = 0.1;
        public final double ROTATIONAL_DEADBAND_RAD_PER_S = 0.1;
        public interface Constraints {
            public final double MAX_VELOCITY_M_PER_S = 4.16;

            public final double MAX_ANGULAR_VEL_RAD_PER_S = Units.degreesToRadians(300.0);

            public final double MAX_ACCEL_M_PER_S_SQUARED = 15.0;
            public final double MAX_ANGULAR_ACCEL_RAD_PER_S_SQUARED = Units.degreesToRadians(900.0);
        }
    }
    
    public interface Vision {
        public final Vector<N3> MT1_STDEVS = VecBuilder.fill(0.5, 0.5, 1.0);
        public final Vector<N3> MT2_STDEVS = VecBuilder.fill(0.7, 0.7, 694694.0);
        public final int RESET_IMU_INDEX = 1;
        public final int INTERNAL_EXTERNAL_ASSIST_INDEX = 4;
        public final Translation2d INVALID_POSITION = new Translation2d(8.2705, 4.0345);
        public final double INVALID_POSITION_TOLERANCE_M = 0.05;
        public final double MAX_ANGULAR_VELOCITY_RAD_SEC = 2 * Math.PI;
        double MIN_TAG_AREA = 5; //TODO: MAKE SURE THIS IS A GOOD VALUE!!!
        public final double MIN_CYCLE_LL_HB = 1; // TODO: tune
        public final double FUEL_RADIUS_M = Units.inchesToMeters(2.955);
        public final double TARGETAREA_SCALAR = 102.0;

        SmartBoolean HDR_ENABLED = new SmartBoolean("Vision/HDR Enabled?", false);
        double HDR_TIMEOUT_SEC = 0.25;

        public final double BUZZ_DEBOUNCE = 0.25;
    }
}
