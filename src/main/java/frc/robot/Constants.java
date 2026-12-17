// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.CANBus;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
    public static final class RobotConstants {
        public static final String CANBUS_NAME_DRIVEBASE = "UpperCAN";
        public static final String CANBUS_NAME_MAIN = "CantShoot";
        public static final String CANBUS_NAME_RIO = "rio";

        public static final CANBus CANBUS_DRIVEBASE = new CANBus(CANBUS_NAME_DRIVEBASE);
        public static final CANBus CANBUS_MAIN = new CANBus(CANBUS_NAME_MAIN);
        public static final CANBus CANBUS_RIO = new CANBus(CANBUS_NAME_RIO);

        public static final int PORT_DRIVER = 0;
        public static final int PORT_OPERATOR = 1;

        public static final String LOG_ROOT = "2026Reefscape";
        public static final String LOG_TUNE = "Tuning";

        public static final boolean ENABLE_FOC = true;
    }

    public static final class IntakeConstants {
        public static final class DeviceIDs {
        }
        public static final class Encoders {
        }
        public static final class Controls {
        }
        public static final class Extras {
        }
    }
    public static final class FunnelConstants {
        public static final class DeviceIDs {
        }
        public static final class Encoders {
        }
        public static final class Controls {
        }
        public static final class Extras {
        }
    }
    public static final class ElevatorConstants {
        public static final class DeviceIDs {
            public static final int motorFront = 25;
            public static final int motorBack = 26;
        }
        public static final class Encoders {
            public static final double motorLimitForward = 11.616699;
            public static final double motorLimitReverse = 0.0;
            public static final double motorSensorToMechanism = 3.6;
        }
        public static final class Controls {
            public static final double posStore = 0.5;
            public static final double posAlgaeStore = 4.4;
            public static final double posCoralWait = 5.08;
            public static final double posCoralIntake = 4.53;
            public static final double posAlgaeWait = 0.0; // TODO
            public static final double posAlgaeIntake = 0.0; // TODO
            public static final double posL1 = 0.5;
            public static final double posL2 = 4.0;
            public static final double posL3 = 7.5;
            public static final double posL4 = 11.0;
            public static final double posAlgae = 11.4;

            public static final double voltsInit = 3.0;
            public static final double timeInit = 0.2;
            public static final double distInit = 0.0; // TODO
            public static final double voltsZeroing = 2.0;
            public static final double timeZeroing = 0.2;
            public static final double distZeroing = 12.0;
        }
        public static final class Extras {
            public static final double posArmSafe = 0.0; // TODO
            public static final double distSetpointCheck = 0.05; // TODO
        }
    }
    public static final class ArmConstants {
        public static final class DeviceIDs {
            public static final int motorArm = 30;
            public static final int motorEnd = 32;
            public static final int encoderArm = 31;
        }
        public static final class Encoders {
            public static final double motorArmRotorToSensor = 34.9714285714;
            public static final double motorArmSensorToMechanism = 0.88235294117647;

            public static final double encoderArmDiscontinuityPoint = 0.5;
            public static final double encoderArmMagnetOffset = 0.023681640625;
        }
        public static final class Controls {
            public static final double posStore = 0.0;
            public static final double posCoralWait = 0.5;
            public static final double posCoralIntake = 0.5;
            public static final double posAlgaeWait = 0.0; // TODO
            public static final double posAlgaeIntake = 0.0; // TODO
            public static final double posCoralReady = 0.15;
            public static final double posCoralScore = 0.25;
            public static final double posAlgaeReady = 0.07;
            public static final double posAlgaeScore = 0.07;

            public static final double voltsHold = 0.0;
            public static final double voltsIntake = 4.0;
            public static final double voltsOuttake = 4.0;
        }
        public static final class Extras {
            public static final double posMinSafe = 0.0; // TODO
            public static final double distSetpointCheck = 0.05; // TODO

            public static final boolean doOuttakeL234 = false;
        }
    }
}
