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
    public static final String DRIVEBASE_CANBUS_NAME = "Drivebase";
    public static final String MAIN_SYSTEMS_CANBUS_NAME = "UpperCAN";
    public static final String RIO_BUS_NAME = "rio";

    public static final CANBus DRIVEBASE_CANBUS = new CANBus(DRIVEBASE_CANBUS_NAME);
    public static final CANBus MAIN_SYSTEMS_CANBUS = new CANBus(MAIN_SYSTEMS_CANBUS_NAME);
    public static final CANBus RIO_BUS = new CANBus(RIO_BUS_NAME);

    public static final boolean ENABLE_FOC = true;

    public static final int DRIVER_CONTROLLER_PORT = 0;
    public static final int OPERATOR_CONTROLLER_PORT = 1;
  }

  public static final class IntakeConstants {
    public static final class DeviceIDs {
    }
    public static final class Positions {
    }
  }
  public static final class FunnelConstants {
    public static final class DeviceIDs {
    }
    public static final class Positions {
    }
  }
  public static final class ElevatorConstants {
    public static final class DeviceIDs {
      public static final int motorFront = 25;
      public static final int motorBack = 26;
    }
    public static final class Positions {
      public static final int posStore = -1; // TODO
      public static final int posL1 = -1; // TODO
      public static final int posL2 = -1; // TODO
      public static final int posL3 = -1; // TODO
      public static final int posL4 = -1; // TODO
      public static final int posAlgae = -1; // TODO
    }
  }
  public static final class ArmConstants {
    public static final class DeviceIDs {
    }
    public static final class Positions {
    }
  }
}
