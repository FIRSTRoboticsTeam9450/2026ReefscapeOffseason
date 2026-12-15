package frc.robot.subsystems;

public class ElevatorConstants {
        // CAN configuration
        public static final int LEADER_ID = 20;
        public static final int FOLLOWER_ID = 21;

        // Mechanical configuration
        public static final double GEAR_RATIO = 4.5;
        public static final double PULLEY_DIAMETER = 1.5;
        public static final double CARRIAGE_WEIGHT_LBS = 13.0;

        public static final double motorToPivot = 36;

        public static final double INCHES_PER_ROTATION = Math.PI * PULLEY_DIAMETER;

        // Travel limits
        public static final double MIN_HEIGHT = 0.0;
        public static final double MAX_HEIGHT = 72.0;

        // Scoring positions (inches)
        public static final double LEVEL_1 = 6.0;
        public static final double LEVEL_2 = 30.0;
        public static final double LEVEL_3 = 48.0;
        public static final double LEVEL_4 = 70.0;
        public static final double STORE = 24.0;

        // motion profile
        public static final double VELOCITY = 60.0;
        public static final double ACCELERATION = 120.0;
        public static final double JERK = 600.0;

        // Current limits
        public static final double STATOR_LIMIT = 60.0;
        public static final double SUPPLY_LIMIT = 40.0;

        // Scoring tolerance
        public static final double POSITION_TOLERANCE = 0.5;
        public static final double VELOCITY_TOLERANCE = 1.0;
}
