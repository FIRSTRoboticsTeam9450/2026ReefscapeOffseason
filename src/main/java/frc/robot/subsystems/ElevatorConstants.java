package frc.robot.subsystems;

public class ElevatorConstants {
        // CAN configuration
        public static final int LEADER_ID = 20;
        public static final int FOLLOWER_ID = 21;
        // public static final String CAN_BUS = "CANivore";

        // Mechanical configuration
        public static final double GEAR_RATIO = 4.5;
        public static final double PULLEY_DIAMETER = 1.5;
        public static final double CARRIAGE_WEIGHT_LBS = 13.0;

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

        // Raising motion profile
        public static final double UP_VELOCITY = 60.0;
        public static final double UP_ACCELERATION = 120.0;
        public static final double UP_JERK = 600.0;

        // Lowering motion profile
        public static final double DOWN_VELOCITY = 45.0;
        public static final double DOWN_ACCELERATION = 90.0;
        public static final double DOWN_JERK = 450.0;

        // PID and feedforward - initial estimates
        public static final double KP = 5.0;
        public static final double KI = 0.0;
        public static final double KD = 0.1;

        public static final double KS = 0.15;
        public static final double KG = 0.25;
        public static final double KV = 0.54;
        public static final double KA = 0.01;

        // Current limits
        public static final double STATOR_LIMIT = 60.0;
        public static final double SUPPLY_LIMIT = 40.0;

        // Scoring tolerance
        public static final double POSITION_TOLERANCE = 0.5;
        public static final double VELOCITY_TOLERANCE = 1.0;
}
