// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.RobotConstants;
import frc.robot.commands.ResetIMUCommand;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.ArmSubsystem;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.CoordinationSubsystem;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.subsystems.CoordinationSubsystem.RobotState;
import frc.robot.util.BezierCurve;
import frc.robot.util.Telemetry;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer { // TODO: Re-generate swerve code (And modify slightly (Logs, PathPlanner, etc.)?)?
    // The robot's subsystems and commands are defined here...
    public static final CommandSwerveDrivetrain subDrivetrain = TunerConstants.createDrivetrain();
    public static final ElevatorSubsystem subElevator = ElevatorSubsystem.getInstance();
    public static final ArmSubsystem subArm = ArmSubsystem.getInstance();
    public static final CoordinationSubsystem subCoord = CoordinationSubsystem.getInstance();

    // Replace with CommandPS4Controller or CommandJoystick if needed
    public static final CommandXboxController contDrive = new CommandXboxController(RobotConstants.PORT_DRIVER);
    public static final CommandXboxController contOp = new CommandXboxController(RobotConstants.PORT_OPERATOR);
    
    /** Enable SysId bindings, and disable conflicting bindings */
    public static final boolean enableSysIdBindings = false;

    /**
     * Woojin's Drive: 117.4, 0.054, 91.4, 0.76, 0.1, 0.01
     * Woojin's Rotate: 120.1, 0.145, 92.2, 0.362, 0.035, 0.03
     */
    public static BezierCurve driveBezier = new BezierCurve("drive", 151.0, 0.137, 116, 0.646, 0.1, 0.01);
    public static BezierCurve rotateBezier = new BezierCurve("rotate", 164.8, 0.093, 100, 0.84, 0.035, 0.03);
    
    public static SlewRateLimiter driveXAccelLimiter = new SlewRateLimiter(5);
    public static SlewRateLimiter driveYAccelLimiter = new SlewRateLimiter(5);
    public static SlewRateLimiter rotationAccelLimiter = new SlewRateLimiter(8.0);
    
    private static final double DEFAULT_MAX_SPEED = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
    private static final double DEFAULT_MAX_ANGULAR_RATE = RotationsPerSecond.of(0.75).in(RadiansPerSecond);

    public static boolean slewMode = false;

    public static double maxSpeed = DEFAULT_MAX_SPEED * 0.8;
    public static double maxAngularRate = DEFAULT_MAX_ANGULAR_RATE * 1;
    
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
        .withDeadband(driveBezier.getDeadband())
        .withRotationalDeadband(rotateBezier.getDeadband())
        .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    private final Telemetry logger = new Telemetry(maxSpeed);

    private final LoggedDashboardChooser<Command> autoChooser = new LoggedDashboardChooser<>(RobotConstants.LOG_ROOT + "/Auto Chooser");

    /** The container for the robot. Contains subsystems, IO devices, and commands. */
    public RobotContainer() {
        // Configure the trigger bindings, autos, etc.
        configureBindings();
        configureNamedCommands();
        configureAutos();
    }

    /**
     * Use this method to define your trigger->command mappings. Triggers can be created via the
     * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
     * predicate, or via the named factories in {@link
     * edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses for {@link
     * CommandXboxController Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller
     * PS4} controllers or {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick Flight
     * joysticks}.
     */
    private void configureBindings() {
        /* ========== SWERVE BINDINGS ========== */

        // Drive
        subDrivetrain.setDefaultCommand(
            subDrivetrain.applyRequest(() -> {
                // double driveX = driveXAccelLimiter.calculate(-driveBezier.getOutput(contDrive.getLeftY())  * maxSpeed);
                // double driveY = driveYAccelLimiter.calculate(-driveBezier.getOutput(contDrive.getLeftX())  * maxSpeed);
                double driveX = contDrive.getLeftY();
                double driveY = contDrive.getLeftX();
                boolean xNegative = driveX < 0;
                boolean yNegative = driveY < 0;
                driveX = xNegative ? (Math.pow(driveX, 2) * -1.0) : Math.pow(driveX, 2);
                driveY = yNegative ? (Math.pow(driveY, 2) * -1.0) : Math.pow(driveY, 2);
                double driveRotate = rotationAccelLimiter.calculate(-rotateBezier.getOutput(contDrive.getRightX()) * maxAngularRate);
                double joyX = -contDrive.getLeftX();
                double joyY = contDrive.getLeftY();
                double speed = driveBezier.getOutput(Math.hypot(joyX, joyY)) * maxSpeed;
                double rotation = Math.atan(joyY / joyX);
                if(joyY < 0 && joyX < 0) rotation = Math.PI - rotation;
                else if(joyY > 0 && joyX < 0) rotation = Math.PI - rotation;
                else if(joyY < 0 && joyX > 0) rotation *= -1;
                else if(joyY > 0 && joyX > 0) rotation *= -1;
                else if(joyY > 0 && joyX == 0) rotation = -Math.PI/2;
                else if(joyY < 0 && joyX == 0) rotation = Math.PI/2;
                else if(joyY == 0 && joyX < 0) rotation = Math.PI;
                else if (joyY == 0 && joyX > 0) rotation = 0;
                else if(joyY == 0 && joyX > 0) rotation = 0;
                else if(joyY == 0 && joyX == 0) rotation = 0;
                double xUsed = speed * Math.cos(rotation);
                double yUsed = speed * Math.sin(rotation);
                
                // double rotate = -rotateBezier.getOutput(contDrive.getRightX()) * maxAngularRate;
                double rotate = contDrive.getRightX();
                boolean xRotatePositive = rotate > 0;
                rotate = xRotatePositive ? (Math.pow(rotate, 2) * -1.0) * maxAngularRate : Math.pow(rotate, 2) * maxAngularRate;

                return drive.withVelocityX(slewMode ? driveX : yUsed) // Drive forward with negative Y (forward)
                .withVelocityY(slewMode ? driveY : xUsed) // Drive left with negative X (left)
                .withRotationalRate(slewMode ? driveRotate : rotate); // Drive counterclockwise with negative X (left)
                
                // return drive.withVelocityX(slewMode ? driveX : -driveBezier.getOutput(contDrive.getLeftY())  * maxSpeed) // Drive forward with negative Y (forward)
                //     .withVelocityY(slewMode ? driveY : (-driveBezier.getOutput(contDrive.getLeftX()) * maxSpeed)) // Drive left with negative X (left)
                //     .withRotationalRate(slewMode ? driveRotate : -rotateBezier.getOutput(contDrive.getRightX()) * maxAngularRate); // Drive counterclockwise with negative X (left)
            })
        );
        
        // Idle
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            subDrivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );
        
        // Log
        subDrivetrain.registerTelemetry(logger::telemeterize);
        

        /* ========== DRIVER BINDINGS ========== */

        // Normal
        contDrive.leftBumper()
            .onTrue(subCoord.setStateCmd(RobotState.STORE));
        contDrive.rightBumper()
            .onTrue(subCoord.setStateCmd(RobotState.ALGAE_STORE));
        contDrive.leftTrigger(0.2)
            .onTrue(subCoord.setStateCmd(RobotState.CORAL_WAIT))
            .onFalse(subCoord.setStateCmd(RobotState.STORE));
        contDrive.leftTrigger(0.8)
            .onTrue(subCoord.setStateCmd(RobotState.CORAL_INTAKE));
        contDrive.rightTrigger(0.2)
            .onTrue(subCoord.setStateCmd(RobotState.ALGAE_WAIT))
            .onFalse(subCoord.setStateCmd(RobotState.ALGAE_STORE));
        contDrive.rightTrigger(0.8)
            .onTrue(subCoord.setStateCmd(RobotState.ALGAE_INTAKE));

        // No SysId
        if (!enableSysIdBindings) {
            contDrive.y().onTrue(new ResetIMUCommand(subDrivetrain));
        }
        

        /* ========== OPERATOR BINDINGS ========== */

        // Normal
        contOp.povLeft()
            .onTrue(subCoord.setStateCmd(RobotState.L1_READY))
            .onFalse(new InstantCommand(() -> {
                if (subCoord.isElevatorAndArmAtSetpoint(false)) subCoord.setState(RobotState.L1_SCORE);
                else subCoord.setState(RobotState.STORE);
            }));
        contOp.povUp()
            .onTrue(subCoord.setStateCmd(RobotState.L2_READY))
            .onFalse(new InstantCommand(() -> {
                if (subCoord.isElevatorAndArmAtSetpoint(false)) subCoord.setState(RobotState.L2_SCORE);
                else subCoord.setState(RobotState.STORE);
            }));
        contOp.x()
            .onTrue(subCoord.setStateCmd(RobotState.L3_READY))
            .onFalse(new InstantCommand(() -> {
                if (subCoord.isElevatorAndArmAtSetpoint(false)) subCoord.setState(RobotState.L3_SCORE);
                else subCoord.setState(RobotState.STORE);
            }));
        contOp.y()
            .onTrue(subCoord.setStateCmd(RobotState.L4_READY))
            .onFalse(new InstantCommand(() -> {
                if (subCoord.isElevatorAndArmAtSetpoint(false)) subCoord.setState(RobotState.L4_SCORE);
                else subCoord.setState(RobotState.STORE);
            }));
        contOp.b()
            .onTrue(subCoord.setStateCmd(RobotState.ALGAE_READY))
            .onFalse(new InstantCommand(() -> {
                if (subCoord.isElevatorAndArmAtSetpoint(false)) subCoord.setState(RobotState.ALGAE_SCORE);
                else subCoord.setState(RobotState.ALGAE_STORE);
            }));
        contOp.back().and(contOp.start()).onTrue(subCoord.setStateCmd(RobotState.INIT));

        // No SysId
        if (!enableSysIdBindings) {
        }


        /* ========== DEVELOPMENT BINDINGS ========== */

        // SysId
        if (enableSysIdBindings) {
            contDrive.back().and(contDrive.y()).whileTrue(subDrivetrain.sysIdDynamic(Direction.kForward));
            contDrive.back().and(contDrive.x()).whileTrue(subDrivetrain.sysIdDynamic(Direction.kReverse));
            contDrive.start().and(contDrive.y()).whileTrue(subDrivetrain.sysIdQuasistatic(Direction.kForward));
            contDrive.start().and(contDrive.x()).whileTrue(subDrivetrain.sysIdQuasistatic(Direction.kReverse));
        }
    }
    private void configureNamedCommands() {
    }
    private void configureAutos() {
    }

    public ChassisSpeeds getRobotFieldCentricVeloc() {
        return new ChassisSpeeds(
            -driveBezier.getOutput(contDrive.getLeftY()) * maxSpeed,
            -driveBezier.getOutput(contDrive.getLeftX()) * maxSpeed,
            -rotateBezier.getOutput(contDrive.getRightX()) * maxAngularRate
        );
    }

    /**
     * Use this to pass the autonomous command to the main {@link Robot} class.
     *
     * @return the command to run in autonomous
     */
    public Command getAutonomousCommand() {
        // The chosen command will be run in autonomous. This can be null.
        return autoChooser.get();
    }
}
