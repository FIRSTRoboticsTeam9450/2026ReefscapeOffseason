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
import frc.robot.subsystems.ArmSubsystem.ArmArmState;
import frc.robot.subsystems.ArmSubsystem.ArmEndState;
import frc.robot.subsystems.ElevatorSubsystem.ElevatorState;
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
    
    public static final boolean enableSysIdKeybinds = false; // Enable SysID keybinds, and disable conflicting keybinds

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
        /* ========== SWERVE KEYBINDS ========== */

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
        

        /* ========== DRIVER KEYBINDS ========== */

        // Normal

        // No SysID
        if (!enableSysIdKeybinds) {
            contDrive.y().onTrue(new ResetIMUCommand(subDrivetrain));
        }
        

        /* ========== OPERATOR KEYBINDS ========== */

        // Normal

        // No SysID
        if (!enableSysIdKeybinds) {
        }


        /* ========== TESTING KEYBINDS ========== */

        // SysID
        if (enableSysIdKeybinds) {
            contDrive.back().and(contDrive.y()).whileTrue(subDrivetrain.sysIdDynamic(Direction.kForward));
            contDrive.back().and(contDrive.x()).whileTrue(subDrivetrain.sysIdDynamic(Direction.kReverse));
            contDrive.start().and(contDrive.y()).whileTrue(subDrivetrain.sysIdQuasistatic(Direction.kForward));
            contDrive.start().and(contDrive.x()).whileTrue(subDrivetrain.sysIdQuasistatic(Direction.kReverse));
        }

        // States
        // contDrive.povDown().onTrue(subElevator.setStateCmd(ElevatorState.L1));
        // contDrive.povLeft().onTrue(subElevator.setStateCmd(ElevatorState.L2));
        // contDrive.povRight().onTrue(subElevator.setStateCmd(ElevatorState.L3));
        // contDrive.povUp().onTrue(subElevator.setStateCmd(ElevatorState.L4));
        // contDrive.a().onTrue(subElevator.setStateCmd(ElevatorState.STORE));
        // contDrive.x().onTrue(subElevator.setStateCmd(ElevatorState.ALGAE));
        // contDrive.b().onTrue(subElevator.setStateCmd(ElevatorState.ZEROING));
        // contDrive.leftTrigger().onTrue(subElevator.setStateCmd(ElevatorState.MANUAL));
        // contOp.povDown().onTrue(subArm.setStateArmCmd(ArmArmState.CORAL_INTAKE));
        // contOp.povLeft().onTrue(subArm.setStateArmCmd(ArmArmState.CORAL_READY));
        // contOp.povRight().onTrue(subArm.setStateArmCmd(ArmArmState.ALGAE_INTAKE));
        // contOp.povUp().onTrue(subArm.setStateArmCmd(ArmArmState.STORE));
        // contOp.a().onTrue(subArm.setStateEndCmd(ArmEndState.HOLD));
        // contOp.x().onTrue(subArm.setStateEndCmd(ArmEndState.INTAKE));
        // contOp.b().onTrue(subArm.setStateEndCmd(ArmEndState.OUTTAKE));
        // contOp.leftTrigger().onTrue(subArm.setStateArmCmd(ArmArmState.MANUAL));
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
        // The chosen command will be run in autonomous. This can be null
        return autoChooser.get();
    }
}
