// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.RobotConstants;
import frc.robot.commands.ResetIMU;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.coordination.Coordination;
import frc.robot.subsystems.endeffector.EndEffector;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.swerve.CommandSwerveDrivetrain;
import frc.robot.subsystems.transfer.Transfer;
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
import edu.wpi.first.wpilibj2.command.Commands;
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
public class RobotContainer {
  // The robot's subsystems and commands are defined here...
  public static final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

  // Replace with CommandPS4Controller or CommandJoystick if needed
  public static final CommandXboxController DRIVER = new CommandXboxController(RobotConstants.DRIVER_CONTROLLER_PORT);
  public static final CommandXboxController OPERATOR = new CommandXboxController(RobotConstants.OPERATOR_CONTROLLER_PORT);

  private final Intake intake = new Intake();
  private final Transfer transfer = new Transfer();
  private final Elevator elevator = new Elevator();
  private final Arm arm = new Arm();
  private final EndEffector endEffector = new EndEffector();
  private final Coordination coordination = new Coordination();
  
  public static final boolean enableSysIdKeybinds = false; // Enable SysID keybinds, and disable conflicting keybinds!

  /**
   * Woojins Drive: 117.4, 0.054, 91.4, 0.76, 0.1, 0.01
   * Woojins Rotate: 120.1, 0.145, 92.2, 0.362, 0.035, 0.03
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

  private final LoggedDashboardChooser<Command> autoChooser = new LoggedDashboardChooser<>("2026Reefscape/Auto Chooser");

  /** The container for the robot. Contains subsystems, IO devices, and commands. */
  public RobotContainer() {
    // Configure the trigger bindings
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
    drivetrain.setDefaultCommand(
      drivetrain.applyRequest(() -> {
        // double driveX = driveXAccelLimiter.calculate(-driveBezier.getOutput(DRIVER.getLeftY())  * maxSpeed);
        // double driveY = driveYAccelLimiter.calculate(-driveBezier.getOutput(DRIVER.getLeftX())  * maxSpeed);
        double driveX = DRIVER.getLeftY();
        double driveY = DRIVER.getLeftX();
        boolean xNegative = driveX < 0;
        boolean yNegative = driveY < 0;
        driveX = xNegative ? (Math.pow(driveX, 2) * -1.0) : Math.pow(driveX, 2);
        driveY = yNegative ? (Math.pow(driveY, 2) * -1.0) : Math.pow(driveY, 2);
        double driveRotate = rotationAccelLimiter.calculate(-rotateBezier.getOutput(DRIVER.getRightX()) * maxAngularRate);
        double joyX = -DRIVER.getLeftX();
        double joyY = DRIVER.getLeftY();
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
        
        // double rotate = -rotateBezier.getOutput(DRIVER.getRightX()) * maxAngularRate;
        double rotate = DRIVER.getRightX();
        boolean xRotatePositive = rotate > 0;
        rotate = xRotatePositive ? (Math.pow(rotate, 2) * -1.0) * maxAngularRate : Math.pow(rotate, 2) * maxAngularRate;

        return drive.withVelocityX(slewMode ? driveX : yUsed) // Drive forward with negative Y (forward)
          .withVelocityY(slewMode ? driveY : xUsed) // Drive left with negative X (left)
          .withRotationalRate(slewMode ? driveRotate : rotate); // Drive counterclockwise with negative X (left)
        
        // return drive.withVelocityX(slewMode ? driveX : -driveBezier.getOutput(DRIVER.getLeftY())  * maxSpeed) // Drive forward with negative Y (forward)
        //   .withVelocityY(slewMode ? driveY : (-driveBezier.getOutput(DRIVER.getLeftX()) * maxSpeed)) // Drive left with negative X (left)
        //   .withRotationalRate(slewMode ? driveRotate : -rotateBezier.getOutput(DRIVER.getRightX()) * maxAngularRate); // Drive counterclockwise with negative X (left)
      })
    );
    
    // Idle
    final var idle = new SwerveRequest.Idle();
    RobotModeTriggers.disabled().whileTrue(
      drivetrain.applyRequest(() -> idle).ignoringDisable(true)
    );
    
    // Log
    drivetrain.registerTelemetry(logger::telemeterize);
    

    /* ========== DRIVER KEYBINDS ========== */
    // Normal

    // No SysID
    if (!enableSysIdKeybinds) {
        DRIVER.y().onTrue(new ResetIMU(drivetrain));
    }
    
    

    /* ========== TESTING KEYBINDS ========== */
    // SysID
    if (enableSysIdKeybinds) {
      DRIVER.back().and(DRIVER.y()).whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
      DRIVER.back().and(DRIVER.x()).whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
      DRIVER.start().and(DRIVER.y()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
      DRIVER.start().and(DRIVER.x()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));
    }

    configureMechanismBindings();
  }

  /** Operator controls call subsystem methods here; mechanism code does not read controllers. */
  private void configureMechanismBindings() {
    // Arm and elevator requests should go through Coordination once its transition logic is added.
    OPERATOR.a().onTrue(new InstantCommand(intake::deploy, intake));
    OPERATOR.b().onTrue(new InstantCommand(intake::stow, intake));
    OPERATOR.rightBumper()
        .onTrue(new InstantCommand(intake::intake, intake))
        .onFalse(new InstantCommand(intake::stopRollers, intake));
    OPERATOR.leftBumper()
        .onTrue(new InstantCommand(intake::outtake, intake))
        .onFalse(new InstantCommand(intake::stopRollers, intake));

    OPERATOR.povUp().onTrue(new InstantCommand(
        () -> coordination.selectCoralLevel(Coordination.CoralLevel.L1), coordination));
    OPERATOR.povRight().onTrue(new InstantCommand(
        () -> coordination.selectCoralLevel(Coordination.CoralLevel.L2), coordination));
    OPERATOR.povDown().onTrue(new InstantCommand(
        () -> coordination.selectCoralLevel(Coordination.CoralLevel.L3), coordination));
    OPERATOR.povLeft().onTrue(new InstantCommand(
        () -> coordination.selectCoralLevel(Coordination.CoralLevel.L4), coordination));

    OPERATOR.start()
        .onTrue(new InstantCommand(transfer::intake, transfer))
        .onFalse(new InstantCommand(transfer::stop, transfer));
    OPERATOR.back()
        .onTrue(new InstantCommand(transfer::outtake, transfer))
        .onFalse(new InstantCommand(transfer::stop, transfer));

    OPERATOR.x()
        .onTrue(new InstantCommand(endEffector::intakeCoral, endEffector))
        .onFalse(new InstantCommand(endEffector::stop, endEffector));
    OPERATOR.y()
        .onTrue(new InstantCommand(endEffector::intakeAlgae, endEffector))
        .onFalse(new InstantCommand(endEffector::stop, endEffector));
    OPERATOR.leftTrigger()
        .onTrue(new InstantCommand(endEffector::outtakeCoral, endEffector))
        .onFalse(new InstantCommand(endEffector::stop, endEffector));
    OPERATOR.rightTrigger()
        .onTrue(new InstantCommand(endEffector::outtakeAlgae, endEffector))
        .onFalse(new InstantCommand(endEffector::stop, endEffector));
  }

  private void configureNamedCommands() {
    // Register short mechanism actions here for PathPlanner event markers.
    // Keep multi-mechanism sequencing in Coordination, which you can build next.
  }

  private void configureAutos() {
    autoChooser.addDefaultOption("Do Nothing", Commands.none());
    // Add autos as they are created, for example:
    // autoChooser.addOption("Example Auto", drivetrain.getAutoPath("Example Auto", false));
  }

  public ChassisSpeeds getRobotFieldCentricVeloc() {
      return new ChassisSpeeds(
          -driveBezier.getOutput(DRIVER.getLeftY()) * maxSpeed,
          -driveBezier.getOutput(DRIVER.getLeftX()) * maxSpeed,
          -rotateBezier.getOutput(DRIVER.getRightX()) * maxAngularRate
      );
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    // An example command will be run in autonomous
    return autoChooser.get();
  }
}
