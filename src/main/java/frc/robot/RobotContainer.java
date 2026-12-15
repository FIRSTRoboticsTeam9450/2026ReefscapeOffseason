// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.RobotConstants;
import frc.robot.commands.ResetIMU;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.Elevator;
import frc.robot.subsystems.Elevator.Position;
import frc.robot.subsystems.CommandSwerveDrivetrain;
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
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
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
  
  // Elevator Subsystem
  private final Elevator elevator = Elevator.getInstance();

  // Replace with CommandPS4Controller or CommandJoystick if needed
  public static final CommandPS5Controller DRIVER = new CommandPS5Controller(RobotConstants.DRIVER_CONTROLLER_PORT);
  public static final CommandXboxController OPERATOR = new CommandXboxController(RobotConstants.OPERATOR_CONTROLLER_PORT);
  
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
    System.out.println("ROBOT CONTAINER CONSTRUCTOR");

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
        else if(joyY == 0 && joyX == 0) rotation = 0;
        double xUsed = speed * Math.cos(rotation);
        double yUsed = speed * Math.sin(rotation);
        
        double rotate = DRIVER.getRightX();
        boolean xRotatePositive = rotate > 0;
        rotate = xRotatePositive ? (Math.pow(rotate, 2) * -1.0) * maxAngularRate : Math.pow(rotate, 2) * maxAngularRate;

        return drive.withVelocityX(slewMode ? driveX : yUsed) // Drive forward with negative Y (forward)
          .withVelocityY(slewMode ? driveY : xUsed) // Drive left with negative X (left)
          .withRotationalRate(slewMode ? driveRotate : rotate); // Drive counterclockwise with negative X (left)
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
        DRIVER.triangle().onTrue(new ResetIMU(drivetrain));    
    }
    
    

    /* ========== elevtor KEYBINDS ========== */
    // Normal
    // D-pad down: Level 1
    // OPERATOR.povDown().onTrue(
    //     Commands.runOnce(
    //         () -> elevator.setState(Position.L1), 
    //         elevator
    //     ).withName("Select L1")
    // );
    
    OPERATOR.povDown().onTrue(new InstantCommand(() -> elevator.setState(Position.L1)).withName("Select L1"));
    OPERATOR.povDown().onTrue(new InstantCommand(() -> elevator.setState(Position.L2)).withName("Select L2"));
    OPERATOR.povDown().onTrue(new InstantCommand(() -> elevator.setState(Position.L3)).withName("Select L3"));
    OPERATOR.povDown().onTrue(new InstantCommand(() -> elevator.setState(Position.L4)).withName("Select L4"));
    // D-pad left: Level 2
    // OPERATOR.povLeft().onTrue(
    //     Commands.runOnce(
    //         () -> elevator.setState(Position.L2), 
    //         elevator
    //     ).withName("Select L2")
    // );

    // // D-pad right: Level 3
    // OPERATOR.povRight().onTrue(
    //     Commands.runOnce(
    //         () -> elevator.setState(Position.L3), 
    //         elevator
    //     ).withName("Select L3")
    // );

    // // D-pad up: Level 4
    // OPERATOR.povUp().onTrue(
    //     Commands.runOnce(
    //         () -> elevator.setState(Position.L4), 
    //         elevator
    //     ).withName("Select L4")
    // );

    // No SysID
    if (!enableSysIdKeybinds) {
    }
    

    /* ========== TESTING KEYBINDS ========== */
    // SysID
    if (enableSysIdKeybinds) {
      // DRIVER.back().and(DRIVER.y()).whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
      // DRIVER.back().and(DRIVER.x()).whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
      // DRIVER.start().and(DRIVER.y()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
      // DRIVER.start().and(DRIVER.x()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));
      
      // Share/Create + Triangle = Dynamic Forward
      DRIVER.create().and(DRIVER.triangle())
          .whileTrue(drivetrain.sysIdDynamic(Direction.kForward));

      // Share/Create + Square = Dynamic Reverse
      DRIVER.create().and(DRIVER.square())
          .whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));

      // Options + Triangle = Quasistatic Forward
      DRIVER.options().and(DRIVER.triangle())
          .whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));

      // Options + Square = Quasistatic Reverse
      DRIVER.options().and(DRIVER.square())
          .whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));

    }
  }

  private void configureNamedCommands() {
  }

  private void configureAutos() {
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