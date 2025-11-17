// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.io.File;

import com.pathplanner.lib.auto.AutoBuilder;

import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.ReefCentering;
import frc.robot.subsystems.ReefCentering.Side;
import frc.robot.subsystems.SwerveSubsystem;
import frc.robot.subsystems.VisionSubsystem;
import swervelib.SwerveInputStream;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  // Subsystems
  private VisionSubsystem vision = new VisionSubsystem();
  private final SwerveSubsystem driveBase = new SwerveSubsystem(
      new File(Filesystem.getDeployDirectory(), "swerve"), vision);
  private ReefCentering reefCentering = new ReefCentering(driveBase);
  
  // Auto chooser
  private final SendableChooser<Command> autoChooser;

  // Controllers
  private final CommandXboxController m_driverController =
      new CommandXboxController(OperatorConstants.kDriverControllerPort);

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    // Configure the trigger bindings
    configureBindings();
    
    // Build auto chooser
    autoChooser = AutoBuilder.buildAutoChooser("Default Auto");
    SmartDashboard.putData("Auto Chooser", autoChooser);
  }
    
  // Drive input streams
  SwerveInputStream driveAngularVelocity = SwerveInputStream.of(driveBase.getSwerveDrive(),
                                          () -> -m_driverController.getLeftY(), 
                                          () -> -m_driverController.getLeftX())
                                          .withControllerRotationAxis(() -> -m_driverController.getRightX())
                                          .deadband(OperatorConstants.DEADBAND)
                                          .scaleTranslation(0.8)
                                          .allianceRelativeControl(true);

  SwerveInputStream driveRegular = driveAngularVelocity.copy().scaleTranslation(1.0);
  SwerveInputStream driveSlow = driveAngularVelocity.copy()
      .scaleTranslation(Constants.Limits.MEDIUM_SPEED_FACTOR);
  SwerveInputStream driveRobotOriented = driveAngularVelocity.copy()
      .robotRelative(true).allianceRelativeControl(false).scaleTranslation(0.3);

  // Drive commands
  Command driveFieldOrientedAngularVelocity = driveBase.driveFieldOriented(driveRegular);
  Command driveFieldOrientedSlow = driveBase.driveFieldOriented(driveSlow);
  Command driveRobotOrientedSlow = driveBase.driveFieldOriented(driveRobotOriented);

  /**
   * Use this method to define your trigger->command mappings.
   */
  private void configureBindings() {
    // Set default drive command
    driveBase.setDefaultCommand(driveFieldOrientedAngularVelocity);

    // Zero gyro
    m_driverController.start().onTrue(Commands.runOnce(driveBase::zeroGyro));

    // Slow mode toggle
    m_driverController.rightStick().whileTrue(driveFieldOrientedSlow);
    m_driverController.leftStick().whileTrue(driveRobotOrientedSlow);

    // Reef alignment commands
    m_driverController.povUp().whileTrue(
        reefCentering.createPathCommand(Side.Middle)
            .until(() -> reefCentering.haveConditionsChanged())
            .repeatedly());
    
    m_driverController.leftBumper().whileTrue(
        reefCentering.createPathCommand(Side.Left)
            .until(() -> reefCentering.haveConditionsChanged())
            .repeatedly());
    
    m_driverController.rightBumper().whileTrue(
        reefCentering.createPathCommand(Side.Right)
            .until(() -> reefCentering.haveConditionsChanged())
            .repeatedly());
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }
}