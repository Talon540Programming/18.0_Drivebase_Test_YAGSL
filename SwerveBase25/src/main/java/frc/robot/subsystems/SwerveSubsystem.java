// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.io.File;
import java.util.function.Supplier;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;
import swervelib.SwerveDrive;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import static edu.wpi.first.units.Units.MetersPerSecond;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.units.measure.LinearVelocity;
import frc.robot.Constants;

import static edu.wpi.first.units.Units.Meter;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class SwerveSubsystem extends SubsystemBase {
  
  SwerveDrive swerveDrive;
  VisionSubsystem vision;

  public SwerveSubsystem(File directory, VisionSubsystem vision) {
    SwerveDriveTelemetry.verbosity = TelemetryVerbosity.LOW;
    this.vision = vision;

    try {
      swerveDrive = new SwerveParser(directory).createSwerveDrive(
          Constants.Limits.MAX_SPEED,
          new Pose2d(new Translation2d(Meter.of(0), Meter.of(0)), Rotation2d.fromDegrees(0)));
    } catch (Exception e) {
      throw new RuntimeException(e);
    }
    
    swerveDrive.setHeadingCorrection(false);
    swerveDrive.setCosineCompensator(false);
    swerveDrive.setAngularVelocityCompensation(true, true, 0.1);
    swerveDrive.setModuleEncoderAutoSynchronize(false, 1);

    setupPathPlanner();
  }

  /**
   * Drive the robot using translative values and heading as a setpoint.
   */
  public void drive(Translation2d translation, double rotation, boolean fieldRelative) {
    swerveDrive.drive(translation, rotation, fieldRelative, false);
  }

  /**
   * Drive according to the chassis robot oriented velocity.
   */
  public void drive(ChassisSpeeds velocity) {
    swerveDrive.drive(velocity);
  }

  public void driveFieldOriented(ChassisSpeeds velocity) {
    swerveDrive.driveFieldOriented(velocity);
  }

  public Command driveFieldOriented(Supplier<ChassisSpeeds> velocity) {
    return run(() -> {
      swerveDrive.driveFieldOriented(velocity.get());
    });
  }

  /**
   * Gets the current pose (position and rotation) of the robot.
   */
  public Pose2d getPose() {
    return swerveDrive.getPose();
  }

  /**
   * Resets the gyro angle to zero and resets odometry.
   */
  public void zeroGyro() {
    swerveDrive.zeroGyro();
  }

  /**
   * Resets odometry to the given pose.
   */
  public void resetOdometry(Pose2d initialHolonomicPose) {
    swerveDrive.resetOdometry(initialHolonomicPose);
  }

  public double getHeadingRadians() {
    return getHeading().getRadians();
  }

  public Rotation2d getHeading() {
    return swerveDrive.getPose().getRotation();
  }

  public SwerveDrive getSwerveDrive() {
    return swerveDrive;
  }

  public double distanceToReef() {
    if (!isRedSide()) {
      return Math.abs(swerveDrive.getPose().getTranslation()
          .getDistance(Constants.FieldPoses.blueCenterOfReef.getTranslation()));
    } else {
      return Math.abs(swerveDrive.getPose().getTranslation()
          .getDistance(Constants.FieldPoses.redCenterOfReef.getTranslation()));
    }
  }

  /**
   * Use PathPlanner Path finding to go to a point on the field.
   */
  public Command driveToPose(Pose2d pose, PathConstraints constraints) {
    return AutoBuilder.pathfindToPose(pose, constraints);
  }

  public Command driveToPose(Pose2d pose, PathConstraints constraints, double endSpeed) {
    return AutoBuilder.pathfindToPose(pose, constraints, endSpeed);
  }

  public ChassisSpeeds getFieldVelocity() {
    return swerveDrive.getFieldVelocity();
  }

  public LinearVelocity getVelocityMagnitude() {
    ChassisSpeeds cs = getFieldVelocity();
    return MetersPerSecond.of(
        new Translation2d(cs.vxMetersPerSecond, cs.vyMetersPerSecond).getNorm());
  }

  @Override
  public void periodic() {
    // Update vision and odometry first
    vision.updatePosesEstimatorMT2(swerveDrive);
    swerveDrive.updateOdometry();

    // Publish odometry data for AdvantageScope
    Pose2d pose = swerveDrive.getPose();
    
    // Field2d pose (AdvantageScope standard format)
    SmartDashboard.putNumberArray("Field/Robot", 
        new double[] {pose.getX(), pose.getY(), pose.getRotation().getRadians()});
    
    // Individual pose components
    NetworkTableInstance.getDefault().getTable("Odometry")
        .getEntry("X").setNumber(pose.getX());
    NetworkTableInstance.getDefault().getTable("Odometry")
        .getEntry("Y").setNumber(pose.getY());
    NetworkTableInstance.getDefault().getTable("Odometry")
        .getEntry("Rotation").setNumber(pose.getRotation().getDegrees());
    
    // Swerve module states for visualization
    var states = swerveDrive.getStates();
    double[] moduleStates = new double[states.length * 2];
    for (int i = 0; i < states.length; i++) {
      moduleStates[i * 2] = states[i].angle.getRadians();
      moduleStates[i * 2 + 1] = states[i].speedMetersPerSecond;
    }
    SmartDashboard.putNumberArray("Swerve/ModuleStates", moduleStates);
    
    // Chassis speeds
    ChassisSpeeds speeds = swerveDrive.getRobotVelocity();
    NetworkTableInstance.getDefault().getTable("Odometry")
        .getEntry("VelocityX").setNumber(speeds.vxMetersPerSecond);
    NetworkTableInstance.getDefault().getTable("Odometry")
        .getEntry("VelocityY").setNumber(speeds.vyMetersPerSecond);
    NetworkTableInstance.getDefault().getTable("Odometry")
        .getEntry("VelocityOmega").setNumber(speeds.omegaRadiansPerSecond);
  }

  /**
   * Setup AutoBuilder for PathPlanner.
   */
  public void setupPathPlanner() {
    RobotConfig config;
    try {
      config = RobotConfig.fromGUISettings();

      AutoBuilder.configure(
          swerveDrive::getPose,
          swerveDrive::resetOdometry,
          swerveDrive::getRobotVelocity,
          (speedsRobotRelative, moduleFeedForwards) -> {
            swerveDrive.drive(
                speedsRobotRelative,
                swerveDrive.kinematics.toSwerveModuleStates(speedsRobotRelative),
                moduleFeedForwards.linearForces());
          },
          new PPHolonomicDriveController(
              new PIDConstants(5.0, 0.0, 0.0),
              new PIDConstants(5.0, 0.0, 0.0)),
          config,
          () -> {
            var alliance = DriverStation.getAlliance();
            if (alliance.isPresent()) {
              return alliance.get() == DriverStation.Alliance.Red;
            }
            return false;
          },
          this);
    } catch (Exception e) {
      e.printStackTrace();
    }
  }

  public boolean isRedSide() {
    var alliance = DriverStation.getAlliance();
    if (alliance.isPresent()) {
      return alliance.get() == DriverStation.Alliance.Red;
    }
    return false;
  }

  /**
   * Get the path follower with events from PathPlanner.
   */
  public Command getAutonomousCommand(String pathName) {
        return new PathPlannerAuto(pathName);
  }
}