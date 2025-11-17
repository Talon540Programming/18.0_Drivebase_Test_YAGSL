// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.ArrayList;
import java.util.List;

import com.pathplanner.lib.path.PathConstraints;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 */
public final class Constants {
  public static final boolean devMode = false;

  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
    public static final double DEADBAND = 0.05;
    public static final double kTriggerDeadband = 0.05;
  }

  public static final class CANConstants {
    // Swerve Module CAN IDs
    // Front Left Module
    public static final int kFrontLeftDriveCanId = 1; //TODO
    public static final int kFrontLeftTurningCanId = 2; //TODO
    public static final int kFrontLeftCanCoderId = 3; //TODO

    // Front Right Module
    public static final int kFrontRightDriveCanId = 4; //TODO
    public static final int kFrontRightTurningCanId = 5; //TODO
    public static final int kFrontRightCanCoderId = 6; //TODO

    // Rear Left Module
    public static final int kRearLeftDriveCanId = 7; //TODO
    public static final int kRearLeftTurningCanId = 8; //TODO
    public static final int kRearLeftCanCoderId = 9; //TODO

    // Rear Right Module
    public static final int kRearRightDriveCanId = 10; //TODO
    public static final int kRearRightTurningCanId = 11; //TODO
    public static final int kRearRightCanCoderId = 12; //TODO

    // Gyro
    public static final int kPigeonCanId = 13; //TODO
    // Values need to be fixed in deploy once they are assigned
    // PID Values need to be tunes as well

    // CANivore name
    public static final String kCANivoreName = "canivore";
  }

  public static final class DriveConstants {
    // Chassis configuration
    // Distance between centers of right and left wheels on robot (meters)
    public static final double kTrackWidth = Units.inchesToMeters(28);
    // Distance between front and back wheels on robot (meters)
    public static final double kWheelBase = Units.inchesToMeters(28);

    // Swerve Module Offsets (radians) - MUST BE CALIBRATED
    public static final double kFrontLeftOffset = 0.0;
    public static final double kFrontRightOffset = 0.0;
    public static final double kRearLeftOffset = 0.0;
    public static final double kRearRightOffset = 0.0;
  }

  public static final class Limits {
    // MK5N L2 theoretical max speed is approximately 14.5 ft/s
    public static final double MAX_SPEED = Units.feetToMeters(14.5); 
    public static final double PATHPLANNER_MAX_SPEED = Units.feetToMeters(12);
    public static final double MEDIUM_SPEED_FACTOR = 0.5;
  }

  public static final class PathPlannerConstants {
    public static final PathConstraints testingConstraints = new PathConstraints(
        Units.feetToMeters(1.5), 2.0,             
        Units.degreesToRadians(50), Units.degreesToRadians(300));

    public static final PathConstraints slowConstraints = new PathConstraints(
        Units.feetToMeters(3.5), 4.0,             
        Units.degreesToRadians(100), Units.degreesToRadians(720));

    public static final PathConstraints defaultConstraints = new PathConstraints(
        Units.feetToMeters(8), 4.0,
        Units.degreesToRadians(200), Units.degreesToRadians(720));

    public static final PathConstraints fastConstraints = new PathConstraints(
      Units.feetToMeters(12), 4.0,
        Units.degreesToRadians(360), Units.degreesToRadians(720));
  }

  public static final class FieldPoses {
    public static final double[] fieldSize = {17.55, 8.05};
    
    // Blue alliance reef center
    public static final Pose2d blueCenterOfReef = new Pose2d(4.487, 4.025, new Rotation2d());
    // Red alliance reef center
    public static final Pose2d redCenterOfReef = new Pose2d(13.065, 4.025, new Rotation2d());

    // Blue alliance reef scoring positions
    public static final List<Pose2d> blueReefPoses = new ArrayList<Pose2d>(){{
      add(new Pose2d(2.890, 4.025, new Rotation2d(Units.degreesToRadians(0))));
      add(new Pose2d(3.689, 2.642, new Rotation2d(Units.degreesToRadians(60.0))));
      add(new Pose2d(5.285, 2.642, new Rotation2d(Units.degreesToRadians(120.0))));
      add(new Pose2d(6.087, 4.025, new Rotation2d(Units.degreesToRadians(180.0))));
      add(new Pose2d(5.285, 5.408, new Rotation2d(Units.degreesToRadians(240.0))));
      add(new Pose2d(3.689, 5.408, new Rotation2d(Units.degreesToRadians(300.0))));
    }};

    // Red alliance reef scoring positions
    public static final List<Pose2d> redReefPoses = new ArrayList<Pose2d>(){{
      add(new Pose2d(11.466, 4.025, new Rotation2d(Units.degreesToRadians(0))));
      add(new Pose2d(12.265, 2.642, new Rotation2d(Units.degreesToRadians(60.0))));
      add(new Pose2d(13.861, 2.642, new Rotation2d(Units.degreesToRadians(120.0))));
      add(new Pose2d(14.663, 4.025, new Rotation2d(Units.degreesToRadians(180.0))));
      add(new Pose2d(13.861, 5.408, new Rotation2d(Units.degreesToRadians(240.0))));
      add(new Pose2d(12.265, 5.408, new Rotation2d(Units.degreesToRadians(300.0))));
    }};

    // Offsets for reef alignment
    public static final double leftOffset = 0.165;
    public static final double generalScoringOffset = 0.285;
    public static final double reefAlignmentRange = 2.0; // meters
  }
 
  public static final class VisionConstants {
    public static final String kLimelightName = "limelight";
    
    // Vision measurement standard deviations
    // Increase these numbers to trust vision less
    public static final double kVisionPoseStdDevX = 0.5;
    public static final double kVisionPoseStdDevY = 0.5;
    public static final double kVisionPoseStdDevTheta = 0.5;
  }
}