// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.LimelightHelpers;
import frc.robot.LimelightHelpers.PoseEstimate;
import swervelib.SwerveDrive;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class VisionSubsystem extends SubsystemBase {

  private final String limelightName = Constants.VisionConstants.kLimelightName;
  private boolean hasTarget = false;

  /** Creates a new VisionSubsystem. */
  public VisionSubsystem() {
    // Set IMU mode for MegaTag2
    LimelightHelpers.SetIMUMode(limelightName, 0);
  }

  /**
   * Updates the pose estimator with MegaTag2 data from the Limelight
   */
  public void updatePosesEstimatorMT2(SwerveDrive swerve) {
    PoseEstimate mt2Pose = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(limelightName);
    
    if (mt2Pose != null && mt2Pose.tagCount > 0) {
      swerve.addVisionMeasurement(mt2Pose.pose, mt2Pose.timestampSeconds);
      
      // Publish vision pose for AdvantageScope
      SmartDashboard.putNumberArray("Vision/EstimatedPose", 
          new double[] {
              mt2Pose.pose.getX(), 
              mt2Pose.pose.getY(), 
              mt2Pose.pose.getRotation().getRadians()
          });
      
      SmartDashboard.putBoolean("Vision/HasTarget", true);
      SmartDashboard.putNumber("Vision/TagCount", mt2Pose.tagCount);
      SmartDashboard.putNumber("Vision/AverageTagDistance", mt2Pose.avgTagDist);
      SmartDashboard.putNumber("Vision/Latency", mt2Pose.latency);
      hasTarget = true;
    } else {
      SmartDashboard.putBoolean("Vision/HasTarget", false);
      hasTarget = false;
    }
  }

  /**
   * Gets the estimated global pose from the Limelight
   */
  public PoseEstimate getEstimatedGlobalPose() {
    if (LimelightHelpers.getTV(limelightName)) {
      hasTarget = true;
      PoseEstimate poseEst = LimelightHelpers.getBotPoseEstimate_wpiBlue(limelightName);
     
      SmartDashboard.putBoolean("Limelight TV", true);
      SmartDashboard.putNumber("Limelight X", poseEst.pose.getX());
      SmartDashboard.putNumber("Limelight Y", poseEst.pose.getY());
      return poseEst;
    }
    
    SmartDashboard.putBoolean("Limelight TV", false);
    return new PoseEstimate();
  }

  /**
   * Updates the robot orientation for the Limelight
   */
  public void updateLimelightOrientation(SwerveSubsystem swerve) {
    LimelightHelpers.SetRobotOrientation(
        limelightName, 
        swerve.getPose().getRotation().getDegrees(), 
        0, 0, 0, 0, 0);
  }

  /**
   * Gets whether the Limelight currently has a valid target
   */
  public boolean hasTarget() {
    return hasTarget;
  }

  /**
   * Gets the horizontal offset from crosshair to target
   */
  public double getTX() {
    return LimelightHelpers.getTX(limelightName);
  }

  /**
   * Gets the vertical offset from crosshair to target
   */
  public double getTY() {
    return LimelightHelpers.getTY(limelightName);
  }

  /**
   * Gets the target area (0-100% of image)
   */
  public double getTA() {
    return LimelightHelpers.getTA(limelightName);
  }

  /**
   * Gets whether the Limelight has a valid target
   */
  public boolean getTV() {
    return LimelightHelpers.getTV(limelightName);
  }

  @Override
  public void periodic() {
    // Update SmartDashboard with Limelight data
    SmartDashboard.putNumber("Limelight TX", getTX());
    SmartDashboard.putNumber("Limelight TY", getTY());
    SmartDashboard.putNumber("Limelight TA", getTA());
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }
}