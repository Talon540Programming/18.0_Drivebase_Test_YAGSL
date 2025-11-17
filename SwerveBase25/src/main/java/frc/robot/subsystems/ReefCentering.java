// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.util.List;
import java.util.Set;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.Waypoint;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants;
import frc.robot.Constants.FieldPoses;

import static edu.wpi.first.units.Units.MetersPerSecond;

/**
 * Handles automatic alignment to reef scoring positions
 */
public class ReefCentering {

  private final SwerveSubsystem m_drive;
  private Pose2d nearestReefSide = new Pose2d();

  public enum Side {
    Left,
    Middle,
    Right
  }

  public ReefCentering(SwerveSubsystem drive) {
    m_drive = drive;
  }

  /**
   * Calculates the nearest reef scoring position based on robot position
   */
  public Pose2d calculateNearestSide() {
    if (m_drive.isRedSide())
      return m_drive.getPose().nearest(FieldPoses.redReefPoses);
    else 
      return m_drive.getPose().nearest(FieldPoses.blueReefPoses);
  }

  /**
   * Calculates the target pose for reef alignment based on side selection
   */
  private Pose2d calculatePath(Side side) {
    double x = nearestReefSide.getX();
    double y = nearestReefSide.getY();
    double rot = nearestReefSide.getRotation().getRadians();

    // Add general scoring offset
    x += FieldPoses.generalScoringOffset * Math.cos(rot);
    y += FieldPoses.generalScoringOffset * Math.sin(rot);

    // Adjust for left/right side selection
    switch (side) {
      case Left:
        x -= FieldPoses.leftOffset * Math.sin(rot);
        y += FieldPoses.leftOffset * Math.cos(rot);
        break;
      case Right:
        x += FieldPoses.leftOffset * Math.sin(rot);
        y -= FieldPoses.leftOffset * Math.cos(rot);
        break;
      case Middle:
      default:
        // No additional offset for middle
        break;
    }

    Pose2d scoringPosition = new Pose2d(x, y, new Rotation2d(rot));
    return scoringPosition;
  }

  /**
   * Checks if conditions have changed requiring path recalculation
   */
  public boolean haveConditionsChanged() {
    Pose2d nearSide = calculateNearestSide();
    if (nearSide != nearestReefSide) {
      return true;
    }
    return false;
  }

  /**
   * Creates a path command to the specified waypoint
   */
  private Command getPathFromWaypoint(Pose2d waypoint) {
    List<Waypoint> waypoints = PathPlannerPath.waypointsFromPoses(
        new Pose2d(m_drive.getPose().getTranslation(), 
            getPathVelocityHeading(m_drive.getFieldVelocity(), waypoint)),
        waypoint
    );

    if (waypoints.get(0).anchor().getDistance(waypoints.get(1).anchor()) < 0.01) {
        return Commands.print("Auto alignment too close to desired position to continue");
    }

    PathPlannerPath path = new PathPlannerPath(
        waypoints, 
        Constants.PathPlannerConstants.slowConstraints,
        new IdealStartingState(m_drive.getVelocityMagnitude(), m_drive.getHeading()), 
        new GoalEndState(0.0, waypoint.getRotation())
    );

    path.preventFlipping = true;

    return AutoBuilder.followPath(path);
  }

  /**
   * Gets the path velocity heading based on current velocity or direction to target
   */
  private Rotation2d getPathVelocityHeading(ChassisSpeeds cs, Pose2d target) {
    if (m_drive.getVelocityMagnitude().in(MetersPerSecond) < 0.25) {
        var diff = target.minus(m_drive.getPose()).getTranslation();
        return (diff.getNorm() < 0.01) ? target.getRotation() : diff.getAngle();
    }
    return new Rotation2d(cs.vxMetersPerSecond, cs.vyMetersPerSecond);
  }

  /**
   * Creates a command to align to the specified side of the reef
   */
  public Command createPathCommand(Side side) {
    return Commands.defer(() -> {
      nearestReefSide = calculateNearestSide();
      Pose2d scoringPosition = calculatePath(side);
      Command pathCommand = getPathFromWaypoint(scoringPosition);
      return pathCommand;
    }, Set.of(m_drive));
  }
}