// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.OIConstants;
import frc.robot.subsystems.AllianceConfigurationSubsystem;
import frc.robot.subsystems.DriveSubsystemSRX;
import frc.robot.subsystems.PoseEstimatorSubsystem;
import frc.utils.RebuiltSimManager;
import frc.utils.StickShaper;

/**
 * Shoot-on-the-Move Auto-Aim command: lets the driver translate freely with the Left Stick while
 * automatically snapping and holding robot heading onto the velocity-compensated virtual Hub target.
 *
 * <p>On real hardware without a gyro (not configured, or not connected), safely
 * exits immediately. In simulation (or with a real gyro connected), locks heading smoothly onto the
 * Alliance Hub with Shoot-on-the-Move lead compensation.
 */
public class DriveFacingHub extends Command {
  private static final double kAimP = 3.2;          // rad error -> [-1, 1] turn command
  private static final double kAimD = 0.18;         // angular velocity damping
  private static final double kAimDeadbandRad = Math.toRadians(1.2);

  private final DriveSubsystemSRX m_drive;
  private final PoseEstimatorSubsystem m_poseEstimator;
  private final XboxController m_controller;
  private double m_prevErrorRad = Double.NaN;

  public DriveFacingHub(
      DriveSubsystemSRX driveSubsystemSRX,
      PoseEstimatorSubsystem poseEstimatorSubsystem,
      XboxController xboxController) {
    m_drive = driveSubsystemSRX;
    m_poseEstimator = poseEstimatorSubsystem;
    m_controller = xboxController;
    addRequirements(driveSubsystemSRX);
  }

  @Override
  public void initialize() {
    m_prevErrorRad = Double.NaN; // no previous error yet
    SmartDashboard.putBoolean("AutoAim/Active", true);
  }

  @Override
  public void execute() {
    if (RobotBase.isReal() && !m_drive.isGyroHealthy()) {
      return;
    }

    Translation2d stick = StickShaper.shapeTranslation(
        -m_controller.getLeftY(),
        -m_controller.getLeftX(),
        OIConstants.kDriveDeadband,
        OIConstants.kTranslationCurve);
    double x = stick.getX();
    double y = stick.getY();

    Pose2d robotPose = m_poseEstimator.getCurrentPose();
    ChassisSpeeds fieldSpeeds = m_drive.getFieldCentricChassisSpeeds();
    Translation2d hub = RebuiltSimManager.getAllianceHubTranslation2d(
        AllianceConfigurationSubsystem.isBlueAlliance());

    // 3-iteration Shoot-on-the-Move virtual target solve (leads moving robot velocity!)
    Translation2d virtualTarget = RebuiltSimManager.computeLeadCompensatedTarget(robotPose, fieldSpeeds, hub);

    double desiredRad = Math.atan2(
        virtualTarget.getY() - robotPose.getY(),
        virtualTarget.getX() - robotPose.getX());
    double currentRad = robotPose.getRotation().getRadians();
    double errorRad = MathUtil.angleModulus(desiredRad - currentRad);

    // Skip the derivative on the first loop; differencing against a made-up 0 kicked the robot.
    double dError = Double.isNaN(m_prevErrorRad)
        ? 0.0
        : MathUtil.angleModulus(errorRad - m_prevErrorRad) / 0.02;
    m_prevErrorRad = errorRad;

    double rotCmd = (Math.abs(errorRad) < kAimDeadbandRad)
        ? 0.0
        : MathUtil.clamp(kAimP * errorRad + kAimD * dError, -1.0, 1.0);

    SmartDashboard.putNumber("AutoAim/HeadingErrorDeg", Math.toDegrees(errorRad));
    SmartDashboard.putBoolean("AutoAim/Locked", Math.abs(errorRad) < Math.toRadians(3.5));

    // In simulation, drive field-relative even when kUseGyro=false so strafing while auto-aiming feels effortless!
    if (RobotBase.isSimulation()) {
      double cos = robotPose.getRotation().getCos();
      double sin = robotPose.getRotation().getSin();
      double sign = AllianceConfigurationSubsystem.isBlueAlliance() ? 1.0 : -1.0;
      double fx = x * sign;
      double fy = y * sign;
      double rx = fx * cos + fy * sin;
      double ry = -fx * sin + fy * cos;
      m_drive.drive(rx, ry, rotCmd, false, true);
    } else {
      m_drive.allianceRelativeDrive(x, y, rotCmd, true, true);
    }
  }

  @Override
  public void end(boolean interrupted) {
    SmartDashboard.putBoolean("AutoAim/Active", false);
    SmartDashboard.putBoolean("AutoAim/Locked", false);
  }

  @Override
  public boolean isFinished() {
    if (RobotBase.isReal() && !m_drive.isGyroHealthy()) {
      return true;
    }
    return Math.abs(RebuiltSimManager.getDriverTurnAxis(m_controller)) > 0.25;
  }
}
