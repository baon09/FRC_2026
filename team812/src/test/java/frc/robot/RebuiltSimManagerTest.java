package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import frc.robot.subsystems.DriveSubsystemSRX;
import frc.robot.subsystems.PoseEstimatorSubsystem;
import frc.utils.PoseEstimatorCamera;
import frc.utils.RebuiltSimManager;

class RebuiltSimManagerTest {

  @Test
  void testPhysicalConstantsMatch4Wide50FuelCad() {
    assertEquals(50, RebuiltSimManager.MAX_HOPPER_FUEL, "Hopper max capacity must match verified 50-Fuel CAD");
    assertEquals(11.95, Units.metersToInches(RebuiltSimManager.SLIDE_STROKE_MAX_M), 1e-4);
    assertEquals(-152.0, Units.radiansToDegrees(RebuiltSimManager.INTAKE_STOWED_PITCH_RAD), 1e-4);
    assertEquals(16.0, Units.radiansToDegrees(RebuiltSimManager.HOOD_TRENCH_STOW_PITCH_RAD), 1e-4);
    assertEquals(-10.0, Units.radiansToDegrees(RebuiltSimManager.HOOD_POPUP_SHOOT_PITCH_RAD), 1e-4);
    assertTrue(
        Units.metersToInches(RebuiltSimManager.SLIDE_STROKE_MAX_M) < 12.0,
        "Deployed slide stroke must stay under 12.0 in FRC 2026 R105 limit");
  }

  @Test
  void testRobotActuallyDrivesAndTurnsInSimulation() throws InterruptedException {
    assertTrue(HAL.initialize(500, 0));
    DriverStationSim.setEnabled(true);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.notifyNewData();

    DriveSubsystemSRX drive = new DriveSubsystemSRX();
    drive.setDrivingMode(DriveSubsystemSRX.DrivingMode.SPEED);
    PoseEstimatorSubsystem poseEst = new PoseEstimatorSubsystem(new PoseEstimatorCamera[0], drive);
    poseEst.setCurrentPose(new Pose2d(2.6, 4.0, drive.getRotation()));
    drive.resetOdometry(new Pose2d(2.6, 4.0, drive.getRotation()));

    Pose2d start = poseEst.getCurrentPose();
    for (int i = 0; i < 40; i++) {
      drive.allianceRelativeDrive(0.8, 0.0, 0.0, true, false);
      drive.simulationPeriodic();
      Thread.sleep(5);
      drive.periodic();
      poseEst.periodic();
    }
    Pose2d mid = poseEst.getCurrentPose();
    for (int i = 0; i < 25; i++) {
      drive.allianceRelativeDrive(0.0, 0.0, 0.5, true, false);
      drive.simulationPeriodic();
      drive.periodic();
      poseEst.periodic();
    }
    Pose2d end = poseEst.getCurrentPose();
    double movedM = mid.getTranslation().getDistance(start.getTranslation());
    double turnedDeg = Math.abs(end.getRotation().minus(mid.getRotation()).getDegrees());
    System.out.printf("SIM DRIVE CHECK: moved=%.3fm turned=%.2fdeg%n", movedM, turnedDeg);
    double expectedMinMoveM = Constants.DriveConstants.kMaxSpeedMetersPerSecond * 0.05;
    double expectedMinTurnDeg = Math.toDegrees(Constants.DriveConstants.kMaxAngularSpeed) * 0.10;
    assertTrue(movedM > expectedMinMoveM, "Simulated robot must translate > " + expectedMinMoveM + " m, actually moved " + movedM + " m");
    assertTrue(turnedDeg > expectedMinTurnDeg, "Simulated robot must rotate > " + expectedMinTurnDeg + " deg, actually turned " + turnedDeg + " deg");
  }

  @Test
  void testAutoAimBallisticSolverHitsHubAcrossRange() {
    for (double targetDist : new double[] {2.2, 3.5, 5.0}) {
      double[] sol = RebuiltSimManager.solveBallisticShot(targetDist, 0.54, 1.83);
      double theta = Units.degreesToRadians(58.0) + sol[0];
      double vx = sol[1] * Math.cos(theta);
      double vz = sol[1] * Math.sin(theta);
      double x = 0.0;
      double z = 0.54;
      double dt = 0.005;
      double hitX = -1.0;
      for (int step = 0; step < 600; step++) {
        double prevZ = z;
        double spd = Math.hypot(vx, vz);
        vx -= vx * 0.18 * spd * dt;
        vz -= (9.81 + vz * 0.18 * spd) * dt;
        x += vx * dt;
        z += vz * dt;
        if (prevZ >= 1.83 && z < 1.83 && vz < 0.0) {
          hitX = x;
          break;
        }
      }
      double errM = Math.abs(hitX - targetDist);
      System.out.printf("AUTO-AIM SHOT @ %.1fm -> landed %.3fm (err=%.3fm, hood=%.1fdeg, v=%.2fm/s)%n",
          targetDist, hitX, errM, Units.radiansToDegrees(sol[0]), sol[1]);
      assertTrue(errM < 0.35, "Ballistic shot at " + targetDist + "m missed Hub funnel (err=" + errM + "m)");
    }
  }
}

