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
  void testRobotActuallyDrivesAndTurnsInSimulation() {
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
    assertTrue(movedM > 0.3, "Simulated robot must translate > 0.3 m, actually moved " + movedM + " m");
    assertTrue(turnedDeg > 30.0, "Simulated robot must rotate > 30 deg, actually turned " + turnedDeg + " deg");
  }
}

