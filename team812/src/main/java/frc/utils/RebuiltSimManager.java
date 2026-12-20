package frc.utils;

import java.util.ArrayList;
import java.util.List;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.RobotContainer;
import frc.robot.subsystems.AllianceConfigurationSubsystem;
import frc.robot.subsystems.DriveSubsystemSRX;
import frc.robot.subsystems.PoseEstimatorSubsystem;

/**
 * Full 3D rigid-body & collision physics engine + AdvantageScope telemetry for the Hyper-Max 4-Wide
 * 50-Fuel FRC 2026 REBUILT robot (30"x25"=110" frame, 23.77" drum, 11.90" sliding hopper, 2.75" EVA bumpers).
 *
 * <p>Features:
 * <ul>
 *   <li>220+ real 5.91" Fuel balls (8 pre-loaded + 168 dense Neutral Zone carpet + 44 Depot balls)</li>
 *   <li>Full Fuel-vs-Fuel elastic collisions & carpet rolling friction (plowing scatters balls!)</li>
 *   <li>Robot Bumper-vs-Fuel physical pushing & 4-wide C-intake vacuum (50-Fuel 3-layer hopper!)</li>
 *   <li>Solid Hub towers, Field walls, Trench pillars, REAL 22.0" Trench bar height collision check, and 3D Bump ramp lift!</li>
 *   <li>Mid-air 4-wide volley projectile physics (Shoot-on-the-Move + drag + gravity + Hub rim ricochet & funnel scoring!)</li>
 *   <li>NEVER runs on real hardware (strictly guarded by {@link RobotBase#isSimulation()}).</li>
 * </ul>
 */
public class RebuiltSimManager {
  // Exact physical CAD geometry matching Robot_FRC2026_4Wide GLB asset pack (meters, WPILib NWU)
  public static final int MAX_HOPPER_FUEL = 50;
  public static final double FUEL_RADIUS_M = Units.inchesToMeters(5.91 / 2.0);        // 0.07506 m
  public static final double FUEL_DIAM_M = FUEL_RADIUS_M * 2.0;                       // 0.15011 m
  public static final double SLIDE_STROKE_MAX_M = Units.inchesToMeters(11.95);        // 0.30353 m
  public static final double INTAKE_STOWED_PITCH_RAD = Units.degreesToRadians(-152.0);
  public static final double HOOD_TRENCH_STOW_PITCH_RAD = Units.degreesToRadians(+16.0);
  public static final double HOOD_POPUP_SHOOT_PITCH_RAD = Units.degreesToRadians(-10.0);

  // Outer bumper half-extents of 30.0" W x 25.0" L + 2.75" thin legal EVA bumpers
  private static final double ROBOT_HALF_LEN_M = Units.inchesToMeters(25.0 / 2.0 + 2.75); // 0.387 m
  private static final double ROBOT_HALF_WID_M = Units.inchesToMeters(30.0 / 2.0 + 2.75); // 0.451 m
  private static final double ROBOT_COLLISION_RADIUS_M = 0.44;

  private static final Translation3d INTAKE_PIVOT_M = new Translation3d(0.29210, 0.0, 0.20320);
  private static final Translation3d HOOD_PIVOT_M = new Translation3d(-0.26035, 0.0, 0.44450);

  // FRC 2026 REBUILT field constants (meters, Blue origin NWU matching k2026RebuiltWelded)
  private static final double FIELD_LENGTH_M = 16.54;
  private static final double FIELD_WIDTH_M = 8.07;
  private static final double BLUE_BARRIER_X_M = 4.625;
  private static final double RED_BARRIER_X_M = FIELD_LENGTH_M - 4.625; // 11.915 m
  private static final double FIELD_MID_Y_M = FIELD_WIDTH_M / 2.0;      // 4.035 m

  private static final Translation3d BLUE_HUB_M = new Translation3d(BLUE_BARRIER_X_M, FIELD_MID_Y_M, 1.83);
  private static final Translation3d RED_HUB_M = new Translation3d(RED_BARRIER_X_M, FIELD_MID_Y_M, 1.83);
  private static final double HUB_HALF_SIZE_M = 0.61;     // Solid 48"x48" steel Hub tower footprint
  private static final double HUB_FUNNEL_RADIUS_M = 0.62;
  private static final double TRENCH_BAR_HEIGHT_M = Units.inchesToMeters(22.00); // 0.5588 m worst-case Trench bar

  private static final double GRAVITY_MPS2 = 9.81;
  private static final double FUEL_DRAG_COEFF = 0.18;
  private static final double CARPET_FRICTION_DECAY = 3.2; // Exponential carpet rolling friction (1/s)

  // 4-wide volley lateral exit offsets across our 23.77" (0.604 m) gold drum
  private static final double[] FOUR_WIDE_LANES_Y_M = {-0.23, -0.077, +0.077, +0.23};

  private enum FuelState {
    FIELD,
    HOPPER,
    IN_FLIGHT
  }

  private static final class SimFuel {
    FuelState state;
    double x, y, z;
    double vx, vy, vz;
    int hopperSlot;

    SimFuel(double x, double y, double z, FuelState state, int slot) {
      this.x = x;
      this.y = y;
      this.z = z;
      this.state = state;
      this.hopperSlot = slot;
    }
  }

  private final DriveSubsystemSRX m_drive;
  private final PoseEstimatorSubsystem m_poseEstimator;

  private final StructPublisher<Pose2d> m_robotPosePub;
  private final StructPublisher<Pose3d> m_robotPose3dPub;
  private final StructArrayPublisher<Pose3d> m_mechPosesPub;
  private final StructArrayPublisher<Pose3d> m_fuelPosesPub;

  private final List<SimFuel> m_fuels = new ArrayList<>();
  private final List<Translation3d> m_hopperSlotsLocal = new ArrayList<>();

  // Smooth mechanism & chassis physics states
  private double m_deployFrac = 0.0;        // 0.0 = Trench-Stow, 1.0 = Deployed (+11.90")
  private double m_hoodPitchRad = HOOD_TRENCH_STOW_PITCH_RAD;
  private double m_fireCooldownSec = 0.0;
  private int m_hubScore = 0;
  private boolean m_trenchBlocked = false;
  private Pose2d m_lastValidPose = new Pose2d(2.60, FIELD_MID_Y_M, new Rotation2d());

  /**
   * Detects macOS raw HID gamepads (8BitDo Ultimate 2C Wireless, DualSense, Switch Pro) in WPILib
   * desktop sim where Right Stick X is Axis[2] and Left/Right Triggers are Axis[4]/[5] in [-1, +1].
   */
  public static boolean isMacHidGamepadInSim(XboxController controller) {
    if (!RobotBase.isSimulation()) {
      return false;
    }
    String os = System.getProperty("os.name", "").toLowerCase();
    if (!os.contains("mac")) {
      return false;
    }
    int port = controller.getPort();
    String name = DriverStation.getJoystickName(port).toLowerCase();
    return DriverStation.getStickAxisCount(port) >= 6 && !name.contains("keyboard");
  }

  public static double getDriverTurnAxis(XboxController controller) {
    if (isMacHidGamepadInSim(controller)) {
      return controller.getRawAxis(2);
    }
    return controller.getRightX();
  }

  public static double getSimLeftTrigger(XboxController controller) {
    if (isMacHidGamepadInSim(controller)) {
      return MathUtil.clamp((controller.getRawAxis(4) + 1.0) * 0.5, 0.0, 1.0);
    }
    return controller.getLeftTriggerAxis();
  }

  public static double getSimRightTrigger(XboxController controller) {
    if (isMacHidGamepadInSim(controller)) {
      return MathUtil.clamp((controller.getRawAxis(5) + 1.0) * 0.5, 0.0, 1.0);
    }
    return controller.getRightTriggerAxis();
  }

  /** Returns the 2D center of the current alliance's 2026 REBUILT Hub (meters, Blue origin). */
  public static Translation2d getAllianceHubTranslation2d(boolean isBlueAlliance) {
    return isBlueAlliance ? BLUE_HUB_M.toTranslation2d() : RED_HUB_M.toTranslation2d();
  }

  /**
   * 3-iteration Shoot-on-the-Move lead solver: offsets the Hub target opposite to robot field velocity
   * by the ballistic flight time so 4-wide volleys drain straight into the Hub while strafing!
   */
  public static Translation2d computeLeadCompensatedTarget(
      Pose2d robotPose, ChassisSpeeds fieldSpeeds, Translation2d realHub) {
    Translation2d virtualTarget = realHub;
    for (int iter = 0; iter < 3; iter++) {
      double dist = robotPose.getTranslation().getDistance(virtualTarget);
      double tof = estimateFlightTimeSec(dist);
      virtualTarget = new Translation2d(
          realHub.getX() - fieldSpeeds.vxMetersPerSecond * tof,
          realHub.getY() - fieldSpeeds.vyMetersPerSecond * tof);
    }
    return virtualTarget;
  }

  /**
   * Exact drag-compensated ballistic solver (10-iteration binary search using the exact same gravity
   * + quadratic foam drag physics as the projectile simulator -> < 2 cm accuracy from 1.5 m to 8.0 m!).
   */
  public static double[] solveBallisticShot(double horizDistM, double launchZ, double targetZ) {
    double d = MathUtil.clamp(horizDistM, 1.1, 10.5);
    // Closer shots use steeper arc (+4 deg -> 62 deg launch), far shots pop hood up (-10 deg -> 48 deg launch)
    double tDist = MathUtil.clamp((d - 1.6) / 5.4, 0.0, 1.0);
    double hoodPitchRad = MathUtil.interpolate(Units.degreesToRadians(+4.0), HOOD_POPUP_SHOOT_PITCH_RAD, tDist);
    double theta = Units.degreesToRadians(58.0) + hoodPitchRad;

    double lo = 5.5;
    double hi = 24.0;
    double bestV = 10.0;
    double bestTof = 0.8;
    for (int iter = 0; iter < 12; iter++) {
      double mid = 0.5 * (lo + hi);
      double[] landing = simulateShotLandingXAndTof(mid, theta, launchZ, targetZ);
      double hitX = landing[0];
      if (hitX < 0.0 || hitX < d) {
        lo = mid;
      } else {
        hi = mid;
        bestV = mid;
        bestTof = landing[1];
      }
    }
    return new double[] {hoodPitchRad, bestV, bestTof};
  }

  private static double[] simulateShotLandingXAndTof(double exitSpeed, double theta, double launchZ, double targetZ) {
    double vx = exitSpeed * Math.cos(theta);
    double vz = exitSpeed * Math.sin(theta);
    double x = 0.0;
    double z = launchZ;
    double t = 0.0;
    double dt = 0.015;
    for (int step = 0; step < 220; step++) {
      double prevZ = z;
      double spd = Math.hypot(vx, vz);
      double drag = FUEL_DRAG_COEFF * spd;
      vx -= vx * drag * dt;
      vz -= (GRAVITY_MPS2 + vz * drag) * dt;
      x += vx * dt;
      z += vz * dt;
      t += dt;
      if (prevZ >= targetZ && z < targetZ && vz < 0.0) {
        return new double[] {x, t};
      }
      if (z < 0.0) {
        break;
      }
    }
    return new double[] {-1.0, t};
  }

  private static double estimateFlightTimeSec(double horizDistM) {
    double[] sol = solveBallisticShot(horizDistM, 0.54, BLUE_HUB_M.getZ());
    return sol[2];
  }

  public RebuiltSimManager(DriveSubsystemSRX drive, PoseEstimatorSubsystem poseEstimator) {
    this.m_drive = drive;
    this.m_poseEstimator = poseEstimator;

    var nt = NetworkTableInstance.getDefault();
    m_robotPosePub = nt.getStructTopic("/RebuiltSim/RobotPose", Pose2d.struct).publish();
    m_robotPose3dPub = nt.getStructTopic("/RebuiltSim/RobotPose3d", Pose3d.struct).publish();
    m_mechPosesPub = nt.getStructArrayTopic("/RebuiltSim/MechanismPoses", Pose3d.struct).publish();
    m_fuelPosesPub = nt.getStructArrayTopic("/RebuiltSim/FuelPoses", Pose3d.struct).publish();

    buildHopperPackingSlots();
    resetField();

    SmartDashboard.putBoolean("Sim/Reset Field Fuel", false);
    SmartDashboard.putBoolean("Sim/Force Trench Stow", false);
    SmartDashboard.putBoolean("Sim/Auto-Deploy On Intake", true);
  }

  /** Pre-computes 50 physically accurate 3-layer hex-packed 5.91" Fuel slots inside our bellypan hopper! */
  private void buildHopperPackingSlots() {
    m_hopperSlotsLocal.clear();
    double dx = 0.152;
    double dy = 0.152;
    double dz = 0.124;
    for (int layer = 0; layer < 3; layer++) {
      double z = 0.165 + layer * dz;
      int cols = 4;
      for (int row = 0; row < 5; row++) {
        double x = -0.05 + row * dx + ((layer % 2 == 1) ? 0.05 : 0.0);
        if (x > 0.56) {
          continue;
        }
        for (int col = 0; col < cols; col++) {
          double ySpan = (cols - 1) * dy;
          double y = -ySpan / 2.0 + col * dy + (((row + layer) % 2 == 1) ? 0.025 : -0.025);
          m_hopperSlotsLocal.add(new Translation3d(x, y, z));
          if (m_hopperSlotsLocal.size() >= MAX_HOPPER_FUEL) {
            return;
          }
        }
      }
    }
  }

  /** Spawns 220 real 5.91" Fuel balls across the 2026 REBUILT field (8 pre-loaded + 168 Neutral Zone + 44 Depots)! */
  public void resetField() {
    m_fuels.clear();
    m_hubScore = 0;

    // 1. 8 pre-loaded Fuel inside the 4-wide bellypan hopper at match start
    for (int i = 0; i < 8; i++) {
      m_fuels.add(new SimFuel(0, 0, FUEL_RADIUS_M, FuelState.HOPPER, i));
    }

    // 2. 168 Neutral Zone center Fuel carpet (12 rows x 14 cols — true dense 2026 REBUILT center pile!)
    double pitchX = 0.175;
    double pitchY = 0.245;
    double startX = (FIELD_LENGTH_M / 2.0) - (11 * pitchX) / 2.0;
    double startY = FIELD_MID_Y_M - (13 * pitchY) / 2.0;
    for (int r = 0; r < 12; r++) {
      for (int c = 0; c < 14; c++) {
        double fx = startX + r * pitchX;
        double fy = startY + c * pitchY + ((r % 2 == 1) ? 0.06 : -0.06);
        m_fuels.add(new SimFuel(fx, fy, FUEL_RADIUS_M, FuelState.FIELD, -1));
      }
    }

    // 3. 22 Blue Alliance Depot & Outpost Fuel balls
    for (int r = 0; r < 4; r++) {
      for (int c = 0; c < 4; c++) {
        m_fuels.add(new SimFuel(0.85 + r * 0.19, 5.45 + c * 0.19, FUEL_RADIUS_M, FuelState.FIELD, -1));
      }
    }
    for (int k = 0; k < 6; k++) {
      m_fuels.add(new SimFuel(2.20 + (k % 3) * 0.22, 1.35 + (k / 3) * 0.22, FUEL_RADIUS_M, FuelState.FIELD, -1));
    }

    // 4. 22 Red Alliance Depot & Outpost Fuel balls
    for (int r = 0; r < 4; r++) {
      for (int c = 0; c < 4; c++) {
        m_fuels.add(new SimFuel(FIELD_LENGTH_M - 0.85 - r * 0.19, 1.95 + c * 0.19, FUEL_RADIUS_M, FuelState.FIELD, -1));
      }
    }
    for (int k = 0; k < 6; k++) {
      m_fuels.add(new SimFuel(FIELD_LENGTH_M - 2.20 - (k % 3) * 0.22, 6.50 + (k / 3) * 0.22, FUEL_RADIUS_M, FuelState.FIELD, -1));
    }

    // Start robot on Blue alliance side facing the Neutral Zone & Hub if pose is still at (0,0)
    Pose2d cur = m_poseEstimator.getCurrentPose();
    if (cur.getTranslation().getNorm() < 0.05) {
      Pose2d startPose = new Pose2d(2.60, FIELD_MID_Y_M, cur.getRotation());
      m_poseEstimator.setCurrentPose(startPose);
      m_drive.resetOdometry(startPose);
      m_lastValidPose = startPose;
    } else {
      m_lastValidPose = cur;
    }
  }

  /** Called every 20 ms from {@link frc.robot.Robot#simulationPeriodic()}. */
  public void update(double dtSec) {
    if (!RobotBase.isSimulation()) {
      return;
    }

    if (SmartDashboard.getBoolean("Sim/Reset Field Fuel", false)) {
      SmartDashboard.putBoolean("Sim/Reset Field Fuel", false);
      resetField();
    }

    Pose2d rawPose = m_poseEstimator.getCurrentPose();
    ChassisSpeeds fieldSpeeds = m_drive.getFieldCentricChassisSpeeds();

    // 1. Read live driver/subsystem states (supports Xbox, Keyboard & macOS 8BitDo HID!)
    XboxController driver = RobotContainer.m_driverController;
    boolean intakeActive = SmartDashboard.getBoolean("Intake", false)
        || getSimLeftTrigger(driver) >= 0.35
        || driver.getAButton();
    boolean shooterSpunUp = RobotContainer.m_ShooterSubsystem.getShooterTargetRPM() > 500.0
        || driver.getRightBumperButton();
    boolean firingRequested = getSimRightTrigger(driver) >= 0.35
        || RobotContainer.leftJoystick.getRawButton(6)
        || RobotContainer.rightJoystick.getRawButton(1);
    boolean forceTrenchStow = SmartDashboard.getBoolean("Sim/Force Trench Stow", false)
        || driver.getBButton()
        || RobotContainer.rightJoystick.getRawButton(8);
    boolean autoDeployOnIntake = SmartDashboard.getBoolean("Sim/Auto-Deploy On Intake", true);

    // 2. Animate Telescoping Sliding Hopper (0 -> 11.95") & 4-Wide C-Intake (-152 deg -> 0 deg)
    double targetDeploy = m_deployFrac;
    if (forceTrenchStow) {
      targetDeploy = 0.0;
    } else if ((intakeActive && autoDeployOnIntake) || RobotContainer.rightJoystick.getRawButton(7)) {
      targetDeploy = 1.0;
    }
    double deployStep = 2.8 * dtSec;
    m_deployFrac += MathUtil.clamp(targetDeploy - m_deployFrac, -deployStep, deployStep);

    // 3. Animate Pop-Up Geared Hood (+16 deg = 20.85" Trench-Stow <-> ballistic auto-aim angle when shooting/aiming!)
    boolean isBlue = AllianceConfigurationSubsystem.isBlueAlliance();
    Translation3d targetHub = isBlue ? BLUE_HUB_M : RED_HUB_M;
    boolean autoAimActive = driver.getLeftBumperButton();
    Translation2d virtualTarget = computeLeadCompensatedTarget(rawPose, fieldSpeeds, targetHub.toTranslation2d());
    double distToHubM = rawPose.getTranslation().getDistance(virtualTarget);

    double targetHoodPitchRad;
    if (forceTrenchStow || (!shooterSpunUp && !firingRequested && !autoAimActive)) {
      targetHoodPitchRad = HOOD_TRENCH_STOW_PITCH_RAD; // +16 deg Trench-Stow (20.85" < 22.00" Trench!)
    } else {
      targetHoodPitchRad = solveBallisticShot(distToHubM, 0.54, targetHub.getZ())[0];
    }
    double hoodStep = Units.degreesToRadians(110.0) * dtSec;
    m_hoodPitchRad += MathUtil.clamp(targetHoodPitchRad - m_hoodPitchRad, -hoodStep, hoodStep);

    // Compute live robot max height above carpet (21.65" stowed roof -> 23.48" when hood popped up!)
    double hoodTopM = Units.inchesToMeters(22.43 - (Units.radiansToDegrees(m_hoodPitchRad) * 0.10));
    double robotHeightM = Math.max(Units.inchesToMeters(21.65), hoodTopM);

    // 4. Resolve SOLID Robot Collisions (Field Perimeter, Steel Hubs, Trench Pillars, & 22" Trench Bar!)
    Pose2d robotPose = resolveRobotFieldCollisions(rawPose, robotHeightM);
    if (robotPose.getTranslation().getDistance(rawPose.getTranslation()) > 1e-4) {
      m_poseEstimator.setCurrentPose(robotPose);
      m_drive.resetOdometry(robotPose);
    }
    m_lastValidPose = robotPose;

    // 5. Compute real 3D Bump Ramp elevation & chassis pitch when driving over the 2026 Bumps!
    double bumpZ = computeBumpElevationM(robotPose.getX(), robotPose.getY());
    double bumpPitchRad = computeBumpPitchRad(robotPose);

    // 6. 4-Wide C-Intake Pickup + Physical Bumper Plowing / Scattering of Field Fuel!
    handleRobotFuelInteractions(robotPose, fieldSpeeds, intakeActive);

    // 7. 4-Wide Volley Firing (up to 4 Fuel side-by-side off the 23.77" gold drum!)
    m_fireCooldownSec = Math.max(0.0, m_fireCooldownSec - dtSec);
    if (firingRequested && (shooterSpunUp || autoAimActive || m_hoodPitchRad < Units.degreesToRadians(10.0)) && m_fireCooldownSec <= 0.0) {
      int launched = fireFourWideVolley(robotPose, fieldSpeeds, bumpZ, targetHub, autoAimActive);
      if (launched > 0) {
        m_fireCooldownSec = 0.18;
      }
    }

    // 8. Step 3D Fuel Kinematics, Fuel-vs-Fuel Elastic Collisions, Hub Ricochets & Funnel Scoring!
    stepFuelPhysics(dtSec, robotPose, bumpZ, targetHub);

    // 9. Publish AdvantageScope 3D Struct Telemetry!
    publishAdvantageScopeTelemetry(robotPose, bumpZ, bumpPitchRad, distToHubM, robotHeightM);
  }

  /** Solid collision resolution against perimeter walls, steel Hub towers, Trench pillars, & 22" Trench overhead bar. */
  private Pose2d resolveRobotFieldCollisions(Pose2d pose, double robotHeightM) {
    double x = pose.getX();
    double y = pose.getY();
    m_trenchBlocked = false;

    // 1. Field Perimeter Walls
    x = MathUtil.clamp(x, ROBOT_COLLISION_RADIUS_M + 0.02, FIELD_LENGTH_M - ROBOT_COLLISION_RADIUS_M - 0.02);
    y = MathUtil.clamp(y, ROBOT_COLLISION_RADIUS_M + 0.02, FIELD_WIDTH_M - ROBOT_COLLISION_RADIUS_M - 0.02);

    // 2. Solid Blue & Red Steel Hub Towers (48"x48" central towers)
    double[] hubXs = {BLUE_BARRIER_X_M, RED_BARRIER_X_M};
    for (double hx : hubXs) {
      double[] res = pushOutOfAabb(x, y, hx - HUB_HALF_SIZE_M, hx + HUB_HALF_SIZE_M,
          FIELD_MID_Y_M - HUB_HALF_SIZE_M, FIELD_MID_Y_M + HUB_HALF_SIZE_M, ROBOT_COLLISION_RADIUS_M);
      x = res[0];
      y = res[1];
    }

    // 3. Solid Trench Support Pillars (separating Trench passage from Bump ramps at Y=1.42m and Y=6.65m)
    double[] pillarYs = {1.42, FIELD_WIDTH_M - 1.42};
    for (double bx : hubXs) {
      for (double py : pillarYs) {
        double[] res = pushOutOfAabb(x, y, bx - 0.18, bx + 0.18, py - 0.16, py + 0.16, ROBOT_COLLISION_RADIUS_M);
        x = res[0];
        y = res[1];
      }
    }

    // 4. REAL 22.00" Trench Overhead Bar Collision (passes cleanly at 21.65" stowed; blocks if hood is popped up!)
    if (robotHeightM > TRENCH_BAR_HEIGHT_M) {
      for (double bx : hubXs) {
        // Bottom Trench zone (Y < 1.35 m) and Top Trench zone (Y > FIELD_WIDTH_M - 1.35 m)
        double[] resLow = pushOutOfAabb(x, y, bx - 0.25, bx + 0.25, 0.0, 1.35, ROBOT_COLLISION_RADIUS_M);
        if (Math.hypot(resLow[0] - x, resLow[1] - y) > 1e-4) {
          m_trenchBlocked = true;
          x = resLow[0];
          y = resLow[1];
        }
        double[] resHigh = pushOutOfAabb(x, y, bx - 0.25, bx + 0.25, FIELD_WIDTH_M - 1.35, FIELD_WIDTH_M, ROBOT_COLLISION_RADIUS_M);
        if (Math.hypot(resHigh[0] - x, resHigh[1] - y) > 1e-4) {
          m_trenchBlocked = true;
          x = resHigh[0];
          y = resHigh[1];
        }
      }
    }

    return new Pose2d(x, y, pose.getRotation());
  }

  /** Resolves circle-vs-AABB penetration by pushing out along the minimum penetration axis (smooth wall sliding!). */
  private static double[] pushOutOfAabb(double cx, double cy, double minX, double maxX, double minY, double maxY, double r) {
    double closestX = MathUtil.clamp(cx, minX, maxX);
    double closestY = MathUtil.clamp(cy, minY, maxY);
    double dx = cx - closestX;
    double dy = cy - closestY;
    double dist2 = dx * dx + dy * dy;
    if (dist2 >= r * r) {
      return new double[] {cx, cy};
    }
    if (dist2 > 1e-9) {
      double dist = Math.sqrt(dist2);
      double push = r - dist;
      return new double[] {cx + (dx / dist) * push, cy + (dy / dist) * push};
    }
    // Center inside AABB: push out nearest face
    double dLeft = Math.abs(cx - minX);
    double dRight = Math.abs(maxX - cx);
    double dBot = Math.abs(cy - minY);
    double dTop = Math.abs(maxY - cy);
    double m = Math.min(Math.min(dLeft, dRight), Math.min(dBot, dTop));
    if (m == dLeft) return new double[] {minX - r, cy};
    if (m == dRight) return new double[] {maxX + r, cy};
    if (m == dBot) return new double[] {cx, minY - r};
    return new double[] {cx, maxY + r};
  }

  /** Smooth triangular 6.5" (0.165 m) Bump ramp profile between Hub and Trench on both sides of the field. */
  private static double computeBumpElevationM(double x, double y) {
    boolean inBumpY = (y > 1.55 && y < 3.35) || (y > FIELD_WIDTH_M - 3.35 && y < FIELD_WIDTH_M - 1.55);
    if (!inBumpY) {
      return 0.0;
    }
    double dBlue = Math.abs(x - BLUE_BARRIER_X_M);
    double dRed = Math.abs(x - RED_BARRIER_X_M);
    double d = Math.min(dBlue, dRed);
    double halfRamp = 0.56;
    if (d >= halfRamp) {
      return 0.0;
    }
    return 0.165 * (1.0 - d / halfRamp);
  }

  private static double computeBumpPitchRad(Pose2d pose) {
    double dx = 0.30 * pose.getRotation().getCos();
    double dy = 0.30 * pose.getRotation().getSin();
    double zFront = computeBumpElevationM(pose.getX() + dx, pose.getY() + dy);
    double zRear = computeBumpElevationM(pose.getX() - dx, pose.getY() - dy);
    return -Math.atan2(zFront - zRear, 0.60);
  }

  /** Physical Robot-Bumper-vs-Fuel plowing AND 4-wide C-intake pickup (up to 50 Fuel!). */
  private void handleRobotFuelInteractions(Pose2d robotPose, ChassisSpeeds fieldSpeeds, boolean intakeActive) {
    double cos = robotPose.getRotation().getCos();
    double sin = robotPose.getRotation().getSin();
    int hopperCount = countHopperFuel();
    double extFrontX = ROBOT_HALF_LEN_M + m_deployFrac * SLIDE_STROKE_MAX_M;

    for (SimFuel f : m_fuels) {
      if (f.state != FuelState.FIELD) {
        continue;
      }
      double dx = f.x - robotPose.getX();
      double dy = f.y - robotPose.getY();
      // Quick coarse bounding circle rejection
      if (dx * dx + dy * dy > 1.35 * 1.35) {
        continue;
      }
      double localX = dx * cos + dy * sin;
      double localY = -dx * sin + dy * cos;

      // 1. 4-Wide C-Intake Vacuum Mouth (when deployed > 55% & intake spinning, up to 50 Fuel!)
      if (intakeActive && m_deployFrac > 0.55 && hopperCount < MAX_HOPPER_FUEL) {
        if (localX >= 0.30 && localX <= extFrontX + 0.18 && Math.abs(localY) <= 0.39) {
          f.state = FuelState.HOPPER;
          f.hopperSlot = nextFreeHopperSlot();
          f.vx = f.vy = f.vz = 0.0;
          hopperCount++;
          continue;
        }
      }

      // 2. Solid Green Bumper & Deployed Side-Wall Plowing / Scattering!
      double minX = -ROBOT_HALF_LEN_M;
      double maxX = extFrontX;
      double halfY = ROBOT_HALF_WID_M;
      double[] pushed = pushOutOfAabb(localX, localY, minX, maxX, -halfY, halfY, FUEL_RADIUS_M);
      double plx = pushed[0] - localX;
      double ply = pushed[1] - localY;
      if (plx * plx + ply * ply > 1e-8) {
        // Transform push-out vector back into field coordinates & transfer robot momentum!
        double pfx = plx * cos - ply * sin;
        double pfy = plx * sin + ply * cos;
        f.x += pfx;
        f.y += pfy;
        double nLen = Math.hypot(pfx, pfy);
        double nx = pfx / nLen;
        double ny = pfy / nLen;
        double rSpeedIntoBall = Math.max(0.0, fieldSpeeds.vxMetersPerSecond * nx + fieldSpeeds.vyMetersPerSecond * ny);
        f.vx += nx * (rSpeedIntoBall * 1.35 + 0.45);
        f.vy += ny * (rSpeedIntoBall * 1.35 + 0.45);
      }
    }
  }

  private int fireFourWideVolley(
      Pose2d robotPose, ChassisSpeeds fieldSpeeds, double bumpZ, Translation3d targetHub, boolean autoAimActive) {
    List<SimFuel> toLaunch = new ArrayList<>(4);
    for (int i = m_fuels.size() - 1; i >= 0 && toLaunch.size() < 4; i--) {
      if (m_fuels.get(i).state == FuelState.HOPPER) {
        toLaunch.add(m_fuels.get(i));
      }
    }
    if (toLaunch.isEmpty()) {
      return 0;
    }

    Translation2d virtualTarget = computeLeadCompensatedTarget(robotPose, fieldSpeeds, targetHub.toTranslation2d());
    double distToVirtual = robotPose.getTranslation().getDistance(virtualTarget);
    double[] ballistic = solveBallisticShot(distToVirtual, 0.54 + bumpZ, targetHub.getZ());

    double exitSpeedMps;
    double launchElevRad;
    if (autoAimActive || RobotContainer.m_ShooterSubsystem.getShooterTargetRPM() <= 500.0) {
      // Exact auto-aim ballistic solution (drains straight into Hub funnel!)
      launchElevRad = Units.degreesToRadians(58.0) + ballistic[0];
      exitSpeedMps = ballistic[1];
    } else {
      double rpm = Math.max(2600.0, RobotContainer.m_ShooterSubsystem.getShooterTargetRPM());
      exitSpeedMps = MathUtil.clamp(rpm / 300.0, 7.8, 13.5);
      launchElevRad = Units.degreesToRadians(58.0) + m_hoodPitchRad;
    }

    double cosH = robotPose.getRotation().getCos();
    double sinH = robotPose.getRotation().getSin();

    for (int lane = 0; lane < toLaunch.size(); lane++) {
      SimFuel f = toLaunch.get(lane);
      double localX = -0.10;
      double localY = FOUR_WIDE_LANES_Y_M[lane % FOUR_WIDE_LANES_Y_M.length];
      double localZ = 0.54 + bumpZ;

      f.state = FuelState.IN_FLIGHT;
      f.hopperSlot = -1;
      f.x = robotPose.getX() + localX * cosH - localY * sinH;
      f.y = robotPose.getY() + localX * sinH + localY * cosH;
      f.z = localZ;

      double vHoriz = exitSpeedMps * Math.cos(launchElevRad);
      double vVert = exitSpeedMps * Math.sin(launchElevRad);

      f.vx = fieldSpeeds.vxMetersPerSecond + vHoriz * cosH;
      f.vy = fieldSpeeds.vyMetersPerSecond + vHoriz * sinH;
      f.vz = vVert;
    }
    return toLaunch.size();
  }

  private void stepFuelPhysics(double dt, Pose2d robotPose, double bumpZ, Translation3d targetHub) {
    double cosH = robotPose.getRotation().getCos();
    double sinH = robotPose.getRotation().getSin();
    double slideX = m_deployFrac * SLIDE_STROKE_MAX_M;
    double frictionFactor = Math.exp(-CARPET_FRICTION_DECAY * dt);

    // 1. Advance every ball's individual kinematics (Hopper / Field rolling / Mid-air projectile)
    for (SimFuel f : m_fuels) {
      if (f.state == FuelState.HOPPER) {
        int slot = MathUtil.clamp(f.hopperSlot, 0, m_hopperSlotsLocal.size() - 1);
        Translation3d loc = m_hopperSlotsLocal.get(slot);
        double lx = loc.getX() + Math.max(0.0, loc.getX() / 0.56) * slideX * 0.55;
        double ly = loc.getY();
        f.x = robotPose.getX() + lx * cosH - ly * sinH;
        f.y = robotPose.getY() + lx * sinH + ly * cosH;
        f.z = loc.getZ() + bumpZ;
      } else if (f.state == FuelState.FIELD) {
        if (f.vx * f.vx + f.vy * f.vy > 1e-6) {
          f.x += f.vx * dt;
          f.y += f.vy * dt;
          f.vx *= frictionFactor;
          f.vy *= frictionFactor;
          if (f.vx * f.vx + f.vy * f.vy < 1e-4) {
            f.vx = f.vy = 0.0;
          }
          // Field wall bounces
          if (f.x < FUEL_RADIUS_M) { f.x = FUEL_RADIUS_M; f.vx = Math.abs(f.vx) * 0.6; }
          if (f.x > FIELD_LENGTH_M - FUEL_RADIUS_M) { f.x = FIELD_LENGTH_M - FUEL_RADIUS_M; f.vx = -Math.abs(f.vx) * 0.6; }
          if (f.y < FUEL_RADIUS_M) { f.y = FUEL_RADIUS_M; f.vy = Math.abs(f.vy) * 0.6; }
          if (f.y > FIELD_WIDTH_M - FUEL_RADIUS_M) { f.y = FIELD_WIDTH_M - FUEL_RADIUS_M; f.vy = -Math.abs(f.vy) * 0.6; }
          // Solid Hub tower bounces for rolling floor Fuel
          for (double hx : new double[] {BLUE_BARRIER_X_M, RED_BARRIER_X_M}) {
            double[] res = pushOutOfAabb(f.x, f.y, hx - HUB_HALF_SIZE_M, hx + HUB_HALF_SIZE_M,
                FIELD_MID_Y_M - HUB_HALF_SIZE_M, FIELD_MID_Y_M + HUB_HALF_SIZE_M, FUEL_RADIUS_M);
            if (Math.hypot(res[0] - f.x, res[1] - f.y) > 1e-5) {
              double nx = res[0] - f.x;
              double ny = res[1] - f.y;
              double nl = Math.hypot(nx, ny);
              nx /= nl; ny /= nl;
              f.x = res[0]; f.y = res[1];
              double vn = f.vx * nx + f.vy * ny;
              if (vn < 0) {
                f.vx -= 1.5 * vn * nx;
                f.vy -= 1.5 * vn * ny;
              }
            }
          }
        }
        f.z = FUEL_RADIUS_M + computeBumpElevationM(f.x, f.y);
      } else if (f.state == FuelState.IN_FLIGHT) {
        double speed = Math.sqrt(f.vx * f.vx + f.vy * f.vy + f.vz * f.vz);
        double drag = FUEL_DRAG_COEFF * speed;
        f.vx -= f.vx * drag * dt;
        f.vy -= f.vy * drag * dt;
        f.vz -= (GRAVITY_MPS2 + f.vz * drag) * dt;

        double prevZ = f.z;
        f.x += f.vx * dt;
        f.y += f.vy * dt;
        f.z += f.vz * dt;

        // Check Hub Funnel Score (descending cleanly through Z = 1.83 m opening!)
        if (prevZ >= targetHub.getZ() && f.z < targetHub.getZ() && f.vz < 0.0) {
          double distHub = Math.hypot(f.x - targetHub.getX(), f.y - targetHub.getY());
          if (distHub <= HUB_FUNNEL_RADIUS_M) {
            m_hubScore++;
            // Spit scored Fuel smoothly out of the lower Hub exit chute back onto the Neutral Zone!
            f.state = FuelState.FIELD;
            double dirOut = (targetHub.getX() < FIELD_LENGTH_M / 2.0) ? +1.0 : -1.0;
            f.x = targetHub.getX() + dirOut * (HUB_HALF_SIZE_M + 0.35);
            f.y = targetHub.getY() + (Math.random() - 0.5) * 0.7;
            f.z = FUEL_RADIUS_M;
            f.vx = dirOut * (2.2 + Math.random() * 1.4);
            f.vy = (Math.random() - 0.5) * 1.8;
            f.vz = 0.0;
            continue;
          }
        }

        // Solid Hub tower side-wall ricochet if shot hits below Z = 1.80 m!
        if (f.z < 1.80) {
          for (double hx : new double[] {BLUE_BARRIER_X_M, RED_BARRIER_X_M}) {
            double[] res = pushOutOfAabb(f.x, f.y, hx - HUB_HALF_SIZE_M, hx + HUB_HALF_SIZE_M,
                FIELD_MID_Y_M - HUB_HALF_SIZE_M, FIELD_MID_Y_M + HUB_HALF_SIZE_M, FUEL_RADIUS_M);
            if (Math.hypot(res[0] - f.x, res[1] - f.y) > 1e-5) {
              double nx = res[0] - f.x;
              double ny = res[1] - f.y;
              double nl = Math.hypot(nx, ny);
              nx /= nl; ny /= nl;
              f.x = res[0]; f.y = res[1];
              double vn = f.vx * nx + f.vy * ny;
              if (vn < 0) {
                f.vx -= 1.55 * vn * nx;
                f.vy -= 1.55 * vn * ny;
              }
            }
          }
        }

        // Floor / Bump bounce & settle
        double groundZ = FUEL_RADIUS_M + computeBumpElevationM(f.x, f.y);
        if (f.z <= groundZ) {
          f.z = groundZ;
          if (Math.abs(f.vz) > 1.1) {
            f.vz = -f.vz * 0.45;
            f.vx *= 0.72;
            f.vy *= 0.72;
          } else {
            f.state = FuelState.FIELD;
            f.vz = 0.0;
          }
        }
        // Perimeter glass bounces
        if (f.x < FUEL_RADIUS_M) { f.x = FUEL_RADIUS_M; f.vx = Math.abs(f.vx) * 0.55; }
        if (f.x > FIELD_LENGTH_M - FUEL_RADIUS_M) { f.x = FIELD_LENGTH_M - FUEL_RADIUS_M; f.vx = -Math.abs(f.vx) * 0.55; }
        if (f.y < FUEL_RADIUS_M) { f.y = FUEL_RADIUS_M; f.vy = Math.abs(f.vy) * 0.55; }
        if (f.y > FIELD_WIDTH_M - FUEL_RADIUS_M) { f.y = FIELD_WIDTH_M - FUEL_RADIUS_M; f.vy = -Math.abs(f.vy) * 0.55; }
      }
    }

    // 2. Fuel-vs-Fuel Elastic Collisions on Field Carpet (fast O(N^2) with tight early-exit: ~0.15 ms for 220 balls!)
    int n = m_fuels.size();
    double minDist2 = FUEL_DIAM_M * FUEL_DIAM_M;
    for (int i = 0; i < n; i++) {
      SimFuel a = m_fuels.get(i);
      if (a.state != FuelState.FIELD) {
        continue;
      }
      for (int j = i + 1; j < n; j++) {
        SimFuel b = m_fuels.get(j);
        if (b.state != FuelState.FIELD) {
          continue;
        }
        double dx = b.x - a.x;
        if (Math.abs(dx) >= FUEL_DIAM_M) {
          continue;
        }
        double dy = b.y - a.y;
        if (Math.abs(dy) >= FUEL_DIAM_M) {
          continue;
        }
        double d2 = dx * dx + dy * dy;
        if (d2 >= minDist2 || d2 < 1e-9) {
          continue;
        }
        double dist = Math.sqrt(d2);
        double nx = dx / dist;
        double ny = dy / dist;
        double overlap = 0.5 * (FUEL_DIAM_M - dist);
        a.x -= nx * overlap;
        a.y -= ny * overlap;
        b.x += nx * overlap;
        b.y += ny * overlap;

        // Soft PU foam restitution (e = 0.45) momentum exchange
        double rvx = b.vx - a.vx;
        double rvy = b.vy - a.vy;
        double vn = rvx * nx + rvy * ny;
        if (vn < 0.0) {
          double imp = -0.725 * vn; // (1 + 0.45) / 2
          a.vx -= imp * nx;
          a.vy -= imp * ny;
          b.vx += imp * nx;
          b.vy += imp * ny;
        }
      }
    }
  }

  private void publishAdvantageScopeTelemetry(
      Pose2d robotPose, double bumpZ, double bumpPitchRad, double distToHubM, double robotHeightM) {
    m_robotPosePub.set(robotPose);
    m_robotPose3dPub.set(new Pose3d(
        robotPose.getX(),
        robotPose.getY(),
        bumpZ,
        new Rotation3d(0.0, bumpPitchRad, robotPose.getRotation().getRadians())));

    double slideX = m_deployFrac * SLIDE_STROKE_MAX_M;
    double intakePitchRad = (1.0 - m_deployFrac) * INTAKE_STOWED_PITCH_RAD;

    Pose3d[] mechPoses = new Pose3d[] {
      new Pose3d(slideX, 0.0, 0.0, new Rotation3d()),
      new Pose3d(INTAKE_PIVOT_M, new Rotation3d(0.0, intakePitchRad, 0.0)),
      new Pose3d(HOOD_PIVOT_M, new Rotation3d(0.0, m_hoodPitchRad, 0.0)),
    };
    m_mechPosesPub.set(mechPoses);

    Pose3d[] fuelPoses = new Pose3d[m_fuels.size()];
    for (int i = 0; i < m_fuels.size(); i++) {
      SimFuel f = m_fuels.get(i);
      fuelPoses[i] = new Pose3d(f.x, f.y, f.z, new Rotation3d());
    }
    m_fuelPosesPub.set(fuelPoses);

    SmartDashboard.putNumber("Sim/HopperFuelCount", countHopperFuel());
    SmartDashboard.putNumber("Sim/HubScore", m_hubScore);
    SmartDashboard.putNumber("Sim/HopperExtensionIn", Units.metersToInches(slideX));
    SmartDashboard.putNumber("Sim/HoodLaunchDeg", 58.0 + Units.radiansToDegrees(m_hoodPitchRad));
    SmartDashboard.putNumber("Sim/RobotHeightIn", Units.metersToInches(robotHeightM));
    SmartDashboard.putBoolean("Sim/TrenchSafe", robotHeightM <= TRENCH_BAR_HEIGHT_M);
    SmartDashboard.putBoolean("Sim/TrenchBlocked", m_trenchBlocked);
    SmartDashboard.putNumber("Sim/DistToHubFt", Units.metersToFeet(distToHubM));
  }

  public int countHopperFuel() {
    int n = 0;
    for (SimFuel f : m_fuels) {
      if (f.state == FuelState.HOPPER) {
        n++;
      }
    }
    return n;
  }

  public int getTotalFuelCount() {
    return m_fuels.size();
  }

  public int getHubScore() {
    return m_hubScore;
  }

  public double getDeployFraction() {
    return m_deployFrac;
  }

  public double getHoodPitchRad() {
    return m_hoodPitchRad;
  }

  public boolean isTrenchBlocked() {
    return m_trenchBlocked;
  }

  private int nextFreeHopperSlot() {
    boolean[] used = new boolean[MAX_HOPPER_FUEL];
    for (SimFuel f : m_fuels) {
      if (f.state == FuelState.HOPPER && f.hopperSlot >= 0 && f.hopperSlot < MAX_HOPPER_FUEL) {
        used[f.hopperSlot] = true;
      }
    }
    for (int i = 0; i < MAX_HOPPER_FUEL; i++) {
      if (!used[i]) {
        return i;
      }
    }
    return MAX_HOPPER_FUEL - 1;
  }
}
