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
 * Simulation-only 3D physics & AdvantageScope telemetry manager for the Hyper-Max 4-Wide 50-Fuel
 * FRC 2026 REBUILT robot (30"x25" = 110" frame, 23.77" 4-wide drum, bellypan-dropped 50-Fuel hopper,
 * 11.90" sliding hopper + solid 7075 C-intake, and 21.65" Trench-Stow / 23.48" Pop-Up geared hood).
 *
 * <p>NEVER runs on real hardware (strictly guarded by {@link RobotBase#isSimulation()}).
 *
 * <p>AdvantageScope 3D Field topics published under {@code /RebuiltSim/}:
 * <ul>
 *   <li>{@code /RebuiltSim/RobotPose} ({@link Pose2d}) — Robot 2D pose (assign to {@code Robot_FRC2026_4Wide})</li>
 *   <li>{@code /RebuiltSim/MechanismPoses} ({@link Pose3d}[]) — Articulated [SlidingHopper, CShapeIntake, GearedHood]</li>
 *   <li>{@code /RebuiltSim/FuelPoses} ({@link Pose3d}[]) — All 5.91" Fuel balls (field + 3-layer hopper + mid-air volleys)</li>
 * </ul>
 */
public class RebuiltSimManager {
  // Exact physical CAD geometry matching Robot_FRC2026_4Wide GLB asset pack (meters, WPILib NWU)
  public static final int MAX_HOPPER_FUEL = 50;
  public static final double FUEL_RADIUS_M = Units.inchesToMeters(5.91 / 2.0);        // 0.07506 m
  public static final double SLIDE_STROKE_MAX_M = Units.inchesToMeters(11.95);      // 0.30353 m
  public static final double INTAKE_STOWED_PITCH_RAD = Units.degreesToRadians(-152.0);
  public static final double HOOD_TRENCH_STOW_PITCH_RAD = Units.degreesToRadians(+16.0);
  public static final double HOOD_POPUP_SHOOT_PITCH_RAD = Units.degreesToRadians(-10.0);

  private static final Translation3d INTAKE_PIVOT_M = new Translation3d(0.29210, 0.0, 0.20320);
  private static final Translation3d HOOD_PIVOT_M = new Translation3d(-0.26035, 0.0, 0.44450);

  // FRC 2026 REBUILT field constants (meters, Blue origin NWU matching k2026RebuiltWelded)
  private static final double FIELD_LENGTH_M = 16.54;
  private static final double FIELD_WIDTH_M = 8.07;
  private static final Translation3d BLUE_HUB_M = new Translation3d(4.625, 4.035, 1.83);
  private static final Translation3d RED_HUB_M = new Translation3d(FIELD_LENGTH_M - 4.625, 4.035, 1.83);
  private static final double HUB_FUNNEL_RADIUS_M = 0.62;
  private static final double GRAVITY_MPS2 = 9.81;
  private static final double FUEL_DRAG_COEFF = 0.18;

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
  private final StructArrayPublisher<Pose3d> m_mechPosesPub;
  private final StructArrayPublisher<Pose3d> m_fuelPosesPub;

  private final List<SimFuel> m_fuels = new ArrayList<>();
  private final List<Translation3d> m_hopperSlotsLocal = new ArrayList<>();

  // Smooth mechanism states
  private double m_deployFrac = 0.0;        // 0.0 = Trench-Stow, 1.0 = Deployed (+11.90")
  private double m_hoodPitchRad = HOOD_TRENCH_STOW_PITCH_RAD;
  private double m_fireCooldownSec = 0.0;
  private int m_hubScore = 0;

  /**
   * Detects macOS raw HID gamepads (such as 8BitDo Ultimate 2C Wireless, DualSense, Switch Pro) in
   * WPILib desktop simulation where Right Stick X is Axis[2] and Left/Right Triggers are Axis[4]/[5]
   * ranging [-1, +1] instead of Windows XInput layout. On real roboRIO this always returns false.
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

  /**
   * Returns driver turn input in [-1, 1]. Identical to {@code controller.getRightX()} on real hardware;
   * in macOS simulation, automatically reads Axis[2] on 6-axis HID gamepads like 8BitDo Ultimate 2C
   * so resting Left Trigger (Axis[4] = -1.0) doesn't spin the robot!
   */
  public static double getDriverTurnAxis(XboxController controller) {
    if (isMacHidGamepadInSim(controller)) {
      return controller.getRawAxis(2);
    }
    return controller.getRightX();
  }

  /** Returns normalized Left Trigger [0..1], supporting both standard Xbox and macOS 8BitDo HID in sim. */
  public static double getSimLeftTrigger(XboxController controller) {
    if (isMacHidGamepadInSim(controller)) {
      return MathUtil.clamp((controller.getRawAxis(4) + 1.0) * 0.5, 0.0, 1.0);
    }
    return controller.getLeftTriggerAxis();
  }

  /** Returns normalized Right Trigger [0..1], supporting both standard Xbox and macOS 8BitDo HID in sim. */
  public static double getSimRightTrigger(XboxController controller) {
    if (isMacHidGamepadInSim(controller)) {
      return MathUtil.clamp((controller.getRawAxis(5) + 1.0) * 0.5, 0.0, 1.0);
    }
    return controller.getRightTriggerAxis();
  }

  public RebuiltSimManager(DriveSubsystemSRX drive, PoseEstimatorSubsystem poseEstimator) {
    this.m_drive = drive;
    this.m_poseEstimator = poseEstimator;

    var nt = NetworkTableInstance.getDefault();
    m_robotPosePub = nt.getStructTopic("/RebuiltSim/RobotPose", Pose2d.struct).publish();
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
    // 3 hex-packed layers inside 25.6"-28.8" wide bellypan hopper (Z=0.14m -> 0.45m, X=-0.12m -> +0.54m)
    double dx = 0.152;
    double dy = 0.152;
    double dz = 0.124;
    for (int layer = 0; layer < 3; layer++) {
      double z = 0.165 + layer * dz;
      int cols = (layer == 0) ? 4 : 4;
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

  /** Spawns 8 pre-loaded Fuel in the hopper + 72 Fuel across the 2026 REBUILT Neutral Zone & Depots! */
  public void resetField() {
    m_fuels.clear();
    m_hubScore = 0;

    // 8 pre-loaded Fuel inside the bellypan hopper at match start
    for (int i = 0; i < 8; i++) {
      m_fuels.add(new SimFuel(0, 0, FUEL_RADIUS_M, FuelState.HOPPER, i));
    }

    // 48 Neutral Zone center Fuel balls (6 rows x 8 cols)
    for (int r = 0; r < 6; r++) {
      for (int c = 0; c < 8; c++) {
        double fx = 7.55 + r * 0.28;
        double fy = 2.05 + c * 0.56 + ((r % 2 == 1) ? 0.14 : 0.0);
        m_fuels.add(new SimFuel(fx, fy, FUEL_RADIUS_M, FuelState.FIELD, -1));
      }
    }

    // 12 Blue Alliance Depot / Outpost Fuel balls (easy to drive over right at start!)
    for (int r = 0; r < 3; r++) {
      for (int c = 0; c < 4; c++) {
        m_fuels.add(new SimFuel(1.30 + r * 0.26, 5.45 + c * 0.26, FUEL_RADIUS_M, FuelState.FIELD, -1));
      }
    }

    // 12 Red Alliance Depot Fuel balls
    for (int r = 0; r < 3; r++) {
      for (int c = 0; c < 4; c++) {
        m_fuels.add(new SimFuel(FIELD_LENGTH_M - 1.30 - r * 0.26, 1.85 + c * 0.26, FUEL_RADIUS_M, FuelState.FIELD, -1));
      }
    }

    // Start robot on Blue alliance side facing the Neutral Zone & Hub if pose is still at (0,0)
    Pose2d cur = m_poseEstimator.getCurrentPose();
    if (cur.getTranslation().getNorm() < 0.05) {
      Pose2d startPose = new Pose2d(2.60, 4.035, cur.getRotation());
      m_poseEstimator.setCurrentPose(startPose);
      m_drive.resetOdometry(startPose);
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

    Pose2d robotPose = m_poseEstimator.getCurrentPose();
    ChassisSpeeds fieldSpeeds = m_drive.getFieldCentricChassisSpeeds();

    // Keep simulated robot cleanly inside the 2026 REBUILT field perimeter walls (30"x25" + 2.75" bumpers)
    double clampedX = MathUtil.clamp(robotPose.getX(), 0.45, FIELD_LENGTH_M - 0.45);
    double clampedY = MathUtil.clamp(robotPose.getY(), 0.48, FIELD_WIDTH_M - 0.48);
    if (Math.abs(clampedX - robotPose.getX()) > 1e-4 || Math.abs(clampedY - robotPose.getY()) > 1e-4) {
      robotPose = new Pose2d(clampedX, clampedY, robotPose.getRotation());
      m_poseEstimator.setCurrentPose(robotPose);
      m_drive.resetOdometry(robotPose);
    }

    // 1. Read live driver/subsystem states (ZERO hardware side effects — supports Xbox, Keyboard & macOS 8BitDo HID!)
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
    double deployStep = 2.8 * dtSec; // Full deploy/stow in ~0.35 s
    m_deployFrac += MathUtil.clamp(targetDeploy - m_deployFrac, -deployStep, deployStep);

    // 3. Animate Pop-Up Geared Hood: auto-stows (+16 deg = 20.85") in Trench / idle, pops UP (-10..+4 deg) when shooting!
    Translation3d targetHub = AllianceConfigurationSubsystem.isBlueAlliance() ? BLUE_HUB_M : RED_HUB_M;
    double distToHubM = robotPose.getTranslation().getDistance(targetHub.toTranslation2d());
    boolean nearTrench = (Math.abs(robotPose.getX() - 4.625) < 0.85 || Math.abs(robotPose.getX() - 11.915) < 0.85)
        && (robotPose.getY() < 1.55 || robotPose.getY() > FIELD_WIDTH_M - 1.55);

    double targetHoodPitchRad;
    if (forceTrenchStow || nearTrench || (!shooterSpunUp && !firingRequested)) {
      targetHoodPitchRad = HOOD_TRENCH_STOW_PITCH_RAD; // +16 deg Trench-Stow (20.85" carpet < 22.00" Trench!)
    } else {
      // Ballistic hood mapping: close = steeper (+2 deg), far = flatter (-10 deg Pop-Up!)
      double tDist = MathUtil.clamp((distToHubM - 2.0) / 5.0, 0.0, 1.0);
      targetHoodPitchRad = MathUtil.interpolate(Units.degreesToRadians(+2.0), HOOD_POPUP_SHOOT_PITCH_RAD, tDist);
    }
    double hoodStep = Units.degreesToRadians(110.0) * dtSec;
    m_hoodPitchRad += MathUtil.clamp(targetHoodPitchRad - m_hoodPitchRad, -hoodStep, hoodStep);

    // 4. 4-Wide C-Intake Fuel Pickup (active when deployed > 60% and intake spinning, up to 50 Fuel!)
    int hopperCount = countHopperFuel();
    if (intakeActive && m_deployFrac > 0.60 && hopperCount < MAX_HOPPER_FUEL) {
      double cos = robotPose.getRotation().getCos();
      double sin = robotPose.getRotation().getSin();
      for (SimFuel fuel : m_fuels) {
        if (fuel.state != FuelState.FIELD) {
          continue;
        }
        // Transform field ball into robot-local frame
        double dx = fuel.x - robotPose.getX();
        double dy = fuel.y - robotPose.getY();
        double localX = dx * cos + dy * sin;
        double localY = -dx * sin + dy * cos;
        // 4-wide intake mouth spans localX in [0.36, 0.90] m and localY in [-0.36, +0.36] m (28.3" catch zone!)
        if (localX >= 0.34 && localX <= 0.92 && Math.abs(localY) <= 0.36) {
          fuel.state = FuelState.HOPPER;
          fuel.hopperSlot = nextFreeHopperSlot();
          hopperCount++;
          if (hopperCount >= MAX_HOPPER_FUEL) {
            break;
          }
        }
      }
    }

    // 5. 4-Wide Volley Firing (up to 4 Fuel side-by-side at once off the 23.77" gold drum!)
    m_fireCooldownSec = Math.max(0.0, m_fireCooldownSec - dtSec);
    if (firingRequested && (shooterSpunUp || m_hoodPitchRad < Units.degreesToRadians(8.0)) && m_fireCooldownSec <= 0.0) {
      int launched = fireFourWideVolley(robotPose, fieldSpeeds, targetHub);
      if (launched > 0) {
        m_fireCooldownSec = 0.18; // ~22 Fuel/sec burst rate across 4 lanes!
      }
    }

    // 6. Step 3D Fuel Physics (Hopper balls ride with robot; In-Flight balls obey gravity + drag + Hub scoring!)
    stepFuelPhysics(dtSec, robotPose, targetHub);

    // 7. Publish AdvantageScope 3D Struct Telemetry!
    publishAdvantageScopeTelemetry(robotPose, distToHubM);
  }

  private int fireFourWideVolley(Pose2d robotPose, ChassisSpeeds fieldSpeeds, Translation3d targetHub) {
    // Collect up to 4 hopper balls (highest slot indices fire first so layers drain top-down cleanly)
    List<SimFuel> toLaunch = new ArrayList<>(4);
    for (int i = m_fuels.size() - 1; i >= 0 && toLaunch.size() < 4; i--) {
      if (m_fuels.get(i).state == FuelState.HOPPER) {
        toLaunch.add(m_fuels.get(i));
      }
    }
    if (toLaunch.isEmpty()) {
      return 0;
    }

    // Compute exact exit speed from drum RPM (or auto-solved speed if firing directly in sim)
    double rpm = Math.max(2600.0, RobotContainer.m_ShooterSubsystem.getShooterTargetRPM());
    // 4.00" drum + 1.33:1 belt + live powered hood rollers -> ~7.5 to 12.5 m/s exit speed
    double exitSpeedMps = MathUtil.clamp(rpm / 300.0, 7.8, 12.8);
    // Launch angle from hood pitch: nominal 0 deg -> 58 deg, -10 deg Pop-Up -> 48 deg far shot
    double launchElevRad = Units.degreesToRadians(58.0) + m_hoodPitchRad;

    double cosH = robotPose.getRotation().getCos();
    double sinH = robotPose.getRotation().getSin();

    for (int lane = 0; lane < toLaunch.size(); lane++) {
      SimFuel f = toLaunch.get(lane);
      double localX = -0.10; // Top-corner drum exit lip
      double localY = FOUR_WIDE_LANES_Y_M[lane % FOUR_WIDE_LANES_Y_M.length];
      double localZ = 0.54;  // Drum top release height (21.3" above carpet)

      f.state = FuelState.IN_FLIGHT;
      f.hopperSlot = -1;
      f.x = robotPose.getX() + localX * cosH - localY * sinH;
      f.y = robotPose.getY() + localX * sinH + localY * cosH;
      f.z = localZ;

      double vHoriz = exitSpeedMps * Math.cos(launchElevRad);
      double vVert = exitSpeedMps * Math.sin(launchElevRad);

      // Shoot-on-the-Move: inherit robot field velocity!
      f.vx = fieldSpeeds.vxMetersPerSecond + vHoriz * cosH;
      f.vy = fieldSpeeds.vyMetersPerSecond + vHoriz * sinH;
      f.vz = vVert;
    }
    return toLaunch.size();
  }

  private void stepFuelPhysics(double dt, Pose2d robotPose, Translation3d targetHub) {
    double cosH = robotPose.getRotation().getCos();
    double sinH = robotPose.getRotation().getSin();
    double slideX = m_deployFrac * SLIDE_STROKE_MAX_M;

    for (SimFuel f : m_fuels) {
      if (f.state == FuelState.HOPPER) {
        int slot = MathUtil.clamp(f.hopperSlot, 0, m_hopperSlotsLocal.size() - 1);
        Translation3d loc = m_hopperSlotsLocal.get(slot);
        // Scale front-half ball positions smoothly with sliding hopper stroke so balls expand forward!
        double lx = loc.getX() + Math.max(0.0, loc.getX() / 0.56) * slideX * 0.55;
        double ly = loc.getY();
        f.x = robotPose.getX() + lx * cosH - ly * sinH;
        f.y = robotPose.getY() + lx * sinH + ly * cosH;
        f.z = loc.getZ();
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

        // Check Hub Funnel Score (ball descending through Hub opening at Z = 1.83 m!)
        if (prevZ >= targetHub.getZ() && f.z < targetHub.getZ() && f.vz < 0.0) {
          double distHub = Math.hypot(f.x - targetHub.getX(), f.y - targetHub.getY());
          if (distHub <= HUB_FUNNEL_RADIUS_M) {
            m_hubScore++;
            // Return scored ball cleanly to the Neutral Zone floor so you can keep cycling forever!
            f.state = FuelState.FIELD;
            f.x = 8.27 + (Math.random() - 0.5) * 1.4;
            f.y = 4.035 + (Math.random() - 0.5) * 3.8;
            f.z = FUEL_RADIUS_M;
            f.vx = f.vy = f.vz = 0.0;
            continue;
          }
        }

        // Floor bounce & settle back onto field carpet
        if (f.z <= FUEL_RADIUS_M) {
          f.z = FUEL_RADIUS_M;
          if (Math.abs(f.vz) > 1.2) {
            f.vz = -f.vz * 0.42;
            f.vx *= 0.65;
            f.vy *= 0.65;
          } else {
            f.state = FuelState.FIELD;
            f.vx = f.vy = f.vz = 0.0;
          }
        }
        // Keep inside field walls
        f.x = MathUtil.clamp(f.x, 0.20, FIELD_LENGTH_M - 0.20);
        f.y = MathUtil.clamp(f.y, 0.20, FIELD_WIDTH_M - 0.20);
      }
    }
  }

  private void publishAdvantageScopeTelemetry(Pose2d robotPose, double distToHubM) {
    m_robotPosePub.set(robotPose);

    // Exact 3 articulated component poses matching Robot_FRC2026_4Wide/config.json:
    //   [0] model_0.glb = Telescoping Sliding Hopper (translates +X up to +0.3035 m)
    //   [1] model_1.glb = 4-Wide Solid 7075 C-Shape Intake (pivots at INTAKE_PIVOT_M from -152 deg -> 0 deg)
    //   [2] model_2.glb = 4-Wide Geared Pop-Up Hood (pivots at HOOD_PIVOT_M from +16 deg -> -10 deg)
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

    // Clean SmartDashboard HUD metrics
    SmartDashboard.putNumber("Sim/HopperFuelCount", countHopperFuel());
    SmartDashboard.putNumber("Sim/HubScore", m_hubScore);
    SmartDashboard.putNumber("Sim/HopperExtensionIn", Units.metersToInches(slideX));
    SmartDashboard.putNumber("Sim/HoodLaunchDeg", 58.0 + Units.radiansToDegrees(m_hoodPitchRad));
    SmartDashboard.putBoolean("Sim/TrenchSafe", m_hoodPitchRad >= Units.degreesToRadians(12.0));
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

  public int getHubScore() {
    return m_hubScore;
  }

  public double getDeployFraction() {
    return m_deployFrac;
  }

  public double getHoodPitchRad() {
    return m_hoodPitchRad;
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
