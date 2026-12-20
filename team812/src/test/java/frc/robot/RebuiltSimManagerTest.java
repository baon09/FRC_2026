package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import edu.wpi.first.math.util.Units;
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
}
