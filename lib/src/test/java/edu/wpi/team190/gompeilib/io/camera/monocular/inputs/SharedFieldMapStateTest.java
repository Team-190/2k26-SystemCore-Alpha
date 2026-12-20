package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

import static org.junit.jupiter.api.Assertions.*;

import com.limelightvision.SharedMapState;
import edu.wpi.team190.gompeilib.io.camera.monocular.limelight.LimelightConversions;
import java.util.Arrays;
import java.util.EnumSet;
import java.util.Set;
import java.util.stream.Collectors;
import org.junit.jupiter.api.Test;

public class SharedFieldMapStateTest {
  @Test
  public void testTelemetryDefaultsToNotSupported() {
    assertEquals(
        SharedFieldMapState.NOT_SUPPORTED,
        new MonocularCameraPipelineAutoLogged().sharedFieldMapState);
  }

  @Test
  public void testLimelightReachesEveryStateButNotSupported() {
    Set<SharedFieldMapState> reached =
        Arrays.stream(SharedMapState.values())
            .map(LimelightConversions::toSharedFieldMapState)
            .collect(Collectors.toSet());
    assertEquals(EnumSet.complementOf(EnumSet.of(SharedFieldMapState.NOT_SUPPORTED)), reached);
  }
}
