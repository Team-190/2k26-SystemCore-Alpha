package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

import static org.junit.jupiter.api.Assertions.*;

import com.limelightvision.PipelineConfigurationOverrideState;
import edu.wpi.team190.gompeilib.io.camera.monocular.limelight.LimelightConversions;
import java.util.Arrays;
import java.util.EnumSet;
import java.util.Set;
import java.util.stream.Collectors;
import org.junit.jupiter.api.Test;

public class PipelineOverrideStateTest {
  @Test
  public void testTelemetryDefaultsToNotSupported() {
    assertEquals(
        PipelineOverrideState.NOT_SUPPORTED,
        new MonocularCameraPipelineAutoLogged().pipelineOverrideState);
  }

  @Test
  public void testLimelightReachesEveryStateButNotSupported() {
    Set<PipelineOverrideState> reached =
        Arrays.stream(PipelineConfigurationOverrideState.values())
            .map(LimelightConversions::toPipelineOverrideState)
            .collect(Collectors.toSet());
    assertEquals(EnumSet.complementOf(EnumSet.of(PipelineOverrideState.NOT_SUPPORTED)), reached);
  }
}
