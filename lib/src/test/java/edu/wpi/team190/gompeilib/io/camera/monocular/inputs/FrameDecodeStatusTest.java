package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

import static org.junit.jupiter.api.Assertions.*;

import com.limelightvision.Status;
import edu.wpi.team190.gompeilib.io.camera.monocular.limelight.LimelightConversions;
import java.util.Arrays;
import java.util.Set;
import java.util.stream.Collectors;
import org.junit.jupiter.api.Test;

public class FrameDecodeStatusTest {
  @Test
  public void testTelemetryDefaultsToNoData() {
    assertEquals(
        FrameDecodeStatus.NO_DATA, new MonocularCameraStatusAutoLogged().frameDecodeStatus);
  }

  @Test
  public void testEveryStatusIsReachableFromLimelight() {
    Set<FrameDecodeStatus> reached =
        Arrays.stream(Status.values())
            .map(LimelightConversions::toFrameDecodeStatus)
            .collect(Collectors.toSet());
    assertEquals(Set.of(FrameDecodeStatus.values()), reached);
  }
}
