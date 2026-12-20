package edu.wpi.team190.gompeilib.io.camera.monocular.outputs;

import static org.junit.jupiter.api.Assertions.*;

import com.limelightvision.DownscaleOverride;
import edu.wpi.team190.gompeilib.io.camera.monocular.limelight.LimelightConversions;
import java.util.Arrays;
import java.util.Set;
import java.util.stream.Collectors;
import org.junit.jupiter.api.Test;

public class TagDownscaleTest {
  @Test
  public void testEachDownscaleMapsToItsOwnLimelightSetting() {
    Set<DownscaleOverride> mapped =
        Arrays.stream(TagDownscale.values())
            .map(LimelightConversions::toLimelightDownscale)
            .collect(Collectors.toSet());
    assertEquals(Set.of(DownscaleOverride.values()), mapped);
    assertEquals(
        DownscaleOverride.X1_5, LimelightConversions.toLimelightDownscale(TagDownscale.X1_5));
  }
}
