package edu.wpi.team190.gompeilib.io.camera.monocular.limelight;

import static org.mockito.Mockito.*;

import com.limelightvision.FieldMap;
import com.limelightvision.Limelight;
import org.junit.jupiter.api.Test;
import org.mockito.MockedStatic;

public class LimelightFieldMapTest {
  @Test
  public void testPublishSharesTheDeployedMapWithEveryLimelight() {
    FieldMap map = mock(FieldMap.class);
    try (MockedStatic<FieldMap> maps = mockStatic(FieldMap.class);
        MockedStatic<Limelight> limelights = mockStatic(Limelight.class)) {
      maps.when(() -> FieldMap.fromDeployDirectory("fields/2027.fmap")).thenReturn(map);

      LimelightFieldMap.publish("fields/2027.fmap");

      limelights.verify(() -> Limelight.setSharedMap(map));
    }
  }

  @Test
  public void testClearRemovesTheSharedMap() {
    try (MockedStatic<Limelight> limelights = mockStatic(Limelight.class)) {
      LimelightFieldMap.clear();
      limelights.verify(Limelight::clearSharedMap);
    }
  }
}
