package edu.wpi.team190.gompeilib.characterization;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.team190.gompeilib.characterization.DerivedAcceleration.SampleTime;
import edu.wpi.team190.gompeilib.characterization.FeedforwardFit.Sample;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

public class DerivedAccelerationTest {
  private final List<Sample> samples = new ArrayList<>();
  private final List<SampleTime> times = new ArrayList<>();

  /** Adds a leg at constant acceleration whose reported acceleration is wrong. */
  private void leg(int leg, double seconds, double startVelocity, double acceleration) {
    int count = (int) Math.round(seconds / 0.01);
    for (int i = 0; i <= count; i++) {
      double t = i * 0.01;
      double velocity = startVelocity + acceleration * t;
      samples.add(new Sample(3, 1, velocity, acceleration / 7, 2 * velocity));
      times.add(new SampleTime(leg, t));
    }
  }

  @Test
  public void testIgnoresTheReportedAcceleration() {
    leg(0, 2.0, 1.0, 5.0);
    List<Sample> derived = DerivedAcceleration.derive(samples, times);

    assertEquals(DerivedAcceleration.WINDOWS_PER_LEG, derived.size());
    for (Sample sample : derived) {
      assertEquals(5.0, sample.acceleration(), 1e-9);
      assertEquals(3.0, sample.effort(), 1e-9);
      assertEquals(1.0, sample.position(), 1e-9);
      assertEquals(2 * sample.velocity(), sample.backEmf(), 1e-9);
    }
    // The first 0.1 s window averages 1 and 1.5 rad/s
    assertEquals(1.25, derived.get(0).velocity(), 1e-9);
  }

  @Test
  public void testShortLegsUseTheMinimumWindow() {
    leg(0, 0.2, 1.0, 5.0);
    assertEquals(4, DerivedAcceleration.derive(samples, times).size());
  }

  @Test
  public void testWindowsNeverSpanLegs() {
    leg(0, 0.2, 1.0, 5.0);
    leg(1, 0.2, -1.0, -8.0);
    List<Sample> derived = DerivedAcceleration.derive(samples, times);

    assertEquals(8, derived.size());
    derived.subList(0, 4).forEach(sample -> assertEquals(5.0, sample.acceleration(), 1e-9));
    derived.subList(4, 8).forEach(sample -> assertEquals(-8.0, sample.acceleration(), 1e-9));
  }

  @Test
  public void testDropsWindowsThatStopOrReverse() {
    leg(0, 0.2, 0.0, 5.0); // starts at rest
    leg(1, 0.2, -0.6, 5.0); // reverses at 0.12 s
    assertEquals(3 + 3, DerivedAcceleration.derive(samples, times).size());
  }

  @Test
  public void testNothingToDerive() {
    assertTrue(DerivedAcceleration.derive(samples, times).isEmpty());
    leg(0, 0.0, 1.0, 1.0);
    assertTrue(DerivedAcceleration.derive(samples, times).isEmpty());
  }

  @Test
  public void shouldRequireATimePerSample() {
    leg(0, 0.2, 1.0, 5.0);
    times.remove(0);
    assertThrows(IllegalArgumentException.class, () -> DerivedAcceleration.derive(samples, times));
  }
}
