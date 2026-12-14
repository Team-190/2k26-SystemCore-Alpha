package edu.wpi.team190.gompeilib.io.phoenix;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.*;

import com.ctre.phoenix6.StatusSignal;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Function;
import org.junit.jupiter.api.Test;

@SuppressWarnings("unchecked") // Mockito mocks of generic types
public class FaultSignalsTest {

  /** A stand-in device with two faults, each with a live and a sticky signal. */
  public static class Device {
    public final StatusSignal<Boolean> hardware = signal(true);
    public final StatusSignal<Boolean> fiveVTooHigh = signal(false);
    public final StatusSignal<Boolean> stickyHardware = signal(false);
    public final StatusSignal<Boolean> stickyFiveVTooHigh = signal(true);

    public StatusSignal<Boolean> getFault_Hardware() {
      return hardware;
    }

    public StatusSignal<Boolean> getFault_5VTooHigh() {
      return fiveVTooHigh;
    }

    public StatusSignal<Boolean> getStickyFault_Hardware() {
      return stickyHardware;
    }

    public StatusSignal<Boolean> getStickyFault_5VTooHigh() {
      return stickyFiveVTooHigh;
    }
  }

  /** The faults {@link Device} reports. */
  public enum TestFault implements PhoenixFault<Device> {
    HARDWARE(0, Device::getFault_Hardware, Device::getStickyFault_Hardware),
    FIVE_V_TOO_HIGH(5, Device::getFault_5VTooHigh, Device::getStickyFault_5VTooHigh);

    private final int bit;
    private final Function<Device, StatusSignal<Boolean>> live;
    private final Function<Device, StatusSignal<Boolean>> sticky;

    TestFault(
        int bit,
        Function<Device, StatusSignal<Boolean>> live,
        Function<Device, StatusSignal<Boolean>> sticky) {
      this.bit = bit;
      this.live = live;
      this.sticky = sticky;
    }

    @Override
    public int bit() {
      return bit;
    }

    @Override
    public Function<Device, StatusSignal<Boolean>> live() {
      return live;
    }

    @Override
    public Function<Device, StatusSignal<Boolean>> sticky() {
      return sticky;
    }
  }

  private static StatusSignal<Boolean> signal(boolean value) {
    StatusSignal<Boolean> signal = mock(StatusSignal.class);
    when(signal.getValue()).thenReturn(value);
    when(signal.hasUpdated()).thenReturn(true);
    return signal;
  }

  private static FaultSignals<TestFault> track(Device device, List<String> tracked) {
    return FaultSignals.of(
        device,
        TestFault.class,
        signal -> {
          tracked.add("live");
          return signal;
        },
        signal -> {
          tracked.add("sticky");
          return signal;
        });
  }

  @Test
  public void testTracksEveryFaultsLiveAndStickySignal() {
    List<String> tracked = new ArrayList<>();
    track(new Device(), tracked);

    assertEquals(2, tracked.stream().filter("live"::equals).count());
    assertEquals(2, tracked.stream().filter("sticky"::equals).count());
  }

  @Test
  public void testPacksLiveAndStickyFaultsOnUpdate() {
    FaultSignals<TestFault> faults = track(new Device(), new ArrayList<>());
    assertEquals(0L, faults.faults());
    assertEquals(0L, faults.stickyFaults());

    assertTrue(faults.update());
    assertEquals(TestFault.HARDWARE.mask(), faults.faults());
    assertEquals(TestFault.FIVE_V_TOO_HIGH.mask(), faults.stickyFaults());
  }

  @Test
  public void testKeepsThePackedFaultsWhenNothingIsNew() {
    Device device = new Device();
    FaultSignals<TestFault> faults = track(device, new ArrayList<>());
    faults.update();
    for (StatusSignal<Boolean> signal :
        List.of(
            device.hardware,
            device.fiveVTooHigh,
            device.stickyHardware,
            device.stickyFiveVTooHigh)) {
      when(signal.hasUpdated()).thenReturn(false);
      when(signal.getValue()).thenReturn(false);
    }

    assertFalse(faults.update());
    assertEquals(TestFault.HARDWARE.mask(), faults.faults());
    assertEquals(TestFault.FIVE_V_TOO_HIGH.mask(), faults.stickyFaults());
  }

  @Test
  public void testRepacksOnlyTheSideWithNewData() {
    Device device = new Device();
    FaultSignals<TestFault> faults = track(device, new ArrayList<>());
    faults.update();
    when(device.hardware.hasUpdated()).thenReturn(false);
    when(device.fiveVTooHigh.hasUpdated()).thenReturn(false);
    when(device.hardware.getValue()).thenReturn(false);
    when(device.stickyHardware.getValue()).thenReturn(true);

    assertTrue(faults.update());
    // Live faults had nothing new, so they keep their last value.
    assertEquals(TestFault.HARDWARE.mask(), faults.faults());
    assertEquals(
        TestFault.HARDWARE.mask() | TestFault.FIVE_V_TOO_HIGH.mask(), faults.stickyFaults());
  }
}
