package edu.wpi.team190.gompeilib.io.phoenix;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.*;
import static org.mockito.Mockito.*;
import static org.wpilib.units.Units.Hertz;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.ParentDevice;
import edu.wpi.team190.gompeilib.io.base.Signal;
import edu.wpi.team190.gompeilib.io.base.SignalGroup;
import edu.wpi.team190.gompeilib.io.base.SignalRates;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.Logger;
import org.mockito.ArgumentCaptor;
import org.mockito.MockedStatic;
import org.wpilib.units.measure.Frequency;

@SuppressWarnings("unchecked") // Mockito mocks of generic types
public class SignalTrackerTest {

  /** Stand-in groups. */
  public enum Groups implements SignalGroup {
    MOTION(50.0),
    DIAGNOSTIC(4.0);

    private final double hertz;

    Groups(double hertz) {
      this.hertz = hertz;
    }

    @Override
    public Frequency defaultRate() {
      return Hertz.of(hertz);
    }
  }

  /** Stand-in signals. */
  public enum Signals implements Signal<Groups> {
    POSITION(Groups.MOTION),
    TEMPERATURE(Groups.DIAGNOSTIC),
    FAULTS(Groups.DIAGNOSTIC),
    STICKY_FAULTS(Groups.DIAGNOSTIC);

    private final Groups group;

    Signals(Groups group) {
      this.group = group;
    }

    @Override
    public Groups group() {
      return group;
    }
  }

  private static SignalRates<Signals, Groups> defaults() {
    return SignalRates.defaults(Signals.class, Groups.class);
  }

  @Test
  public void testGroupsSignalsByRateAndRegistersThem() {
    SignalTracker<Signals, Groups> tracker = new SignalTracker<>(defaults());
    StatusSignal<Double> position = mock(StatusSignal.class);
    StatusSignal<Double> temperature = mock(StatusSignal.class);
    ParentDevice device = mock(ParentDevice.class);
    CANBus bus = new CANBus("rio");

    assertSame(position, tracker.track(Signals.POSITION, position));
    assertSame(temperature, tracker.track(Signals.TEMPERATURE, temperature));

    try (MockedStatic<BaseStatusSignal> signals = mockStatic(BaseStatusSignal.class);
        MockedStatic<PhoenixUtil> phoenix = mockStatic(PhoenixUtil.class)) {
      tracker.apply(device, bus);

      signals.verify(() -> BaseStatusSignal.setUpdateFrequencyForAll(Hertz.of(50.0), position));
      signals.verify(() -> BaseStatusSignal.setUpdateFrequencyForAll(Hertz.of(4.0), temperature));
      // Each rate is registered separately so it can be refreshed at its own rate.
      phoenix.verify(() -> PhoenixUtil.registerSignals(bus, Hertz.of(50.0), position));
      phoenix.verify(() -> PhoenixUtil.registerSignals(bus, Hertz.of(4.0), temperature));
    }
    verify(device).optimizeBusUtilization();
  }

  @Test
  public void testSignalOverridesApply() {
    SignalTracker<Signals, Groups> tracker =
        new SignalTracker<>(defaults().withSignal(Signals.POSITION, Hertz.of(250.0)));
    StatusSignal<Double> position = mock(StatusSignal.class);
    tracker.track(Signals.POSITION, position);

    try (MockedStatic<BaseStatusSignal> signals = mockStatic(BaseStatusSignal.class);
        MockedStatic<PhoenixUtil> phoenix = mockStatic(PhoenixUtil.class)) {
      tracker.apply(mock(ParentDevice.class), new CANBus("rio"));

      signals.verify(() -> BaseStatusSignal.setUpdateFrequencyForAll(Hertz.of(250.0), position));
    }
  }

  @Test
  public void testOffSignalsAreDisabledAndNotRefreshed() {
    SignalTracker<Signals, Groups> tracker =
        new SignalTracker<>(defaults().withGroup(Groups.DIAGNOSTIC, SignalRates.OFF));
    StatusSignal<Double> position = mock(StatusSignal.class);
    StatusSignal<Double> temperature = mock(StatusSignal.class);
    ParentDevice device = mock(ParentDevice.class);
    CANBus bus = new CANBus("rio");

    tracker.track(Signals.POSITION, position);
    tracker.track(Signals.TEMPERATURE, temperature);

    try (MockedStatic<BaseStatusSignal> signals = mockStatic(BaseStatusSignal.class);
        MockedStatic<PhoenixUtil> phoenix = mockStatic(PhoenixUtil.class)) {
      tracker.apply(device, bus);

      signals.verify(() -> BaseStatusSignal.setUpdateFrequencyForAll(SignalRates.OFF, temperature));
      ArgumentCaptor<BaseStatusSignal[]> registered =
          ArgumentCaptor.forClass(BaseStatusSignal[].class);
      phoenix.verify(
          () -> PhoenixUtil.registerSignals(eq(bus), any(Frequency.class), registered.capture()));
      assertArrayEquals(new BaseStatusSignal[] {position}, registered.getValue());
    }
  }

  @Test
  public void testLogsSkippedSignalsOnceOnApply() {
    SignalTracker<Signals, Groups> tracker =
        new SignalTracker<>(defaults().withGroup(Groups.DIAGNOSTIC, SignalRates.OFF));
    ParentDevice device = mock(ParentDevice.class);
    when(device.getDeviceID()).thenReturn(7);
    CANBus bus = new CANBus("rio");
    tracker.track(Signals.POSITION, mock(StatusSignal.class));

    try (MockedStatic<BaseStatusSignal> signals = mockStatic(BaseStatusSignal.class);
        MockedStatic<PhoenixUtil> phoenix = mockStatic(PhoenixUtil.class);
        MockedStatic<Logger> logger = mockStatic(Logger.class)) {
      tracker.apply(device, bus);

      String key = SignalTracker.skippedSignalsKey(device, bus);
      assertTrue(key.startsWith("SkippedSignals/rio/"));
      assertTrue(key.endsWith("7"));
      logger.verify(() -> Logger.recordOutput(key, tracker.skippedSignalNames()));
      List<String> skipped = Arrays.asList(tracker.skippedSignalNames());
      assertTrue(skipped.contains(Signals.TEMPERATURE.name()));
      assertFalse(skipped.contains(Signals.POSITION.name()));
    }
  }

  @Test
  public void testTracksFaultsAtTheirSignalsRates() {
    SignalTracker<Signals, Groups> tracker =
        new SignalTracker<>(defaults().withSignal(Signals.STICKY_FAULTS, SignalRates.OFF));

    FaultSignals<?> faults =
        tracker.trackFaults(
            new FaultSignalsTest.Device(),
            FaultSignalsTest.TestFault.class,
            Signals.FAULTS,
            Signals.STICKY_FAULTS);

    assertNotNull(faults);
    try (MockedStatic<BaseStatusSignal> signals = mockStatic(BaseStatusSignal.class);
        MockedStatic<PhoenixUtil> phoenix = mockStatic(PhoenixUtil.class)) {
      tracker.apply(mock(ParentDevice.class), new CANBus("rio"));

      ArgumentCaptor<BaseStatusSignal[]> registered =
          ArgumentCaptor.forClass(BaseStatusSignal[].class);
      phoenix.verify(
          () -> PhoenixUtil.registerSignals(any(), any(Frequency.class), registered.capture()));
      // Only the two live fault signals are refreshed; the sticky ones are off.
      assertEquals(2, registered.getValue().length);
    }
  }
}
