package edu.wpi.team190.gompeilib.logging;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.*;

import java.util.ArrayList;
import java.util.List;
import org.aspectj.lang.JoinPoint;
import org.aspectj.lang.ProceedingJoinPoint;
import org.aspectj.lang.reflect.MethodSignature;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.Logger;
import org.mockito.MockedStatic;

public class TracerAspectTest {
  private static class Module {}

  private final TracerAspect aspect = new TracerAspect();

  private static ProceedingJoinPoint call(String method) {
    MethodSignature signature = mock(MethodSignature.class);
    when(signature.getDeclaringType()).thenReturn(Module.class);
    when(signature.getName()).thenReturn(method);
    JoinPoint.StaticPart staticPart = mock(JoinPoint.StaticPart.class);
    when(staticPart.getSignature()).thenReturn(signature);
    ProceedingJoinPoint joinPoint = mock(ProceedingJoinPoint.class);
    when(joinPoint.getStaticPart()).thenReturn(staticPart);
    return joinPoint;
  }

  @Test
  public void testLogsTheTotalOfEveryCallInALoop() throws Throwable {
    // Overloads are separate join points that share a log key
    ProceedingJoinPoint first = call("update");
    ProceedingJoinPoint overload = call("update");
    when(first.proceed()).thenReturn("result");
    List<Double> logged = new ArrayList<>();
    try (MockedStatic<Logger> logger = mockStatic(Logger.class)) {
      logger
          .when(() -> Logger.recordOutput(eq("Tracer/Module/updateMS"), anyDouble()))
          .thenAnswer(invocation -> logged.add(invocation.getArgument(1)) ? null : null);

      logger.when(Logger::getTimestamp).thenReturn(1L);
      assertEquals("result", aspect.profile(first));
      aspect.profile(first);
      aspect.profile(overload);
    }
    assertEquals(3, logged.size());
    assertTrue(logged.get(1) > logged.get(0));
    assertTrue(logged.get(2) > logged.get(1));
  }

  @Test
  public void testLogsTheTimeWhenTheMethodThrows() throws Throwable {
    ProceedingJoinPoint joinPoint = call("fail");
    when(joinPoint.proceed()).thenThrow(new IllegalStateException("broken"));
    try (MockedStatic<Logger> logger = mockStatic(Logger.class)) {
      assertThrows(IllegalStateException.class, () -> aspect.profile(joinPoint));
      logger.verify(() -> Logger.recordOutput(eq("Tracer/Module/failMS"), anyDouble()));
    }
  }
}
