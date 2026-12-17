package edu.wpi.team190.gompeilib.logging;

import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;
import org.aspectj.lang.JoinPoint;
import org.aspectj.lang.ProceedingJoinPoint;
import org.aspectj.lang.annotation.Around;
import org.aspectj.lang.annotation.Aspect;
import org.aspectj.lang.reflect.MethodSignature;
import org.littletonrobotics.junction.Logger;

/**
 * An AspectJ aspect that intercepts calls to methods annotated with @Trace and logs their execution
 * time to AdvantageKit's logger. A method called more than once in a loop, on one object or
 * several, logs the total for that loop. This is the core of the automatic profiling system.
 */
@Aspect
public class TracerAspect {
  /** Totals cached per join point so the hot path does no reflection or string building. */
  private static final Map<JoinPoint.StaticPart, LoopTotal> TOTALS = new ConcurrentHashMap<>();

  /** The same totals by log key, so methods that share a key also share a total. */
  private static final Map<String, LoopTotal> TOTALS_BY_KEY = new ConcurrentHashMap<>();

  /**
   * This is the "advice" that runs "around" any method annotated with @Trace.
   *
   * @param joinPoint The point in the code where the advice is being executed.
   * @return The return value of the original method.
   * @throws Throwable If the original method throws an exception.
   */
  @Around("execution(@Trace * *.*(..))")
  public Object profile(ProceedingJoinPoint joinPoint) throws Throwable {
    // Use the real JVM clock. Timer/FPGA timestamps are pinned to the cycle timestamp by
    // AdvantageKit's LoggedRobot, so they would always measure 0.
    long startNanos = System.nanoTime();

    try {
      return joinPoint.proceed();
    } finally {
      double executionTimeMs = (System.nanoTime() - startNanos) / 1.0e6;

      // Log the loop's total so far, so the last call in the loop leaves the full total. The
      // Logger's timestamp stays the same for the whole loop.
      LoopTotal total = TOTALS.computeIfAbsent(joinPoint.getStaticPart(), TracerAspect::findTotal);
      Logger.recordOutput(total.logKey, total.add(Logger.getTimestamp(), executionTimeMs));
    }
  }

  private static LoopTotal findTotal(JoinPoint.StaticPart staticPart) {
    return TOTALS_BY_KEY.computeIfAbsent(buildLogKey(staticPart), LoopTotal::new);
  }

  private static String buildLogKey(JoinPoint.StaticPart staticPart) {
    MethodSignature signature = (MethodSignature) staticPart.getSignature();
    return "Tracer/"
        + signature.getDeclaringType().getSimpleName()
        + "/"
        + signature.getName()
        + "MS";
  }
}
