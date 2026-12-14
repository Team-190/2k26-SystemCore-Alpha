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
 * An AspectJ aspect that intercepts calls to methods annotated with @Tracer and logs their
 * execution time to AdvantageKit's logger. This is the core of the automatic profiling system.
 */
@Aspect
public class TracerAspect {
  /** Log keys cached per join point so the hot path does no reflection or string building. */
  private static final Map<JoinPoint.StaticPart, String> LOG_KEYS = new ConcurrentHashMap<>();

  /**
   * This is the "advice" that runs "around" any method annotated with @Tracer.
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

    // Proceed with the original method call
    Object result = joinPoint.proceed();

    double executionTimeMs = (System.nanoTime() - startNanos) / 1.0e6;

    // Log the result to AdvantageKit Logger under the "Tracer/" directory
    String logKey = LOG_KEYS.computeIfAbsent(joinPoint.getStaticPart(), TracerAspect::buildLogKey);
    Logger.recordOutput(logKey, executionTimeMs);

    return result;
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
