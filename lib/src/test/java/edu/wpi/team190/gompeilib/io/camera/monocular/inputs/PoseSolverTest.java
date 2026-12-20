package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

public class PoseSolverTest {
  @Test
  public void testThereAreThreeWaysToSolve() {
    // Vision weighs heading-constrained solves apart from tags-only ones; a new solver needs a rule
    assertArrayEquals(
        new PoseSolver[] {
          PoseSolver.SINGLE_TAG, PoseSolver.MULTI_TAG, PoseSolver.MULTI_TAG_HEADING_CONSTRAINED
        },
        PoseSolver.values());
  }
}
