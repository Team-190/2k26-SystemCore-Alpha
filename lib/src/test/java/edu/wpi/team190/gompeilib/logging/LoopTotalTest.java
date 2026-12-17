package edu.wpi.team190.gompeilib.logging;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

public class LoopTotalTest {
  @Test
  public void testAddsWithinALoopAndStartsOverInTheNext() {
    LoopTotal total = new LoopTotal("Key");
    assertEquals("Key", total.logKey);
    assertEquals(1.0, total.add(10, 1.0), 1e-9);
    assertEquals(3.5, total.add(10, 2.5), 1e-9);
    assertEquals(4.0, total.add(20, 4.0), 1e-9);
  }
}
