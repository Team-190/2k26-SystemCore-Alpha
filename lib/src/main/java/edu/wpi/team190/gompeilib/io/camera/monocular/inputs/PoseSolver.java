package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

/** How a camera solved for the robot's pose. */
public enum PoseSolver {
  /** From one tag; ambiguous, since a tag can be seen the same way from two poses */
  SINGLE_TAG,

  /** From every visible tag at once, such as Limelight MegaTag1 */
  MULTI_TAG,

  /** From the visible tags with the robot's heading fixed, such as Limelight MegaTag2 */
  MULTI_TAG_HEADING_CONSTRAINED
}
