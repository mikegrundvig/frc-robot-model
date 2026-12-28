package com.michaelgrundvig.frc.world.game;

import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.within;

import com.michaelgrundvig.frc.world.field.Alliance;
import com.michaelgrundvig.frc.world.field.FieldModel;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/**
 * Which way is forward for each alliance's drivers, checked against a real field and not against a
 * number: 2024's layout has a tag in the middle of each alliance's own wall (its speaker's), facing
 * the field. So the check holds wherever WPILib measures the field from, and fails if WPILib moves
 * its frame and {@link FieldModel#driverForward} does not follow.
 *
 * <p>No check of a position catches a wrong answer here. The robot would know where it is and drive
 * backwards against the sticks.
 */
class DriverForwardTest {
  /** A quarter of a degree: the walls' tags are level with each other, and square to the walls. */
  private static final double SAME_WAY_RADIANS = Math.toRadians(0.25);

  private final FieldModel field = Crescendo.field();

  @ParameterizedTest(name = "{0}: forward is from tag {1}''s wall to tag {2}''s")
  @CsvSource({"BLUE, 7, 4", "RED, 4, 7"})
  void forwardIsFromAnAlliancesOwnWallToTheFarOne(
      Alliance alliance, int ownWallTag, int farWallTag) {
    Pose2d ownWall = onTheFloor(ownWallTag);
    Pose2d farWall = onTheFloor(farWallTag);
    Rotation2d forward = FieldModel.driverForward(alliance);

    Rotation2d toTheFarWall =
        farWall.getTranslation().minus(ownWall.getTranslation()).getAngle().orElseThrow();
    assertThat(forward.minus(toTheFarWall).getRadians())
        .as("forward, measured from the way to the far wall")
        .isCloseTo(0, within(SAME_WAY_RADIANS));

    // A tag faces out of its face, so the tag on the drivers' own wall faces the way they do.
    assertThat(forward.minus(ownWall.getRotation()).getRadians())
        .as("forward, measured from the way the own wall's tag faces")
        .isCloseTo(0, within(SAME_WAY_RADIANS));
  }

  private Pose2d onTheFloor(int tag) {
    return field.tag(tag).orElseThrow().toPose2d();
  }
}
