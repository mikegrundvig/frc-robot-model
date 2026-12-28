package com.michaelgrundvig.frc.world.game;

import com.michaelgrundvig.frc.world.field.Block;
import com.michaelgrundvig.frc.world.field.TagLayout;
import com.michaelgrundvig.frc.world.physical.Material;
import com.michaelgrundvig.frc.world.physical.Polygon2d;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * Places measured as the game manuals measure them, turned into the field frame. A manual gives a
 * thing's distance out from the alliance wall, and across the field from a guardrail. So a season
 * writes its numbers that way, for blue, and this is the only code that knows where the field
 * frame's origin is from there.
 *
 * <p>Everything here is measured from one corner of the field, on the floor where the blue alliance
 * wall meets the guardrail on the blue drivers' right:
 *
 * <ul>
 *   <li><b>out:</b> meters from the blue alliance wall, toward red's
 *   <li><b>across:</b> meters from that guardrail, toward the blue drivers' left
 *   <li><b>facing:</b> counterclockwise from straight out from the blue alliance wall
 * </ul>
 *
 * @param length the field's, from alliance wall to alliance wall, in meters
 * @param width the field's, from guardrail to guardrail, in meters
 */
record FromBlue(double length, double width) {
  /** From the blue corner of a layout's own field. */
  static FromBlue on(TagLayout layout) {
    return new FromBlue(layout.lengthMeters(), layout.widthMeters());
  }

  /** A place on the floor. */
  Translation2d at(double out, double across) {
    // The field frame starts at the field's center and its x runs toward blue, so out from blue's
    // wall is toward -x, and the blue drivers' left is toward -y.
    return new Translation2d(length / 2 - out, width / 2 - across);
  }

  /** A place on the floor, measured out as its x and across as its y. */
  Translation2d at(Translation2d measured) {
    return at(measured.getX(), measured.getY());
  }

  /** A place on the floor and the way something there faces. */
  Pose2d at(double out, double across, Rotation2d facing) {
    return new Pose2d(at(out, across), facing(facing));
  }

  /** The way something faces. */
  Rotation2d facing(Rotation2d measured) {
    return measured.plus(Rotation2d.PI);
  }

  /** An area between two lines across the field and two along it. */
  Polygon2d area(double fromOut, double toOut, double fromAcross, double toAcross) {
    return Polygon2d.rectangle(at(fromOut, fromAcross), at(toOut, toAcross));
  }

  /**
   * A box standing on such an area, or hung over it.
   *
   * @param bottom its underside above the floor, and {@code top} its top
   */
  Block box(
      double fromOut,
      double toOut,
      double fromAcross,
      double toAcross,
      double bottom,
      double top,
      Material material) {
    return new Block(area(fromOut, toOut, fromAcross, toAcross), bottom, top, material);
  }
}
