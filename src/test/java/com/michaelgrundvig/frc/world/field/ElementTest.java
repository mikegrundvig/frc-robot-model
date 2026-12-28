package com.michaelgrundvig.frc.world.field;

import static com.michaelgrundvig.frc.world.field.TestFields.polygon;
import static com.michaelgrundvig.frc.world.field.TestFields.refused;
import static com.michaelgrundvig.frc.world.field.TestFields.xy;
import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.assertThatThrownBy;
import static org.assertj.core.api.Assertions.within;

import com.michaelgrundvig.frc.world.physical.Material;
import com.michaelgrundvig.frc.world.physical.Polygon2d;
import java.util.List;
import java.util.stream.Stream;
import org.assertj.core.api.ThrowableAssert.ThrowingCallable;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.Arguments;
import org.junit.jupiter.params.provider.MethodSource;
import org.wpilib.math.geometry.Translation3d;

/**
 * Elements on the small made-up field ({@link TestFields}): a "hub" between tags 2 and 3 with a bar
 * reaching out from it overhead, and what a field refuses.
 */
class ElementTest {
  private static final Material STEEL = Material.of("steel");

  /** The hub's body: 1 m square between its tags' faces at x = 4 and x = 5, 2 m tall. */
  private static final Block BODY = Block.standing(square(3, -0.5, 4, 0.5), 2, STEEL);

  /** A bar out of the hub's left side, from 1.5 m up: something to drive under. */
  private static final Block BAR = new Block(square(3.4, -2, 3.6, -0.5), 1.5, 2, STEEL);

  private static final Element HUB = new Element("Hub", List.of(BODY, BAR), List.of(2, 3));

  private static Polygon2d square(double x0, double y0, double x1, double y1) {
    return Polygon2d.rectangle(xy(x0, y0), xy(x1, y1));
  }

  private static FieldModel.Builder field() {
    return FieldModel.builder(TestFields.tagLayout(), Symmetry.ROTATED);
  }

  private static Element block(String name, Polygon2d outline, int... tags) {
    return Element.standing(name, outline, 2, STEEL, tags);
  }

  @Test
  void anElementAnswersWhatItCoversHowTallItIsAndWhatIsInTheWay() {
    assertThat(HUB.footprint().area())
        .as("the outline around the body and the bar")
        .isGreaterThan(1.3);
    assertThat(HUB.footprint().contains(xy(3.5, -1.9))).isTrue();
    assertThat(HUB.heightMeters()).isEqualTo(2);
    // Bumpers from 0.05 to 0.2 m up run into the body, and pass under the bar.
    assertThat(HUB.inTheWayOf(0.05, 0.2)).containsExactly(BODY.outline());
    assertThat(HUB.inTheWayOf(1.4, 1.6)).containsExactly(BODY.outline(), BAR.outline());
    assertThat(HUB.inTheWayOf(2, 3)).isEmpty();

    assertThat(HUB.contains(new Translation3d(3.5, -1, 1.7))).as("in the bar").isTrue();
    assertThat(HUB.distance(new Translation3d(3.5, -1, 1.2)))
        .as("under the bar")
        .isCloseTo(0.3, within(1e-9));
    assertThat(HUB.distance(new Translation3d(2.7, 0, 2.4)))
        .as("off its top edge")
        .isCloseTo(0.5, within(1e-9));
  }

  @Test
  void theFieldHasEachElementOnBothHalvesWithItsTagsAndWhatIsSharedOnce() {
    Element pillar = block("Pillar", square(-0.5, -1, 0.5, 1));
    FieldModel model = field().elements(List.of(HUB)).shared(List.of(pillar)).build();

    assertThat(model.elements())
        .extracting(Element::name)
        .containsExactly("Hub (blue)", "Hub (red)", "Pillar");
    Element red = model.elements().get(1);
    assertThat(red.tags()).as("the partners of 2 and 3").containsExactly(12, 13);
    assertThat(red.contains(new Translation3d(-3.5, 1, 1.7)))
        .as("the bar, turned half a turn")
        .isTrue();
    assertThat(red.inTheWayOf(0.05, 0.2))
        .singleElement()
        .satisfies(body -> assertThat(body.centroid().getDistance(xy(-3.5, 0))).isLessThan(1e-9));
    assertThat(model.outline().corners())
        .containsExactly(xy(-8, -4), xy(8, -4), xy(8, 4), xy(-8, 4));
    assertThat(TestFields.FIELD.elements()).as("a field with none written").isEmpty();
    FieldModel bare = model.withoutElements();
    assertThat(bare.elements()).as("the same field, with nothing standing on it").isEmpty();
    assertThat(bare.tags()).isEqualTo(model.tags());
    assertThat(bare.outline()).isEqualTo(model.outline());
  }

  /** Whether one point can be seen from another. */
  enum Sight {
    HIDDEN,
    CLEAR
  }

  /** A row: two points, and whether the hub stands between them. */
  private static Arguments sight(String label, Translation3d from, Translation3d to, Sight sight) {
    return Arguments.argumentSet(label, from, to, sight);
  }

  private static Translation3d point(double x, double y, double z) {
    return new Translation3d(x, y, z);
  }

  static Stream<Arguments> sightLines() {
    return Stream.of(
        sight("straight through the body", point(6, 0, 1), point(1, 0, 1), Sight.HIDDEN),
        sight("the same line the other way", point(1, 0, 1), point(6, 0, 1), Sight.HIDDEN),
        sight("past the body, beside it", point(6, 1, 1), point(1, 1, 1), Sight.CLEAR),
        sight("over the body", point(6, 0, 2.5), point(1, 0, 2.5), Sight.CLEAR),
        sight("down across the body's top edge", point(6, 0, 3), point(3.5, 0, 1), Sight.HIDDEN),
        sight("under the bar", point(6, -1, 1), point(1, -1, 1), Sight.CLEAR),
        sight("through the bar", point(6, -1, 1.7), point(1, -1, 1.7), Sight.HIDDEN),
        sight(
            "rising under the bar and clearing it",
            point(3.5, -1, 0.2),
            point(2.5, -1, 1.6),
            Sight.CLEAR),
        sight("stopping short of the body", point(6, 0, 1), point(4.1, 0, 1), Sight.CLEAR),
        sight("along the body's face, touching it", point(4, 2, 1), point(4, -2, 1), Sight.CLEAR),
        sight("grazing its corner", point(5, 0.5, 1), point(3, -1.5, 1), Sight.CLEAR),
        sight("straight down onto it", point(3.5, 0, 5), point(3.5, 0, 1), Sight.HIDDEN),
        sight("straight down beside it", point(4.5, 0, 5), point(4.5, 0, 1), Sight.CLEAR));
  }

  @ParameterizedTest
  @MethodSource("sightLines")
  void anElementHidesWhatIsBehindItAndNothingElse(
      Translation3d from, Translation3d to, Sight sight) {
    FieldModel model = field().elements(List.of(HUB)).build();

    assertThat(model.hides(from.getX(), from.getY(), from.getZ(), to.getX(), to.getY(), to.getZ()))
        .isEqualTo(sight == Sight.HIDDEN);
  }

  /**
   * Tag 2 hangs on the hub's face toward blue's wall, facing it. From in front it is seen, however
   * steeply, and along the face too; from behind the hub it is hidden, and so is tag 3 on the far
   * face from where tag 2 is seen.
   */
  @Test
  void aTagIsSeenFromInFrontOfItsOwnElementAndHiddenFromBehind() {
    FieldModel model = field().elements(List.of(HUB)).build();
    Translation3d tag2 = model.tag(2).orElseThrow().getTranslation();
    Translation3d tag3 = model.tag(3).orElseThrow().getTranslation();
    Translation3d towardBlue = point(1, 0, 0);
    Translation3d towardRed = point(-1, 0, 0);

    assertThat(model.hidesOnAFace(point(7, 0, 0.5), tag2, towardBlue)).as("square on").isFalse();
    assertThat(model.hidesOnAFace(point(4.1, 3.5, 0.5), tag2, towardBlue)).as("steeply").isFalse();
    assertThat(model.hidesOnAFace(point(4, 3, 1), tag2, towardBlue)).as("along the face").isFalse();
    assertThat(model.hidesOnAFace(point(0, 0, 0.5), tag2, towardBlue)).as("from behind").isTrue();
    assertThat(model.hidesOnAFace(point(7, 0, 0.5), tag3, towardRed)).as("the far face").isTrue();
  }

  static Stream<Arguments> refusals() {
    Polygon2d onTheHub = square(3, -0.5, 4, 0.5);
    return Stream.of(
        refused(
            "an element with no name",
            () -> new Element(" ", List.of(BODY), List.of()),
            "needs a name"),
        refused(
            "an element with no block",
            () -> new Element("Hub", List.of(), List.of()),
            "needs a block"),
        refused("a tag twice", () -> new Element("Hub", List.of(BODY), List.of(2, 2)), "each once"),
        refused(
            "a block upside down", () -> new Block(onTheHub, 2, 1, STEEL), "up to a greater one"),
        refused(
            "an outline with a corner pointing in",
            () -> Block.standing(polygon(0, 0, 2, 0, 2, 2, 1, 0.5, 0, 2), 1, STEEL),
            "several blocks"),
        refused(
            "two of a name",
            () -> field().elements(List.of(HUB, HUB)).build(),
            "two elements are named Hub (blue)"),
        refused(
            "a tag the layout lacks",
            () -> field().elements(List.of(block("Hub", onTheHub, 99))).build(),
            "Hub: the layout has no tag 99"),
        refused(
            "a tag hanging somewhere else",
            () -> field().elements(List.of(block("Post", square(6, 2, 7, 3), 2))).build(),
            "Post (blue): tag 2 is 2.83 m off it"),
        refused(
            "a tag on two elements",
            () ->
                field()
                    .elements(
                        List.of(
                            block("Near", square(4, -0.5, 4.5, 0.5), 2), block("Far", onTheHub, 2)))
                    .build(),
            "tag 2 is on two elements, Near (blue) and Far (blue)"),
        refused(
            "a block off the field",
            () -> field().elements(List.of(block("Lost", square(10, 2, 11, 3)))).build(),
            "Lost (blue): a block of it is wholly off the field"),
        refused(
            "something shared that is off center",
            () -> field().shared(List.of(block("Pillar", square(-1, -1, 0.5, 1)))).build(),
            "Pillar: it isn't its own image under the field's symmetry"),
        refused(
            "something shared carrying half a pair of tags",
            () -> field().shared(List.of(block("Wide", square(-4, -0.5, 4, 0.5), 2))).build(),
            "Wide: it carries tag 2 but not its partner, 12"));
  }

  @ParameterizedTest
  @MethodSource("refusals")
  void whatCannotStandIsRefusedByName(ThrowingCallable building, String message) {
    assertThatThrownBy(building)
        .isInstanceOf(IllegalArgumentException.class)
        .hasMessageContaining(message);
  }
}
