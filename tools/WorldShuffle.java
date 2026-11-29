import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Random;

/**
 * Writes a variant of a world file for robustness runs: the five jars are placed at random in
 * the jar bay, and the robot's start pose is nudged. With {@code --boxes}, every cardboard box is
 * nudged and turned a little too. Seed 0 leaves the world unchanged, so it reproduces the
 * standard run.
 *
 * <p>Usage: {@code java WorldShuffle world.wbt seed [--boxes]} rewrites the file in place. Only
 * the robot's translation and rotation, the jars' translations and (with {@code --boxes}) the
 * cardboard boxes' translations and rotations change; everything else is copied line for line.
 * The boxes are drawn from their own random sequence, so a seed puts the jars and the robot in
 * the same places with or without {@code --boxes}.
 */
public class WorldShuffle {

  /** Where jars may go: the jar bay, within the distances the original jars span. */
  static final double JAR_MIN_X = 820;
  static final double JAR_MAX_X = 950;
  static final double JAR_MIN_Y = -115;
  static final double JAR_MAX_Y = 15;
  /** Centre-to-centre spacing between jars (each is 9 cm across). */
  static final double JAR_SPACING_CM = 25;
  /** Gap between a jar's centre and any wall or box. */
  static final double JAR_CLEARANCE_CM = 12;
  /** Height the jars are dropped from (the original world drops them from 12-21 cm). */
  static final double JAR_DROP_Y = 0.15;

  /** Start pose nudge: up to this far from the original position, and this much heading. */
  static final double START_SHIFT_CM = 8;
  static final double START_TURN_DEG = 6;
  /** The robot's footprint radius for the start-position check (the Pioneer is 45 x 38 cm). */
  static final double ROBOT_CLEARANCE_CM = 26;

  /** Cardboard box nudge (with --boxes): up to this far, and this much turn either way. */
  static final double BOX_SHIFT_CM = 15;
  static final double BOX_TURN_DEG = 15;
  /** A nudged box keeps at least this gap to walls, wooden boxes and other cardboard boxes. */
  static final double BOX_GAP_CM = 1;
  /** Tries per box before it is left where it was. */
  static final int BOX_TRIES = 50;

  /** The variant for {@code seed}. */
  static final class Variant {
    final List<Vec2> jars;
    final Vec2 start;
    /** Rotation about the vertical axis from the original pose, degrees (left is positive). */
    final double startTurnDeg;
    /** Each cardboard box, in file order: where it goes and its rotation; empty if not moved. */
    final List<Box> boxes;

    Variant(List<Vec2> jars, Vec2 start, double startTurnDeg, List<Box> boxes) {
      this.jars = jars;
      this.start = start;
      this.startTurnDeg = startTurnDeg;
      this.boxes = boxes;
    }
  }

  /** A cardboard box's centre (cm) and its rotation about the vertical axis (radians). */
  static final class Box {
    final Vec2 center;
    final double yaw;
    final Vec2[] corners;

    Box(Vec2 center, double yaw, Vec2[] corners) {
      this.center = center;
      this.yaw = yaw;
      this.corners = corners;
    }
  }

  public static void main(String[] args) throws IOException {
    Path world = Path.of(args[0]);
    long seed = Long.parseLong(args[1]);
    boolean boxes = args.length > 2 && args[2].equals("--boxes");
    if (seed == 0) {
      return;
    }
    WorldFile parsed = WorldFile.read(world);
    Variant v = variant(parsed, seed, boxes);
    List<String> lines = Files.readAllLines(world, StandardCharsets.UTF_8);
    Files.write(world, apply(lines, v), StandardCharsets.UTF_8);
    StringBuilder msg = new StringBuilder(String.format(Locale.ROOT,
        "seed %d: start %s turned %+.1f deg; jars", seed, v.start, v.startTurnDeg));
    for (Vec2 jar : v.jars) {
      msg.append(' ').append(jar);
    }
    if (!v.boxes.isEmpty()) {
      msg.append("; ").append(v.boxes.size()).append(" cardboard boxes nudged");
    }
    System.out.println(msg);
  }

  static Variant variant(WorldFile world, long seed) {
    return variant(world, seed, false);
  }

  static Variant variant(WorldFile world, long seed, boolean moveBoxes) {
    Random random = new Random(seed);
    List<Vec2[]> solids = new ArrayList<>();
    for (WorldFile.Obstacle o : world.obstacles) {
      if (o.kind != WorldFile.Kind.HONEY_JAR) {
        solids.add(o.corners);
      }
    }
    // Never start closer to a box than the original start is.
    double needed = Math.min(ROBOT_CLEARANCE_CM, clearance(world.robotStart, solids));
    Vec2 start;
    do {
      double angle = random.nextDouble() * 2 * Math.PI;
      double r = START_SHIFT_CM * Math.sqrt(random.nextDouble());
      start = Vec2.of(world.robotStart.x + r * Math.cos(angle),
          world.robotStart.y + r * Math.sin(angle));
    } while (clearance(start, solids) < needed);
    double turn = (random.nextDouble() * 2 - 1) * START_TURN_DEG;

    int count = world.ofKind(WorldFile.Kind.HONEY_JAR).size();
    List<Vec2> jars = new ArrayList<>();
    while (jars.size() < count) {
      Vec2 p = Vec2.of(JAR_MIN_X + random.nextDouble() * (JAR_MAX_X - JAR_MIN_X),
          JAR_MIN_Y + random.nextDouble() * (JAR_MAX_Y - JAR_MIN_Y));
      if (clearance(p, solids) < JAR_CLEARANCE_CM) {
        continue;
      }
      boolean spaced = true;
      for (Vec2 other : jars) {
        spaced &= p.distanceTo(other) >= JAR_SPACING_CM;
      }
      if (spaced) {
        jars.add(p);
      }
    }
    List<Box> boxes = moveBoxes ? boxes(world, seed, start, jars) : new ArrayList<>();
    return new Variant(jars, start, turn, boxes);
  }

  /**
   * Every cardboard box nudged by up to {@link #BOX_SHIFT_CM} and turned by up to {@link
   * #BOX_TURN_DEG}, without touching a wall, a wooden box, another cardboard box, a jar or the
   * robot's start. A box with no such nudge in {@link #BOX_TRIES} tries stays where it was.
   */
  static List<Box> boxes(WorldFile world, long seed, Vec2 start, List<Vec2> jars) {
    Random random = new Random(seed * 1_000_003L + 17); // independent of the jars' sequence
    List<Vec2[]> fixed = new ArrayList<>();
    List<WorldFile.Obstacle> cardboard = new ArrayList<>();
    for (WorldFile.Obstacle o : world.obstacles) {
      if (o.kind == WorldFile.Kind.CARDBOARD_BOX) {
        cardboard.add(o);
      } else if (o.kind != WorldFile.Kind.HONEY_JAR) {
        fixed.add(o.corners);
      }
    }
    List<Box> boxes = new ArrayList<>();
    for (WorldFile.Obstacle o : cardboard) {
      boxes.add(new Box(o.center, yawOf(o.corners), o.corners));
    }
    for (int i = 0; i < boxes.size(); i++) {
      Box original = boxes.get(i);
      double width = original.corners[0].distanceTo(original.corners[1]);
      double depth = original.corners[1].distanceTo(original.corners[2]);
      for (int attempt = 0; attempt < BOX_TRIES; attempt++) {
        double angle = random.nextDouble() * 2 * Math.PI;
        double r = BOX_SHIFT_CM * Math.sqrt(random.nextDouble());
        Vec2 c = Vec2.of(original.center.x + r * Math.cos(angle),
            original.center.y + r * Math.sin(angle));
        double yaw = original.yaw + Math.toRadians((random.nextDouble() * 2 - 1) * BOX_TURN_DEG);
        Vec2[] corners = rectangle(c, yaw, width, depth);
        if (fits(corners, i, boxes, fixed, start, jars)) {
          boxes.set(i, new Box(c, yaw, corners));
          break;
        }
      }
    }
    return boxes;
  }

  private static boolean fits(Vec2[] corners, int index, List<Box> boxes, List<Vec2[]> fixed,
      Vec2 start, List<Vec2> jars) {
    for (Vec2[] other : fixed) {
      if (gap(corners, other) < BOX_GAP_CM) {
        return false;
      }
    }
    for (int j = 0; j < boxes.size(); j++) {
      if (j != index && gap(corners, boxes.get(j).corners) < BOX_GAP_CM) {
        return false;
      }
    }
    if (RoutePlanner.distanceToPolygon(start, corners) < ROBOT_CLEARANCE_CM) {
      return false;
    }
    for (Vec2 jar : jars) {
      if (RoutePlanner.distanceToPolygon(jar, corners) < JAR_CLEARANCE_CM) {
        return false;
      }
    }
    return true;
  }

  /** Distance between two convex footprints: 0 when they overlap (a corner of one is inside). */
  static double gap(Vec2[] a, Vec2[] b) {
    double d = Double.POSITIVE_INFINITY;
    for (Vec2 p : a) {
      d = Math.min(d, RoutePlanner.distanceToPolygon(p, b));
    }
    for (Vec2 p : b) {
      d = Math.min(d, RoutePlanner.distanceToPolygon(p, a));
    }
    return d;
  }

  /** The footprint's rotation in the controllers' frame (radians), from its first edge. */
  private static double yawOf(Vec2[] corners) {
    return Math.atan2(corners[1].y - corners[0].y, corners[1].x - corners[0].x);
  }

  /** A width x depth rectangle centred on {@code c}, its first edge along {@code yaw}. */
  static Vec2[] rectangle(Vec2 c, double yaw, double width, double depth) {
    double ux = Math.cos(yaw);
    double uy = Math.sin(yaw);
    double vx = -uy;
    double vy = ux;
    double hw = width / 2;
    double hd = depth / 2;
    return new Vec2[] {
        Vec2.of(c.x - hw * ux - hd * vx, c.y - hw * uy - hd * vy),
        Vec2.of(c.x + hw * ux - hd * vx, c.y + hw * uy - hd * vy),
        Vec2.of(c.x + hw * ux + hd * vx, c.y + hw * uy + hd * vy),
        Vec2.of(c.x - hw * ux + hd * vx, c.y - hw * uy + hd * vy)};
  }

  private static double clearance(Vec2 p, List<Vec2[]> solids) {
    double nearest = Double.POSITIVE_INFINITY;
    for (Vec2[] polygon : solids) {
      nearest = Math.min(nearest, RoutePlanner.distanceToPolygon(p, polygon));
    }
    return nearest;
  }

  /** The world's lines with the robot's pose and the jars' positions replaced. */
  static List<String> apply(List<String> lines, Variant v) {
    List<String> out = new ArrayList<>();
    String node = "";
    int depth = 0;
    int jar = 0;
    int box = -1;
    for (String line : lines) {
      String trimmed = line.trim();
      if (depth == 0 && trimmed.endsWith("{")) {
        String[] words = trimmed.split(" ");
        node = words[0].equals("DEF") ? words[2] : words[0];
        if (node.equals("CardboardBox")) {
          box++;
        }
      }
      String indent = line.substring(0, line.length() - line.stripLeading().length());
      if (depth == 1 && node.equals("Pioneer3dx") && trimmed.startsWith("translation ")) {
        double y = Double.parseDouble(trimmed.split(" ")[2]);
        line = indent + String.format(Locale.ROOT, "translation %.5f %s %.5f",
            v.start.x / 100, fmt(y), -v.start.y / 100);
      } else if (depth == 1 && node.equals("Pioneer3dx") && trimmed.startsWith("rotation ")) {
        line = indent + String.format(Locale.ROOT, "rotation 0 1 0 %.6f",
            Math.toRadians(v.startTurnDeg));
      } else if (depth == 1 && node.equals("HoneyJar") && trimmed.startsWith("translation ")) {
        Vec2 p = v.jars.get(jar++);
        line = indent + String.format(Locale.ROOT, "translation %.5f %s %.5f",
            p.x / 100, fmt(JAR_DROP_Y), -p.y / 100);
      } else if (depth == 1 && node.equals("CardboardBox") && !v.boxes.isEmpty()
          && trimmed.startsWith("translation ")) {
        Box b = v.boxes.get(box);
        double y = Double.parseDouble(trimmed.split(" ")[2]);
        line = indent + String.format(Locale.ROOT, "translation %.5f %s %.5f",
            b.center.x / 100, fmt(y), -b.center.y / 100);
      } else if (depth == 1 && node.equals("CardboardBox") && !v.boxes.isEmpty()
          && trimmed.startsWith("rotation ")) {
        // The controllers' frame has y = -Z, so a turn of a in it is a turn of a about +Y.
        line = indent + String.format(Locale.ROOT, "rotation 0 1 0 %.6f", v.boxes.get(box).yaw);
      }
      out.add(line);
      depth += count(line, '{') - count(line, '}');
    }
    return out;
  }

  private static String fmt(double d) {
    return String.format(Locale.ROOT, "%.6f", d);
  }

  private static int count(String s, char c) {
    int n = 0;
    for (int i = 0; i < s.length(); i++) {
      if (s.charAt(i) == c) {
        n++;
      }
    }
    return n;
  }
}
