import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/** End-to-end runs of the v2 mission logic on the kinematic model (control flow, not physics). */
class MissionTest {

  private static WorldFile world;

  @BeforeAll
  static void setUp() throws Exception {
    Log.useSink(line -> { });
    world = WorldFile.read(Path.of("worlds/ProjectWorld2025.wbt"));
  }

  /** Walls and immovable boxes are solid, so a route through them stalls the robot. */
  private static KinematicRobot robotWithJars() {
    return KinematicRobot.atMissionStart(world);
  }

  @Test
  void deliversAllFiveJarsToTheirPads() {
    KinematicRobot robot = robotWithJars();
    Mission mission = new Mission(robot);
    assertEquals(5, mission.run());
    assertEquals(5, robot.deliveredJars.size());
    for (Vec2 jar : robot.deliveredJars) {
      assertTrue(jar.x < -940 && jar.y > 590 && jar.y < 740, "jar left at " + jar);
    }
    MissionStats stats = mission.stats();
    assertEquals(0, stats.navigationProblems());
    assertEquals(0, stats.failedSearches());
  }

  @Test
  void stillDeliversAllJarsWithMotorLagAndWheelSlip() {
    KinematicRobot robot = robotWithJars().withImperfections(2, 0.7);
    assertEquals(5, new Mission(robot).run());
  }

  @Test
  void carriesEveryJarWithoutThrowingItWhenFastTurnsWould() {
    // In Webots a held jar flies out when the robot turns in place at 5 rad/s (v1's speed) but
    // stays put at 2.5 rad/s. The model's threshold sits between the two measurements.
    KinematicRobot robot = robotWithJars();
    robot.throwsJarAboveTurnSpeed = Config.MAX_SPEED / 2;
    assertEquals(5, new Mission(robot).run());
    assertEquals(5, robot.deliveredJars.size());
    assertEquals(List.of(), robot.thrownJars);
  }

  @Test
  void plannedRoutesDeliverAllJarsSoonerThanV1sHandTunedOnes() {
    KinematicRobot handTuned = robotWithJars();
    assertEquals(5, new Mission(handTuned, Routes.HAND_TUNED).run());
    KinematicRobot planned = robotWithJars();
    assertEquals(5, new Mission(planned, Routes.PLANNED).run());
    assertTrue(planned.elapsedMs() < handTuned.elapsedMs(),
        planned.elapsedMs() + " ms vs " + handTuned.elapsedMs() + " ms");
  }

  @Test
  void identicalRunsGiveIdenticalReports() {
    List<String> logs = new ArrayList<>();
    for (int run = 0; run < 2; run++) {
      StringBuilder log = new StringBuilder();
      Log.useSink(line -> log.append(line).append('\n'));
      new Mission(robotWithJars()).run();
      logs.add(log.toString());
    }
    Log.useSink(line -> { });
    assertEquals(logs.get(0), logs.get(1));
    // The run ends by logging the result and the report.
    String log = logs.get(0);
    assertTrue(log.contains("ALL JARS COLLECTED!"), log);
    assertTrue(log.indexOf("MISSION REPORT") > log.indexOf("ALL JARS COLLECTED!"));
    assertTrue(log.contains("5/5 jars delivered"));
  }

  @Test
  void stopsAfterRepeatedFailedSearchesInsteadOfLoopingForever() {
    KinematicRobot robot = new KinematicRobot(world.robotStart, 90).withStepLimit(1_000_000);
    Mission mission = new Mission(robot);
    assertEquals(0, mission.run());
    assertEquals(Config.MAX_CONSECUTIVE_FAILED_SEARCHES, mission.stats().failedSearches());
    assertTrue(mission.stats().report().contains("0/5 jars delivered"));
    assertTrue(mission.stats().jars().stream().noneMatch(jar -> jar.delivered));
  }

  @Test
  void unwindsCleanlyWhenWebotsEndsTheSimulation() {
    KinematicRobot robot = robotWithJars().withStepLimit(3_000);
    assertThrows(RobotPlatform.SimulationEnded.class, () -> new Mission(robot).run());
    assertEquals(3_000, robot.stepsTaken());
  }

  /**
   * Regression test for v2's most important fix: after a failed search the robot must go back to
   * the search point the short way. Taking the drop-off route instead (v1's behaviour) drives
   * straight through immovable boxes, which stalls this model.
   */
  @Test
  void failedSearchesRetryFromTheSearchPointWithoutHittingAnything() {
    KinematicRobot robot = new KinematicRobot(world.robotStart, 90)
        .withStaticObstacles(world, KinematicRobot.ROBOT_RADIUS_CM);
    robot.jars.add(world.ofKind(WorldFile.Kind.HONEY_JAR).get(1).center); // only one jar
    Mission mission = new Mission(robot);
    assertEquals(1, mission.run());
    assertEquals(Config.MAX_CONSECUTIVE_FAILED_SEARCHES, mission.stats().failedSearches());
    assertEquals(0, mission.stats().driveStalls() + mission.stats().driveTimeouts());
  }

  @Test
  void startUpOpensTheGripperAndWaitsLikeV1BeforeMoving() {
    KinematicRobot robot = robotWithJars().withStepLimit(100);
    robot.fingers = Config.FINGERS_CLOSED; // start-up must open and lower the gripper
    robot.lift = Config.LIFT_UP;
    assertThrows(RobotPlatform.SimulationEnded.class, () -> new Mission(robot).run());
    // v1: delay(1000) = 32 steps of 32 ms, then a 10-step sensor test.
    assertEquals(32 + Config.SENSOR_SELF_TEST_STEPS, robot.firstMoveStep);
    assertEquals(Config.FINGERS_OPEN, robot.fingers);
    assertEquals(Config.LIFT_DOWN, robot.lift);
  }

  @Test
  void reportCoversEveryPhaseAndJar() {
    Mission mission = new Mission(robotWithJars());
    mission.run();
    MissionStats stats = mission.stats();
    assertEquals(List.of(Mission.PHASE_STARTUP, Mission.PHASE_CLEARING, Mission.PHASE_TO_SEARCH,
        Mission.PHASE_SEARCH, Mission.PHASE_TO_DROPOFF, Mission.PHASE_PLACE),
        new ArrayList<>(stats.phases().keySet()));
    for (long ms : stats.phases().values()) {
      assertTrue(ms > 0);
    }
    assertEquals(5, stats.jars().size());
    for (int i = 0; i < 5; i++) {
      assertEquals(i + 1, stats.jars().get(i).number);
    }
    for (MissionStats.JarRecord jar : stats.jars()) {
      assertTrue(jar.delivered && jar.approaches >= 1 && jar.endMs > jar.startMs);
    }
    assertTrue(stats.report().contains("5/5 jars delivered"));
  }

  @Test
  void laterJarsAreFoundFromTheFirstScanWithoutScanningAgain() {
    Mission mission = new Mission(robotWithJars());
    assertEquals(5, mission.run());
    List<MissionStats.JarRecord> jars = mission.stats().jars();
    assertEquals(1, jars.get(0).scans);
    int scans = 0;
    for (MissionStats.JarRecord jar : jars) {
      scans += jar.scans;
      assertEquals(1, jar.approaches, "jar " + jar.number);
    }
    // Seen from the search point, (845, -102) is right behind (850, 10), so the first scan
    // maps them as one jar and the last one takes a second scan. v1 scanned for every jar.
    assertEquals(2, scans);
  }

  @Test
  void phaseTimesAddUpToTheWholeMission() {
    KinematicRobot robot = robotWithJars();
    Mission mission = new Mission(robot);
    mission.run();
    long total = 0;
    for (long ms : mission.stats().phases().values()) {
      total += ms;
    }
    assertEquals(robot.elapsedMs(), total);
  }

  @Test
  void grabCheckRecoversFromJarsThatSlipOut() {
    KinematicRobot robot = robotWithJars();
    robot.grabsThatMiss = 2;
    Mission mission = new Mission(robot, new Mission.Options().verifyGrabs(true));
    assertEquals(5, mission.run());
    assertEquals(5, robot.deliveredJars.size());
    assertEquals(2, mission.stats().missedGrabs());
  }

  @Test
  void evenWithoutTheGrabCheckASlippedJarIsNoticedAndFetchedAgain() {
    // With the grab check off, the grip watch notices on the first step of the carry that the
    // fingers hold nothing (v1, and v2 before the watch, counted that jar as delivered).
    KinematicRobot robot = robotWithJars();
    robot.grabsThatMiss = 1;
    Mission mission = new Mission(robot, new Mission.Options().verifyGrabs(false));
    assertEquals(5, mission.run());
    assertEquals(5, robot.deliveredJars.size()); // all actually on the pads
    assertEquals(List.of(), robot.jars);
    assertEquals(1, mission.stats().droppedJars());
  }

  @Test
  void aJarThrownOutOnTheWayIsNotCountedAndTheMissionCarriesOn() {
    // The first carry turn throws the jar (it lands on its side: the model won't let it be
    // grabbed again). v2 notices, goes back to the search point and delivers the other four.
    KinematicRobot robot = robotWithJars().withStepLimit(2_000_000);
    robot.throwsJarAboveTurnSpeed = 0.5;
    robot.jarsToThrow = 1;
    Mission mission = new Mission(robot);
    assertEquals(4, mission.run());
    assertEquals(4, robot.deliveredJars.size());
    assertEquals(1, robot.thrownJars.size());
    assertEquals(1, mission.stats().droppedJars());
  }

  @Test
  void deliversAllJarsOnTheExtremeRobotVariants() {
    for (int lag : new int[] {0, 3}) {
      for (double turnRate : new double[] {0.6, 1.0}) {
        KinematicRobot robot = robotWithJars().withImperfections(lag, turnRate);
        assertEquals(5, new Mission(robot).run(), lag + " / " + turnRate);
        assertEquals(5, robot.deliveredJars.size());
      }
    }
  }

  @Test
  void sonarWatchChangesNothingOnAClearCourse() {
    KinematicRobot off = robotWithJars();
    new Mission(off, new Mission.Options().sonarWatch(false)).run();
    KinematicRobot on = robotWithJars();
    Mission watched = new Mission(on, new Mission.Options().sonarWatch(true));
    assertEquals(5, watched.run());
    assertEquals(off.stepsTaken(), on.stepsTaken());
    assertEquals(0, watched.stats().obstacleStops());
  }

  @Test
  void theLogSaysWhichOptionsAndRoutesAreOn() {
    StringBuilder plain = new StringBuilder();
    Log.useSink(line -> plain.append(line).append('\n'));
    assertThrows(RobotPlatform.SimulationEnded.class,
        () -> new Mission(robotWithJars().withStepLimit(200), new Mission.Options()
            .routes(Routes.HAND_TUNED).verifyGrabs(false).sonarWatch(false)).run());
    StringBuilder all = new StringBuilder();
    Log.useSink(line -> all.append(line).append('\n'));
    assertThrows(RobotPlatform.SimulationEnded.class,
        () -> new Mission(robotWithJars().withStepLimit(200), new Mission.Options()
            .routes(Routes.PLANNED).verifyGrabs(true).sonarWatch(true)).run());
    Log.useSink(line -> { });
    for (String option : List.of("carry and return routes", "Grab check on", "Sonar watch on")) {
      assertTrue(all.indexOf(option) >= 0, option + " missing from:\n" + all);
      assertTrue(plain.indexOf(option) < 0, option + " logged when off:\n" + plain);
    }
  }

  @Test
  void aJarThatSlipsOutOnTheWayIsPickedUpAgainAndDelivered() {
    // About 10 s into the first carry the jar slips out and is left standing on the floor.
    KinematicRobot robot = robotWithJars();
    robot.slipsAfterCarrySteps = 300;
    robot.jarsToSlip = 1;
    Mission mission = new Mission(robot);
    assertEquals(5, mission.run());
    assertEquals(1, robot.slippedJars.size());
    assertEquals(5, robot.deliveredJars.size());
    for (Vec2 jar : robot.deliveredJars) {
      assertTrue(jar.x < -940 && jar.y > 590 && jar.y < 740, "jar left at " + jar);
    }
    assertEquals(1, mission.stats().droppedJars());
    assertEquals(1, mission.stats().pickedUpJars());
    assertTrue(mission.stats().report().contains("dropped jars=1 (picked up again: 1)"));
  }

  @Test
  void aJarLostOnTheWayIsLookedForWhereItFellOnceTheBayIsEmpty() {
    // It slips out 29 s into the first carry, far from the jar bay, and is out of sight for
    // about 100 s (rolling away), so the immediate look round finds nothing.
    KinematicRobot robot = robotWithJars().withStepLimit(2_000_000);
    robot.slipsAfterCarrySteps = 900;
    robot.jarsToSlip = 1;
    robot.slippedJarAppearsAfterSteps = 3000;
    StringBuilder log = new StringBuilder();
    Log.useSink(line -> log.append(line).append('\n'));
    Mission mission = new Mission(robot);
    int delivered = mission.run();
    Log.useSink(line -> { });
    assertEquals(5, delivered, log.toString());
    assertEquals(5, robot.deliveredJars.size());
    assertEquals(1, mission.stats().droppedJars());
    assertEquals(0, mission.stats().pickedUpJars());
    assertTrue(log.indexOf("looking for the jar lost at") >= 0);
  }

  @Test
  void aLostJarThatNeverTurnsUpLeavesTheRobotBackAtTheSearchPoint() {
    KinematicRobot robot = robotWithJars().withStepLimit(2_000_000);
    robot.slipsAfterCarrySteps = 900;
    robot.jarsToSlip = 1;
    robot.slippedJarAppearsAfterSteps = Integer.MAX_VALUE; // rolled out of reach for good
    StringBuilder log = new StringBuilder();
    Log.useSink(line -> log.append(line).append('\n'));
    Mission mission = new Mission(robot);
    int delivered = mission.run();
    Log.useSink(line -> { });
    assertEquals(4, delivered);
    assertTrue(log.indexOf("It isn't there either") >= 0, log.toString());
    // It went back and searched the jar bay again rather than staying where the jar was lost.
    assertEquals(Config.MAX_CONSECUTIVE_FAILED_SEARCHES, mission.stats().failedSearches());
    assertTrue(robot.positionCm().distanceTo(Routes.SEARCH_POINT) < 150, "ended at "
        + robot.positionCm());
    // ...on a planned route: straight back would have run into the wooden boxes.
    assertEquals(0, mission.stats().driveStalls());
  }

  @Test
  void aJarIsPickedUpAgainOnlyOncePerCarry() {
    // It slips out twice on the same carry: picked up after the first, left after the second.
    KinematicRobot robot = robotWithJars().withStepLimit(2_000_000);
    robot.slipsAfterCarrySteps = 300;
    robot.jarsToSlip = 2;
    Mission mission = new Mission(robot);
    assertEquals(5, mission.run());
    assertEquals(2, mission.stats().droppedJars());
    assertEquals(1, mission.stats().pickedUpJars());
  }
}
