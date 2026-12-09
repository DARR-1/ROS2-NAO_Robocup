/**
 * Runs B-Human's Motion thread on synthetic LoLA data, without ROS. The fake
 * robot is a perfect servo: every joint with stiffness reaches its commanded
 * angle in the next frame. Checks:
 *  1. standing upright on both feet       -> upright
 *  2. lifted (no weight on the feet)      -> pickedUp
 *  3. tipping forward onto the front      -> falling, then fallen / front
 *  4. command stand                       -> MotionEngine stands, legs stiff, stand pose reached
 *  5. walk forward, turn, too fast        -> walk phase, odometry follows, speed clipped
 *  6. no command (heartbeat) for 4+ s     -> B-Human sits down and goes limp
 * In 1-3 the fake robot ignores the commands, so its joints match the IMU.
 *
 * The values imitate LoLA on a real NAO (accelerometer z ≈ -9.8 when upright),
 * so the default Runtime::Options signs apply.
 *
 * Usage: bhuman_motion_selftest <bhuman dir containing Config/> <motion_threads.cfg>
 */

#include "nao_bhuman_motion/runtime.hpp"

#include <chrono>
#include <cmath>
#include <algorithm>
#include <cstdio>
#include <exception>
#include <thread>

using nao_bhuman_motion::FallState;
using nao_bhuman_motion::JointCommand;
using nao_bhuman_motion::MotionCommand;
using nao_bhuman_motion::MotionStatus;
using nao_bhuman_motion::Odometry;
using nao_bhuman_motion::WalkLimits;
using nao_bhuman_motion::LolaSensors;
using nao_bhuman_motion::Runtime;

namespace
{
  constexpr float g = 9.81f;
  constexpr float pi = 3.14159265f;

  /** Roughly B-Human's stand pose, in LoLA joint order. */
  LolaSensors standing()
  {
    LolaSensors s;
    s.positions = {
      0.f, 0.f,                                   // head
      1.57f, 0.2f, -1.57f, -0.1f, -1.57f,         // left arm
      0.f, 0.f, -0.45f, 0.9f, -0.45f, 0.f,        // left leg
      0.f, -0.45f, 0.9f, -0.45f, 0.f,             // right leg
      1.57f, -0.2f, 1.57f, 0.1f, 1.57f,           // right arm
      0.f, 0.f};                                  // hands
    s.temperatures.fill(30.f);
    s.acc = {0.f, 0.f, -g};                       // LoLA sign convention
    s.fsr.fill(5.4f / 8.f);                       // ~5.4 kg spread over both feet
    s.batteryCharge = 0.9f;
    return s;
  }

  /** Torso pitched forward by `pitch` rad, in LoLA's sign convention. */
  void pitchForward(LolaSensors& s, float pitch, float pitchRate)
  {
    s.angle = {0.f, pitch};
    s.gyro = {0.f, pitchRate, 0.f};
    s.acc = {g * std::sin(pitch), 0.f, -g * std::cos(pitch)};
  }

  double totalStepMs = 0.0, maxStepMs = 0.0;
  int steps = 0;

  /** If set, sent before every frame (keeps the heartbeat alive). */
  const MotionCommand* heartbeat = nullptr;
  /** Whether the fake robot follows the joint commands. */
  bool servo = false;

  FallState run(Runtime& runtime, LolaSensors& s, int frames)
  {
    for(int i = 0; i < frames; ++i)
    {
      if(heartbeat)
        runtime.setCommand(*heartbeat);
      const auto start = std::chrono::steady_clock::now();
      runtime.step(s);
      const JointCommand command = runtime.jointCommand();
      for(std::size_t j = 0; servo && j < command.positions.size(); ++j)
        if(command.stiffnesses[j] > 0.f)
          s.positions[j] = command.positions[j];
      const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
      totalStepMs += ms;
      if(steps++ > 0) // the first frame creates all modules and loads their configuration
        maxStepMs = std::max(maxStepMs, ms);
      std::this_thread::sleep_for(std::chrono::milliseconds(12)); // B-Human uses wall-clock time
    }
    return runtime.fallState();
  }

  void printMotion(const char* what, Runtime& runtime)
  {
    const MotionStatus m = runtime.motionStatus();
    const JointCommand c = runtime.jointCommand();
    // LoLA indexes: 10 = lKneePitch, 2 = lShoulderPitch.
    std::printf("%-26s phase=%-14s stable=%d timedOut=%d lKnee=%5.1f° stiffness lKnee=%.2f lShoulder=%.2f\n", what,
                MotionStatus::name(m.phase), m.isMotionStable, m.behaviorTimedOut, c.positions[10] * 180.f / pi,
                c.stiffnesses[10], c.stiffnesses[2]);
  }

  void printOdometry(const char* what, Runtime& runtime)
  {
    const Odometry o = runtime.odometry();
    std::printf("%-26s phase=%-14s odometry x=%6.3f m y=%6.3f m theta=%6.1f° speed x=%5.3f m/s rot=%5.1f°/s\n", what,
                MotionStatus::name(runtime.motionStatus().phase), o.x, o.y, o.theta * 180.f / pi, o.speedX,
                o.speedRotation * 180.f / pi);
  }

  /**
   * Walks for `frames` frames. The fake robot imitates what B-Human's walk
   * needs from a real one: the weight moves to the straighter leg (the support
   * foot), so the FSRs show the support switches, and the gyro sways a little
   * (with a gyro at rest for 1 s, B-Human assumes the robot is stuck and
   * aborts its steps). The gyro's yaw rate is `yawRate`.
   */
  void walk(Runtime& runtime, LolaSensors& s, float yawRate, int frames)
  {
    static int t = 0;
    for(int i = 0; i < frames; ++i, ++t)
    {
      // LoLA indexes: 10 = lKneePitch, 15 = rKneePitch.
      const float leftShare = 0.5f + std::clamp((s.positions[15] - s.positions[10]) * 10.f, -0.5f, 0.5f);
      for(int j = 0; j < 4; ++j)
      {
        s.fsr[j] = 5.4f * leftShare / 4.f;
        s.fsr[4 + j] = 5.4f * (1.f - leftShare) / 4.f;
      }
      s.gyro[0] = 0.05f * std::sin(0.4f * t);
      s.gyro[1] = 0.05f * std::cos(0.4f * t);
      s.gyro[2] = yawRate + 0.01f * std::sin(0.7f * t);
      run(runtime, s, 1);
    }
    s.gyro = {0.f, 0.f, 0.f};
    s.fsr.fill(5.4f / 8.f);
  }

  float maxStiffness(const JointCommand& c)
  {
    float result = 0.f;
    for(float s : c.stiffnesses)
      result = std::max(result, s);
    return result;
  }

  void print(const char* phase, const FallState& f)
  {
    std::printf("%-26s state=%-10s direction=%-5s contact=%d roll=%6.1f° pitch=%6.1f° accZ=%5.1f\n", phase,
                FallState::name(f.state), FallState::name(f.direction), f.groundContact,
                f.torsoRoll * 180.f / pi, f.torsoPitch * 180.f / pi, f.accZ);
  }

  bool expect(bool ok, const char* what)
  {
    std::printf("  %s %s\n", ok ? "OK  " : "FAIL", what);
    return ok;
  }
}

int main(int argc, char** argv)
{
  if(argc != 3)
  {
    std::fprintf(stderr, "Usage: %s <bhuman dir> <motion_threads.cfg>\n", argv[0]);
    return 2;
  }

  try
  {
    Runtime::Options options;
    options.bhumanDir = argv[1];
    options.threadsFile = argv[2];
    Runtime runtime(options);

    bool ok = true;
    const MotionCommand playDead;
    MotionCommand stand;
    stand.motion = MotionCommand::stand;
    heartbeat = &playDead;
    LolaSensors s = standing();
    FallState f = run(runtime, s, 250);
    print("1. standing", f);
    ok &= expect(f.state == FallState::upright, "standing robot is upright");
    ok &= expect(f.groundContact, "standing robot has ground contact");
    ok &= expect(std::abs(f.torsoPitch) < 0.1f && std::abs(f.torsoRoll) < 0.1f, "torso is level");

    LolaSensors lifted = s;
    lifted.fsr.fill(0.f);
    f = run(runtime, lifted, 200);
    print("2. lifted", f);
    ok &= expect(f.state == FallState::pickedUp, "lifted robot is pickedUp");

    f = run(runtime, s, 200);
    print("   back on the ground", f);
    ok &= expect(f.state == FallState::upright, "upright again");

    // Tip over forward within ~0.6 s, feet leave the ground.
    bool sawFalling = false;
    const int tipFrames = 50;
    for(int i = 1; i <= tipFrames; ++i)
    {
      const float pitch = (pi / 2.f) * i / tipFrames;
      LolaSensors t = s;
      pitchForward(t, pitch, (pi / 2.f) / (tipFrames * 0.012f));
      if(i > tipFrames / 3)
        t.fsr.fill(0.f);
      f = run(runtime, t, 1);
      sawFalling |= f.state == FallState::falling;
    }
    print("3. after tipping", f);

    LolaSensors lying = standing();
    pitchForward(lying, pi / 2.f, 0.f);
    lying.fsr.fill(0.f);
    f = run(runtime, lying, 250);
    print("   lying for 3 s", f);
    ok &= expect(sawFalling, "falling was detected while tipping over");
    ok &= expect(f.state == FallState::fallen, "lying robot is fallen");
    ok &= expect(f.direction == FallState::front, "fell to the front");
    ok &= expect(f.torsoPitch > 1.2f, "filtered torso pitch is about +90°");

    s = standing();
    // 4. Back on its feet, then stand. Start with the legs bent further than B-Human's stand, so reaching the
    // stand pose shows that the commands are followed.
    s.positions[9] = s.positions[14] = -0.7f; // hip pitch
    s.positions[10] = s.positions[15] = 1.4f; // knee
    s.positions[11] = s.positions[16] = -0.7f; // ankle pitch

    servo = true;
    run(runtime, s, 250);
    print("4. back on its feet", runtime.fallState());
    ok &= expect(runtime.fallState().state == FallState::upright, "upright again");
    printMotion("   playDead", runtime);
    ok &= expect(maxStiffness(runtime.jointCommand()) == 0.f, "playDead: all joints limp");

    heartbeat = &stand;
    run(runtime, s, 400);
    printMotion("   stand for 5 s", runtime);
    const JointCommand standCommand = runtime.jointCommand();
    ok &= expect(runtime.motionStatus().phase == MotionStatus::stand, "MotionEngine executes stand");
    ok &= expect(standCommand.stiffnesses[10] > 0.f && standCommand.stiffnesses[15] > 0.f, "knees are stiff");
    ok &= expect(standCommand.positions[10] > 0.6f && standCommand.positions[10] < 1.3f,
                 "knee moved from 80° to B-Human's stand pose");
    ok &= expect(std::abs(s.positions[10] - standCommand.positions[10]) < 0.01f, "fake robot follows the commands");

    // 5. Walk.
    const WalkLimits limits = runtime.walkLimits();
    std::printf("   walk limits: forward %.3f m/s, backward %.3f m/s, sideways %.3f m/s, rotation %.1f°/s\n",
                limits.forward, limits.backward, limits.sideways, limits.rotation * 180.f / pi);
    ok &= expect(limits.forward > 0.1f && limits.rotation > 0.5f, "walk limits from walkingEngine.cfg");

    MotionCommand walkCommand;
    walkCommand.motion = MotionCommand::walk;
    walkCommand.speedX = 0.15f;
    heartbeat = &walkCommand;
    const Odometry start = runtime.odometry();
    bool sawWalk = false;
    for(int i = 0; i < 4; ++i) // 4 s
    {
      walk(runtime, s, 0.f, 83);
      sawWalk |= runtime.motionStatus().phase == MotionStatus::walk;
    }
    Odometry o = runtime.odometry();
    printOdometry("5. walk 0.15 m/s for 4 s", runtime);
    ok &= expect(sawWalk && runtime.motionStatus().phase == MotionStatus::walk, "MotionEngine walks");
    // How far depends on when the fake robot's FSRs show the landing of each step,
    // so only the direction is checked; accuracy needs a simulator with ground truth.
    ok &= expect(o.x - start.x > 0.05f, "odometry moved forward");
    ok &= expect(std::abs(o.y - start.y) < 0.05f, "no sideways drift");
    ok &= expect(std::abs(o.speedX - 0.15f) < 0.03f, "walk speed is the commanded one");

    walkCommand.speedX = 0.f;
    walkCommand.speedRotation = 0.5f;
    const float startTheta = runtime.odometry().theta;
    walk(runtime, s, 0.5f, 250); // 3 s
    o = runtime.odometry();
    printOdometry("   turn 0.5 rad/s for 3 s", runtime);
    ok &= expect(o.theta - startTheta > 1.0f && o.theta - startTheta < 2.0f, "odometry turned (expected ~1.5 rad, from the gyro)");

    walkCommand.speedX = 1.f; // 4x B-Human's maximum
    walkCommand.speedRotation = 0.f;
    walk(runtime, s, 0.f, 250);
    printOdometry("   ask for 1 m/s", runtime);
    // walkingEngine.cfg: maxSpeed x = 230 mm/s.
    ok &= expect(runtime.odometry().speedX > 0.15f && runtime.odometry().speedX <= 0.25f, "speed clipped to B-Human's maximum");

    heartbeat = &stand;
    run(runtime, s, 250);
    printOdometry("   stand again", runtime);
    ok &= expect(runtime.motionStatus().phase == MotionStatus::stand, "stands again");
    ok &= expect(runtime.odometry().speedX == 0.f, "speed 0 when standing");
    {
      const Odometry o = runtime.odometry();
      std::printf("   torso in odom frame: x=%.3f y=%.3f z=%.3f m (valid %d)\n", o.torsoPosition[0], o.torsoPosition[1],
                  o.torsoPosition[2], o.torsoValid);
      ok &= expect(o.torsoValid && o.torsoPosition[2] > 0.2f && o.torsoPosition[2] < 0.4f, "torso about 0.3 m above the ground");
      ok &= expect(std::abs(o.torsoPosition[0] - o.x) < 0.1f && std::abs(o.torsoPosition[1] - o.y) < 0.1f,
                   "torso above the odometry origin");
    }

    heartbeat = nullptr; // the behavior "hangs"
    run(runtime, s, 250);
    printMotion("6. no command for 3 s", runtime);
    ok &= expect(runtime.motionStatus().phase == MotionStatus::stand, "still standing within 4 s");
    bool sawSitDown = false;
    for(int i = 0; i < 500 && runtime.jointCommand().stiffnesses[10] > 0.f; ++i)
    {
      run(runtime, s, 1);
      sawSitDown |= runtime.motionStatus().phase == MotionStatus::keyframeMotion;
    }
    run(runtime, s, 250); // let the sitDown motion finish
    printMotion("   no command for longer", runtime);
    {
      const JointCommand c = runtime.jointCommand();
      std::printf("   joints still stiff (LoLA index:stiffness):");
      for(std::size_t j = 0; j < c.stiffnesses.size(); ++j)
        if(c.stiffnesses[j] > 0.f)
          std::printf(" %zu:%.2f", j, c.stiffnesses[j]);
      std::printf("\n");
    }
    ok &= expect(runtime.motionStatus().behaviorTimedOut, "timeout reported");
    ok &= expect(sawSitDown, "B-Human sat down (keyframe sitDown)");
    // B-Human then stays in the sitDown keyframe motion until the next command,
    // with only the hips stiff (LoLA 7, 9, 14) so the sitting robot does not tip over.
    {
      JointCommand c = runtime.jointCommand();
      c.stiffnesses[7] = c.stiffnesses[9] = c.stiffnesses[14] = 0.f;
      ok &= expect(maxStiffness(c) == 0.f, "sitting: all joints but the hips limp");
    }


    std::printf("%u frames, step() took %.3f ms on average, %.3f ms at most (after the first frame).\n",
                runtime.frames(), totalStepMs / steps, maxStepMs);
    std::printf("%s\n", ok ? "ALL CHECKS PASSED" : "SOME CHECKS FAILED");
    return ok ? 0 : 1;
  }
  catch(const std::exception& e)
  {
    std::fprintf(stderr, "Error: %s\n", e.what());
    return 2;
  }
}
