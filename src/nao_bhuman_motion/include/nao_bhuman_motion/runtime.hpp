#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>

namespace nao_bhuman_motion
{
  /** Number of joints in LoLA order (nao_lola_sensor_msgs/JointIndexes). */
  constexpr std::size_t numLolaJoints = 25;

  /**
   * One frame of sensor data, in LoLA's order and units, i.e. exactly what
   * nao_lola publishes on /sensors/*. Signs of the IMU axes can differ between
   * LoLA and a simulator; Runtime::Options has per-axis signs for that.
   */
  struct LolaSensors
  {
    std::array<float, numLolaJoints> positions{}; /**< rad */
    std::array<float, numLolaJoints> currents{}; /**< A */
    std::array<float, numLolaJoints> temperatures{}; /**< °C */
    std::array<int, numLolaJoints> statuses{}; /**< 0 normal ... 3 critically hot */
    std::array<float, 3> gyro{}; /**< rad/s */
    std::array<float, 3> acc{}; /**< m/s² */
    std::array<float, 2> angle{}; /**< Torso roll and pitch (rad) */
    /** kg, order: left front-left, front-right, back-left, back-right, then right foot. */
    std::array<float, 8> fsr{};
    bool chest = false;
    bool headFront = false, headMiddle = false, headRear = false;
    bool lFootLeft = false, lFootRight = false, rFootLeft = false, rFootRight = false;
    float batteryCharge = 1.f; /**< 0..1 */
    float batteryCurrent = 0.f; /**< A */
    float batteryTemperature = 0.f;
    bool batteryCharging = false;
  };

  /** What B-Human's FallDownStateProvider and InertialDataProvider computed. */
  struct FallState
  {
    /** B-Human's FallDownState::State */
    enum State : std::uint8_t {pickedUp, upright, staggering, falling, fallen, squatting};
    /** B-Human's FallDownState::Direction */
    enum Direction : std::uint8_t {none, front, left, back, right};

    State state = pickedUp;
    Direction direction = none;
    unsigned msSinceStateSwitch = 0;
    bool groundContact = false; /**< At least one foot touches the ground. */
    float torsoRoll = 0.f; /**< Filtered torso orientation (rad), B-Human's InertialData. */
    float torsoPitch = 0.f;
    float accZ = 0.f; /**< Acceleration along the torso's z axis after sign correction (≈ +9.8 upright). */

    static const char* name(State state);
    static const char* name(Direction direction);
  };

  /** What the behavior asks B-Human's MotionEngine to do (B-Human's MotionRequest). */
  struct MotionCommand
  {
    /** Subset of B-Human's MotionRequest::Motion, same values. */
    enum Motion : std::uint8_t {playDead = 0, stand = 1, walk = 2 /**< walkAtAbsoluteSpeed */};

    Motion motion = playDead;
    bool standHigh = false; /**< Stand with stretched knees (only for stand). */
    /**
     * Walk velocity in the robot frame (x forward, y left, only for walk):
     * m/s and rad/s. B-Human limits it to its maximum (see WalkLimits).
     */
    float speedX = 0.f, speedY = 0.f, speedRotation = 0.f;
  };

  /** B-Human's maximum walk speeds (WalkingEngineOutput), m/s and rad/s. */
  struct WalkLimits
  {
    float forward = 0.f, backward = 0.f, sideways = 0.f, rotation = 0.f;
  };

  /**
   * B-Human's odometry (MotionEngine's OdometryData): where the robot's origin
   * (on the ground, between the feet) is relative to where it was at start.
   * Translation from the walk's kinematics, rotation from the IMU (kept
   * constant while falling or fallen).
   */
  struct Odometry
  {
    float x = 0.f, y = 0.f; /**< m */
    float theta = 0.f; /**< rad */
    /** Current walk speed in the robot frame (MotionInfo.speed), m/s and rad/s. */
    float speedX = 0.f, speedY = 0.f, speedRotation = 0.f;
    /**
     * Pose of the torso (base_link) in the odometry frame: the 2D odometry
     * combined with B-Human's TorsoMatrix (torso height and tilt). Position in
     * m, orientation as quaternion x, y, z, w.
     */
    std::array<float, 3> torsoPosition{};
    std::array<float, 4> torsoOrientation{{0.f, 0.f, 0.f, 1.f}};
    bool torsoValid = false; /**< B-Human's TorsoMatrix is only valid with ground contact. */
  };

  /** Joint commands for LoLA, in LoLA order, as B-Human's NaoProvider sends them. */
  struct JointCommand
  {
    std::array<float, numLolaJoints> positions{}; /**< rad */
    std::array<float, numLolaJoints> stiffnesses{}; /**< 0..1 */
  };

  /** What MotionEngine is executing (B-Human's MotionInfo). */
  struct MotionStatus
  {
    /** B-Human's MotionPhase::Type, same values. */
    enum Phase : std::uint8_t {playDead, stand, walk, kick, fall, getUp, keyframeMotion, replayWalk, photoMode, freeze};

    Phase phase = playDead;
    bool isMotionStable = false; /**< The current motion is stable (e.g. standing still). */
    /** B-Human forced playDead because no command arrived for too long (see Options::requireHeartbeat). */
    bool behaviorTimedOut = false;

    static const char* name(Phase phase);
  };

  /**
   * B-Human's Motion thread, run one frame at a time by the caller.
   *
   * Construct it, then call step() once per LoLA frame (every 12 ms) with the
   * newest sensor data. All calls must come from one thread at a time.
   * Only one Runtime may exist per process.
   */
  class Runtime
  {
  public:
    struct Options
    {
      /**
       * Folder that contains B-Human's Config/ folder (installed as
       * share/nao_bhuman_motion/bhuman). The process changes its working
       * directory to it, because B-Human resolves some paths relative to it.
       */
      std::string bhumanDir;
      /** The threads.cfg with the single Motion thread (config/motion_threads.cfg). */
      std::string threadsFile;
      /** Robot names for per-robot calibration in Config/Robots/<name>/. */
      std::string headName = "Default";
      std::string bodyName = "Default";
      /**
       * True in Webots: B-Human then treats the robot as simulated, and its
       * clock advances exactly 12 ms per step() instead of following the wall
       * clock, so a simulation running slower or faster than real time still
       * looks like a NAO at 83 Hz to B-Human. The simulator must then step
       * 12 ms per frame (basicTimeStep 12).
       */
      bool simulated = false;
      /** Per-axis signs applied to LoLA's IMU values. LoLA on the real NAO needs acc = {-1,-1,-1}. */
      std::array<float, 3> accSign{{-1.f, -1.f, -1.f}};
      std::array<float, 3> gyroSign{{1.f, 1.f, 1.f}};
      std::array<float, 2> angleSign{{1.f, 1.f}};
      /**
       * If true, every setCommand() counts as a sign of life of the behavior,
       * and on the real robot B-Human makes the robot sit down and go limp
       * when none arrives for 4 s (MotionEngine's emergencySitDownDelay).
       * If false, the behavior always counts as alive.
       */
      bool requireHeartbeat = true;
    };

    /** Throws std::runtime_error if the configuration cannot be loaded or the module graph is invalid. */
    explicit Runtime(const Options& options);
    ~Runtime();
    Runtime(const Runtime&) = delete;
    Runtime& operator=(const Runtime&) = delete;

    /**
     * Sets the motion to execute from the next step() on.
     * @param heartbeat Whether this also counts as a sign of life of the behavior
     *                  (see Options::requireHeartbeat).
     */
    void setCommand(const MotionCommand& command, bool heartbeat = true);

    /** Runs one Motion frame with these sensor values. */
    void step(const LolaSensors& sensors);

    FallState fallState() const;

    /** The joint positions and stiffnesses computed by the last step(). */
    JointCommand jointCommand() const;

    MotionStatus motionStatus() const;

    Odometry odometry() const;

    /** Valid after the first step(). */
    WalkLimits walkLimits() const;

    /** Number of frames executed so far. */
    unsigned frames() const;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl;
  };
}
