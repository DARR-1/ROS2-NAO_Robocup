/**
 * Runs B-Human's Motion thread one frame at a time, without B-Human's own
 * thread framework (Libs/Framework/ThreadFrame, ModuleContainer, Robot), which
 * also brings debugging over the network, logging and inter-thread
 * communication. What is kept is the part that matters for executing modules:
 * the per-thread globals, the blackboard and the ModuleGraphRunner.
 */

#include "nao_bhuman_motion/runtime.hpp"
#include "nao_bhuman_motion/platform.hpp"

#include "Debugging/AnnotationManager.h"
#include "Debugging/DebugDataTable.h"
#include "Debugging/DebugDrawings.h"
#include "Debugging/DebugRequest.h"
#include "Debugging/TimingManager.h"
#include "Framework/Blackboard.h"
#include "Framework/Configuration.h"
#include "Framework/ModuleGraphCreator.h"
#include "Framework/ModuleGraphRunner.h"
#include "Framework/Settings.h"
#include "Modules/Infrastructure/InterThreadProviders/PerceptionProviders.h"
#include "Platform/File.h"
#include "Platform/Time.h"
#include "Representations/Configuration/JointCalibration.h"
#include "Representations/Infrastructure/FrameInfo.h"
#include "Representations/Infrastructure/JointRequest.h"
#include "Representations/Infrastructure/SensorData/FsrSensorData.h"
#include "Representations/Infrastructure/SensorData/JointSensorData.h"
#include "Representations/Infrastructure/SensorData/KeyStates.h"
#include "Representations/Infrastructure/SensorData/RawInertialSensorData.h"
#include "Representations/Infrastructure/SensorData/SystemSensorData.h"
#include "Representations/MotionControl/MotionInfo.h"
#include "Representations/MotionControl/OdometryData.h"
#include "Representations/MotionControl/WalkingEngineOutput.h"
#include "Representations/MotionControl/MotionRequest.h"
#include "Representations/Sensing/FallDownState.h"
#include "Representations/Sensing/GroundContactState.h"
#include "Representations/Sensing/InertialData.h"
#include "Representations/Sensing/TorsoMatrix.h"
#include "Streaming/FunctionList.h"
#include "Streaming/Global.h"
#include "Streaming/InStreams.h"
#include "Streaming/OutStreams.h"

#include <filesystem>
#include <mutex>
#include <stdexcept>
#include <system_error>

/**
 * B-Human lets only its ThreadFrame class set the per-thread globals and the
 * blackboard instance (they are private, ThreadFrame is a friend). The real
 * ThreadFrame (Libs/Framework/ThreadFrame.cpp) is not part of this package, so
 * this class takes its name to get the same access. It must stay the only
 * definition of ::ThreadFrame linked into a program.
 */
class ThreadFrame
{
public:
  static void install(Settings& settings, AnnotationManager& annotationManager, DebugRequestTable& debugRequestTable,
                      DebugDataTable& debugDataTable, DrawingManager& drawingManager, TimingManager& timingManager,
                      Blackboard& blackboard)
  {
    Global::theSettings = &settings;
    Global::theAnnotationManager = &annotationManager;
    Global::theDebugRequestTable = &debugRequestTable;
    Global::theDebugDataTable = &debugDataTable;
    Global::theDrawingManager = &drawingManager;
    Global::theTimingManager = &timingManager;
    Global::theDebugOut = nullptr; // OUTPUT_ERROR/WARNING then print to stderr.
    File::setSearchPath(settings.searchPath);
    Blackboard::setInstance(blackboard);
  }
};

namespace nao_bhuman_motion
{
  namespace
  {
    /** LoLA joint index -> B-Human joint (same table as B-Human's NaoProvider). */
    constexpr Joints::Joint lolaJoints[numLolaJoints] =
    {
      Joints::headYaw, Joints::headPitch,
      Joints::lShoulderPitch, Joints::lShoulderRoll, Joints::lElbowYaw, Joints::lElbowRoll, Joints::lWristYaw,
      Joints::lHipYawPitch, Joints::lHipRoll, Joints::lHipPitch, Joints::lKneePitch, Joints::lAnklePitch, Joints::lAnkleRoll,
      Joints::rHipRoll, Joints::rHipPitch, Joints::rKneePitch, Joints::rAnklePitch, Joints::rAnkleRoll,
      Joints::rShoulderPitch, Joints::rShoulderRoll, Joints::rElbowYaw, Joints::rElbowRoll, Joints::rWristYaw,
      Joints::lHand, Joints::rHand
    };

    std::string absolute(const std::string& path)
    {
      std::error_code ec;
      const std::filesystem::path p = std::filesystem::absolute(path, ec);
      return ec ? path : p.lexically_normal().string();
    }
  }

  struct Runtime::Impl
  {
    Options options;
    std::unique_ptr<Settings> settings;
    AnnotationManager annotationManager;
    DebugRequestTable debugRequestTable;
    DebugDataTable debugDataTable;
    DrawingManager drawingManager;
    TimingManager timingManager;
    Blackboard blackboard;
    std::unique_ptr<ModuleGraphRunner> runner;

    // Representations written from the sensors / for the module graph.
    FrameInfo* frameInfo = nullptr;
    CognitionFrameInfo* cognitionFrameInfo = nullptr;
    UpperFrameInfo* upperFrameInfo = nullptr;
    LowerFrameInfo* lowerFrameInfo = nullptr;
    JointSensorData* jointSensorData = nullptr;
    RawInertialSensorData* rawInertialSensorData = nullptr;
    FsrSensorData* fsrSensorData = nullptr;
    KeyStates* keyStates = nullptr;
    SystemSensorData* systemSensorData = nullptr;
    MotionRequest* motionRequest = nullptr;

    std::array<float, numLolaJoints> measuredPositions{};
    unsigned lastCommandTime = 0; /**< When setCommand() was called last (B-Human time, 0 = never). */
    unsigned frames = 0;
    unsigned lastTime = 0;
    float lastAccZ = 0.f;

    void install()
    {
      ThreadFrame::install(*settings, annotationManager, debugRequestTable, debugDataTable, drawingManager,
                           timingManager, blackboard);
    }

    template<typename T> T* alloc(const char* name)
    {
      return &blackboard.alloc<T>(name);
    }
  };

  Runtime::Runtime(const Options& options) : impl(std::make_unique<Impl>())
  {
    Impl& d = *impl;
    d.options = options;
    d.options.bhumanDir = absolute(options.bhumanDir);
    d.options.threadsFile = absolute(options.threadsFile);
    setSimulated(options.simulated);

    if(!std::filesystem::is_directory(std::filesystem::path(d.options.bhumanDir) / "Config"))
      throw std::runtime_error("No B-Human Config folder in " + d.options.bhumanDir);
    if(!std::filesystem::is_regular_file(d.options.threadsFile))
      throw std::runtime_error("Missing threads file " + d.options.threadsFile);

    // B-Human's getBHDir() is "." on a robot build: Settings' search path and
    // KickEngine's Config/KickEngine are relative to the working directory.
    std::filesystem::current_path(d.options.bhumanDir);

    // Registers B-Human's types (enums, streamable classes) once per process,
    // as Apps/Nao/Main.cpp does before anything reads a configuration file.
    static std::once_flag typesRegistered;
    std::call_once(typesRegistered, [] { FunctionList::execute(); });

    // The motion cycle time of the NAO with LoLA (12 ms).
    d.settings = std::make_unique<Settings>(options.headName, options.bodyName, 0.012f, Settings::nao);
    d.install();

    InMapFile threadsStream(d.options.threadsFile);
    Configuration config;
    threadsStream >> config;
    if(config().size() != 1)
      throw std::runtime_error(d.options.threadsFile + " must contain exactly one thread");

    ModuleGraphCreator creator(config);
    {
      OutBinaryMemory configOut(200000);
      configOut << config;
      InBinaryMemory configIn(configOut.data());
      if(!creator.update(configIn))
        throw std::runtime_error("Invalid B-Human module graph in " + d.options.threadsFile + " (details on stderr)");
    }

    d.runner = std::make_unique<ModuleGraphRunner>(1);
    {
      OutBinaryMemory valuesOut(200000);
      valuesOut << creator.getExecutionValues(0) << 1u; // values + timestamp of the configuration
      InBinaryMemory valuesIn(valuesOut.data());
      d.runner->update(valuesIn);
    }
    if(!d.runner->isValid())
      throw std::runtime_error("ModuleGraphRunner rejected the configuration");

    // Keep these alive for the lifetime of the runtime; modules that require
    // them share the same entries.
    d.frameInfo = d.alloc<FrameInfo>("FrameInfo");
    d.cognitionFrameInfo = d.alloc<CognitionFrameInfo>("CognitionFrameInfo");
    d.upperFrameInfo = d.alloc<UpperFrameInfo>("UpperFrameInfo");
    d.lowerFrameInfo = d.alloc<LowerFrameInfo>("LowerFrameInfo");
    d.jointSensorData = d.alloc<JointSensorData>("JointSensorData");
    d.rawInertialSensorData = d.alloc<RawInertialSensorData>("RawInertialSensorData");
    d.fsrSensorData = d.alloc<FsrSensorData>("FsrSensorData");
    d.keyStates = d.alloc<KeyStates>("KeyStates");
    d.systemSensorData = d.alloc<SystemSensorData>("SystemSensorData");
    d.motionRequest = d.alloc<MotionRequest>("MotionRequest");
  }

  Runtime::~Runtime()
  {
    if(impl && impl->runner)
    {
      impl->install();
      impl->runner.reset(); // Destroys the modules while the globals are still valid.
    }
  }

  void Runtime::step(const LolaSensors& s)
  {
    Impl& d = *impl;
    d.install();

    const Options& o = d.options;
    // Simulation: one frame is 12 ms of simulated time. Starts at 100 s like
    // B-Human's clock (0 marks "never" in many modules).
    const unsigned now = o.simulated ? (d.lastTime ? d.lastTime + 12 : 100000)
                                     : std::max(Time::getCurrentSystemTime(), d.lastTime + 1);
    d.lastTime = now;

    d.frameInfo->time = now;
    // MotionEngine watches these to see whether the other B-Human threads are
    // alive. Here they stand for the behavior: the time of the last command.
    const unsigned behaviorTime = o.requireHeartbeat ? d.lastCommandTime : now;
    d.cognitionFrameInfo->time = behaviorTime;
    d.upperFrameInfo->time = behaviorTime;
    d.lowerFrameInfo->time = behaviorTime;
    d.measuredPositions = s.positions;

    // Same conversions as B-Human's NaoProvider.
    JointSensorData& joints = *d.jointSensorData;
    for(std::size_t i = 0; i < numLolaJoints; ++i)
    {
      const Joints::Joint joint = lolaJoints[i];
      joints.angles[joint] = s.positions[i];
      joints.currents[joint] = static_cast<short>(1000.f * s.currents[i]);
      joints.temperatures[joint] = static_cast<unsigned char>(std::clamp(s.temperatures[i], 0.f, 255.f));
      joints.status[joint] = static_cast<JointSensorData::TemperatureStatus>(std::clamp(s.statuses[i], 0, 3));
    }
    joints.angles[Joints::rHipYawPitch] = joints.angles[Joints::lHipYawPitch];
    joints.currents[Joints::rHipYawPitch] = joints.currents[Joints::lHipYawPitch];
    joints.temperatures[Joints::rHipYawPitch] = joints.temperatures[Joints::lHipYawPitch];
    joints.status[Joints::rHipYawPitch] = joints.status[Joints::lHipYawPitch];
    // A simulator has no motor currents. Like B-Human's own simulator, mark
    // them as not measured: with 0 instead, FilteredCurrentProvider reports a
    // motor malfunction whenever a joint lags behind (e.g. while getting up),
    // and the get-up gives up.
    if(o.simulated)
      joints.currents.fill(static_cast<short>(SensorData::off));
    joints.timestamp = now;

    RawInertialSensorData& imu = *d.rawInertialSensorData;
    for(int i = 0; i < 3; ++i)
    {
      imu.gyro(i) = o.gyroSign[i] * s.gyro[i];
      imu.acc(i) = o.accSign[i] * s.acc[i];
    }
    imu.angle.x() = o.angleSign[0] * s.angle[0];
    imu.angle.y() = o.angleSign[1] * s.angle[1];
    imu.angle.z() = 0.f;
    d.lastAccZ = imu.acc.z();

    FsrSensorData& fsr = *d.fsrSensorData;
    FOREACH_ENUM(Legs::Leg, leg)
    {
      fsr.totals[leg] = 0.f;
      FOREACH_ENUM(FsrSensors::FsrSensor, sensor)
      {
        const float value = s.fsr[leg * FsrSensors::numOfFsrSensors + sensor];
        fsr.pressures[leg][sensor] = value;
        fsr.totals[leg] += value;
      }
    }

    KeyStates& keys = *d.keyStates;
    keys.pressed.fill(false);
    keys.pressed[KeyStates::chest] = s.chest;
    keys.pressed[KeyStates::headFront] = s.headFront;
    keys.pressed[KeyStates::headMiddle] = s.headMiddle;
    keys.pressed[KeyStates::headRear] = s.headRear;
    keys.pressed[KeyStates::lFootLeft] = s.lFootLeft;
    keys.pressed[KeyStates::lFootRight] = s.lFootRight;
    keys.pressed[KeyStates::rFootLeft] = s.rFootLeft;
    keys.pressed[KeyStates::rFootRight] = s.rFootRight;

    SystemSensorData& system = *d.systemSensorData;
    system.batteryLevel = s.batteryCharge;
    system.batteryCurrent = s.batteryCurrent;
    system.batteryTemperature = s.batteryTemperature;
    system.batteryCharging = s.batteryCharging;

    d.runner->execute();
    d.annotationManager.getOut().clear();
    ++d.frames;
  }

  void Runtime::setCommand(const MotionCommand& command, bool heartbeat)
  {
    Impl& d = *impl;
    d.install();
    MotionRequest& request = *d.motionRequest;
    switch(command.motion)
    {
      case MotionCommand::stand: request.motion = MotionRequest::stand; break;
      case MotionCommand::walk: request.motion = MotionRequest::walkAtAbsoluteSpeed; break;
      default: request.motion = MotionRequest::playDead; break;
    }
    request.standHigh = command.standHigh;
    // B-Human: mm/s and rad/s.
    request.walkSpeed = Pose2f(command.speedRotation, 1000.f * command.speedX, 1000.f * command.speedY);
    if(heartbeat)
      d.lastCommandTime = d.options.simulated ? std::max(d.lastTime, 1u) : std::max(Time::getCurrentSystemTime(), 1u);
  }

  JointCommand Runtime::jointCommand() const
  {
    Impl& d = *impl;
    JointCommand result;
    if(!d.frames)
    {
      result.positions = d.measuredPositions;
      return result; // stiffness 0
    }
    d.install();
    const auto& request = static_cast<const JointRequest&>(d.blackboard["JointRequest"]);
    const auto& calibration = static_cast<const JointCalibration&>(d.blackboard["JointCalibration"]);
    // Same as B-Human's NaoProvider::sendPacket().
    for(std::size_t i = 0; i < numLolaJoints; ++i)
    {
      const Joints::Joint joint = lolaJoints[i];
      const int stiffness = request.stiffnessData.stiffnesses[joint];
      if(request.angles[joint] == SensorData::off || !stiffness)
      {
        result.positions[i] = d.measuredPositions[i];
        result.stiffnesses[i] = 0.f;
      }
      else
      {
        result.positions[i] = request.angles[joint] + calibration.offsets[joint];
        result.stiffnesses[i] = std::clamp(static_cast<float>(stiffness) * 0.01f, 0.f, 1.f);
      }
    }
    return result;
  }

  MotionStatus Runtime::motionStatus() const
  {
    Impl& d = *impl;
    MotionStatus result;
    if(!d.frames)
      return result;
    d.install();
    const auto& info = static_cast<const MotionInfo&>(d.blackboard["MotionInfo"]);
    result.phase = static_cast<MotionStatus::Phase>(info.executedPhase);
    result.isMotionStable = info.isMotionStable;
    // Mirrors MotionEngine's check (emergencySitDownDelay = 4000 in motionEngine.cfg).
    result.behaviorTimedOut = d.options.requireHeartbeat && !d.options.simulated && d.lastTime > 110000 &&
                              d.lastTime - d.lastCommandTime > 4000;
    return result;
  }

  Odometry Runtime::odometry() const
  {
    Impl& d = *impl;
    Odometry result;
    if(!d.frames)
      return result;
    d.install();
    const auto& odometry = static_cast<const OdometryData&>(d.blackboard["OdometryData"]);
    const auto& info = static_cast<const MotionInfo&>(d.blackboard["MotionInfo"]);
    result.x = odometry.translation.x() / 1000.f;
    result.y = odometry.translation.y() / 1000.f;
    result.theta = odometry.rotation;
    result.speedX = info.speed.translation.x() / 1000.f;
    result.speedY = info.speed.translation.y() / 1000.f;
    result.speedRotation = info.speed.rotation;

    const auto& torso = static_cast<const TorsoMatrix&>(d.blackboard["TorsoMatrix"]);
    const Pose3f odometry3D(RotationMatrix::aroundZ(odometry.rotation),
                            Vector3f(odometry.translation.x(), odometry.translation.y(), 0.f));
    const Pose3f base = odometry3D * static_cast<const Pose3f&>(torso);
    const Quaternionf q(base.rotation);
    result.torsoPosition = {base.translation.x() / 1000.f, base.translation.y() / 1000.f, base.translation.z() / 1000.f};
    result.torsoOrientation = {q.x(), q.y(), q.z(), q.w()};
    result.torsoValid = torso.isValid;
    return result;
  }

  WalkLimits Runtime::walkLimits() const
  {
    Impl& d = *impl;
    WalkLimits result;
    if(!d.frames)
      return result;
    d.install();
    const auto& output = static_cast<const WalkingEngineOutput&>(d.blackboard["WalkingEngineOutput"]);
    result.forward = output.maxSpeed.translation.x() / 1000.f;
    result.backward = std::abs(output.maxSpeedBackwards) / 1000.f;
    result.sideways = output.maxSpeed.translation.y() / 1000.f;
    result.rotation = output.maxSpeed.rotation;
    return result;
  }

  const char* MotionStatus::name(Phase phase)
  {
    static const char* names[] = {"playDead", "stand", "walk", "kick", "fall", "getUp", "keyframeMotion",
                                  "replayWalk", "photoMode", "freeze"};
    return phase < 10 ? names[phase] : "unknown";
  }

  FallState Runtime::fallState() const
  {
    Impl& d = *impl;
    FallState result;
    if(!d.frames)
      return result;
    d.install();
    const Blackboard& bb = d.blackboard;
    const auto& fall = static_cast<const FallDownState&>(bb["FallDownState"]);
    const auto& contact = static_cast<const GroundContactState&>(bb["GroundContactState"]);
    const auto& inertial = static_cast<const InertialData&>(bb["InertialData"]);
    result.state = static_cast<FallState::State>(fall.state);
    result.direction = static_cast<FallState::Direction>(fall.direction);
    result.msSinceStateSwitch = fall.timestampSinceStateSwitch && d.lastTime > fall.timestampSinceStateSwitch
                                ? d.lastTime - fall.timestampSinceStateSwitch : 0;
    result.groundContact = contact.contact;
    result.torsoRoll = inertial.angle.x();
    result.torsoPitch = inertial.angle.y();
    result.accZ = d.lastAccZ;
    return result;
  }

  unsigned Runtime::frames() const
  {
    return impl->frames;
  }

  const char* FallState::name(State state)
  {
    static const char* names[] = {"pickedUp", "upright", "staggering", "falling", "fallen", "squatting"};
    return state < 6 ? names[state] : "unknown";
  }

  const char* FallState::name(Direction direction)
  {
    static const char* names[] = {"none", "front", "left", "back", "right"};
    return direction < 5 ? names[direction] : "unknown";
  }
}

// The enums above mirror B-Human's; fail to compile if B-Human changes them.
static_assert(FallDownState::numOfStates == 6 && FallDownState::fallen == nao_bhuman_motion::FallState::fallen);
static_assert(FallDownState::numOfDirections == 5 && FallDownState::right == nao_bhuman_motion::FallState::right);
static_assert(MotionPhase::numOfTypes == 10 && MotionPhase::freeze == nao_bhuman_motion::MotionStatus::freeze &&
              MotionPhase::getUp == nao_bhuman_motion::MotionStatus::getUp);
static_assert(MotionRequest::playDead == nao_bhuman_motion::MotionCommand::playDead &&
              MotionRequest::stand == nao_bhuman_motion::MotionCommand::stand &&
              MotionRequest::walkAtAbsoluteSpeed == nao_bhuman_motion::MotionCommand::walk);
