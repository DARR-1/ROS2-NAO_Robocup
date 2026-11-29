#include "nao_walk/htwk_adapter.hpp"

#include <algorithm>
#include <cmath>

#include "walking_engine.h"
#include "ankle_balancer.h"
#include "arm_controller.h"
#include "odometry.h"

namespace nao_walk
{
struct HTWKAdapter::Impl
{
  explicit Impl(double period)
  : control_period(period)
  {
    engine.frames_per_second = static_cast<float>(1.0 / period);
  }

  WalkingEngine engine;
  AnkleBalancer ankle_balancer;
  ArmController arm_controller;
  Odometry odometry;
  LolaSensorFrame sensor_frame;
  WalkCommand command;
  FSR last_valid_fsr;
  double control_period;
  float yaw{0.0f};
  float pitch_offset{0.0f};
  bool have_valid_fsr{false};
};

namespace
{
FSR make_fsr(const std::array<float, 8> & values)
{
  FSR fsr;
  fsr.left.fl = values[0];
  fsr.left.fr = values[1];
  fsr.left.rl = values[2];
  fsr.left.rr = values[3];
  fsr.right.fl = values[4];
  fsr.right.fr = values[5];
  fsr.right.rl = values[6];
  fsr.right.rr = values[7];
  return fsr;
}

float fsr_total(const FSR & fsr)
{
  return fsr.left.fl + fsr.left.fr + fsr.left.rl + fsr.left.rr +
         fsr.right.fl + fsr.right.fr + fsr.right.rl + fsr.right.rr;
}

bool fsr_valid(const FSR & fsr)
{
  const float total = fsr_total(fsr);
  const float left = fsr.left.fl + fsr.left.fr + fsr.left.rl + fsr.left.rr;
  const float right = fsr.right.fl + fsr.right.fr + fsr.right.rl + fsr.right.rr;
  return std::isfinite(total) && std::isfinite(left) && std::isfinite(right) &&
         left >= 0.0f && right >= 0.0f && total > 0.5f;
}

FSR neutral_fsr()
{
  FSR fsr;
  fsr.left.fl = fsr.left.fr = fsr.left.rl = fsr.left.rr = 1.0f;
  fsr.right.fl = fsr.right.fr = fsr.right.rl = fsr.right.rr = 0.0f;
  return fsr;
}

float finite_or_zero(float value)
{
  return std::isfinite(value) ? value : 0.0f;
}
}

HTWKAdapter::HTWKAdapter(double control_period)
: impl_(std::make_unique<Impl>(control_period))
{
  impl_->last_valid_fsr = neutral_fsr();
}

HTWKAdapter::~HTWKAdapter() = default;

void HTWKAdapter::set_command(const WalkCommand & command)
{
  impl_->command = command;
}

void HTWKAdapter::stop()
{
  impl_->command = WalkCommand{};
}

void HTWKAdapter::reset()
{
  impl_->engine.reset();
  impl_->engine.setRequest(0.0f, 0.0f, 0.0f, 0.0f, Shoot::NONE, false);
  impl_->odometry.getMovementVec();
  impl_->have_valid_fsr = false;
  impl_->last_valid_fsr = neutral_fsr();
}

void HTWKAdapter::set_pitch_offset(float offset)
{
  impl_->pitch_offset = finite_or_zero(offset);
}

WalkCommand HTWKAdapter::command() const
{
  return impl_->command;
}

bool HTWKAdapter::ready() const
{
  return true;
}

WalkFrame HTWKAdapter::step(const WalkSensors & sensors)
{
  auto & impl = *impl_;

  const FSR fsr = make_fsr(sensors.fsr);

  if (fsr_valid(fsr)) {
    impl.last_valid_fsr = fsr;
    impl.have_valid_fsr = true;
  }

  const float gyro_x = finite_or_zero(sensors.gyro_x);
  const float gyro_y = finite_or_zero(sensors.gyro_y);
  const float gyro_z = finite_or_zero(sensors.gyro_z);
  const float pitch = finite_or_zero(sensors.pitch) + impl.pitch_offset;
  const float roll = finite_or_zero(sensors.roll);

  impl.ankle_balancer.proceed(YPR(gyro_z, gyro_y, gyro_x));

  impl.yaw += gyro_z * static_cast<float>(impl.control_period);

  impl.engine.setRequest(
    static_cast<float>(impl.command.vx),
    static_cast<float>(impl.command.vy),
    static_cast<float>(impl.command.vtheta),
    0.0f,
    Shoot::NONE,
    false);

  const LegJoints legs = impl.engine.proceed(
    impl.last_valid_fsr,
    pitch,
    roll,
    impl.ankle_balancer,
    impl.yaw,
    impl.sensor_frame,
    &impl.odometry,
    &impl.arm_controller);

  const ArmJoints arms = impl.arm_controller.proceed();

  WalkFrame frame;

  for (size_t i = 0; i < frame.legs.size(); ++i) {
    frame.legs[i] = legs[i].angle;
  }

  for (size_t i = 0; i < 5; ++i) {
    frame.arms[i] = arms[LShoulderPitch + i].angle;
    frame.arms[5 + i] = arms[RShoulderPitch + i].angle;
  }

  frame.leg_stiffness = legs[0].stiffness;
  frame.arm_stiffness = arms[LShoulderPitch].stiffness;
  frame.standing = impl.engine.isStanding();

  const Position movement = impl.odometry.getMovementVec();

  if (!frame.standing) {
    frame.movement.x = movement.x;
    frame.movement.y = movement.y;
    frame.movement.theta = movement.a;
  }

  return frame;
}
}
