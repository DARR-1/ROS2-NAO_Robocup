#pragma once

#include <array>
#include <memory>

#include "nao_walk/walk_command.hpp"

namespace nao_walk
{
struct WalkSensors
{
  std::array<float, 8> fsr{};
  float pitch{0.0f};
  float roll{0.0f};
  float gyro_x{0.0f};
  float gyro_y{0.0f};
  float gyro_z{0.0f};
};

struct WalkMovement
{
  double x{0.0};
  double y{0.0};
  double theta{0.0};
};

struct WalkFrame
{
  std::array<float, 11> legs{};
  std::array<float, 10> arms{};
  float leg_stiffness{0.6f};
  float arm_stiffness{0.7f};
  WalkMovement movement{};
  bool standing{true};
};

class HTWKAdapter
{
public:
  explicit HTWKAdapter(double control_period = 0.012);
  ~HTWKAdapter();

  void set_command(const WalkCommand & command);
  void stop();
  void reset();
  void set_pitch_offset(float offset);
  WalkFrame step(const WalkSensors & sensors);
  WalkCommand command() const;
  bool ready() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
