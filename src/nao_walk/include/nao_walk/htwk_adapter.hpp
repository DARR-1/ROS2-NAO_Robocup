#pragma once

#include "nao_walk/walk_command.hpp"

namespace nao_walk
{
class HTWKAdapter
{
public:
  HTWKAdapter();
  void set_command(const WalkCommand & command);
  void stop();
  WalkCommand command() const;
  bool ready() const;

private:
  WalkCommand command_{};
  bool ready_{false};
};
}
