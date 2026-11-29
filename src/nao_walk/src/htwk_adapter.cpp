#include "nao_walk/htwk_adapter.hpp"

namespace nao_walk
{
HTWKAdapter::HTWKAdapter() = default;

void HTWKAdapter::set_command(const WalkCommand & command)
{
  command_ = command;
}

void HTWKAdapter::stop()
{
  command_ = WalkCommand{};
}

WalkCommand HTWKAdapter::command() const
{
  return command_;
}

bool HTWKAdapter::ready() const
{
  return ready_;
}
}
