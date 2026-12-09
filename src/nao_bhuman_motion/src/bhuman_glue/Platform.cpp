/**
 * Pieces B-Human expects from its application (Src/Apps/Nao/Main.cpp) and from
 * its NAO-only platform file (Src/Libs/Platform/Nao/NaoBHAssert.cpp), which
 * are not vendored.
 */

#include "nao_bhuman_motion/platform.hpp"

#include "Platform/BHAssert.h"
#include "Platform/SystemCall.h"

#include <atomic>
#include <cstdio>
#include <string>

namespace
{
  std::atomic<SystemCall::Mode> mode{SystemCall::physicalRobot};
}

SystemCall::Mode SystemCall::getMode()
{
  return mode.load(std::memory_order_relaxed);
}

namespace nao_bhuman_motion
{
  void setSimulated(bool simulated)
  {
    mode.store(simulated ? SystemCall::simulatedRobot : SystemCall::physicalRobot, std::memory_order_relaxed);
  }

  bool isSimulated()
  {
    return SystemCall::getMode() == SystemCall::simulatedRobot;
  }
}

#ifdef TARGET_ROBOT
// B-Human keeps a crash ring buffer in shared memory on the NAO. Here the
// messages simply go to stderr, which ROS 2 forwards to the node's log.

bool Assert::logInit(const char*)
{
  return true;
}

void Assert::logAdd(int, const char* file, int line, const std::string& message)
{
  std::fprintf(stderr, "[bhuman] %s:%d: %s\n", file, line, message.c_str());
}

void Assert::logDump(bool, int)
{}
#endif
