#pragma once

namespace nao_bhuman_motion
{
  /**
   * Tells B-Human whether it runs in a simulator (SystemCall::simulatedRobot)
   * or on the real NAO (SystemCall::physicalRobot, the default). A few
   * modules behave differently, e.g. MotionEngine only forces the robot to sit
   * down after missing behavior data on a physical robot.
   */
  void setSimulated(bool simulated);

  bool isSimulated();
}
