/**
 * Stand-in for B-Human's JointAnglePredictor, which needs onnxruntime and HDF5.
 *
 * It always reports an invalid prediction. B-Human's WalkingEngine and
 * JointPlayTranslationProvider check JointAnglePred::isValid and fall back to
 * the measured joint angles, so nothing else has to change. The cost is that
 * the walk does not get the neural-network compensation for joint play.
 */

#include "Framework/Module.h"
// JointAnglePred.h does not include what it uses; the original module gets
// ENUM_INDEXED_ARRAY through JointAngles.h first.
#include "Representations/Infrastructure/JointAngles.h"
#include "Representations/Sensing/JointAnglePred.h"

MODULE(JointAnglePredictorStub,
{,
  PROVIDES(JointAnglePred),
});

class JointAnglePredictorStub : public JointAnglePredictorStubBase
{
  void update(JointAnglePred& jointAnglePred) override
  {
    jointAnglePred.isValid = false;
  }
};

MAKE_MODULE(JointAnglePredictorStub);
