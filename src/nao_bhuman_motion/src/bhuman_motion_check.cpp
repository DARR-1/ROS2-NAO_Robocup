/**
 * Phase-1 check: loads a threads.cfg and asks B-Human's ModuleGraphCreator to
 * build the module graph from the modules linked into bhuman_motion.
 *
 * It proves that every module named in the configuration was compiled and
 * registered, that each REQUIRES is satisfied, and prints the execution order.
 * It does not run any module.
 *
 * Usage: bhuman_motion_check <path/to/motion_threads.cfg>
 */

#include "Framework/Configuration.h"
#include "Framework/ModuleGraphCreator.h"
#include "Streaming/InStreams.h"
#include "Streaming/OutStreams.h"

#include <cstdio>

int main(int argc, char** argv)
{
  if(argc != 2)
  {
    std::fprintf(stderr, "Usage: %s <threads.cfg>\n", argv[0]);
    return 2;
  }

  InMapFile file(argv[1]);
  if(!file.exists())
  {
    std::fprintf(stderr, "Cannot open %s\n", argv[1]);
    return 2;
  }
  Configuration config;
  file >> config;
  if(config().size() != 1)
  {
    std::fprintf(stderr, "Expected exactly one thread in %s, found %zu\n", argv[1], config().size());
    return 2;
  }

  ModuleGraphCreator creator(config);
  OutBinaryMemory out(200000);
  out << config;
  InBinaryMemory in(out.data());
  if(!creator.update(in))
  {
    std::fprintf(stderr, "Module graph is NOT valid (errors above).\n");
    return 1;
  }

  const ModuleGraphCreator::ExecutionValues values = creator.getExecutionValues(0);
  std::printf("Module graph is valid. Execution order of thread %s:\n", config()[0].name.c_str());
  for(const Configuration::RepresentationProvider& rp : values.providers)
    std::printf("  %-32s <- %s\n", rp.representation.c_str(), rp.provider.c_str());
  std::printf("%zu representations, filled by default: %zu\n", values.providers.size(), config.defaultRepresentations.size());
  return 0;
}
