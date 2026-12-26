// [claudio/gg] er mescer da config: quale mescer (marcio, domani er facile) e li param sua stanno ner config,
//              l'app nun lo sa: legge la ply, chiama compute, scrive la mesh.
#include "srrg_system_utils/parse_command_line.h"
#include "srrg_system_utils/system_utils.h"
#include "srrg_property/property_container_manager.h"
#include "srrg_config/configurable_manager.h"
#include "kd_io/read_vpoints_ply_.h"
#include "kd_io/write_vpoints_ply_.h"
#include "kd_mesh/mesher_base.h"

using namespace srrg2_core;
using namespace kd_mesh;

const char* banner[] = {
  "kd_mesher: mesh from a VPoints ply, mesher and params from the config",
  "usage: kd_mesher -c mesher.conf [-n mesher] -i in.ply -o out.ply",
  nullptr
};

int main(int argc, char** argv) {
  srrgInit(argc, argv);
  ConfigurableManager::initFactory(crawlForFile("dl.conf"));

  ParseCommandLine cmd(argv, banner);
  ArgumentString a_config(&cmd, "c", "config", "config with the mesher",   "mesher.conf");
  ArgumentString a_name  (&cmd, "n", "name",   "mesher name in the config", "mesher");
  ArgumentString a_input (&cmd, "i", "input",  "input VPoints ply",         "");
  ArgumentString a_output(&cmd, "o", "output", "output ply with the mesh",  "");
  cmd.parse();
  cmd.summary();
  if (a_input.value().empty() || a_output.value().empty()) {
    std::cerr << "need -i and -o" << std::endl;
    return -1;
  }

  PropertyContainerManager manager;
  manager.read(a_config.value());
  auto mesher = manager.getByName<MesherBase>(a_name.value());
  if (! mesher) {
    std::cerr << "mesher '" << a_name.value() << "' not found or wrong type" << std::endl;
    return -1;
  }

  std::vector<VPoint> vpoints;
  kd_io::readVPointsPLY(a_input.value(), vpoints);
  Mesh mesh;
  if (! mesher->compute(mesh, vpoints))
    return -1;
  if (! kd_io::writeVPointsPLY(a_output.value(), mesh.vertices, mesh.triangles))
    return -1;
  std::cerr << "written " << a_output.value() << std::endl;
  return 0;
}
