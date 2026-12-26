// [claudio/gg] scratchpad: mesh dai punti de 'na ply (medie dei leaf + normali), ventaglio per punto.
// [claudio/gg] uso: kd_leaf_mesh_test -h pe' la legenda
#include "kd_mesh/kd_leaf_mesh_common_.h"
#include "srrg_system_utils/parse_command_line.h"

using namespace srrg2_core;
using namespace kd_mesh;

const char* banner[] = {
  "kd_leaf_mesh_test: mesh a ventaglio sulle medie delle foje de 'na ply (x y z nx ny nz)",
  "usage: kd_leaf_mesh_test -i in.ply -o out.ply [options]",
  nullptr
};

int main(int argc, char** argv) {
  // [claudio/gg] ParseCommandLine, cosi' armeno c'avemo 'na legenda
  ParseCommandLine cmd(argv, banner);
  ArgumentString a_input     (&cmd, "i",  "input",        "input ply (medie + normali)",                       "");
  ArgumentString a_output    (&cmd, "o",  "output",       "output ply co' le facce",                           "");
  ArgumentFloat  a_radius    (&cmd, "r",  "radius",       "raggio della ricerca dei vicini [m]",               0.3f);
  ArgumentInt    a_max_points(&cmd, "mp", "max-points",   "max punti per foja dell'arbero (solo velocita')",   20);
  ArgumentFloat  a_voxel_res (&cmd, "vr", "voxel-res",    "risoluzione der voxel [m]; 0 = nun voxelizza",      0.f);
  ArgumentFloat  a_normal_deg(&cmd, "na", "normal-angle", "angolo max tra le normali dei vertici [deg]",       45.f);
  ArgumentFloat  a_gap_deg   (&cmd, "ga", "gap-angle",    "buco max tra du' vicini consecutivi der ventaglio [deg]", 180.f);
  cmd.parse();
  cmd.summary();
  if (a_input.value().empty() || a_output.value().empty()) {
    std::cerr << "ce vonno -i e -o" << std::endl;
    return -1;
  }
  const std::string in_filename  = a_input.value();
  const std::string out_filename = a_output.value();
  const float radius = a_radius.value();
  const int max_points = a_max_points.value();
  const float voxel_res = a_voxel_res.value();
  const float cos_normal = std::cos(a_normal_deg.value() * M_PI / 180.);
  const float max_gap = a_gap_deg.value() * M_PI / 180.;

  std::vector<VPoint> vpoints;
  kd_io::readVPointsPLY(in_filename, vpoints);
  std::cerr << "read " << vpoints.size() << " points" << std::endl;
  voxelize(vpoints, voxel_res, cos_normal);
  std::cerr << "voxelized: " << vpoints.size() << " points" << std::endl;

  // [claudio/gg] c) l'arbero direttamente sui VPoint: li permuta, e da qui in poi l'indici so' posizioni in vpoints
  VPolicy policy;
  policy.max_points = max_points;
  VTree tree(vpoints, policy);
  std::cerr << "tree nodes: " << tree.numNodes() << std::endl;

  std::set<Face> faces = fanFaces(vpoints, tree, radius, cos_normal, max_gap);
  std::cerr << "faces: " << faces.size() << std::endl;

  // [claudio/gg] uscita: li stessi vpoints (nell'ordine dell'arbero) cor colore fisso + facce
  for (auto& vp : vpoints) {
    vp.rgba[0] = vp.rgba[1] = vp.rgba[2] = 200;
    vp.rgba[3] = 255;
  }
  std::vector<std::array<int32_t, 3>> triangles;
  triangles.reserve(faces.size());
  for (const auto& f : faces)
    triangles.push_back({int32_t(f[0]), int32_t(f[1]), int32_t(f[2])});
  if (! kd_io::writeVPointsPLY(out_filename, vpoints, triangles))
    return -1;
  std::cerr << "written " << out_filename << std::endl;
  return 0;
}
