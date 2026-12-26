// written by claudio. [claudio/gg] la mesh dai supporti da riga de comando: -m preview (griglie de elevazione,
//   cuciture lungo li tagli, foje grige come punti) o -m tsdf (TSDF comune a mattoni, 'na MC sola).
//   li flag riempono li param der mescer; co' la config c'e' kd_mesher.
#include <iostream>
#include <memory>
#include "srrg_system_utils/parse_command_line.h"
#include "srrg_system_utils/system_utils.h"
#include "kd_io/read_vpoints_ply_.h"
#include "kd_io/write_vpoints_ply_.h"
#include "kd_mesh/mesher_preview.h"
#include "kd_mesh/mesher_mc.h"

using namespace srrg2_core;
using namespace kd_mesh;

const char* banner[] = {
  "kd_mesh_support_test: mesh from the elevation-map supports of the KD tree",
  "usage: kd_mesh_support_test -i in.ply -o out.ply [-m preview|tsdf] [options]",
  "defaults are the mesher's own (nominal values, different for preview and tsdf);",
  "a flag overrides its parameter only when given, the numbers below are just placeholders",
  nullptr
};

int main(int argc, char** argv) {
  srrgInit(argc, argv);
  ParseCommandLine cmd(argv, banner);
  ArgumentString a_input     (&cmd, "i",   "input",       "input VPoints ply",                                  "");
  ArgumentString a_output    (&cmd, "o",   "output",      "output ply with the mesh",                           "");
  ArgumentString a_mode      (&cmd, "m",   "mode",        "preview (supports + seams, fast) or tsdf (marching cubes)", "preview");
  ArgumentFloat  a_voxel_res (&cmd, "vr",  "voxel-res",   "voxel resolution [m]; 0 = no voxelization",          0.f);
  ArgumentFloat  a_normal_deg(&cmd, "na",  "normal-angle","max angle between normals in a voxel [deg]",         45.f);
  ArgumentInt    a_max_points(&cmd, "mp",  "max-points",  "max points per tree leaf",                           20);
  ArgumentInt    a_min_points(&cmd, "mn",  "min-points",  "min points in a node to try a support",              50);
  ArgumentFloat  a_res       (&cmd, "res", "grid-res",    "elevation grid resolution [m]",                      0.05f);
  ArgumentFloat  a_low       (&cmd, "lo",  "low-eigen",   "flat: max smallest eigenvalue [m^2]",                1e-3f);
  ArgumentFloat  a_high      (&cmd, "hi",  "high-eigen",  "flat: min other eigenvalues [m^2]",                  1e-2f);
  ArgumentFloat  a_ratio     (&cmd, "er",  "eigen-ratio", "flat: max smallest/middle eigenvalue ratio",         0.1f);
  ArgumentFloat  a_cone_deg  (&cmd, "ca",  "cone-angle",  "normal cone half angle around the plane normal [deg]",60.f);
  ArgumentFloat  a_zerr      (&cmd, "ze",  "zerr-max",    "max ratio of sideways normals / min ratio two sided",0.2f);
  ArgumentFloat  a_zgap      (&cmd, "zg",  "zgap-max",    "max thickness in z of a support [m]",                0.5f);
  ArgumentInt    a_fill      (&cmd, "fh",  "fill-holes",  "hole fill passes in the support polygon: N passes, -1 until done, 0 off", 0);
  ArgumentInt    a_stitch    (&cmd, "st",  "stitch",      "preview: 1 = also stitch border cells by proximity and zip them", 0);
  ArgumentFloat  a_stitch_r  (&cmd, "sr",  "stitch-radius","preview: search radius between border cell vertices [m] (~1.5 res)", 0.08f);
  ArgumentFloat  a_cube_size (&cmd, "cs",  "cube-size",   "tsdf: lattice cube side [m]",                        0.05f);
  ArgumentFloat  a_sigma     (&cmd, "ks",  "kernel-sigma","tsdf: gaussian vote sigma [m], cut at 3 sigma (at most 7 cubes)", 0.05f);
  ArgumentFloat  a_min_weight(&cmd, "mw",  "min-weight",  "tsdf: min sum of weights to define a corner",        0.f);
  ArgumentInt    a_min_comp  (&cmd, "cm",  "min-component","tsdf: drop components with fewer triangles (0 = keep all)", 0);
  cmd.parse();
  cmd.summary();
  if (a_input.value().empty() || a_output.value().empty()) {
    std::cerr << "need -i and -o" << std::endl;
    return -1;
  }

  // [claudio/gg] li default so' quelli der mescer (nominali de Aielli, diversi pe' preview e tsdf):
  //   'na flag scrive er param solo si l'hai data
  auto set = [](auto& arg, auto& param) { if (arg.isSet()) param.setValue(arg.value()); };
  std::shared_ptr<MesherSupports> mesher;
  if (a_mode.value() == "preview") {
    auto m = std::make_shared<MesherPreview>();
    set(a_stitch, m->param_stitch);
    set(a_stitch_r, m->param_stitch_radius);
    mesher = m;
  } else if (a_mode.value() == "tsdf") {
    auto m = std::make_shared<MesherMC>();
    set(a_cube_size, m->param_cube_size);
    set(a_sigma, m->param_kernel_sigma);
    set(a_min_weight, m->param_min_weight);
    set(a_min_comp, m->param_min_component);
    mesher = m;
  } else {
    std::cerr << "unknown mode '" << a_mode.value() << "': preview or tsdf" << std::endl;
    return -1;
  }
  set(a_voxel_res, mesher->param_voxel_res);
  set(a_normal_deg, mesher->param_normal_angle);
  set(a_max_points, mesher->param_max_points);
  set(a_min_points, mesher->param_min_points);
  set(a_res, mesher->param_grid_res);
  set(a_low, mesher->param_flat_low);
  set(a_high, mesher->param_flat_high);
  set(a_ratio, mesher->param_flat_ratio);
  set(a_cone_deg, mesher->param_cone_angle);
  set(a_zerr, mesher->param_zerr_max);
  set(a_zgap, mesher->param_zgap_max);
  set(a_fill, mesher->param_fill_holes);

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
