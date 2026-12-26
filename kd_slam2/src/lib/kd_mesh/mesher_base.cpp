#include <algorithm>
#include <cmath>
#include <iostream>
#include "kd_mesh/mesher_base.h"
#include "kd_mesh/voxelize.h"
#include "kd_slam/utils/time_utils.h"

namespace kd_mesh {

  using kd_slam::utils::getNow;
  using kd_slam::utils::getDurationMs;

  float MesherBase::cosNormal() const {
    return std::cos(param_normal_angle.constValue() * M_PI / 180.);
  }

  bool MesherBase::compute(Mesh& mesh, std::vector<VPoint>& vpoints) {
    mesh = Mesh();
    std::cerr << "mesher: input " << vpoints.size() << " points" << std::endl;
    auto t0 = getNow();
    voxelize(vpoints, param_voxel_res.constValue(), cosNormal());
    std::cerr << "mesher: voxelized " << vpoints.size() << " points  [" << getDurationMs(t0) << " ms]" << std::endl;
    if (vpoints.empty())
      return false;
    t0 = getNow();
    VPolicy policy;
    policy.max_points = param_max_points.constValue();
    VTree tree(vpoints, policy);
    std::cerr << "mesher: tree nodes " << tree.numNodes() << "  [" << getDurationMs(t0) << " ms]" << std::endl;
    if (! meshImpl(mesh, vpoints, tree))
      return false;
    // [claudio/gg] er colore doppo, uguale pe' tutti li mescer: ogni vertice lo chiede ar punto piu' vicino.
    //              alpha 0 = nun l'ha pittato nessuno, e allora resta quello che ha messo er figlio
    for (auto& vp : mesh.vertices) {
      const VPoint& src = vpoints[tree.searchFast(vp.point)];
      if (src.rgba[3])
        std::copy(src.rgba, src.rgba + 4, vp.rgba);
    }
    return true;
  }

} // namespace kd_mesh
