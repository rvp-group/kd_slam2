#include <iostream>
#include "srrg_boss/serializable.h"
#include "kd_mesh/mesher_mc.h"
#include "kd_mesh/support_visit.h"
#include "kd_mesh/brick_grid.h"
#include "kd_mesh/smearer.h"
#include "kd_mesh/marching_cubes.h"
#include "kd_slam/utils/time_utils.h"

namespace kd_mesh {

  using kd_slam::utils::getNow;
  using kd_slam::utils::getDurationMs;

  bool MesherMC::meshImpl(Mesh& out_mesh, const std::vector<VPoint>& vpoints, const VTree& tree) {
    SupportParams params = supportParams();
    params.rows = false;  // [claudio] la TSDF le righe nun le vo' (le fa solo si se tappa)
    Smearer smearer;
    smearer.sigma = param_kernel_sigma.constValue();
    size_t n_cells = 0;
    const VPoint* pts = tree._points_ptr;
    auto on_support = [&](Support& sup, const std::vector<Support::Cut>&) {
      // [claudio/gg] nodo acceso: ogni cella piena vota (z media, normale, peso)
      const Eigen::Isometry3f inv = sup.proj.inverse();
      const Eigen::Matrix3f to_world = sup.proj.linear().transpose();
      for (int r = 0; r < sup.rows; ++r)
        for (int c = 0; c < sup.cols; ++c) {
          const auto& cell = sup.cells[r * sup.cols + c];
          if (cell.n == 0) continue;
          const Eigen::Vector3f local = sup.lower_corner + Eigen::Vector3f((r + 0.5f) * sup.res, (c + 0.5f) * sup.res, cell.s_sum / cell.n);
          smearer.add(inv * local, to_world * cell.n_sum.normalized(), cell.n);
          ++n_cells;
        }
    };
    auto on_grey = [&](int, size_t s, size_t e) {  // [claudio/gg] foja grigia: ogni punto vota da solo
      for (size_t i = s; i < e; ++i)
        smearer.add(pts[i].point, pts[i].normal, pts[i].support_size);
    };
    auto t0 = getNow();
    const SupportVisitStats st = visitSupports(tree, params, on_support, on_grey);
    printStats(st);
    std::cerr << "mesher_mc: visit [" << getDurationMs(t0) << " ms]" << std::endl;

    BrickGrid grid;
    grid.h = param_cube_size.constValue();
    if (! smearer.build(grid))
      return false;
    std::cerr << "mesher_mc: support cells " << n_cells << "  leaf points " << st.grey_points
              << "  bricks " << grid.bricks.size() << "  corners " << grid.numCorners() << std::endl;
    t0 = getNow();
    MCMesh mesh;
    marchBricks(mesh, grid, param_min_weight.constValue());
    std::cerr << "mesher_mc: march [" << getDurationMs(t0) << " ms]" << std::endl;
    t0 = getNow();
    size_t dropped_tri = 0;
    dropSmallComponents(mesh, param_min_component.constValue(), dropped_tri);
    std::cerr << "mesher_mc: components [" << getDurationMs(t0) << " ms]" << std::endl;
    std::cerr << "mesher_mc: vertices " << mesh.vertices.size() << " triangles " << mesh.triangles.size() << std::endl;

    // [claudio/gg] uscita: bianco sporco, normale ner vertice = soma delle normali dei trianguli (pesate pe' l'area)
    t0 = getNow();
    out_mesh.vertices.resize(mesh.vertices.size());
    for (size_t i = 0; i < out_mesh.vertices.size(); ++i) {
      VPoint& vp = out_mesh.vertices[i];
      vp.point = mesh.vertices[i];
      vp.normal.setZero();
      vp.rgba[0] = vp.rgba[1] = vp.rgba[2] = 230;
      vp.rgba[3] = 255;
      vp.support_size = 0;
    }
    for (const auto& t : mesh.triangles) {
      Eigen::Vector3f n = (mesh.vertices[t[1]] - mesh.vertices[t[0]]).cross(mesh.vertices[t[2]] - mesh.vertices[t[0]]);
      for (int k = 0; k < 3; ++k)
        out_mesh.vertices[t[k]].normal += n;
    }
    for (auto& vp : out_mesh.vertices)
      vp.normal.normalize();
    out_mesh.triangles.swap(mesh.triangles);
    std::cerr << "mesher_mc: output [" << getDurationMs(t0) << " ms]" << std::endl;
    return true;
  }

  // [claudio/gg] la factory: er marcio se registra da solo quanno se carica la lib
  void __attribute__((constructor)) registerMesherMC() {
    BOSS_REGISTER_CLASS(MesherMC);
  }

} // namespace kd_mesh
