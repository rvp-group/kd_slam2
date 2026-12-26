// [claudio/gg] er mescer marcio: TSDF comune a mattoni, 'na MC sola. la visita accende li nodi: ogni cella
//   piena de 'n supporto vota (z media, normale, peso = soma dei support_size), ogni punto de foja grigia
//   vota da solo (peso support_size). lo smearer vota in avanti: nun cerca, mette.
#pragma once
#include "kd_mesh/mesher_supports.h"

namespace kd_mesh {

  struct MesherMC : public MesherSupports {
    // [claudio/gg] nominali de Aielli pe' la TSDF (ex -sg 5)
    MesherMC() {
      param_max_points.setValue(100);
      param_min_points.setValue(20);
      param_grid_res.setValue(0.075f);
      param_fill_holes.setValue(2);
    }

    PARAM(srrg2_core::PropertyFloat, cube_size,     "lattice cube side [m]",                                       0.075f, nullptr);
    PARAM(srrg2_core::PropertyFloat, kernel_sigma,  "gaussian vote sigma [m], cut at 3 sigma (at most 7 cubes)",   0.075f,  nullptr);
    PARAM(srrg2_core::PropertyFloat, min_weight,    "min sum of weights to define a corner",                       5.f,   nullptr);
    PARAM(srrg2_core::PropertyInt,   min_component, "drop connected components with fewer triangles (0 = keep all)", 100,   nullptr);

  protected:
    bool meshImpl(Mesh& mesh, const std::vector<VPoint>& vpoints, const VTree& tree) override;
  };

} // namespace kd_mesh
