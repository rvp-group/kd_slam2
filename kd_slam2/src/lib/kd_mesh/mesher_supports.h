// [claudio/gg] la base dei mescer che passano dai supporti (preview e marcio): li param der supporto, 'na vorta sola.
#pragma once
#include "kd_mesh/mesher_base.h"
#include "kd_mesh/support.h"

namespace kd_mesh {

  struct MesherSupports : public MesherBase {
    PARAM(srrg2_core::PropertyInt,   min_points, "min points in a node to try a support",                       50,    nullptr);
    PARAM(srrg2_core::PropertyFloat, grid_res,   "elevation grid resolution [m]",                               0.05f, nullptr);
    PARAM(srrg2_core::PropertyFloat, flat_low,   "flat: max smallest eigenvalue [m^2]",                         1e-1f, nullptr);
    PARAM(srrg2_core::PropertyFloat, flat_high,  "flat: min other eigenvalues [m^2]",                           1e-3f, nullptr);
    PARAM(srrg2_core::PropertyFloat, flat_ratio, "flat: max smallest/middle eigenvalue ratio",                  0.5f,  nullptr);
    PARAM(srrg2_core::PropertyFloat, cone_angle, "normal cone half angle around the plane normal [deg]",       60.f,  nullptr);
    PARAM(srrg2_core::PropertyFloat, zerr_max,   "max ratio of sideways normals / min ratio two sided",        0.2f,  nullptr);
    PARAM(srrg2_core::PropertyFloat, zgap_max,   "max thickness in z of a support [m]",                         0.6f,  nullptr);
    PARAM(srrg2_core::PropertyInt,   fill_holes, "hole fill passes in the support polygon: N passes, -1 until done, 0 off", 0, nullptr);

  protected:
    // [claudio/gg] li nominali de Aielli comuni ai due; quelli diversi li mette er costruttore der figlio
    MesherSupports() { param_normal_angle.setValue(60.f); }

    SupportParams supportParams() const {
      SupportParams p;
      p.min_points = param_min_points.constValue();
      p.res        = param_grid_res.constValue();
      p.low        = param_flat_low.constValue();
      p.high       = param_flat_high.constValue();
      p.ratio      = param_flat_ratio.constValue();
      p.cone_deg   = param_cone_angle.constValue();
      p.zerr       = param_zerr_max.constValue();
      p.zgap       = param_zgap_max.constValue();
      p.fill       = param_fill_holes.constValue();
      return p;
    }
  };

} // namespace kd_mesh
