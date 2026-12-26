// [claudio/gg] er mescer facile: ventaglio intorno a ogni punto. vicini ner raggio co' normale compatibile,
//              ordinati pe' angolo sur piano tangente, trianguli tra consecutivi. niente griglia, niente campo.
#pragma once
#include "kd_mesh/mesher_base.h"

namespace kd_mesh {

  struct MesherFan : public MesherBase {
    PARAM(srrg2_core::PropertyFloat, radius,    "neighbor search radius [m]",                    0.3f,   nullptr);
    PARAM(srrg2_core::PropertyFloat, gap_angle, "max gap between consecutive fan neighbors [deg]", 180.f, nullptr);

  protected:
    bool meshImpl(Mesh& mesh, const std::vector<VPoint>& vpoints, const VTree& tree) override;
  };

} // namespace kd_mesh
