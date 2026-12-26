// [claudio/gg] er previewatore dai supporti (era -sg 3): pe' ogni supporto la griglia de elevazione in triangoli,
//   cuciture lungo le righe dei tagli (stesso taglio, lato opposto, quasi complanari: indice e lato, niente
//   ricerca), le foje grige come punti. a scelta la cucitura a celle de bordo (stitch, pe' vicinanza).
#pragma once
#include "kd_mesh/mesher_supports.h"

namespace kd_mesh {

  struct MesherPreview : public MesherSupports {
    // [claudio/gg] nominali de Aielli pe' la preview (ex -sg 3)
    MesherPreview() {
      param_max_points.setValue(50);
      param_min_points.setValue(5);
      param_grid_res.setValue(0.2f);
      param_fill_holes.setValue(3);
    }

    PARAM(srrg2_core::PropertyInt,   stitch,        "1 = also stitch border cells of different supports by proximity (kd on border cells) and zip them", 1, nullptr);
    PARAM(srrg2_core::PropertyFloat, stitch_radius, "stitch: search radius between border cell vertices [m] (~1.5 grid res)", 0.3f, nullptr);

  protected:
    bool meshImpl(Mesh& mesh, const std::vector<VPoint>& vpoints, const VTree& tree) override;
  };

} // namespace kd_mesh
