// [claudio/gg] er voxelizzatore dei VPoint: dichiarazione, er corpo sta in voxelize.cpp.
#pragma once
#include <vector>
#include "kd_mesh/vpoint_tree.h"

namespace kd_mesh {
  // [claudio/gg] voxelizzatore mini: chiave floor(p/res) 3D, gruppi per normale, media dei punti, somma delle normali normalizzata.
  //              serve a schiaccia' li strati dello stesso muro visto da piu' KF. res <= 0: nun fa gnente.
  //              medie pesate cor peso (support_size), er punto che esce c'ha la somma dei pesi.
  void voxelize(std::vector<VPoint>& vpoints, float res, float cos_normal);

} // namespace kd_mesh
