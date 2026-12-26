#pragma once
#include <iostream>
#include "kd_io/vpoints_ply_file_.h"

namespace kd_io {

  // [claudio/gg] caca un vettore de VPoint (e si ce stanno li trianguli, indici nei vpoints, antiorari) in un ply.
  //              formato: vedi VPointsPlyFile_.
  template <typename VPoint_>
  bool writeVPointsPLY(const std::string& filename, const std::vector<VPoint_>& vpoints,
                       const std::vector<PlyFace>& triangles = {}) {
    VPointsPlyFile_<VPoint_> ply(filename);
    if (! ply.good()) {
      std::cerr << "writeVPointsPLY| cannot open " << filename << std::endl;
      return false;
    }
    for (const auto& vp : vpoints)
      ply.append(vp);
    for (const auto& t : triangles)
      ply.append(t);
    return ply.close();
  }

} // namespace kd_io
