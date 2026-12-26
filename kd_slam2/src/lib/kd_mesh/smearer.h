// [claudio/gg] lo smearer: chi c'ha er dato lo spalma, nessuno cerca. ogni scrittore (p, n, w), cella
//   de supporto o punto de foja, vota sull'angoli della BrickGrid entro 3 sigma: media pesata
//   (w x gauss) de n.(x - p). du' giri: prima se marcano e s'allocano li mattoni, poi se spalma.
#pragma once
#include <vector>
#include "kd_mesh/brick_grid.h"

namespace kd_mesh {

  struct Smearer {
    struct Writer { Eigen::Vector3f p, n; float w; };
    float sigma = 0.1f;
    std::vector<Writer> writers;

    void add(const Eigen::Vector3f& p, const Eigen::Vector3f& n, float w) {
      writers.push_back({p, n, w});
    }

    // [claudio] angoli de raggio pe' 3 sigma
    int half(float h) const;

    // [claudio/gg] marca, alloca e spalma; false si 3 sigma sfora B/2 voxel (la scatola esce max de un mattone)
    bool build(BrickGrid& grid) const;
  };

} // namespace kd_mesh
