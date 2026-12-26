#include <algorithm>
#include <cmath>
#include "kd_mesh/brick_grid.h"
#include "kd_mesh/marching_cubes.h"

namespace kd_mesh {

  void BrickGrid::lowCorner(const Eigen::Vector3f& p, int half, int lo[3]) const {
    for (int d = 0; d < 3; ++d)
      lo[d] = int(std::floor(p(d) / h)) - half + 1;
  }

  // ------------------------------------------------------------------

  void BrickGrid::mark(const Eigen::Vector3f& p, int half) {
    int lo[3];
    lowCorner(p, half, lo);
    const int last = 2 * half - 1;  // [claudio/gg] 2 half angoli: l'urtimo e' lo + 2 half - 1
    for (int x = lo[0] >> 3; x <= (lo[0] + last) >> 3; ++x)
      for (int y = lo[1] >> 3; y <= (lo[1] + last) >> 3; ++y)
        for (int z = lo[2] >> 3; z <= (lo[2] + last) >> 3; ++z)
          keys.push_back(packKey(x, y, z));
  }

  // ------------------------------------------------------------------
  int BrickGrid::find(uint64_t k) const {
    auto it = std::lower_bound(keys.begin(), keys.end(), k);
    return (it != keys.end() && *it == k) ? int(it - keys.begin()) : -1;
  }

  int BrickGrid::find(int bx, int by, int bz) const {
    return find(packKey(bx, by, bz));
  }


  // ------------------------------------------------------------------

  void BrickGrid::allocate() {

    // --- chiavi uniche, mattoni azzerati
    std::sort(keys.begin(), keys.end());
    keys.erase(std::unique(keys.begin(), keys.end()), keys.end());
    bricks.resize(keys.size());
    for (size_t i = 0; i < keys.size(); ++i) {
      Brick& b = bricks[i];
      auto coords=unpackKey(keys[i]);
      b.bx = coords[0], b.by = coords[1], b.bz = coords[2];
      std::fill(b.wd, b.wd + B3, 0.f);
      std::fill(b.w, b.w + B3, 0.f);
      std::fill(b.nb, b.nb + 27, -1);
      b.nb[13] = int(i);
    }

    // --- vicini: [claudio/gg] se cerca solo la meta' positiva (k > 13); si A e' vicino mio a k,
    //     io so' vicino suo a 26 - k. er +z (k = 14) e' la chiave dopo, si c'e': manco la find
    for (size_t i = 0; i < bricks.size(); ++i) {
      Brick& b = bricks[i];
      for (int k = 14; k < 27; ++k) {
        int j;
        if (k == 14)
          j = (i + 1 < keys.size() && keys[i + 1] == packKey(b.bx, b.by, b.bz + 1)) ? int(i + 1) : -1;
        else
          j = find(b.bx + k / 9 - 1, b.by + (k / 3) % 3 - 1, b.bz + k % 3 - 1);
        if (j < 0) continue;
        b.nb[k] = j;
        bricks[j].nb[26 - k] = int(i);
      }
    }
  }

  // ------------------------------------------------------------------

  size_t BrickGrid::numCorners() const {
    size_t n = 0;
    for (const auto& b : bricks)
      for (int c = 0; c < B3; ++c) n += b.w[c] > 0;
    return n;
  }

} // namespace kd_mesh
