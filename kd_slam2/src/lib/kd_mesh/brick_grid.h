// [claudio/gg] la griglia sparsa a mattoni: 8x8x8 angoli densi pe' mattone, statico, niente fantasia.
//   chiavi dei mattoni ordinate (x, y, z lessicografico = ordine de scansione pe' MC), i 26 vicini trovati
//   'na vorta sola. nun sa chi ce scrive ne' che ce sta scritto: (wd, w) pe' angolo e basta.
//   uso: mark(...) pe' tutti, allocate(), poi se scrive a indice.
#pragma once
#include <cstdint>
#include <vector>
#include <Eigen/Core>

namespace kd_mesh {

  

  struct BrickGrid {
    static constexpr int B = 8, B3 = B * B * B;
    struct Brick {
      int bx, by, bz;
      // [claudio/gg] vista 3x3x3: offset (ox, oy, oz) in -1..1 -> slot (ox+1)*9 + (oy+1)*3 + (oz+1),
      //   13 = se stesso, 26 - k = l'opposto de k; -1 = nun c'e'
      int nb[27];
      float wd[B3], w[B3];
    };

    // [claudio/gg] 20 bit pe' coordinata (offset 2^19: +-524288 cubi, a 4 cm so' +-20 km) + 2 bit d'avanzo
    static inline uint64_t packKey(int ix, int iy, int iz, int extra=0) {
      const int64_t offset = 1 << 19;
      uint64_t x = uint64_t(ix + offset) & 0xFFFFF;
      uint64_t y = uint64_t(iy + offset) & 0xFFFFF;
      uint64_t z = uint64_t(iz + offset) & 0xFFFFF;
      return (x << 42) | (y << 22) | (z << 2) | uint64_t(extra & 3);
    }

    static inline std::array<int, 4> unpackKey(uint64_t k) {
      const int64_t o = 1 << 19;
      return std::array<int, 4> {
        (int)(((k>>42)&0xFFFFF) - o),
        (int)(((k>>22)&0xFFFFF) - o),
        (int)(((k>>2)&0xFFFFF) - o),
        (int)(k&0x3)
      };
    }

    float h = 0.04f;                 // lato der cubo [m]
    std::vector<uint64_t> keys;      // ordinate dopo allocate, una pe' mattone
    std::vector<Brick> bricks;

    // [claudio/gg] l'angolo piu' basso della scatola intorno a p: floor(p/h) - half + 1
    void lowCorner(const Eigen::Vector3f& p, int half, int lo[3]) const;

    // [claudio/gg] marca li mattoni toccati dalla scatola (lo .. lo + 2 half - 1) intorno a p
    void mark(const Eigen::Vector3f& p, int half);

    // [claudio/gg] sort + unique delle chiavi, mattoni azzerati, vicini trovati (13 find, l'altri pe' simmetria)
    void allocate();

    // [claudio] indice der mattone (bx, by, bz), -1 si nun c'e' (ricerca binaria)
    int find(int bx, int by, int bz) const;

    // [claudio] indice der mattone per chiave, -1 si nun c'e' (ricerca binaria)
    int find(uint64_t brick_key) const;

    // [claudio] quanti angoli c'hanno peso
    size_t numCorners() const;
  };

} // namespace kd_mesh
