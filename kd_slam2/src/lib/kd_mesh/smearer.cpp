#include <cmath>
#include <iostream>
#include "kd_mesh/smearer.h"
#include "kd_slam/utils/time_utils.h"

namespace kd_mesh {

  using kd_slam::utils::getNow;
  using kd_slam::utils::getDurationMs;

  int Smearer::half(float h) const {
    return int(std::ceil(3 * sigma / h));
  }

  // ------------------------------------------------------------------
  // [claudio/gg] FExp: la gauss de 'no scrittore sur reticolo, fattorizzata pe' asse.
  //   col corner j = f + j0 + i e p/h = f + t:
  //   exp(-c (j0 + i - t)^2) = exp(-c (j0 + i)^2) * exp(2 c t)^i * exp(-c (t^2 - 2 t j0))
  //                            ---- T[i] ----     --- E^i ---    ---- A, uno pe' tutti l'assi ----
  //   c = h^2 / (2 sigma^2). T fisso, E una exp pe' asse, A una pe' scrittore: 4 exp in tutto.
  //   uso: init(p, n, w) pe' scrittore, poi query(ix, iy, iz) sull'angoli.
  // ------------------------------------------------------------------
  struct FExp {
    static constexpr int B = BrickGrid::B;

    // --- fissi, dati griglia e sigma
    int n;           // corner pe' asse (2 hf)
    int j0;          // er primo, relativo a floor(p/h)
    float h, c, cutoff2;
    float T[B];

    // --- de 'no scrittore, da init
    int f[3];        // floor(p/h): er corner i dell'asse d e' f[d] + j0 + i
    float t[3];      // p/h - f
    float nrm[3];    // normale
    float wa;        // w * A
    float g[3][B];   // T[i] * E^i: accesso a caso, quindi E^i fatto prima, in fila

    FExp(float h_, float sigma, int hf) :
      n(2 * hf), j0(1 - hf), h(h_), c(h_ * h_ / (2 * sigma * sigma)), cutoff2(9 * sigma * sigma) {
      for (int i = 0; i < n; ++i)
        T[i] = std::exp(-c * float((j0 + i) * (j0 + i)));
    }

    void init(const Eigen::Vector3f& p, const Eigen::Vector3f& n_, float w) {
      float a_arg = 0;
      for (int d = 0; d < 3; ++d) {
        const float q = p(d) / h;
        f[d] = int(std::floor(q));
        t[d] = q - f[d];
        nrm[d] = n_(d);
        a_arg += c * (t[d] * t[d] - 2 * t[d] * j0);
        const float E = std::exp(2 * c * t[d]);
        float Ei = 1;
        for (int i = 0; i < n; ++i) {
          g[d][i] = T[i] * Ei;
          Ei *= E;
        }
      }
      wa = w * std::exp(-a_arg);
    }

    // [claudio] corner - p lungo l'asse d
    float dd(int d, int i) const { return (j0 + i - t[d]) * h; }

    // [claudio/gg] dx^2 + dy^2: si sfora, tutta la colonna in z sta fori dalla sfera
    bool outsideXY(int ix, int iy) const {
      const float dx = dd(0, ix), dy = dd(1, iy);
      return dx * dx + dy * dy > cutoff2;
    }

    // [claudio/gg] false si fori dalla sfera; w = peso, wd = w * n.(corner - p)
    bool query(int ix, int iy, int iz, float& w, float& wd) const {
      const float dx = dd(0, ix), dy = dd(1, iy), dz = dd(2, iz);
      if (dx * dx + dy * dy + dz * dz > cutoff2)
        return false;
      w = wa * g[0][ix] * g[1][iy] * g[2][iz];
      wd = w * (nrm[0] * dx + nrm[1] * dy + nrm[2] * dz);
      return true;
    }
  };

  // ------------------------------------------------------------------

  bool Smearer::build(BrickGrid& grid) const {
    constexpr int B = BrickGrid::B;
    const float h = grid.h;
    const int hf = half(h);

    // [claudio/gg] +-hf in un mattone da B: se esce de uno ar massimo, quindi la vista 3x3x3 basta
    if (hf > B / 2) {
      std::cerr << "smearer: 3 sigma is more than " << B / 2 << " voxels, raise the cube size or lower sigma" << std::endl;
      return false;
    }

    // ------------------------------------------------------------------
    // giro 1: mattoni toccati dalla scatola de ogni scrittore
    // ------------------------------------------------------------------
    auto t0 = getNow();
    for (const auto& wr : writers)
      grid.mark(wr.p, hf);
    grid.allocate();
    std::cerr << "smearer: writers " << writers.size() << "  bricks " << grid.bricks.size()
              << "  mark + allocate [" << getDurationMs(t0) << " ms]" << std::endl;

    // ------------------------------------------------------------------
    // giro 2: se spalma
    // ------------------------------------------------------------------
    t0 = getNow();
    FExp fexp(h, sigma, hf);
    const int n = fexp.n, j0 = fexp.j0;

    // la vista 3x3x3 cor coglione ar centro: er mattone de floor(p/h) c'e' de sicuro (l'ha marcato mark)
    // cachata: scrittori in fila de albero, er mattone de prima e' quasi sempre lo stesso
    uint64_t prev_key = 1ull << 63;
    int brick_idx = -1;
    const int* view = 0;

    for (const auto& wr : writers) {
      fexp.init(wr.p, wr.n, wr.w);
      const int* f = fexp.f;

      const uint64_t brick_key = BrickGrid::packKey(f[0] >> 3, f[1] >> 3, f[2] >> 3);
      if (brick_idx < 0 || prev_key != brick_key) {
        prev_key = brick_key;
        brick_idx = grid.find(brick_key);
        view = grid.bricks[brick_idx].nb;
      }

      // ritorna l'offset (+1) del brick che contiene l'indice globale gi
      // d direzione (asse)
      // il brick in cui cade p sta in mezzo.
      // il +1 serve a gestire i negativi
      auto slot = [&](int d, int gi) {
        return (gi >> 3) - (f[d] >> 3) + 1;
      };  // -1..1 -> 0..2

      // spalma sull'angoli dentro la sfera; [claudio] er lavoro de riga fori dar giro de z
      for (int ix = 0; ix < n; ++ix) {
        const int gx = f[0] + j0 + ix;
        const int sx = slot(0, gx) * 9, cx = (gx & 7) * B * B;
        for (int iy = 0; iy < n; ++iy) {
          if (fexp.outsideXY(ix, iy)) continue;
          const int gy = f[1] + j0 + iy;
          const int sxy = sx + slot(1, gy) * 3, cxy = cx + (gy & 7) * B;
          for (int iz = 0; iz < n; ++iz) {
            float w, wd;
            if (! fexp.query(ix, iy, iz, w, wd)) continue;
            const int gz = f[2] + j0 + iz;
            BrickGrid::Brick& b = grid.bricks[view[sxy + slot(2, gz)]];
            const int cell = cxy + (gz & 7);
            b.wd[cell] += wd;
            b.w[cell] += w;
          }
        }
      }
    }
    std::cerr << "smearer: splat [" << getDurationMs(t0) << " ms]" << std::endl;
    return true;
  }

} // namespace kd_mesh
