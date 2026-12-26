#include <algorithm>
#include <cmath>
#include <limits>
#include <Eigen/Eigenvalues>
#include "kd_mesh/support.h"

namespace kd_mesh {

  using V3 = Eigen::Vector3f;

  // [claudio] media e autosistema dar range contiguo der nodo
  // [claudio/gg] soje morbide: piatto si lo spessore e' fino, er piano e' largo e er rapporto e' basso
  void Support::fillStats(const VPoint* pts, size_t s, size_t e, const SupportParams& p) {
    V3 m = V3::Zero();
    for (size_t i = s; i < e; ++i) m += pts[i].point;
    m /= float(e - s);
    Eigen::Matrix3f cov = Eigen::Matrix3f::Zero();
    for (size_t i = s; i < e; ++i) { V3 d = pts[i].point - m; cov += d * d.transpose(); }
    cov /= float(e - s);
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> es(cov); // crescenti: col(0) e' la normale
    mean = m;
    eigenvalues = es.eigenvalues();
    eigenvectors = es.eigenvectors();
    idx_start = s;
    idx_end = e;
    const auto& ev = eigenvalues;
    is_flat = ev(0) < p.low && ev(1) > p.high && ev(2) > p.high && ev(0) / ev(1) < p.ratio;
  }

  bool Support::computeSupport(const VPoint* points, float res_, float zerr_max, float zgap_max, float ncos) {
    // extract projection.
    wp.linear() = eigenvectors;
    if (wp.linear().determinant() < 0) {
      wp.linear().col(2) *= -1;     // giri x: z resta quella giusta
    }
    wp.translation() = mean;
    if (! is_flat)
      return false;

    res = res_; // resolution
    proj = wp.inverse();

    // some stat test
    int num_zup = 0;
    int num_zdw = 0;
    int num_zerr = 0;
    int num_points = idx_end - idx_start;
    for (auto i = idx_start; i < idx_end; ++i) {
      float e = points[i].normal.dot(eigenvectors.col(0));
      if (e > ncos) {
        ++num_zup;
        continue;
      }
      if (e < -ncos) {
        ++num_zdw;
        continue;
      }
      ++num_zerr;
    }

    float zerr_ratio = (float)num_zerr / (float)num_points;
    if (zerr_ratio > zerr_max) {
      is_normal_broken = true;
      return false;
    }

    float zup_ratio = (float)num_zup / (float)num_points;
    float zdw_ratio = (float)num_zdw / (float)num_points;
    float zgap = std::min(zup_ratio, zdw_ratio);
    if (zgap > zerr_max) {
      is_two_sided = true;
      return false;
    }
    is_flipped = (num_zup < num_zdw);

    Eigen::Matrix3f flipper;
    if (is_flipped) {
      flipper << 0, 1, 0,
        0, 0, -1,
        -1, 0, 0;
    } else {
      flipper << 0, 1, 0,
        0, 0, 1,
        1, 0, 0;
    }
    // lowers evec is first, move to the end
    proj.translation() = flipper * proj.translation();
    proj.linear() = flipper * proj.linear();

    // for each point, compute the projection and the bounding box
    std::vector<VPoint> projected_points;
    projected_points.reserve(idx_end - idx_start);
    V3 lower;
    lower.fill(std::numeric_limits<float>::max());
    V3 upper;
    upper.fill(-std::numeric_limits<float>::max());
    for (auto i = idx_start; i < idx_end; ++i) {
      VPoint pp = points[i];
      pp.point = proj * points[i].point;
      pp.normal = proj.linear() * points[i].normal;
      lower = lower.cwiseMin(pp.point);
      upper = upper.cwiseMax(pp.point);
      projected_points.push_back(pp);
    }
    // compute the grid size
    lower_corner = lower;
    if (upper.z() - lower.z() > zgap_max) {
      is_zcluttered = true;
      return false;
    }

    float ires = 1. / res;
    V3 span = (upper - lower) * ires;
    rows = span(0) + 1;
    cols = span(1) + 1;
    cells.assign(rows * cols, Cell());

    // final projection to get the extent
    for (auto& pp : projected_points) {
      V3 pgrid = pp.point - lower;
      int r = (int)(pgrid.x() * ires);
      int c = (int)(pgrid.y() * ires);
      cells[r * cols + c].add(pgrid.z(), pp.normal, pp.support_size);
    }
    is_surface = true;
    return true;
  }

  void Support::findSegments(float min_sin, float eps, const std::vector<Cut>& cuts) {
    segments.clear();
    if (! is_surface)
      return;
    // in mesh coordinates
    V3 n(0, 0, 1);

    auto labelSegment = [&](Segment& seg, const Cut& cut) -> bool {
      V3 on = proj.linear() * cut.direction;
      V3 op = proj * cut.mean;
      seg.split_idx = cut.idx;
      seg.surf_idx = idx;
      seg.side = cut.direction.dot(mean - cut.mean) > 0;
      seg.dir = n.cross(on);
      if (fabs(seg.dir.norm()) < min_sin)
        return false;
      seg.dir.normalize();
      Eigen::Matrix<float, 2, 3> A;
      A.row(0) = n.transpose();
      A.row(1) = on.transpose();
      Eigen::Matrix<float, 2, 1> b;
      b(0, 0) = 0;
      b(1, 0) = on.dot(op);
      // could be simplified
      seg.p0 = A.transpose() * (A * A.transpose()).inverse() * b;

      // [claudio] la riga contro er supporto: celle piene vicine alla riga (in xy), proiettate sulla riga
      seg.s_start = std::numeric_limits<float>::max();
      seg.s_end = -std::numeric_limits<float>::max();
      seg.n_cells = 0;
      for (int r = 0; r < rows; ++r)
        for (int c = 0; c < cols; ++c) {
          if (! cells[r * cols + c].n)
            continue;
          V3 q(lower_corner.x() + (r + 0.5) * res, lower_corner.y() + (c + 0.5) * res, 0);
          V3 dq = q - seg.p0;
          float d = fabs(dq.x() * seg.dir.y() - dq.y() * seg.dir.x()); // distanza 2D dalla riga
          if (d > eps)
            continue;
          float t = dq.dot(seg.dir);
          seg.s_start = std::min(seg.s_start, t);
          seg.s_end = std::max(seg.s_end, t);
          ++seg.n_cells;
        }
      return true;
    };

    for (const auto& cut : cuts) {
      Segment seg;
      if (labelSegment(seg, cut))
        segments.push_back(seg);
    }
  }

  // [claudio/gg] parti dar rettangolo della griglia e lo sforbici co' 'na riga alla vorta. se tiene la parte
  //   dove sta l'origine der frame, cioe' la media der supporto, cosi' nun conta er segno de direction().
  //   va chiamata dopo findSegments.
  void Support::findPolygon(float margin) {
    polygon.clear();
    if (! is_surface)
      return;
    const Vector2 lo = Vector2(lower_corner.x(), lower_corner.y()) - Vector2(margin, margin);
    const Vector2 hi = Vector2(lower_corner.x() + rows * res, lower_corner.y() + cols * res) + Vector2(margin, margin);
    polygon = {{lo, -1}, {Vector2(hi.x(), lo.y()), -1}, {hi, -1}, {Vector2(lo.x(), hi.y()), -1}};
    std::vector<PolyVertex> clipped;
    for (size_t k = 0; k < segments.size() && ! polygon.empty(); ++k) {
      const auto& seg = segments[k];
      const Vector2 p0(seg.p0.x(), seg.p0.y());
      Vector2 m(-seg.dir.y(), seg.dir.x());  // normale 2D della riga
      if (m.dot(-p0) < 0)                    // girata verso l'origine: se tiene g>=0
        m = -m;
      auto g = [&](const Vector2& x) { return m.dot(x - p0); };
      clipped.clear();
      const int N = polygon.size();
      for (int i = 0; i < N; ++i) {
        const PolyVertex& vi = polygon[i];
        const PolyVertex& vj = polygon[(i + 1) % N];
        const float gi = g(vi.p), gj = g(vj.p);
        if (gi >= 0)
          clipped.push_back(vi);
        if ((gi >= 0) != (gj >= 0)) {
          const Vector2 x = vi.p + (gi / (gi - gj)) * (vj.p - vi.p);
          // dentro -> fori: da qui ar prossimo se cammina sulla riga k; fori -> dentro: resta er lato vecchio
          clipped.push_back({x, gi >= 0 ? int(k) : vi.seg});
        }
      }
      std::swap(polygon, clipped);
    }
  }

  // [claudio/gg] le celle vote che cascano dentro er poligono se riempiono co' la media dei vicini pieni
  //   (8-vicini, almeno 2), a passate; poi 3 passate de media sulle sole celle tappate. z e normali.
  //   ogni passata magna 'n anello de celle: co' max_passes > 0 se chiudono solo li buchi piccoli.
  int Support::fillHoles(int max_passes) {
    const int R = rows, C = cols;
    const int N = polygon.size();
    if (N < 3)
      return 0;

    // vera se sta drento al poligono
    // se sta fora non se nventamo gnente
    auto inside = [&](int r, int c) {
      const Eigen::Vector2f q(lower_corner.x() + (r + 0.5f) * res, lower_corner.y() + (c + 0.5f) * res);
      int pos = 0, neg = 0;
      for (int i = 0; i < N; ++i) {
        const Eigen::Vector2f a = polygon[i].p, b = polygon[(i + 1) % N].p;
        const float x = (b - a).x() * (q - a).y() - (b - a).y() * (q - a).x();
        pos += x > 0; neg += x < 0;
      }
      return ! (pos && neg);
    };

    // celle vote drento al supporto
    std::vector<char> todo(R * C, 0);
    for (int r = 0; r < R; ++r)
      for (int c = 0; c < C; ++c)
        todo[r * C + c] = cells[r * C + c].n == 0 && inside(r, c);

    // fa la media dei vicini e te rirorna quanti hanno votato
    auto average = [&](int r, int c, float& z, V3& n) {
      int k = 0;
      z = 0; n.setZero();
      for (int dr = -1; dr <= 1; ++dr)
        for (int dc = -1; dc <= 1; ++dc) {
          const int rr = r + dr, cc = c + dc;
          if ((! dr && ! dc) || rr < 0 || rr >= R || cc < 0 || cc >= C) continue;
          const auto& nb = cells[rr * C + cc];
          if (! nb.n) continue;
          z += nb.s_sum / nb.n;
          n += nb.n_sum.normalized();
          ++k;
        }
      if (k) z /= k;
      return k;
    };
    
    int n_filled = 0;
    struct Fill { int i; float z; V3 n; };
    std::vector<Fill> fills;
    for (int pass = 0; max_passes <= 0 || pass < max_passes; ++pass) {
      bool changed = false;
      fills.clear();
      for (int r = 0; r < R; ++r)
        for (int c = 0; c < C; ++c) {
          if (! todo[r * C + c]) continue;
          float z; V3 n;
          if (average(r, c, z, n) >= 2) fills.push_back({r * C + c, z, n});
        }
      for (const auto& f : fills) {  // [claudio] chi se riempie mo nun conta pe' 'sta passata
        auto& cell = cells[f.i];
        cell.n = 1; cell.s_sum = f.z; cell.s = f.z; cell.n_sum = f.n.normalized();
        todo[f.i] = 0;
        cell.invented = true;
        ++n_filled;
        changed = true;
      }
      if (! changed) break;
    }

    // convolution, 3 passes
    for (int pass = 0; pass < 3; ++pass) {
      fills.clear();
      for (int r = 0; r < R; ++r)
        for (int c = 0; c < C; ++c) {
          if (! cells[r * C + c].invented)
            continue;
          
          float z; V3 n;
          if (average(r, c, z, n))
            fills.push_back({r * C + c, z, n});
        }
      for (const auto& f : fills) {
        auto& cell = cells[f.i];
        cell.s_sum = f.z; cell.s = f.z; cell.n_sum = f.n.normalized();
      }
    }
    return n_filled;
  }

} // namespace kd_mesh
