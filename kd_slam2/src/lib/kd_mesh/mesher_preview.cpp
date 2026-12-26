#include <algorithm>
#include <cmath>
#include <iostream>
#include <map>
#include "srrg_boss/serializable.h"
#include "kd_mesh/mesher_preview.h"
#include "kd_mesh/support_visit.h"
#include "kd_mesh/stitch.h"
#include "kd_slam/utils/time_utils.h"

namespace kd_mesh {

using V3 = Eigen::Vector3f;
using kd_slam::utils::getNow;
using kd_slam::utils::getDurationMs;

// [claudio] la griglia in frame mondo: un vertice a cella piena; quattro angoli du' triangoli, tre angoli uno
static std::vector<int32_t> emitGrid(Mesh& mesh, const Support& md, const uint8_t rgb[3]) {
  const Eigen::Isometry3f inv = md.proj.inverse();
  const Eigen::Matrix3f to_world = md.proj.linear().transpose(); // [claudio/gg] le normali de cella stanno ner frame der piano
  std::vector<int32_t> vidx(md.rows * md.cols, -1);
  for (int r = 0; r < md.rows; ++r)
    for (int c = 0; c < md.cols; ++c) {
      const auto& cell = md.cells[r * md.cols + c];
      if (cell.n == 0) continue;
      V3 local = md.lower_corner + V3((r + 0.5f) * md.res, (c + 0.5f) * md.res, cell.s_sum / cell.n);
      VPoint vp;
      vp.point = inv * local;
      vp.normal = to_world * cell.n_sum.normalized();
      vp.rgba[0] = rgb[0]; vp.rgba[1] = rgb[1]; vp.rgba[2] = rgb[2]; vp.rgba[3] = 255;
      vp.support_size = cell.n;
      if (cell.invented) {  // [claudio] cella tappata: piu' scura, support_size 0
        vp.rgba[0] /= 2; vp.rgba[1] /= 2; vp.rgba[2] /= 2;
        vp.support_size = 0;
      }
      vidx[r * md.cols + c] = mesh.vertices.size();
      mesh.vertices.push_back(vp);
    }
  for (int r = 0; r + 1 < md.rows; ++r)
    for (int c = 0; c + 1 < md.cols; ++c) {
      int32_t a = vidx[r * md.cols + c],       b = vidx[(r + 1) * md.cols + c];
      int32_t d = vidx[r * md.cols + c + 1],   x = vidx[(r + 1) * md.cols + c + 1];
      // [claudio/gg] quattro angoli: du' triangoli. tre angoli: er triangolo che c'e', cosi' er bordo
      //              della mesh passa sulle celle dell'anello (scalini compresi) e lo zipper ce s'attacca.
      const int nf = (a >= 0) + (b >= 0) + (d >= 0) + (x >= 0);
      if (nf < 3) continue;
      if (nf == 4) {
        mesh.triangles.push_back({a, b, d}); // x,y,z destrorso: la faccia guarda +z
        mesh.triangles.push_back({b, x, d});
        continue;
      }
      if (a < 0)      mesh.triangles.push_back({b, x, d});
      else if (b < 0) mesh.triangles.push_back({a, x, d});
      else if (d < 0) mesh.triangles.push_back({a, b, x});
      else            mesh.triangles.push_back({a, b, d});
    }
  return vidx;
}

// [claudio/gg] cuciture sulle righe. pe' ogni riga coperta de 'n supporto, la fila de vertici
//   lungo la riga: le celle piene a meno de 'na cella dalla riga, una sola pe' passo lungo la riga
//   (la piu' vicina), ordinate. in mondo, cor verso della traccia messo uguale pe' tutti.
struct RowRec {
  int cut, support;
  bool side;
  V3 n, axis;                   // normale der supporto e direzione della traccia, in mondo
  std::vector<int32_t> verts;   // vertici della mesh lungo la riga, ordinati
};

static void collectRows(std::vector<RowRec>& rows, const Mesh& mesh, const Support& md,
                        const std::vector<int32_t>& vidx, int support) {
  const Eigen::Isometry3f inv = md.proj.inverse();
  const float eps = md.res;
  for (const auto& seg : md.segments) {
    if (! seg.n_cells) continue;
    std::map<int, std::pair<float, int32_t>> best;  // passo lungo la riga -> (distanza, vertice)
    for (int r = 0; r < md.rows; ++r)
      for (int c = 0; c < md.cols; ++c) {
        const int32_t v = vidx[r * md.cols + c];
        if (v < 0) continue;
        const V3 q(md.lower_corner.x() + (r + 0.5f) * md.res, md.lower_corner.y() + (c + 0.5f) * md.res, 0);
        const V3 dq = q - seg.p0;
        const float d = std::fabs(dq.x() * seg.dir.y() - dq.y() * seg.dir.x());
        if (d > eps) continue;
        const int k = int(std::floor(dq.dot(seg.dir) / md.res));
        auto it = best.find(k);
        if (it == best.end() || d < it->second.first) best[k] = {d, v};
      }
    if (best.size() < 2) continue;
    RowRec rec;
    rec.cut = seg.split_idx;
    rec.support = support;
    rec.side = seg.side;
    rec.n = inv.linear() * V3(0, 0, 1);
    rec.axis = inv.linear() * seg.dir;
    int m = 0;  // [claudio] verso canonico: la componente piu' grossa positiva
    rec.axis.cwiseAbs().maxCoeff(&m);
    const bool flip = rec.axis(m) < 0;
    if (flip) rec.axis = -rec.axis;
    for (const auto& kv : best) rec.verts.push_back(kv.second.second);
    if (flip) std::reverse(rec.verts.begin(), rec.verts.end());
    rows.push_back(std::move(rec));
  }
}

// [claudio/gg] pe' ogni taglio, le coppie (lato 0, lato 1) quasi complanari, vicine e che se sovrappongono
//   lungo la traccia: zipper tra le due file sur tratto comune (diagonale piu' corta, come quello de prima).
static void zipRows(Mesh& mesh, const std::vector<RowRec>& rows, float res) {
  const float min_cos = 0.94f;     // [claudio] quasi complanari: ~20 gradi
  const float max_gap = 3 * res;   // [claudio] distanza massima tra le due file, de traverso alla traccia
  auto vpos = [&](int32_t v) -> const V3& { return mesh.vertices[v].point; };
  auto emit = [&](int32_t a, int32_t b, int32_t c) {
    if (a == b || b == c || a == c) return 0;
    V3 n = (vpos(b) - vpos(a)).cross(vpos(c) - vpos(a));
    V3 ref = mesh.vertices[a].normal + mesh.vertices[b].normal + mesh.vertices[c].normal;
    if (n.dot(ref) < 0) std::swap(b, c);
    mesh.triangles.push_back({a, b, c});
    return 1;
  };
  std::map<int, std::vector<int>> by_cut;
  for (size_t i = 0; i < rows.size(); ++i) by_cut[rows[i].cut].push_back(i);
  size_t n_pairs = 0, n_tri = 0, n_far = 0, n_tilted = 0;
  for (const auto& kv : by_cut) {
    const auto& ids = kv.second;
    for (int ia : ids)
      for (int ib : ids) {
        const RowRec& A = rows[ia];
        const RowRec& B = rows[ib];
        if (A.side || ! B.side) continue;                    // A dar lato 0, B dar lato 1
        if (std::fabs(A.n.dot(B.n)) < min_cos) { ++n_tilted; continue; }
        const V3 ax = A.axis;
        auto t = [&](int32_t v) { return vpos(v).dot(ax); };
        const float lo = std::max(t(A.verts.front()), t(B.verts.front()));
        const float hi = std::min(t(A.verts.back()), t(B.verts.back()));
        if (hi <= lo) continue;
        std::vector<int32_t> ra, rb;
        for (int32_t v : A.verts) if (t(v) >= lo - res && t(v) <= hi + res) ra.push_back(v);
        for (int32_t v : B.verts) if (t(v) >= lo - res && t(v) <= hi + res) rb.push_back(v);
        if (ra.empty() || rb.empty() || ra.size() + rb.size() < 3) continue;
        V3 ca = V3::Zero(), cb = V3::Zero();
        for (int32_t v : ra) ca += vpos(v);
        for (int32_t v : rb) cb += vpos(v);
        V3 off = ca / ra.size() - cb / rb.size();
        off -= ax * off.dot(ax);
        if (off.norm() > max_gap) { ++n_far; continue; }
        ++n_pairs;
        size_t i = 0, j = 0;
        while (i + 1 < ra.size() || j + 1 < rb.size()) {
          bool step_a;
          if (i + 1 >= ra.size()) step_a = false;
          else if (j + 1 >= rb.size()) step_a = true;
          else step_a = (vpos(ra[i + 1]) - vpos(rb[j])).squaredNorm() <= (vpos(rb[j + 1]) - vpos(ra[i])).squaredNorm();
          if (step_a) { n_tri += emit(ra[i], ra[i + 1], rb[j]); ++i; }
          else        { n_tri += emit(ra[i], rb[j + 1], rb[j]); ++j; }
        }
      }
  }
  std::cerr << "row seams: rows " << rows.size() << "  pairs " << n_pairs << "  triangles " << n_tri
            << "  skipped tilted " << n_tilted << "  skipped far " << n_far << std::endl;
}

bool MesherPreview::meshImpl(Mesh& mesh, const std::vector<VPoint>& vpoints, const VTree& tree) {
  SupportParams params = supportParams();
  const bool do_stitch = param_stitch.constValue() != 0;
  StitchTable stitch;
  std::vector<RowRec> rows;
  int n_support = 0;
  size_t n_rows = 0;
  const VPoint* pts = tree._points_ptr;

  auto on_support = [&](Support& sup, const std::vector<Support::Cut>& cuts) {
    uint32_t h = uint32_t(sup.idx) * 2654435761u; // [claudio] colore a caso ma fisso pe' nodo
    uint8_t rgb[3] = {uint8_t(64 + (h & 127)),
                      uint8_t(64 + ((h >> 8) & 127)),
                      uint8_t(64 + ((h >> 16) & 127))};
    
    std::vector<int32_t> vidx = emitGrid(mesh, sup, rgb);
    if (do_stitch)
      stitch.add(sup, borderLoops(sup), vidx);
    n_rows += sup.segments.size();
    collectRows(rows, mesh, sup, vidx, n_support);
    ++n_support;
  };

  auto on_grey = [&](int idx, size_t s, size_t e) {
    for (size_t i = s; i < e; ++i) {
      VPoint vp = pts[i];
      vp.rgba[0] = vp.rgba[1] = vp.rgba[2] = 128;
      vp.rgba[3] = 255;
      mesh.vertices.push_back(vp);
    }
  };
  auto t0 = getNow();
  printStats(visitSupports(tree, params, on_support, on_grey));
  std::cerr << "mesher_preview: visit + grids [" << getDurationMs(t0) << " ms]" << std::endl;
  std::cerr << "mesher_preview: rows " << n_rows << "  vertices " << mesh.vertices.size()
            << "  grid triangles " << mesh.triangles.size() << std::endl;
  t0 = getNow();
  zipRows(mesh, rows, params.res);
  std::cerr << "mesher_preview: row seams [" << getDurationMs(t0) << " ms]" << std::endl;
  if (do_stitch) {
    t0 = getNow();
    stitch.match(mesh, param_stitch_radius.constValue());
    stitch.zip(mesh);
    std::cerr << "mesher_preview: stitch [" << getDurationMs(t0) << " ms]" << std::endl;
  }
  return true;
}

// [claudio/gg] la factory: er previewatore se registra da solo quanno se carica la lib
void __attribute__((constructor)) registerMesherPreview() {
  BOSS_REGISTER_CLASS(MesherPreview);
}

} // namespace kd_mesh
