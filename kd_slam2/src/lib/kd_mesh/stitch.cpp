#include <iostream>
#include <limits>
#include <set>
#include <unordered_map>
#include "kd_mesh/stitch.h"
// [claudio/gg] l'arbero delle celle de bordo s'istanzia qua, implicito, solo pe' BorderCell
#include "kd_slam/utils/geometry_3d_impl_.h"
#include "kd_slam/tree/tree_impl_.h"
#include "kd_slam/tree/tree_cpu_impl_.h"

namespace kd_mesh {

  using V3 = Eigen::Vector3f;

  // [claudio/gg] la cella de bordo come punto: er vertice suo, e l'annotazione (supporto, cella) ce viaggia
  //              dentro, cosi' quando l'arbero permuta nun se perde de chi e'.
  struct BorderCell {
    Eigen::Vector3f point, normal;
    int support, cell;
  };

  struct BorderCellTraits {
    using PointType  = BorderCell;
    using VectorType = Eigen::Vector3f;
    using Scalar     = float;
    static constexpr int Dim = 3;
    using GeometryTraits = geometry::GeometryTraits_<Dim, Scalar>;
    static constexpr bool HasTimestamp = false;
    static inline const VectorType& coordinates(const PointType& p) { return p.point; }
    static inline VectorType& coordinates(PointType& p) { return p.point; }
    static inline const VectorType& normal(const PointType& p) { return p.normal; }
    static inline VectorType& normal(PointType& p) { return p.normal; }
  };

  using BNode   = kd_slam::Node_<BorderCellTraits>;
  using BTree   = kd_slam::TreeCPU_<kd_slam::Tree_<BNode>>;
  using BPolicy = kd_slam::CountLeafPolicy_<BNode>;

  std::vector<std::vector<int>> borderLoops(const Support& md) {
    const int R = md.rows, C = md.cols, VC = C + 1;  // vertici der reticolo: (R+1) x (C+1)
    auto filled = [&](int r, int c) { return r >= 0 && r < R && c >= 0 && c < C && md.cells[r * C + c].n > 0; };
    struct Edge { int from, to, cell; bool used; };
    std::vector<Edge> edges;
    std::unordered_multimap<int, int> out;  // vertice -> spigoli che partono da li'
    auto add = [&](int r0, int c0, int r1, int c1, int cell) {
      out.insert({r0 * VC + c0, int(edges.size())});
      edges.push_back({r0 * VC + c0, r1 * VC + c1, cell, false});
    };
    for (int r = 0; r < R; ++r)
      for (int c = 0; c < C; ++c) {
        if (! filled(r, c)) continue;
        const int cell = r * C + c;
        if (! filled(r, c - 1)) add(r, c, r + 1, c, cell);              // sotto  (y-)
        if (! filled(r + 1, c)) add(r + 1, c, r + 1, c + 1, cell);      // destra (x+)
        if (! filled(r, c + 1)) add(r + 1, c + 1, r, c + 1, cell);      // sopra  (y+)
        if (! filled(r - 1, c)) add(r, c + 1, r, c, cell);              // mancina (x-)
      }
    std::vector<std::vector<int>> loops;
    for (size_t e0 = 0; e0 < edges.size(); ++e0) {
      if (edges[e0].used) continue;
      std::vector<int> loop;
      int e = e0;
      while (e >= 0) {
        edges[e].used = true;
        if (loop.empty() || loop.back() != edges[e].cell)
          loop.push_back(edges[e].cell);

        int next = -1;
        auto range = out.equal_range(edges[e].to);
        for (auto it = range.first; it != range.second; ++it)
          if (! edges[it->second].used) { next = it->second; break; }
        e = next;
      }
      if (loop.size() > 1 && loop.front() == loop.back()) loop.pop_back();
      loops.push_back(loop);
    }
    return loops;
  }

  // [claudio] er supporto novo: celle de bordo dagli anelli
  void StitchTable::add(const Support& md, const std::vector<std::vector<int>>& loops, const std::vector<int32_t>& vidx) {
    StitchSupport sup;
    sup.vidx = vidx;
    sup.border.assign(md.rows * md.cols, 0);
    sup.matched.assign(md.rows * md.cols, 0);
    sup.partner_sup.assign(md.rows * md.cols, -1);
    sup.partner_cell.assign(md.rows * md.cols, -1);
    sup.partner_d2.assign(md.rows * md.cols, std::numeric_limits<float>::max());
    sup.loops = loops;
    sup.loop_of.assign(md.rows * md.cols, -1);
    sup.loop_pos.assign(md.rows * md.cols, -1);
    for (size_t l = 0; l < loops.size(); ++l)
      for (size_t k = 0; k < loops[l].size(); ++k) {
        sup.loop_of[loops[l][k]] = l;
        sup.loop_pos[loops[l][k]] = k;
      }
    for (const auto& l : loops)
      for (int c : l) sup.border[c] = 1;
    supports.push_back(std::move(sup));
  }

  // [claudio/gg] l'arbero sulle sole celle de bordo (er vertice suo), e da ogni cella searchFull li':
  //              compagno = cella de bordo de n'antro supporto, la piu' vicina. le celle accoppiate
  //              (tutte e due le parti) se colorano de verde.
  void StitchTable::match(Mesh& mesh, float radius) {
    std::vector<BorderCell> cells;
    for (int sid = 0; sid < int(supports.size()); ++sid) {
      const auto& sup = supports[sid];
      for (size_t c = 0; c < sup.border.size(); ++c)
        if (sup.border[c] && sup.vidx[c] >= 0)
          cells.push_back({mesh.vertices[sup.vidx[c]].point, mesh.vertices[sup.vidx[c]].normal, sid, int(c)});
    }
    BPolicy policy;
    policy.max_points = 10;
    BTree tree(cells, policy);  // [claudio] permuta cells, l'annotazione viaggia dentro
    std::vector<size_t> found;
    std::set<std::pair<int, int>> pairs;
    for (const auto& ci : cells) {
      found.clear();
      tree.searchFull(found, ci.point, radius);
      auto& si = supports[ci.support];
      for (size_t j : found) {
        const auto& cj = cells[j];
        if (cj.support == ci.support) continue;
        si.matched[ci.cell] = 1;
        supports[cj.support].matched[cj.cell] = 1;
        const float d2 = (ci.point - cj.point).squaredNorm();
        if (d2 < si.partner_d2[ci.cell]) {
          si.partner_d2[ci.cell] = d2;
          si.partner_sup[ci.cell] = cj.support;
          si.partner_cell[ci.cell] = cj.cell;
          pairs.insert({std::min(cj.support, ci.support), std::max(cj.support, ci.support)});
        }
      }
    }
    size_t n_border = 0, n_matched = 0;
    for (auto& sup : supports)
      for (size_t c = 0; c < sup.border.size(); ++c) {
        if (! sup.border[c]) continue;
        ++n_border;
        if (! sup.matched[c]) continue;
        ++n_matched;
        if (sup.vidx[c] < 0) continue;
        auto& vp = mesh.vertices[sup.vidx[c]];
        vp.rgba[0] = 0; vp.rgba[1] = 255; vp.rgba[2] = 0;
      }
    std::cerr << "stitch: border cells " << cells.size() << " (with vertex) / " << n_border
              << "  matched cells " << n_matched << "  support pairs " << pairs.size() << std::endl;
  }

  // [claudio/gg] cuciture, passo 2: lo zipper. pe' ogni anello de A, i tratti de celle consecutive
  //   cor compagno ner medesimo B (solo A < B, senno' se cuce du' vorte). la fila de B e' quella dei
  //   compagni, ner giro de A, doppioni de fila levati. se avanza sulla fila che da' la diagonale piu'
  //   corta; ogni triangolo se gira d'accordo colle normali dei vertici sua.
  void StitchTable::zip(Mesh& mesh) {
    size_t n_tri = 0, n_corners = 0;
    auto vpos = [&](int32_t v) -> const V3& { return mesh.vertices[v].point; };
    auto emit = [&](int32_t a, int32_t b, int32_t c) {
      if (a < 0 || b < 0 || c < 0 || a == b || b == c || a == c) return;
      V3 n = (vpos(b) - vpos(a)).cross(vpos(c) - vpos(a));
      V3 ref = mesh.vertices[a].normal + mesh.vertices[b].normal + mesh.vertices[c].normal;
      if (n.dot(ref) < 0) std::swap(b, c);
      mesh.triangles.push_back({a, b, c});
      ++n_tri;
    };
    for (int sa = 0; sa < int(supports.size()); ++sa) {
      const auto& A = supports[sa];
      for (const auto& loop : A.loops) {
        const int L = loop.size();
        if (L < 2) continue;
        // [claudio] se parte da 'n cambio de compagno, cosi' un tratto nun resta spezzato a cavallo dell'inizio
        int start = 0;
        for (int k = 0; k < L; ++k)
          if (A.partner_sup[loop[k]] != A.partner_sup[loop[(k + L - 1) % L]]) { start = k; break; }
        // [claudio] prima li tratti: compagno, fila de A, fila de B (pure quelli che cuce l'antro)
        struct Run { int sb; std::vector<int32_t> ra, rb; };
        std::vector<Run> runs;
        int k = 0;
        while (k < L) {
          Run run;
          run.sb = A.partner_sup[loop[(start + k) % L]];
          std::vector<int> pc;  // celle compagne de B, ner giro de A
          while (k < L && A.partner_sup[loop[(start + k) % L]] == run.sb) {
            const int ca = loop[(start + k) % L];
            run.ra.push_back(A.vidx[ca]);
            if (run.sb >= 0) {
              const int32_t vb = supports[run.sb].vidx[A.partner_cell[ca]];
              if (run.rb.empty() || run.rb.back() != vb) run.rb.push_back(vb);
              pc.push_back(A.partner_cell[ca]);
            }
            ++k;
          }
          // [claudio/gg] la fila de B dall'anello de B: dar primo compagno all'urtimo, all'indietro
          //              (sur lato comune B gira ar contrario), cosi' ce stanno pure l'angoli de li scalini.
          //              si all'indietro e' piu' de mezz'anello, li compagni so' fori ordine: resta la fila de prima.
          if (run.sb >= 0 && ! pc.empty()) {
            const auto& B = supports[run.sb];
            const int lb = B.loop_of[pc.front()];
            if (lb >= 0 && lb == B.loop_of[pc.back()]) {
              const auto& bl = B.loops[lb];
              const int LB = bl.size();
              const int pf = B.loop_pos[pc.front()], pl = B.loop_pos[pc.back()];
              const int back = (pf - pl + LB) % LB;
              if (2 * back <= LB) {
                run.rb.clear();
                for (int t = 0; t <= back; ++t) {
                  const int32_t vb = B.vidx[bl[(pf - t + LB) % LB]];
                  if (run.rb.empty() || run.rb.back() != vb) run.rb.push_back(vb);
                }
              }
            }
          }
          runs.push_back(std::move(run));
        }
        for (const auto& run : runs) {
          if (run.sb <= sa || run.ra.empty() || run.rb.empty()) continue;
          const auto& ra = run.ra;
          const auto& rb = run.rb;
          size_t i = 0, j = 0;
          while (i + 1 < ra.size() || j + 1 < rb.size()) {
            bool step_a;
            if (i + 1 >= ra.size()) step_a = false;
            else if (j + 1 >= rb.size()) step_a = true;
            else step_a = (vpos(ra[i + 1]) - vpos(rb[j])).squaredNorm() <= (vpos(rb[j + 1]) - vpos(ra[i])).squaredNorm();
            if (step_a) { emit(ra[i], ra[i + 1], rb[j]); ++i; }
            else        { emit(ra[i], rb[j + 1], rb[j]); ++j; }
          }
        }
        // [claudio/gg] li cambi de compagno (B -> C): tappo er quadrilatero (A fine B, A inizio C, C inizio, B fine).
        //              lo tappa solo er piu' piccolo dei tre, senno' l'angolo se tappa tre vorte.
        for (size_t r = 0; r < runs.size(); ++r) {
          const Run& r1 = runs[r];
          const Run& r2 = runs[(r + 1) % runs.size()];
          if (&r1 == &r2 || r1.sb < 0 || r2.sb < 0 || r1.sb == r2.sb) continue;
          if (sa > std::min(r1.sb, r2.sb)) continue;
          emit(r1.ra.back(), r2.ra.front(), r2.rb.front());
          emit(r1.ra.back(), r2.rb.front(), r1.rb.back());
          n_corners += 1;
        }
      }
    }
    std::cerr << "stitch: zipper triangles " << n_tri << "  corners " << n_corners << std::endl;
  }

} // namespace kd_mesh
