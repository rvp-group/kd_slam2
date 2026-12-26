#include <cmath>
#include <iostream>
#include "kd_mesh/support_visit.h"

namespace kd_mesh {

  SupportVisitStats visitSupports(const VTree& tree, const SupportParams& p,
                                  const OnSupport& on_support, const OnGrey& on_grey) {
    SupportVisitStats st;
    if (! tree.numNodes())
      return st;
    const float ncos = std::cos(p.cone_deg * M_PI / 180.);
    const VPoint* pts = tree._points_ptr;
    // [claudio/gg] (nodo, profondita'): cuts[0..depth) so' l'antenati
    std::vector<Support::Cut> cuts;
    std::vector<std::pair<int, int>> stack = {{0, 0}};
    while (! stack.empty()) {
      const int idx = stack.back().first;
      const int depth = stack.back().second;
      stack.pop_back();
      cuts.resize(depth);
      const auto& node = tree._nodes_ptr[idx];
      const size_t s = node._idx_start, e = node._idx_end;
      const bool is_leaf = node._idx_left < 0 && node._idx_right < 0;
      if (int(e - s) >= p.min_points) {
        Support sup;
        sup.idx = idx;
        sup.fillStats(pts, s, e, p);
        if (sup.computeSupport(pts, p.res, p.zerr, p.zgap, ncos)) {
          // [claudio/gg] righe dai tagli (coperture dai dati veri, prima de tappa'), poligono, tappo
          if (p.rows || p.fill)
            sup.findSegments(0.2f, p.res, cuts);  // [claudio] min_sin 0.2 (~12 gradi), eps = 'na cella
          if (p.fill) {
            sup.findPolygon(2 * p.res);  // [claudio/gg] rettangolo allargato de 2 celle
            st.filled_cells += sup.fillHoles(std::max(0, p.fill));
          }
          ++st.supports;
          on_support(sup, cuts);
          continue;
        }
        st.not_flat += ! sup.is_flat;
        st.broken += sup.is_normal_broken;
        st.two_sided += sup.is_two_sided;
        st.zcluttered += sup.is_zcluttered;
      }
      if (is_leaf) {
        st.grey_points += e - s;
        on_grey(idx, s, e);
        continue;
      }
      cuts.push_back({idx, node._mean, node._direction});  // [claudio] er taglio de 'sto nodo, pe' li figli
      if (node._idx_left >= 0)  stack.push_back({node._idx_left, depth + 1});
      if (node._idx_right >= 0) stack.push_back({node._idx_right, depth + 1});
    }
    return st;
  }

  void printStats(const SupportVisitStats& st) {
    std::cerr << "supports: " << st.supports << "  not flat: " << st.not_flat << "  broken: " << st.broken
              << "  two sided: " << st.two_sided << "  z cluttered: " << st.zcluttered
              << "  grey points: " << st.grey_points << "  filled cells: " << st.filled_cells << std::endl;
  }

} // namespace kd_mesh
