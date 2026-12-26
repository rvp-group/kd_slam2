// [claudio/gg] la visita: l'unico posto che conosce l'arbero. scende dall'alto portandose li tagli dei padri;
//   dove er nodo passa li gate se ferma e chiama on_support (er supporto, gia' tappato si fill != 0),
//   le foje che nun passano chiamano on_grey. li nodi interni che nun passano: se scende.
#pragma once
#include <functional>
#include "kd_mesh/support.h"

namespace kd_mesh {

  struct SupportVisitStats {
    int supports = 0, not_flat = 0, broken = 0, two_sided = 0, zcluttered = 0;
    size_t grey_points = 0, filled_cells = 0;
  };

  using OnSupport = std::function<void(Support& support, const std::vector<Support::Cut>& cuts)>;
  using OnGrey    = std::function<void(int idx, size_t start, size_t end)>;

  SupportVisitStats visitSupports(const VTree& tree, const SupportParams& params,
                                  const OnSupport& on_support, const OnGrey& on_grey);

  void printStats(const SupportVisitStats& stats);

} // namespace kd_mesh
