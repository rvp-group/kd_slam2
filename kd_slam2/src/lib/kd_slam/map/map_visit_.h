#pragma once
#include <limits>
#include <queue>
#include <unordered_map>
#include <vector>

namespace kd_slam {
  namespace map {

    // [cl/gg] visita unica: Dijkstra solo sui Frame e solo sui PGO de KD, poi na passata piatta in ordine de pop.
    // [cl/gg] cost(src, dest, f) -> double (max = nun se passa), assign(src, dest, f) scrive er fijo.
    // [cl/gg] in ordine de pop er padre e' sempre gia' assegnato quanno tocca ar fijo: niente DFS, niente ricorsione.
    // [cl/gg] l'ordine dei fattori per frame e' per graphId, come er vecchio FactorSet per _id: stessi pareggi.
    template <typename Node_>
    template <typename CostFn_, typename AssignFn_>
    void Map_<Node_>::visit(int root_ref, CostFn_&& cost_fn, AssignFn_&& assign_fn, double max_cost) {
      constexpr double inf = std::numeric_limits<double>::max();
      if (! frame(root_ref))
        throw std::runtime_error("Map| visit, non existing root");

      std::unordered_map<int, std::vector<PGOFactor*>> adj;
      for (auto& f_: _kd_factors) {
        auto* f = dynamic_cast<PGOFactor*>(f_.get());
        if (! f)
          continue;
        adj[f->fromRef()].push_back(f);
        adj[f->toRef()].push_back(f);
      }

      struct Entry {
        double     cost;
        int        parent;
        PGOFactor* factor;
      };
      std::unordered_map<int, Entry> best;
      auto costOf = [&](int ref) {
        auto it = best.find(ref);
        return it == best.end() ? inf : it->second.cost;
      };

      using QEntry = std::pair<double, int>;
      struct QCompare {
        bool operator()(const QEntry& a, const QEntry& b) const {return a.first > b.first;}
      };
      std::priority_queue<QEntry, std::vector<QEntry>, QCompare> q;
      std::vector<int> order;  // [cl/gg] ordine de pop, radice esclusa

      best[root_ref] = {0, -1, nullptr};
      q.push({0, root_ref});
      while (! q.empty()) {
        auto [c, ref] = q.top();
        q.pop();
        if (c > costOf(ref))
          continue;
        if (ref != root_ref)
          order.push_back(ref);
        auto src = frame(ref);
        for (PGOFactor* f: adj[ref]) {
          int next  = f->fromRef() == ref ? f->toRef() : f->fromRef();
          auto dest = frame(next);
          double nc = c + cost_fn(*src, *dest, *f);
          if (nc >= costOf(next) || nc > max_cost)
            continue;
          best[next] = {nc, ref, f};
          q.push({nc, next});
        }
      }

      for (int ref: order) {
        const Entry& e = best[ref];
        assign_fn(*frame(e.parent), *frame(ref), *e.factor);
      }
    }

  }
}
