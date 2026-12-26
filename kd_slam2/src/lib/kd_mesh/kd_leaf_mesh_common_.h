// [claudio/gg] scratchpad: la roba comune de la mesh dalle foje (ply, voxel, ventaglio),
//              pe' li main kd_leaf_mesh e quelli che vengono dopo.
#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <fstream>
#include <iostream>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <algorithm>
#include <Eigen/Core>
#include "kd_mesh/vpoint_tree.h"
#include "kd_mesh/voxelize.h"
#include "kd_io/read_vpoints_ply_.h"
#include "kd_io/write_vpoints_ply_.h"

namespace kd_mesh {
  using namespace kd_slam;

  using Face    = std::array<size_t, 3>;

  // [claudio/gg] giramo la faccia che er piu' piccolo sta davanti: l'orientamento resta
  inline Face rotateFace(size_t a, size_t b, size_t c) {
    if (a < b && a < c)
      return Face{a, b, c};
    if (b < a && b < c)
      return Face{b, c, a};
    return Face{c, a, b};
  }

  // [claudio/gg] d) le facce a ventaglio: pe' ogni punto uperto, vicini ner raggio co' normale compatibile,
  //              ordinati pe' angolo sur piano tangente, trianguli tra consecutivi. l'indici so' posizioni in vpoints.
  inline std::set<Face> fanFaces(const std::vector<VPoint>& vpoints, const VTree& tree,
                                 float radius, float cos_normal, float max_gap) {
    std::set<Face> faces;
    std::set<size_t> not_opened;
    for (size_t i = 0; i < vpoints.size(); ++i)
      not_opened.insert(i);
    std::vector<bool> opened(vpoints.size(), false);
    std::deque<size_t> queue;

    std::vector<size_t> found;
    std::vector<std::pair<float, size_t>> fan;  // [claudio/gg] (angolo, indice in vpoints)
    while (! not_opened.empty()) {
      // [claudio/gg] coda vota: se pija er primo non uperto (componente staccata)
      if (queue.empty())
        queue.push_back(*not_opened.begin());
      size_t p_idx = queue.front();
      queue.pop_front();
      if (opened[p_idx])
        continue;
      opened[p_idx] = true;
      not_opened.erase(p_idx);
      // [claudio/gg] la barra pe' chi aspetta er villaggio
      size_t num_opened = vpoints.size() - not_opened.size();
      if (num_opened % 10000 == 0 || not_opened.empty())
        std::cerr << "\ropened " << num_opened << "/" << vpoints.size()
                  << " faces " << faces.size() << "   " << std::flush;

      const Eigen::Vector3f& p = vpoints[p_idx].point;
      const Eigen::Vector3f& n = vpoints[p_idx].normal;

      // [claudio/gg] base co' n come z: x = l'asse meno allineato co' n, levata la parte lungo n
      Eigen::Vector3f axis = Eigen::Vector3f::UnitX();
      if (std::fabs(n.y()) < std::fabs(n(0)) && std::fabs(n.y()) <= std::fabs(n.z()))
        axis = Eigen::Vector3f::UnitY();
      else if (std::fabs(n.z()) < std::fabs(n(0)) && std::fabs(n.z()) < std::fabs(n.y()))
        axis = Eigen::Vector3f::UnitZ();
      Eigen::Vector3f x_axis = (axis - n * n.dot(axis)).normalized();
      Eigen::Vector3f y_axis = n.cross(x_axis);

      // [claudio/gg] ricerca completa, se scartano se stesso e le normali a cazzo (n_p . n_q <= cos_normal)
      found.clear();
      tree.searchFull(found, p, radius);
      fan.clear();
      for (size_t k = 0; k < found.size(); ++k) {
        size_t q_idx = found[k];
        if (q_idx == p_idx)
          continue;
        if (n.dot(vpoints[q_idx].normal) <= cos_normal)
          continue;
        Eigen::Vector3f d = vpoints[q_idx].point - p;
        float angle = std::atan2(d.dot(y_axis), d.dot(x_axis));
        fan.push_back(std::make_pair(angle, q_idx));
        if (! opened[q_idx])
          queue.push_back(q_idx);
      }
      if (fan.size() < 2)
        continue;
      std::sort(fan.begin(), fan.end());

      // [claudio/gg] trianguli tra consecutivi, pure ultimo-primo; se er buco e' >= max_gap nun se fa gnente,
      //              e manco si le normali de q1 e q2 nun vanno d'accordo (p co' loro e' gia' controllato sopra)
      for (size_t k = 0; k < fan.size(); ++k) {
        size_t k_next = (k + 1) % fan.size();
        float gap = fan[k_next].first - fan[k].first;
        if (k_next == 0)
          gap += 2 * M_PI;
        if (gap >= max_gap)
          continue;
        if (vpoints[fan[k].second].normal.dot(vpoints[fan[k_next].second].normal) <= cos_normal)
          continue;
        faces.insert(rotateFace(p_idx, fan[k].second, fan[k_next].second));
      }
    }
    std::cerr << std::endl;
    return faces;
  }
}
