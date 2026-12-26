// [claudio/gg] er voxelizzatore dei VPoint (de gg, ricapillato).
#include <algorithm>
#include <array>
#include <cmath>
#include "kd_mesh/voxelize.h"

namespace kd_mesh {

  struct VoxelEntry {
    std::array<int, 3> key;
    size_t pos;
    bool operator<(const VoxelEntry& other) const {
      return key < other.key;
    }
  };

  void voxelize(std::vector<VPoint>& vpoints, float res, float cos_normal) {
    if (res <= 0 || vpoints.empty())
      return;
    std::vector<VoxelEntry> entries(vpoints.size());
    for (size_t i = 0; i < vpoints.size(); ++i) {
      for (int d = 0; d < 3; ++d)
        entries[i].key[d] = (int) std::floor(vpoints[i].point(d) / res);
      entries[i].pos = i;
    }
    std::sort(entries.begin(), entries.end());

    std::vector<VPoint> out_vpoints;
    size_t start = 0;
    // [claudio/gg] drento ar voxel: er punto va ner primo gruppo co' n . n_seme > cos_normal, senno' ne upre uno novo.
    //              er seme e' la normale der primo punto der gruppo: cosi' er gruppo nun deriva si la normale gira piano.
    //              stessa soglia der ventaglio: le du' facce de un muro fino nun se mischiano.
    struct VGroup {
      Eigen::Vector3f p_sum=Eigen::Vector3f::Zero();
      Eigen::Vector3f n_sum=Eigen::Vector3f::Zero();
      Eigen::Vector4f c_sum=Eigen::Vector4f::Zero();
      Eigen::Vector3f seed=Eigen::Vector3f::Zero();
      uint32_t weight=0;
      VGroup(const Eigen::Vector3f& p,
             const Eigen::Vector3f& n,
             const Eigen::Vector4f& c,
             uint32_t w)
      {add(p,n,c,w,0.);}
    
      bool add(const Eigen::Vector3f& p,
               const Eigen::Vector3f& n,
               const Eigen::Vector4f& c,
               uint32_t w,
               float cos_n) {
        if (! weight) 
          seed=n;

        if (n.dot(seed)<=cos_n)
          return false;

        n_sum+=n*float(w);
        p_sum+=p*float(w);
        c_sum+=c*float(w);
        weight+=w;
        return true;
      }
    };
  
    std::vector<VGroup> groups;
    while (start < entries.size()) {
      size_t end = start;
      groups.clear();
      while (end < entries.size() && entries[end].key == entries[start].key) {
        const VPoint& vp = vpoints[entries[end].pos];

        bool added=false;
        Eigen::Vector4f color(vp.rgba[0], vp.rgba[1], vp.rgba[2], vp.rgba[3]);
        for (auto& g: groups) {
          if (g.add(vp.point, vp.normal, color, vp.support_size, cos_normal)) {
            added=true;
            break;
          }
        }
        if (! added)
          groups.push_back(VGroup(vp.point, vp.normal, color, vp.support_size));
        ++end;
      }
      for (auto& g: groups) {
        VPoint out;
        out.point  = g.p_sum / float(g.weight);
        out.normal = g.n_sum.normalized();
        Eigen::Vector4f color=(g.c_sum/float(g.weight));
        out.rgba[0] = color(0);
        out.rgba[1] = color(1);
        out.rgba[2] = color(2);
        out.rgba[3] = color(3);
        out.support_size = g.weight;
        out_vpoints.push_back(out);
      }
      start = end;
    }
    vpoints.swap(out_vpoints);
  }

} // namespace kd_mesh
