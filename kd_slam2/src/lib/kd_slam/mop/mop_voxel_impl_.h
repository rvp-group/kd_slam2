#pragma once
#include "mop_voxel_.h"
#include "mop_base_impl_.h"

namespace kd_slam {
  namespace mop {

    template <typename Node_>
    void MopVoxel_<Node_>::_resizeImages(const CoordinateType& sizes,
                                                const FCoordinateType& amin,
                                                const FCoordinateType& amax) {
      s_img.resize(sizes, amin, amax);
      d_img.resize(sizes, amin, amax);
    }

    template <typename Node_>
    void MopVoxel_<Node_>::mop(std::vector<Voxel>& dest,
                                      const IsometryType& d_pose,
                                      const std::vector<PointType>& src,
                                      const std::vector<VectorType>& src_normals,
                                      const IsometryType& s_pose) {
      const Scalar merge_threshold=this->merge_threshold;
      const Scalar remove_ratio=this->remove_ratio;

      auto t0=utils::getNow();
      d_img.project(dest, d_pose);
      this->t_proj_map=utils::getDurationMs(t0);

      t0=utils::getNow();
      s_img.project(src, src_normals, s_pose);
      this->t_proj_cloud=utils::getDurationMs(t0);


      t0=utils::getNow();
      replaces.clear();
      merges.clear();
      adds.clear();

      for (size_t i=0; i<s_img.data.size(); ++i) {
        auto &d_cell=d_img.data[i];
        auto &s_cell=s_img.data[i];
        // no cell in src
        if (s_cell.vox_idx<0)
          continue;

        // no cell in dest, add
        if (d_cell.vox_idx<0) {
          adds.push_back(s_cell.vox_idx);
          continue;
        }

        // cells covered n both images

        // delta_range, if negative see through dest
        Scalar dr=d_cell.range-s_cell.range;

        // see in front. add
        if (dr>merge_threshold) {
          adds.push_back(s_cell.vox_idx);
          continue;
        }

        // see through, replace
        if (dr<-merge_threshold) {
          replaces.push_back(std::make_pair(d_cell.vox_idx, s_cell.vox_idx));
          continue;
        }

        // close, merge
        merges.push_back(std::make_pair(d_cell.vox_idx, s_cell.vox_idx));
      }
      IsometryType r_pose=d_pose*s_pose.inverse();

      // 1st, merge what you can
      for (auto& m: merges) {
        auto& d=dest[m.first];
        const auto& s=src[m.second];
        const auto& s_normal=src_normals[m.second];
        d.sum+=r_pose*PointTraits::coordinates(s);
        d.nsum+=r_pose.linear()*s_normal;
        d.hits++;
        if constexpr (HasTimestamp) {
          d.last_ts=PointTraits::stamp(s);
        }
      }
      size_t true_replaces=0;
      // 2nd, handle the replaces
      for (auto& r: replaces) {
        auto& d=dest[r.first];
        const auto& s=src[r.second];
        const auto& n=src_normals[r.second];
        d.misses++;
        Scalar ratio=Scalar(d.hits)/Scalar(d.hits+d.misses);
        if (ratio<remove_ratio) {
          d.hits=1;
          d.misses=0;
          d.sum=r_pose*PointTraits::coordinates(s);
          d.nsum=r_pose.linear()*n;
          if constexpr (HasTimestamp) {
            d.last_ts=PointTraits::stamp(s);
          }
          ++true_replaces;
        }
      }

      for (auto a: adds) {
        const auto& s=src[a];
        const auto& n=src_normals[a];
        Voxel v{r_pose*PointTraits::coordinates(s), r_pose.linear()*n, 0., 1, 0};
        if constexpr (HasTimestamp) {
          v.last_ts=PointTraits::stamp(s);
        }
        dest.push_back(v);
      }
      this->num_adds=adds.size();
      this->num_merges=merges.size();
      this->num_replaces=replaces.size();
      this->true_replaces=true_replaces;
      this->t_mop=utils::getDurationMs(t0);
    }

  }
}
