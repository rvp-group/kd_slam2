#pragma once
#include "mop_projective_.h"
#include "mop_base_impl_.h"

namespace kd_slam {
  namespace mop {

    template <typename Node_>
    void MopProjective_<Node_>::_resizeImages(const CoordinateType& sizes,
                                                     const FCoordinateType& amin,
                                                     const FCoordinateType& amax) {
      img2.resize(sizes, amin, amax);
    }

    template <typename Node_>
    void MopProjective_<Node_>::mop(std::vector<Voxel>& ref,
                                           const IsometryType& ref_pose,
                                           const std::vector<PointType>& src,
                                           const std::vector<VectorType>& src_normals,
                                           const IsometryType& s_pose) {

      img2.clear();
      auto t0=utils::getNow();
      img2.project(src, src_normals, s_pose);
      adds.clear();
      this->t_proj_cloud=utils::getDurationMs(t0);

      t0=utils::getNow();
      const Scalar merge_threshold=this->merge_threshold;
      const IsometryType r_pose=ref_pose*s_pose.inverse();

      
      size_t num_merges=0;

      auto projectReference=[&]
        (DepthImage2&img,
         size_t r_min=0,
         size_t r_max=0){
        
        if (r_max==0)
          r_max=ref.size();
        const IsometryType ipose=ref_pose.inverse();
        for (size_t idx=0; idx<ref.size(); ++idx) {
          auto& s=ref[idx];
          Scalar icount=Scalar(1./s.hits);
          VectorType p=ipose*(s.sum*icount);
          auto px=img.project(p);
          if (px.first<0)
            continue;
          auto& d=img.at(px.second);

          // no cell from floating, do nothing
          if (d.vox_idx<0)
            continue;

          Scalar range=px.first;
          Scalar dr=d.range-range;
          if (dr>merge_threshold) {
            ++s.misses;
            continue;
          }
          if (dr<=-merge_threshold)
            continue;

          // in band
          if (d.reference_idx<0) {
            // first one becomes the accumulator, takes the floating point
            d.reference_idx=idx;
            s.sum+=r_pose*PointTraits::coordinates(src[d.vox_idx]);
            s.nsum+=r_pose.linear()*src_normals[d.vox_idx];
            s.hits++;
            if constexpr (HasTimestamp) {
              s.last_ts=PointTraits::stamp(src[d.vox_idx]);
            }
            ++num_merges;
            continue;
          }
          // the others collapse into the accumulator
          auto& acc=ref[d.reference_idx];
          acc.sum+=s.sum;
          acc.nsum+=s.nsum;
          acc.misses+=s.misses;
          acc.hits+=s.hits;
          s.hits=0;
        }
      };
      projectReference(img2);
      this->t_proj_map=utils::getDurationMs(t0);
      t0=utils::getNow();
      for (auto& c: img2.data) {
        if (c.vox_idx>=0 && c.reference_idx<0)
          adds.push_back(c.vox_idx);
      }
      Scalar thr=this->remove_ratio;
      auto when_to_kill=[thr](const Voxel& v) {
        return v.hits<=0 || Scalar(v.hits)/Scalar(v.hits+v.misses)<thr;
      };
      size_t size_before=ref.size();
      ref.erase(std::remove_if(ref.begin(), ref.end(), when_to_kill), ref.end());

      for (auto a: adds) {
        VectorType p=r_pose*PointTraits::coordinates(src[a]);
        VectorType n=r_pose.linear()*src_normals[a];
        double ts=0;
        if constexpr (HasTimestamp) {
          ts=PointTraits::stamp(src[a]);
        }
        Voxel v{p, n, ts, 1, 0};
        ref.push_back(v);
      }
      this->num_adds=adds.size();
      this->num_merges=num_merges;
      this->num_replaces=0;
      this->true_replaces=size_before-(ref.size()-adds.size());
      this->t_mop=utils::getDurationMs(t0);
    }

  }
}
