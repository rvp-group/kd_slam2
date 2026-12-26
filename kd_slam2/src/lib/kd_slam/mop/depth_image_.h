#pragma once
#include <Eigen/Core>
#include <vector>
#include <cstdint>
#include <cmath>
#include "voxel_.h"

namespace kd_slam {
  namespace mop {
    template <typename PointTraits_, typename DepthCell_>
    struct DepthImage_ {
      using PointTraits=PointTraits_;
      using PointType  = typename PointTraits_::PointType;
      using Scalar     = typename PointType::Scalar;
      using VectorType = typename PointType::VectorType;
      using GeometryTraits = typename PointTraits_::GeometryTraits;
      using IsometryType = typename GeometryTraits::IsometryType;
      static constexpr int Dim = VectorType::RowsAtCompileTime;
      static constexpr bool HasTimestamp = PointTraits::HasTimestamp;

      using DepthCell=DepthCell_;
      using CoordinateType=Eigen::Matrix<int, Dim-1, 1>;
      using FCoordinateType=Eigen::Matrix<Scalar, Dim-1, 1>;
      Eigen::Matrix<Scalar, Dim-1, 1> angles_min, angles_max, angles_res, angles_ires;
      CoordinateType sizes;
      FCoordinateType fsizes;
    
      std::vector<DepthCell> data;
      using Voxel=Voxel_<PointTraits>;
      Scalar s_el_min=-1.;
      Scalar s_el_max=1.;
      Eigen::Matrix<Scalar, 2,1> u_az;
      Scalar c_az2=-1;
      
      inline
      std::pair<Scalar, CoordinateType> project(const VectorType& p) const {
        auto p_xy=p.template head<2>();
        auto n_xy=p_xy.norm();
        if (p_xy.dot(u_az)<c_az2*n_xy) {
          return std::make_pair(-1.f, CoordinateType::Zero());
        }
        
        Scalar n=p.norm();
        
        if  constexpr (Dim==3) {
          if (p.z()<s_el_min*n || p.z()>s_el_max*n) {
            return std::make_pair(-1.f, CoordinateType::Zero());
          }
        }
        FCoordinateType fpix=(GeometryTraits::toAngles(p)-angles_min).cwiseProduct(angles_ires);
        if ((fpix.array()<0).any() || (fpix.array()>= fsizes.array()).any()) {
          return std::make_pair(-1.f, CoordinateType::Zero());
        }
        return std::make_pair(n, fpix.template cast<int>());
      }
    

      inline int32_t toIdx(const CoordinateType& pos) const {
        int idx=0;
        int packed_stride=1;
        for (int c=Dim-2; c>=0; --c) {
          idx+=packed_stride*pos(c);
          packed_stride*=sizes(c);
        }
        return idx;
      }

      inline DepthCell& at(const CoordinateType& pos) {
        return data[toIdx(pos)];
      }

      inline const DepthCell& at(const CoordinateType& pos) const {
        return data[toIdx(pos)];
      }

      void update() {
        fsizes=sizes.template cast<Scalar>();
        for (int c=0; c<Dim-1; ++c) {
          Scalar res=(angles_max(c)-angles_min(c))/sizes(c);
          angles_res(c)=res;
          angles_ires(c)=Scalar(1.)/res;
        }
        Scalar az2=(angles_max(0)-angles_min(0))/2;
        c_az2=cos(az2);
        Scalar au=(angles_max(0)+angles_min(0))/2;
        u_az << cos(au), sin(au);
        s_el_min=-1;
        s_el_max=1.;
        if constexpr (Dim==3) {
          s_el_min=sin(angles_min(1));
          s_el_max=sin(angles_max(1));
        }
      }

      void resize(const CoordinateType& s,
                  const FCoordinateType& amin,
                  const FCoordinateType& amax) {
        sizes=s;
        angles_min=amin;  
        angles_max=amax;
        int sfull=sizes.prod();
        data.resize(sfull);
        clear();
        update();
      }
    
      void clear() {
        std::fill(data.begin(), data.end(), DepthCell());
      }

      void project(const std::vector<Voxel>& src,
                   const IsometryType& pose, size_t r_min=0, size_t r_max=0) {
        clear();
        const IsometryType ipose=pose.inverse();
        if (r_max==0)
          r_max=src.size();
        for (size_t idx=r_min; idx<r_max; ++idx) {
          auto& s=src[idx];
          Scalar icount=Scalar(1./s.hits);
          VectorType p=ipose*(s.sum*icount);
          
          auto px=project(p);
          if (px.first<0)
            continue;
          Scalar range=px.first;
          
          auto& d=at(px.second);

          // voxel not there
          if (d.vox_idx<0 || range<d.range) {
            d.vox_idx=idx;
            d.range=range;
            continue;
          }
        }
      }
      
      void project(const std::vector<PointType>& src,
                   const std::vector<VectorType>& src_normal,
                   const IsometryType& pose,
                   size_t r_min=0, size_t r_max=0) {
        clear();
        const IsometryType ipose=pose.inverse();
        if (r_max==0)
          r_max=src.size();
        for (size_t idx=r_min; idx<r_max; ++idx) { 
          VectorType n = src_normal[idx];
          if (n.squaredNorm()==0)
            continue;
          VectorType p=ipose*PointTraits::coordinates(src[idx]);
  
          auto px=project(p);
          if (px.first<0)
            continue;
          Scalar range=px.first;
          auto& d=at(px.second);

          // voxel not there
          if (d.vox_idx<0 || range<d.range) {
            d.vox_idx=idx;
            d.range=range;
            continue;
          }
        }
      }

    };
  }
}
