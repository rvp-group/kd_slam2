#pragma once
#include <Eigen/Geometry>
#include <vector>
#include "kd_slam/tree/point_traits_.h"
#include "kd_slam/tree/tree_.h"
#include <cstdint>

namespace kd_slam {
  template <typename PointTraits_>
  struct Voxel_{
    using PointTraits = PointTraits_;
    using Voxel      = Voxel_<PointTraits>;
    using PointType  = typename PointTraits::PointType;
    using VectorType = typename PointType::VectorType;
    using Scalar     = typename PointTraits::Scalar;
    using VPoint=typename Tree_<Node_<PointTraits> >::VPoint;
    static constexpr bool HasTimestamp=PointTraits::HasTimestamp;
    VectorType sum=VectorType::Zero();
    VectorType nsum=VectorType::Zero();
    VectorType point() const {return sum*(Scalar(1)/hits);}
    VectorType normal() const {return nsum.normalized();}
    double last_ts=0;
    int hits=0;
    int misses=0;

    void convertTo(PointType& p, double ts=-1) const {
      PointTraits::coordinates(p)=point();
      if constexpr(HasTimestamp) {
        PointTraits::stamp(p)=(ts<0) ? last_ts : ts;
      }
    }

    void convertTo(VPoint& vp,  double) const {
      vp=VPoint{point(), normal(), {0,0,0,0} };
    }
      
    template <typename Target_>
    static void convertTo(std::vector<Target_>& dest,
                          const std::vector<Voxel>& src, double ts=-1) {
      size_t ds=dest.size();
      dest.resize(dest.size()+src.size());
      auto b=dest.begin()+ds;
      for (const auto & s: src) {
        s.convertTo(*b, ts);
        ++b;
      }
    }
  };

    
  
}
