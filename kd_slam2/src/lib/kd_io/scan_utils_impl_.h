#pragma once
#include "scan_utils_.h"
#include <cmath>

namespace kd_slam {

  template <typename PointTraits_,
            typename PointCloudMsgType>
  std::vector<typename PointTraits_::PointType>
  toPointsVector(const PointCloudMsgType& msg, double scan_duration) {
    using PointType = typename PointTraits_::PointType;
    std::vector<PointType> pts;
    pts.reserve(msg.points.size());
    for (const auto& pt : msg.points) {
      PointType p;
      PointTraits_::coordinates(p) = pt.coords;
      if constexpr (PointTraits_::HasTimestamp) {
        PointTraits_::stamp(p) = pt.t;
      }
      pts.push_back(p);
    }
    return pts;
  }
 

} // namespace kd_slam
