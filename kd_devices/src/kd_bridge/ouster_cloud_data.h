#pragma once
#include <cstdint>
#include <vector>
#include <Eigen/Core>
#include "kd_io/slam_message_data.h"

namespace kd_devices {
  struct PointXYZTR {
    int64_t         t = 0;                          // absolute timestamp [ns]
    Eigen::Vector3f coords = Eigen::Vector3f::Zero();
    uint8_t         reflectivity = 0;               // clipped to 8 bits
  };

  // an organized ouster cloud: points[row*columns+column], row == ring.
  // row and column are the position, empty pixels have zero coords
  struct PointCloudXYZTOrganizedData {
    RosHeader header;
    int32_t   rows = 0;
    int32_t   columns = 0;
    std::vector<PointXYZTR> points;   // rows*columns
    void serialize(srrg2_core::ObjectData&, srrg2_core::IdContext& );
    void deserialize(srrg2_core::ObjectData&, srrg2_core::IdContext&);
  };
}
