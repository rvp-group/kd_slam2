#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include "kd_slam/utils/geometry_.h"
#include "kd_slam/utils/geometry_2d_.h"
#include "kd_slam/utils/geometry_3d_.h"
#include "kd_slam/tree/tree_defs.h"
#include "srrg_boss/serializable.h"

struct RosHeader {
  uint64_t    stamp_ns = 0;
  std::string frame_id;
  void serialize(srrg2_core::ObjectData&, srrg2_core::IdContext& );
  void deserialize(srrg2_core::ObjectData&, srrg2_core::IdContext&);
};

struct ImuData {
  RosHeader          header;
  Eigen::Quaterniond orientation          = Eigen::Quaterniond::Identity();
  Eigen::Vector3d    angular_velocity     = Eigen::Vector3d::Zero();
  Eigen::Vector3d    linear_acceleration  = Eigen::Vector3d::Zero();
  void serialize(srrg2_core::ObjectData&, srrg2_core::IdContext& );
  void deserialize(srrg2_core::ObjectData&, srrg2_core::IdContext&);
};

struct OdometryData {
  RosHeader          header;
  std::string        child_frame_id;
  Eigen::Vector3d    position             = Eigen::Vector3d::Zero();
  Eigen::Quaterniond orientation          = Eigen::Quaterniond::Identity();
  Eigen::Matrix<double,6,6> pose_covariance  = Eigen::Matrix<double,6,6>::Zero();
  Eigen::Vector3d    linear_velocity      = Eigen::Vector3d::Zero();
  Eigen::Vector3d    angular_velocity     = Eigen::Vector3d::Zero();
  Eigen::Matrix<double,6,6> twist_covariance = Eigen::Matrix<double,6,6>::Zero();
  void serialize(srrg2_core::ObjectData&, srrg2_core::IdContext& );
  void deserialize(srrg2_core::ObjectData&, srrg2_core::IdContext&);
};

struct TransformData {
  RosHeader          header;
  std::string        child_frame_id;
  Eigen::Vector3d    translation          = Eigen::Vector3d::Zero();
  Eigen::Quaterniond rotation             = Eigen::Quaterniond::Identity();
  void serialize(srrg2_core::ObjectData&, srrg2_core::IdContext& );
  void deserialize(srrg2_core::ObjectData&, srrg2_core::IdContext&);
};

struct TFMessageData {
  // header is dummy
  RosHeader header; // dummy
  std::vector<TransformData> transforms;
  void serialize(srrg2_core::ObjectData&, srrg2_core::IdContext& );
  void deserialize(srrg2_core::ObjectData&, srrg2_core::IdContext&);
};

struct LaserScanData {
  // serialization not yet implemented
  RosHeader header;
  float     angle_min       = 0.f;
  float     angle_max       = 0.f;
  float     angle_increment = 0.f;
  float     range_min       = 0.f;
  float     range_max       = 0.f;
  std::vector<Eigen::Vector2f> points;   // already unprojected to (x,y)
  void serialize(srrg2_core::ObjectData&, srrg2_core::IdContext& ); // not impl
  void deserialize(srrg2_core::ObjectData&, srrg2_core::IdContext&); // not impl
};

struct PointXYZT {
  Eigen::Vector3f coords;
  double t = 0.0;  // absolute timestamp [s]; 0.0 if no per-point field
};

struct PointCloudXYZTData {
  RosHeader header;
  std::vector<PointXYZT> points;
  void serialize(srrg2_core::ObjectData&, srrg2_core::IdContext& );
  void deserialize(srrg2_core::ObjectData&, srrg2_core::IdContext&);
};

// [claudio/gg] la nuvola organizzata stava in kd_devices (esce dallo squeezer), mo' e' un messaggio come l'altri
struct PointXYZTR {
  int64_t         t = 0;                          // absolute timestamp [ns]
  Eigen::Vector3f coords = Eigen::Vector3f::Zero();
  uint8_t         reflectivity = 0;               // clipped to 8 bits
};

// an organized cloud: points[row*columns+column], row == ring.
// row and column are the position, empty pixels have zero coords
struct PointCloudXYZTOrganizedData {
  RosHeader header;
  int32_t   rows = 0;
  int32_t   columns = 0;
  std::vector<PointXYZTR> points;   // rows*columns
  void serialize(srrg2_core::ObjectData&, srrg2_core::IdContext& );
  void deserialize(srrg2_core::ObjectData&, srrg2_core::IdContext&);
};

struct PointXYT {
  Eigen::Vector2f coords = Eigen::Vector2f::Zero();
  double t = 0.0;  // absolute timestamp [s]; 0.0 if no per-point field
};

struct PointCloudXYTData {
  RosHeader header;
  std::vector<PointXYT> points;
  void serialize(srrg2_core::ObjectData&, srrg2_core::IdContext& );
  void deserialize(srrg2_core::ObjectData&, srrg2_core::IdContext&);
};

// mirror of sensor_msgs/PointField
struct PointField2Data {
  enum Type: uint8_t {Int8=1, UInt8=2, Int16=3, UInt16=4,
                      Int32=5, UInt32=6, Float32=7, Float64=8};  // as in ROS
  std::string name;
  uint32_t    offset   = 0;   // [bytes] in the point
  uint8_t     datatype = 0;   // Type
  uint32_t    count    = 1;   // elements
};

// mirror of sensor_msgs/PointCloud2, the data is not interpreted:
// field f of point (r,c) is at data[r*row_step+c*point_step+f.offset]
struct PointCloud2Data {
  RosHeader header;
  uint32_t  height       = 0;     // rows, 1 if unorganized
  uint32_t  width        = 0;     // columns
  std::vector<PointField2Data> fields;
  bool      is_bigendian = false;
  uint32_t  point_step   = 0;     // [bytes] per point
  uint32_t  row_step     = 0;     // [bytes] per row
  std::vector<uint8_t> data;      // row_step*height
  bool      is_dense     = false;
  void serialize(srrg2_core::ObjectData&, srrg2_core::IdContext& );
  void deserialize(srrg2_core::ObjectData&, srrg2_core::IdContext&);
};

// Flat (type-erased) descriptor message.
// dim = 2 or 3; level = extraction level; Size = (1<<level)-2
// entries: Size * 2 * dim floats -- interleaved as [m0_0..m0_{dim-1} d0_0..d0_{dim-1} m1... d1...]
// root_eigenvectors: dim*dim floats, col-major -- stored to allow re-canonization without the tree.
struct KDDescriptorData {
  RosHeader   header;
  std::string src_topic;
  int32_t     dim               = 0;
  int32_t     level             = 0;
  int32_t     axes_canonization = -1;
  std::vector<float> root_eigenvectors;  // dim*dim, col-major
  std::vector<float> entries;            // ((1<<level)-2) * 2 * dim
  void serialize(srrg2_core::ObjectData&, srrg2_core::IdContext& );
  void deserialize(srrg2_core::ObjectData&, srrg2_core::IdContext&);
};

struct KDTreeData2f {
  RosHeader        header;
  std::string      src_topic;
  kd_slam::TreeCPUPoint2f tree;    // default-constructed; _points_storage=nullptr, no points
  void serialize(srrg2_core::ObjectData&, srrg2_core::IdContext& );
  void deserialize(srrg2_core::ObjectData&, srrg2_core::IdContext&);
  
};

struct KDTreeData3f {
  RosHeader        header;
  std::string      src_topic;
  kd_slam::TreeCPUPoint3f tree;    // default-constructed; _points_storage=nullptr, no points
  void serialize(srrg2_core::ObjectData&, srrg2_core::IdContext& );
  void deserialize(srrg2_core::ObjectData&, srrg2_core::IdContext&);

};

