#include "ros_conversions.h"
#include <rclcpp/serialization.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <kd_slam2_msgs/msg/kd_tree2f.hpp>
#include <kd_slam2_msgs/msg/kd_tree3f.hpp>
#include <kd_slam2_msgs/msg/kd_descriptor.hpp>
#include <cmath>
#include <cstring>
#include <typeindex>

namespace kd_ros {

  // ===========================================================================
  // ROS -> kd
  // ===========================================================================

  static rclcpp::SerializedMessage fromRaw(const rcutils_uint8_array_t& data) {
    return rclcpp::SerializedMessage(data);
  }

  template <typename RosT>
  static RosT deserialize(const rcutils_uint8_array_t& data) {
    auto ser = fromRaw(data);
    RosT ros;
    rclcpp::Serialization<RosT>{}.deserialize_message(&ser, &ros);
    return ros;
  }

  static RosHeader fromRosHeader(const std_msgs::msg::Header& h) {
    RosHeader r;
    r.stamp_ns = static_cast<uint64_t>(h.stamp.sec) * 1'000'000'000ULL + h.stamp.nanosec;
    r.frame_id = h.frame_id;
    return r;
  }

  static double readTs(const uint8_t* p, int off, uint8_t dtype, double msg_t) {
    using PF = sensor_msgs::msg::PointField;
    if (dtype == PF::UINT32) { uint32_t v; memcpy(&v, p+off, 4); return msg_t + v * 1e-9; }
    if (dtype == PF::INT32)  { int32_t  v; memcpy(&v, p+off, 4); return msg_t + v * 1e-9; }
    if (dtype == PF::FLOAT64){ double   v; memcpy(&v, p+off, 8); return msg_t + v; }
    if (dtype == PF::FLOAT32){ float   v; memcpy(&v, p+off, 4); return msg_t + v; }
    throw std::runtime_error("can't cast the timestamp");
  }

  template <typename CloudMsgType>
  static std::shared_ptr<MessageBase>
  pc2ToCloud(sensor_msgs::msg::PointCloud2& ros) {
    constexpr bool is3D = std::is_same_v<CloudMsgType, PointCloudXYZTData>;
    int off_t = -1; uint8_t type_t = 7;
    for (const auto& f : ros.fields)
      if (f.name == "t" || f.name == "time" || f.name == "timestamp" || f.name == "time_stamp")
        { off_t = static_cast<int>(f.offset); type_t = f.datatype; }
    auto msg = std::make_shared<Message_<CloudMsgType>>();
    msg->header = fromRosHeader(ros.header);
    const double msg_t = msg->header.stamp_ns * 1e-9;
    const size_t n = static_cast<size_t>(ros.width) * ros.height;
    msg->points.reserve(n);
    sensor_msgs::PointCloud2Iterator<float> it_x(ros, "x"), it_y(ros, "y");
    const uint8_t* raw = ros.data.data();
    if constexpr (is3D) {
      sensor_msgs::PointCloud2Iterator<float> it_z(ros, "z");
      for (size_t i = 0; i < n; ++i, ++it_x, ++it_y, ++it_z, raw += ros.point_step) {
        Eigen::Vector3f coords(*it_x, *it_y, *it_z);
        if (!coords.allFinite()) continue;
        PointXYZT pt;
        pt.coords = coords;
        pt.t = off_t >= 0 ? readTs(raw, off_t, type_t, msg_t) : msg_t;
        msg->points.push_back(pt);
      }
    } else {
      for (size_t i = 0; i < n; ++i, ++it_x, ++it_y, raw += ros.point_step) {
        Eigen::Vector2f coords(*it_x, *it_y);
        if (!coords.allFinite()) continue;
        PointXYT pt;
        pt.coords = coords;
        pt.t = off_t >= 0 ? readTs(raw, off_t, type_t, msg_t) : msg_t;
        msg->points.push_back(pt);
      }
    }
    msg->points.shrink_to_fit();
    return msg;
  }

  static std::shared_ptr<MessageBase>
  pc2ToAny(const rcutils_uint8_array_t& data) {
    auto ros = deserialize<sensor_msgs::msg::PointCloud2>(data);
    bool has_z = false;
    for (const auto& f : ros.fields) if (f.name == "z") { has_z = true; break; }
    return has_z ? pc2ToCloud<PointCloudXYZTData>(ros) : pc2ToCloud<PointCloudXYTData>(ros);
  }

  std::shared_ptr<MessageBase>
  pc2ToRaw(const rcutils_uint8_array_t& data) {
    auto ros = deserialize<sensor_msgs::msg::PointCloud2>(data);
    auto msg = std::make_shared<Message_<PointCloud2Data>>();
    msg->header = fromRosHeader(ros.header);
    msg->height = ros.height;
    msg->width  = ros.width;
    msg->fields.resize(ros.fields.size());
    for (size_t i = 0; i < ros.fields.size(); ++i) {
      msg->fields[i].name     = ros.fields[i].name;
      msg->fields[i].offset   = ros.fields[i].offset;
      msg->fields[i].datatype = ros.fields[i].datatype;
      msg->fields[i].count    = ros.fields[i].count;
    }
    msg->is_bigendian = ros.is_bigendian;
    msg->point_step   = ros.point_step;
    msg->row_step     = ros.row_step;
    msg->data         = std::move(ros.data);
    msg->is_dense     = ros.is_dense;
    return msg;
  }

  // the scan unprojected in the sensor plane, each point stamped with its
  // time_increment so it can be deskewed. Ranges out of [range_min, range_max] dropped
  static std::shared_ptr<MessageBase>
  laserScanToMsg(const rcutils_uint8_array_t& data) {
    auto ros = deserialize<sensor_msgs::msg::LaserScan>(data);
    auto msg = std::make_shared<Message_<PointCloudXYTData>>();
    msg->header = fromRosHeader(ros.header);
    const double msg_t = msg->header.stamp_ns * 1e-9;
    msg->points.reserve(ros.ranges.size());
    for (size_t i = 0; i < ros.ranges.size(); ++i) {
      const float r = ros.ranges[i];
      if (!std::isfinite(r) || r < ros.range_min || r > ros.range_max)
        continue;
      const float a = ros.angle_min + i * ros.angle_increment;
      PointXYT pt;
      pt.coords = Eigen::Vector2f(r * std::cos(a), r * std::sin(a));
      pt.t = msg_t + i * double(ros.time_increment);
      msg->points.push_back(pt);
    }
    msg->points.shrink_to_fit();
    return msg;
  }

  static std::shared_ptr<MessageBase>
  imuToMsg(const rcutils_uint8_array_t& data) {
    auto ros = deserialize<sensor_msgs::msg::Imu>(data);
    auto msg = std::make_shared<Message_<ImuData>>();
    msg->header           = fromRosHeader(ros.header);
    msg->orientation      = Eigen::Quaterniond(
        ros.orientation.w, ros.orientation.x,
        ros.orientation.y, ros.orientation.z);
    msg->angular_velocity    = {ros.angular_velocity.x,
                                ros.angular_velocity.y,
                                ros.angular_velocity.z};
    msg->linear_acceleration = {ros.linear_acceleration.x,
                                ros.linear_acceleration.y,
                                ros.linear_acceleration.z};
    return msg;
  }

  static std::shared_ptr<MessageBase>
  tfMessageToMsg(const rcutils_uint8_array_t& data) {
    auto ros = deserialize<tf2_msgs::msg::TFMessage>(data);
    auto msg = std::make_shared<Message_<TFMessageData>>();
    for (const auto& t : ros.transforms) {
      TransformData td;
      td.header         = fromRosHeader(t.header);
      td.child_frame_id = t.child_frame_id;
      td.translation    = {t.transform.translation.x,
                           t.transform.translation.y,
                           t.transform.translation.z};
      td.rotation       = Eigen::Quaterniond(t.transform.rotation.w,
                                             t.transform.rotation.x,
                                             t.transform.rotation.y,
                                             t.transform.rotation.z);
      msg->transforms.push_back(std::move(td));
    }
    return msg;
  }

  static std::shared_ptr<MessageBase>
  odometryToMsg(const rcutils_uint8_array_t& data) {
    auto ros = deserialize<nav_msgs::msg::Odometry>(data);
    auto msg = std::make_shared<Message_<OdometryData>>();
    msg->header           = fromRosHeader(ros.header);
    msg->child_frame_id   = ros.child_frame_id;
    msg->position         = {ros.pose.pose.position.x,
                             ros.pose.pose.position.y,
                             ros.pose.pose.position.z};
    msg->orientation      = Eigen::Quaterniond(ros.pose.pose.orientation.w,
                                               ros.pose.pose.orientation.x,
                                               ros.pose.pose.orientation.y,
                                               ros.pose.pose.orientation.z);
    msg->linear_velocity  = {ros.twist.twist.linear.x,
                             ros.twist.twist.linear.y,
                             ros.twist.twist.linear.z};
    msg->angular_velocity = {ros.twist.twist.angular.x,
                             ros.twist.twist.angular.y,
                             ros.twist.twist.angular.z};
    msg->pose_covariance  = Eigen::Map<const Eigen::Matrix<double,6,6,Eigen::RowMajor>>(ros.pose.covariance.data());
    msg->twist_covariance = Eigen::Map<const Eigen::Matrix<double,6,6,Eigen::RowMajor>>(ros.twist.covariance.data());
    return msg;
  }

  template <typename T> constexpr int DimFromTree_ = 0;
  template<> constexpr int DimFromTree_<kd_slam2_msgs::msg::KDTree2f> = 2;
  template<> constexpr int DimFromTree_<kd_slam2_msgs::msg::KDTree3f> = 3;

  template <typename T> struct TreeDataFromRos_;
  template<> struct TreeDataFromRos_<kd_slam2_msgs::msg::KDTree2f> { using type = KDTreeData2f; };
  template<> struct TreeDataFromRos_<kd_slam2_msgs::msg::KDTree3f> { using type = KDTreeData3f; };

  template <typename RosMsgType_>
  static std::shared_ptr<MessageBase>
  kdTreefToMsg_(const rcutils_uint8_array_t& data) {
    static constexpr int Dim=DimFromTree_<RosMsgType_>;
    using TreeDataType = typename TreeDataFromRos_<RosMsgType_>::type;
    auto ros = deserialize<RosMsgType_>(data);
    auto msg = std::make_shared<Message_<TreeDataType>>();
    msg->header    = fromRosHeader(ros.header);
    msg->src_topic = ros.src_topic;
    auto& tree     = msg->tree;
    tree._ts_start = ros.ts_start;
    for (int i = 0; i < Dim; ++i) {
      tree.root_mean[i]        = ros.root_mean[i];
      tree.root_eigenvalues[i] = ros.root_eigenvalues[i];
    }
    for (int col = 0; col < Dim; ++col)
      for (int row = 0; row < Dim; ++row)
        tree.root_eigenvectors(row, col) = ros.root_eigenvectors[col * Dim + row];
    size_t n = ros.nodes.size();
    tree._nodes_storage.resize(n);
    for (size_t i = 0; i < n; ++i) {
      const auto& k = ros.nodes[i];
      auto& nd      = tree._nodes_storage[i];
      for (int d = 0; d < Dim; ++d) nd._mean[d]      = k.mean[d];
      for (int d = 0; d < Dim; ++d) nd._direction[d] = k.direction[d];
      nd._idx_start = k.idx_start; nd._idx_end  = k.idx_end;
      nd._idx_left  = k.idx_left;  nd._idx_right = k.idx_right;
      nd._dts_mean  = k.dts_mean;  nd._dts_covariance = k.dts_covariance;
    }
    tree._nodes_ptr = n ? tree._nodes_storage.data() : nullptr;
    tree._num_nodes = n;
    return msg;
  }

  static std::shared_ptr<MessageBase>
  kdDescriptorToMsg(const rcutils_uint8_array_t& data) {
    auto ros = deserialize<kd_slam2_msgs::msg::KDDescriptor>(data);
    auto msg = std::make_shared<Message_<KDDescriptorData>>();
    msg->header            = fromRosHeader(ros.header);
    msg->src_topic         = ros.src_topic;
    msg->dim               = ros.dim;
    msg->level             = ros.level;
    msg->axes_canonization = ros.axes_canonization;
    msg->root_eigenvectors = ros.root_eigenvectors;
    msg->entries           = ros.entries;
    return msg;
  }

  const std::unordered_map<std::string, FromRosFn>& fromRosHandlers() {
    static const std::unordered_map<std::string, FromRosFn> m = {
      {"sensor_msgs/msg/PointCloud2",     pc2ToAny},
      {"sensor_msgs/msg/LaserScan",       laserScanToMsg},
      {"sensor_msgs/msg/Imu",             imuToMsg},
      {"nav_msgs/msg/Odometry",           odometryToMsg},
      {"tf2_msgs/msg/TFMessage",          tfMessageToMsg},
      {"kd_slam2_msgs/msg/KDTree2f",      kdTreefToMsg_<kd_slam2_msgs::msg::KDTree2f>},
      {"kd_slam2_msgs/msg/KDTree3f",      kdTreefToMsg_<kd_slam2_msgs::msg::KDTree3f>},
      {"kd_slam2_msgs/msg/KDDescriptor",  kdDescriptorToMsg},
    };
    return m;
  }

  // ===========================================================================
  // kd -> ROS
  // ===========================================================================

  static std_msgs::msg::Header makeHeader(const RosHeader& h) {
    std_msgs::msg::Header r;
    r.stamp.sec     = static_cast<int32_t>(h.stamp_ns / 1'000'000'000ULL);
    r.stamp.nanosec = static_cast<uint32_t>(h.stamp_ns % 1'000'000'000ULL);
    r.frame_id      = h.frame_id;
    return r;
  }

  static sensor_msgs::msg::PointField makeField(const char* name, uint32_t offset, uint8_t dtype) {
    sensor_msgs::msg::PointField f;
    f.name = name; f.offset = offset; f.datatype = dtype; f.count = 1;
    return f;
  }

  // internal: absolute t [s]; bag: uint32 [ns] relative to header (Ouster driver convention)
  static uint32_t relativeNs(double t, double msg_t) {
    double dt = (t - msg_t) * 1e9;
    if (dt <= 0.) return 0;
    if (dt >= 4294967295.) return 4294967295u;
    return static_cast<uint32_t>(std::llround(dt));
  }

  static sensor_msgs::msg::Imu toRosMsg(const ImuData& m) {
    sensor_msgs::msg::Imu r;
    r.header                = makeHeader(m.header);
    r.orientation.x         = m.orientation.x();
    r.orientation.y         = m.orientation.y();
    r.orientation.z         = m.orientation.z();
    r.orientation.w         = m.orientation.w();
    r.angular_velocity.x    = m.angular_velocity.x();
    r.angular_velocity.y    = m.angular_velocity.y();
    r.angular_velocity.z    = m.angular_velocity.z();
    r.linear_acceleration.x = m.linear_acceleration.x();
    r.linear_acceleration.y = m.linear_acceleration.y();
    r.linear_acceleration.z = m.linear_acceleration.z();
    return r;
  }

  static nav_msgs::msg::Odometry toRosMsg(const OdometryData& m) {
    nav_msgs::msg::Odometry r;
    r.header                  = makeHeader(m.header);
    r.child_frame_id          = m.child_frame_id;
    r.pose.pose.position.x    = m.position.x();
    r.pose.pose.position.y    = m.position.y();
    r.pose.pose.position.z    = m.position.z();
    r.pose.pose.orientation.x = m.orientation.x();
    r.pose.pose.orientation.y = m.orientation.y();
    r.pose.pose.orientation.z = m.orientation.z();
    r.pose.pose.orientation.w = m.orientation.w();
    r.twist.twist.linear.x    = m.linear_velocity.x();
    r.twist.twist.linear.y    = m.linear_velocity.y();
    r.twist.twist.linear.z    = m.linear_velocity.z();
    r.twist.twist.angular.x   = m.angular_velocity.x();
    r.twist.twist.angular.y   = m.angular_velocity.y();
    r.twist.twist.angular.z   = m.angular_velocity.z();
    Eigen::Map<Eigen::Matrix<double,6,6,Eigen::RowMajor>>(r.pose.covariance.data())  = m.pose_covariance;
    Eigen::Map<Eigen::Matrix<double,6,6,Eigen::RowMajor>>(r.twist.covariance.data()) = m.twist_covariance;
    return r;
  }

  static sensor_msgs::msg::PointCloud2 toRosMsg(const PointCloudXYZTData& m) {
    sensor_msgs::msg::PointCloud2 r;
    r.header     = makeHeader(m.header);
    r.height     = 1;
    r.width      = static_cast<uint32_t>(m.points.size());
    r.point_step = 16u;
    r.fields     = { makeField("x", 0, sensor_msgs::msg::PointField::FLOAT32),
                     makeField("y", 4, sensor_msgs::msg::PointField::FLOAT32),
                     makeField("z", 8, sensor_msgs::msg::PointField::FLOAT32),
                     makeField("t", 12, sensor_msgs::msg::PointField::UINT32) };
    r.is_bigendian = false;
    r.row_step     = r.point_step * r.width;
    r.is_dense     = true;
    r.data.resize(r.row_step);
    uint8_t* p = r.data.data();
    const double msg_t = m.header.stamp_ns * 1e-9;
    for (const auto& pt : m.points) {
      float x = pt.coords.x(), y = pt.coords.y(), z = pt.coords.z();
      memcpy(p, &x, 4); p += 4;
      memcpy(p, &y, 4); p += 4;
      memcpy(p, &z, 4); p += 4;
      uint32_t t = relativeNs(pt.t, msg_t); memcpy(p, &t, 4); p += 4;
    }
    return r;
  }

  static sensor_msgs::msg::PointCloud2 toRosMsg(const PointCloudXYTData& m) {
    sensor_msgs::msg::PointCloud2 r;
    r.header     = makeHeader(m.header);
    r.height     = 1;
    r.width      = static_cast<uint32_t>(m.points.size());
    r.point_step = 12u;
    r.fields     = { makeField("x", 0, sensor_msgs::msg::PointField::FLOAT32),
                     makeField("y", 4, sensor_msgs::msg::PointField::FLOAT32),
                     makeField("t", 8, sensor_msgs::msg::PointField::UINT32) };
    r.is_bigendian = false;
    r.row_step     = r.point_step * r.width;
    r.is_dense     = true;
    r.data.resize(r.row_step);
    uint8_t* p = r.data.data();
    const double msg_t = m.header.stamp_ns * 1e-9;
    for (const auto& pt : m.points) {
      float x = pt.coords.x(), y = pt.coords.y();
      memcpy(p, &x, 4); p += 4;
      memcpy(p, &y, 4); p += 4;
      uint32_t t = relativeNs(pt.t, msg_t); memcpy(p, &t, 4); p += 4;
    }
    return r;
  }

  // [claudio/gg] la nuvola organizzata (squeezer) come la pubblica ouster-ros: height=righe, width=colonne,
  // [claudio/gg] pixel vuoti a zero, t relativo all'header in ns. intensity/ambient/range nun ce stanno (buttati dallo squeezer)
  static sensor_msgs::msg::PointCloud2 toRosMsg(const PointCloudXYZTOrganizedData& m) {
    using PF = sensor_msgs::msg::PointField;
    sensor_msgs::msg::PointCloud2 r;
    r.header     = makeHeader(m.header);
    r.height     = static_cast<uint32_t>(m.rows);
    r.width      = static_cast<uint32_t>(m.columns);
    r.point_step = 20u;
    r.fields     = { makeField("x", 0, PF::FLOAT32),
                     makeField("y", 4, PF::FLOAT32),
                     makeField("z", 8, PF::FLOAT32),
                     makeField("t", 12, PF::UINT32),
                     makeField("reflectivity", 16, PF::UINT16),
                     makeField("ring", 18, PF::UINT16) };
    r.is_bigendian = false;
    r.row_step     = r.point_step * r.width;
    r.is_dense     = false;
    r.data.assign(static_cast<size_t>(r.row_step) * r.height, 0);
    const int64_t msg_ns = static_cast<int64_t>(m.header.stamp_ns);
    const size_t n = std::min(m.points.size(), static_cast<size_t>(r.width) * r.height);
    for (size_t i = 0; i < n; ++i) {
      const auto& pt = m.points[i];
      uint8_t* p = r.data.data() + i * r.point_step;
      float x = pt.coords.x(), y = pt.coords.y(), z = pt.coords.z();
      const int64_t dt = std::max<int64_t>(0, pt.t - msg_ns);
      uint32_t t    = static_cast<uint32_t>(std::min<int64_t>(dt, 4294967295LL));
      uint16_t refl = pt.reflectivity;
      uint16_t ring = static_cast<uint16_t>(i / r.width);
      memcpy(p,      &x,    4);
      memcpy(p + 4,  &y,    4);
      memcpy(p + 8,  &z,    4);
      memcpy(p + 12, &t,    4);
      memcpy(p + 16, &refl, 2);
      memcpy(p + 18, &ring, 2);
    }
    return r;
  }

  static tf2_msgs::msg::TFMessage toRosMsg(const TFMessageData& m) {
    tf2_msgs::msg::TFMessage r;
    for (const auto& td : m.transforms) {
      geometry_msgs::msg::TransformStamped ts;
      ts.header                  = makeHeader(td.header);
      ts.child_frame_id          = td.child_frame_id;
      ts.transform.translation.x = td.translation.x();
      ts.transform.translation.y = td.translation.y();
      ts.transform.translation.z = td.translation.z();
      ts.transform.rotation.x    = td.rotation.x();
      ts.transform.rotation.y    = td.rotation.y();
      ts.transform.rotation.z    = td.rotation.z();
      ts.transform.rotation.w    = td.rotation.w();
      r.transforms.push_back(std::move(ts));
    }
    return r;
  }

  static kd_slam2_msgs::msg::KDDescriptor toRosMsg(const KDDescriptorData& m) {
    kd_slam2_msgs::msg::KDDescriptor r;
    r.header            = makeHeader(m.header);
    r.src_topic         = m.src_topic;
    r.dim               = m.dim;
    r.level             = m.level;
    r.axes_canonization = m.axes_canonization;
    r.root_eigenvectors = m.root_eigenvectors;
    r.entries           = m.entries;
    return r;
  }

  template <typename RosTree, typename RosNode, int Dim, typename TreeData>
  static RosTree treeToRos(const TreeData& src) {
    RosTree ros;
    ros.header    = makeHeader(src.header);
    ros.src_topic = src.src_topic;
    ros.ts_start  = src.tree._ts_start;
    for (int i = 0; i < Dim; ++i) {
      ros.root_mean[i]        = src.tree.root_mean[i];
      ros.root_eigenvalues[i] = src.tree.root_eigenvalues[i];
    }
    for (int col = 0; col < Dim; ++col)
      for (int row = 0; row < Dim; ++row)
        ros.root_eigenvectors[col * Dim + row] =
            static_cast<float>(src.tree.root_eigenvectors(row, col));
    ros.nodes.resize(src.tree._num_nodes);
    for (size_t i = 0; i < src.tree._num_nodes; ++i) {
      const auto& n = src.tree._nodes_storage[i];
      RosNode& k    = ros.nodes[i];
      for (int d = 0; d < Dim; ++d) k.mean[d]      = n._mean[d];
      for (int d = 0; d < Dim; ++d) k.direction[d] = n._direction[d];
      k.idx_start = static_cast<uint32_t>(n._idx_start);
      k.idx_end   = static_cast<uint32_t>(n._idx_end);
      k.idx_left  = n._idx_left; k.idx_right = n._idx_right;
      k.dts_mean  = n._dts_mean; k.dts_covariance = n._dts_covariance;
    }
    return ros;
  }

  static kd_slam2_msgs::msg::KDTree2f toRosMsg(const KDTreeData2f& m) {
    return treeToRos<kd_slam2_msgs::msg::KDTree2f, kd_slam2_msgs::msg::KDNode2f, 2>(m);
  }

  static kd_slam2_msgs::msg::KDTree3f toRosMsg(const KDTreeData3f& m) {
    return treeToRos<kd_slam2_msgs::msg::KDTree3f, kd_slam2_msgs::msg::KDNode3f, 3>(m);
  }

  // er messaggio kd -> ROS -> cdr
  template <typename T>
  static rclcpp::SerializedMessage serializeAs(const MessageBase& m) {
    const T& data = static_cast<const Message_<T>&>(m);
    auto ros = toRosMsg(data);
    rclcpp::SerializedMessage ser;
    rclcpp::Serialization<decltype(ros)>{}.serialize_message(&ros, &ser);
    return ser;
  }

  const ToRos* toRos(const MessageBase& m) {
    static const std::unordered_map<std::type_index, ToRos> table = {
      {typeid(Message_<ImuData>),                     {"sensor_msgs/msg/Imu",             serializeAs<ImuData>}},
      {typeid(Message_<PointCloudXYZTData>),          {"sensor_msgs/msg/PointCloud2",     serializeAs<PointCloudXYZTData>}},
      {typeid(Message_<PointCloudXYTData>),           {"sensor_msgs/msg/PointCloud2",     serializeAs<PointCloudXYTData>}},
      {typeid(Message_<PointCloudXYZTOrganizedData>), {"sensor_msgs/msg/PointCloud2",     serializeAs<PointCloudXYZTOrganizedData>}},
      {typeid(Message_<OdometryData>),                {"nav_msgs/msg/Odometry",           serializeAs<OdometryData>}},
      {typeid(Message_<TFMessageData>),               {"tf2_msgs/msg/TFMessage",          serializeAs<TFMessageData>}},
      {typeid(Message_<KDTreeData2f>),                {"kd_slam2_msgs/msg/KDTree2f",      serializeAs<KDTreeData2f>}},
      {typeid(Message_<KDTreeData3f>),                {"kd_slam2_msgs/msg/KDTree3f",      serializeAs<KDTreeData3f>}},
      {typeid(Message_<KDDescriptorData>),            {"kd_slam2_msgs/msg/KDDescriptor",  serializeAs<KDDescriptorData>}},
    };
    auto it = table.find(typeid(m));
    return it == table.end() ? nullptr : &it->second;
  }

} // namespace kd_ros
