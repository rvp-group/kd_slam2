#pragma once
#include "ouster/ouster_metadata.h"
#include "kd_net/json_item.h"
#include <Eigen/Geometry>
#include <functional>
#include <memory>
#include <vector>

// one pixel, rosbag style: all the fields of the profile.
// pixels without return (range 0) or in invalid columns stay all zero
struct OusterPoint {
  float x=0, y=0, z=0;     // [m] sensor frame
  uint32_t t=0;            // [ns] since the first column of the scan
  uint32_t range=0;        // [mm]
  uint16_t signal=0;
  uint16_t near_ir=0;
  uint8_t  reflectivity=0;
  uint8_t  ring=0;         // beam index (row)
  uint16_t column=0;       // measurement_id
};

// organized: points[row*width+column], column = measurement_id (staggered)
struct OusterCloud {
  uint64_t stamp_ns=0;      // sensor clock, first column of the scan
  uint64_t host_stamp_ns=0; // host clock, arrival of the packet with that column
  uint16_t frame_id=0;
  int width=0;              // columns_per_frame
  int height=0;             // pixels_per_column
  std::vector<OusterPoint> points;
};

// accel [g], gyro [deg/s], as sent by the sensor
struct OusterImu {
  uint64_t host_stamp_ns=0;
  uint64_t stamp_ns=0;      // sensor clock (gyro)
  uint64_t acc_stamp_ns=0;
  uint64_t gyro_stamp_ns=0;
  float accel[3]={0,0,0};
  float gyro[3]={0,0,0};
};

struct Profile;

// decodes the raw packets of an ouster into clouds and imu readings.
// hooks to a device: configure() on on_config, parse() on on_data.
// the first (partial) scan is dropped, a scan is emitted when the next starts
struct OusterParser {
  OusterParser();
  ~OusterParser();
  void configure(JsonMapItem& config); // reads "ouster_metadata", throws if unsupported
  void parse(uint64_t host_ts, int channel, const uint8_t* data, size_t size); // 0 lidar, 1 imu

  std::function<void(const OusterCloud&)> on_cloud;
  std::function<void(const OusterImu&)> on_imu;

  Eigen::Isometry3f lidar_to_sensor=Eigen::Isometry3f::Identity(); // [m]
  Eigen::Isometry3f imu_to_sensor=Eigen::Isometry3f::Identity();   // [m]
  int columns_per_packet=0;
  int columns_per_frame=0;
  int pixels_per_column=0;

  // stats
  size_t frames=0;
  size_t valid_columns=0;
  size_t dropped_columns=0;
  size_t wrong_size_packets=0;

  // called by the profiles
  void checkFrame(uint16_t frame_id, uint64_t stamp_ns, uint64_t host_ts);
  void beginColumn(uint16_t measurement_id, uint64_t stamp_ns);
  void setPixel(int row, uint32_t range, uint8_t reflectivity, uint16_t signal, uint16_t near_ir);

protected:
  std::unique_ptr<Profile> _lidar_profile;
  std::unique_ptr<Profile> _imu_profile;
  std::vector<Eigen::Vector3f> _beam_vectors;
  Eigen::Vector3f _b2l_t=Eigen::Vector3f::Zero();
  float _b2l_n=0;
  float _angle_inc=0;
  size_t _frames_seen=0;
  OusterCloud _cloud;
  int _col=-1;
  uint32_t _col_t=0;
  Eigen::Matrix3f _col_R=Eigen::Matrix3f::Identity();
};
