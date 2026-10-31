#include "ouster/ouster_parser.h"
#include "ouster/legacy_profile.h"
#include "ouster/rng19_profile.h"
#include <stdexcept>

using namespace std;

OusterParser::OusterParser() {}

OusterParser::~OusterParser() {}

void OusterParser::configure(JsonMapItem& config) {
  auto it=config.find("ouster_metadata");
  if (it==config.end())
    throw std::runtime_error("ouster parser: no ouster_metadata in config");
  OusterMetadata metadata;
  fillOusterMetadata(*it->second->asMap(), metadata);

  // the transforms come in mm
  lidar_to_sensor=metadata.lidar_intrinsics.lidar_to_sensor_transform;
  lidar_to_sensor.translation()*=1e-3;
  imu_to_sensor=metadata.imu_intrinsics.imu_to_sensor_transform;
  imu_to_sensor.translation()*=1e-3;
  columns_per_packet=metadata.lidar_data_format.columns_per_packet;
  columns_per_frame=metadata.lidar_data_format.columns_per_frame;
  pixels_per_column=metadata.lidar_data_format.pixels_per_column;
  _b2l_t=metadata.beam_intrinsics.beam_to_lidar_transform.translation()*1e-3;
  _b2l_n=sqrt(_b2l_t.x()*_b2l_t.x()+_b2l_t.z()*_b2l_t.z());

  const auto& azimuths=metadata.beam_intrinsics.beam_azimuth_angles;
  const auto& altitudes=metadata.beam_intrinsics.beam_altitude_angles;
  if (azimuths.size()!=altitudes.size() || (int)azimuths.size()!=pixels_per_column)
    throw std::runtime_error("ouster parser: mismatch in beam config");
  _beam_vectors.clear();
  for (size_t i=0; i<azimuths.size(); ++i) {
    float az=azimuths[i]*(M_PI/180.f);
    float el=altitudes[i]*(M_PI/180.f);
    Eigen::Vector3f r=
      Eigen::AngleAxisf(-az, Eigen::Vector3f::UnitZ())
      *Eigen::AngleAxisf(-el, Eigen::Vector3f::UnitY())
      *Eigen::Vector3f::UnitX();
    _beam_vectors.push_back(r);
  }
  _angle_inc=-(2.f*M_PI)/columns_per_frame;

  const std::string& lidar_profile=metadata.config_params.udp_profile_lidar;
  if (lidar_profile=="LEGACY")
    _lidar_profile=std::make_unique<LegacyLidarProfile>(*this);
  else if (lidar_profile=="RNG19_RFL8_SIG16_NIR16")
    _lidar_profile=std::make_unique<Rng19LidarProfile>(*this);
  else
    throw std::runtime_error("unsupported udp_profile_lidar: "+lidar_profile);

  // IMU stays LEGACY on every sensor seen so far
  const std::string& imu_profile=metadata.config_params.udp_profile_imu;
  if (imu_profile!="LEGACY")
    throw std::runtime_error("unsupported udp_profile_imu: "+imu_profile);
  _imu_profile=std::make_unique<LegacyImuProfile>(*this);

  _frames_seen=0;
  _col=-1;
}

void OusterParser::parse(uint64_t host_ts, int channel, const uint8_t* data, size_t size) {
  Profile* profile=channel==0 ? _lidar_profile.get() : _imu_profile.get();
  if (!profile)
    throw std::runtime_error("ouster parser: parse before configure");
  if (profile->parsePacket(data, size, host_ts)<0)
    ++wrong_size_packets;
}

void OusterParser::checkFrame(uint16_t frame_id, uint64_t stamp_ns, uint64_t host_ts) {
  if (_frames_seen && frame_id==_cloud.frame_id)
    return;
  // the first scan is partial (we joined in the middle): dropped
  if (_frames_seen>=2) {
    ++frames;
    if (on_cloud)
      on_cloud(_cloud);
  }
  ++_frames_seen;
  _cloud.stamp_ns=stamp_ns;
  _cloud.host_stamp_ns=host_ts;
  _cloud.frame_id=frame_id;
  _cloud.width=columns_per_frame;
  _cloud.height=pixels_per_column;
  _cloud.points.assign(columns_per_frame*pixels_per_column, OusterPoint());
  _col=-1;
}

void OusterParser::beginColumn(uint16_t measurement_id, uint64_t stamp_ns) {
  if (measurement_id>=columns_per_frame) {
    _col=-1;
    ++dropped_columns;
    return;
  }
  ++valid_columns;
  _col=measurement_id;
  _col_t=stamp_ns>_cloud.stamp_ns ? stamp_ns-_cloud.stamp_ns : 0;
  _col_R=lidar_to_sensor.linear()
    *Eigen::AngleAxisf(_angle_inc*measurement_id, Eigen::Vector3f::UnitZ()).toRotationMatrix();
}

void OusterParser::setPixel(int row, uint32_t range, uint8_t reflectivity, uint16_t signal, uint16_t near_ir) {
  if (_col<0 || range==0)
    return;
  float r=range*1e-3f;
  Eigen::Vector3f ep=_col_R*(_beam_vectors[row]*(r-_b2l_n)+_b2l_t)+lidar_to_sensor.translation();
  OusterPoint& p=_cloud.points[row*columns_per_frame+_col];
  p.x=ep.x();
  p.y=ep.y();
  p.z=ep.z();
  p.t=_col_t;
  p.range=range;
  p.signal=signal;
  p.near_ir=near_ir;
  p.reflectivity=reflectivity;
  p.ring=row;
  p.column=_col;
}
