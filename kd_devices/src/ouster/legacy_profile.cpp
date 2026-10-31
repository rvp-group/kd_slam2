#include "ouster/legacy_profile.h"
#include "ouster/ouster_parser.h"
#include "ouster/ouster_legacy_packets.h"

LegacyLidarProfile::LegacyLidarProfile(OusterParser& parser):
  Profile(parser,
          parser.columns_per_packet*(sizeof(LegacyMeasurementBlockHeader)
                                     +parser.pixels_per_column*sizeof(LegacyChannelBlock)
                                     +sizeof(uint32_t))) {}

int LegacyLidarProfile::parsePacket(const uint8_t* packet, size_t size, uint64_t host_ts) {
  if (size!=_packet_size)
    return -1;
  auto& p=_parser;
  const uint8_t* bstart=packet;
  for (int i=0; i<p.columns_per_packet; ++i) {
    // a column: header, pixels, status
    const auto* header=reinterpret_cast<const LegacyMeasurementBlockHeader*>(bstart);
    const auto* rays=reinterpret_cast<const LegacyChannelBlock*>(bstart+sizeof(LegacyMeasurementBlockHeader));
    const uint32_t* status=reinterpret_cast<const uint32_t*>(rays+p.pixels_per_column);
    p.checkFrame(header->frame_id, header->timestamp_ns, host_ts);
    if (*status==0xffffffff) {
      p.beginColumn(header->measurement_id, header->timestamp_ns);
      for (int r=0; r<p.pixels_per_column; ++r)
        p.setPixel(r, rays[r].range, rays[r].reflectivity, rays[r].signal, rays[r].near_ir);
    } else
      ++p.dropped_columns;
    bstart=reinterpret_cast<const uint8_t*>(status+1);
  }
  return 0;
}

LegacyImuProfile::LegacyImuProfile(OusterParser& parser):
  Profile(parser, sizeof(LegacyIMUPacket)) {}

int LegacyImuProfile::parsePacket(const uint8_t* packet, size_t size, uint64_t host_ts) {
  if (size!=_packet_size)
    return -1;
  const LegacyIMUPacket& ip=*reinterpret_cast<const LegacyIMUPacket*>(packet);
  OusterImu imu;
  imu.host_stamp_ns=host_ts;
  imu.stamp_ns=ip.gyro_timestamp_ns;
  imu.acc_stamp_ns=ip.acc_timestamp_ns;
  imu.gyro_stamp_ns=ip.gyro_timestamp_ns;
  imu.accel[0]=ip.accel_x;
  imu.accel[1]=ip.accel_y;
  imu.accel[2]=ip.accel_z;
  imu.gyro[0]=ip.gyro_x;
  imu.gyro[1]=ip.gyro_y;
  imu.gyro[2]=ip.gyro_z;
  if (_parser.on_imu)
    _parser.on_imu(imu);
  return 0;
}
