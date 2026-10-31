#include "ouster/rng19_profile.h"
#include "ouster/ouster_parser.h"
#include "ouster/ouster_rng19_packets.h"

Rng19LidarProfile::Rng19LidarProfile(OusterParser& parser):
  Profile(parser,
          sizeof(PacketHeader)
          +parser.columns_per_packet*(sizeof(Rng19ColumnHeader)+parser.pixels_per_column*sizeof(Rng19ChannelBlock))
          +sizeof(PacketFooter)) {}

int Rng19LidarProfile::parsePacket(const uint8_t* packet, size_t size, uint64_t host_ts) {
  if (size!=_packet_size)
    return -1;
  auto& p=_parser;
  // unlike LEGACY, frame_id lives once per packet, not repeated per column
  const auto* pheader=reinterpret_cast<const PacketHeader*>(packet);
  const uint8_t* bstart=packet+sizeof(PacketHeader);
  const auto* first_column=reinterpret_cast<const Rng19ColumnHeader*>(bstart);
  p.checkFrame(pheader->frame_id, first_column->timestamp_ns, host_ts);
  for (int i=0; i<p.columns_per_packet; ++i) {
    const auto* header=reinterpret_cast<const Rng19ColumnHeader*>(bstart);
    const auto* rays=reinterpret_cast<const Rng19ChannelBlock*>(bstart+sizeof(Rng19ColumnHeader));
    if (header->status & 0x1) {
      p.beginColumn(header->measurement_id, header->timestamp_ns);
      for (int r=0; r<p.pixels_per_column; ++r)
        p.setPixel(r, rays[r].range, rays[r].reflectivity, rays[r].signal, rays[r].near_ir);
    } else
      ++p.dropped_columns;
    bstart=reinterpret_cast<const uint8_t*>(rays+p.pixels_per_column);
  }
  return 0;
}
