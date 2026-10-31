#pragma once
#include <cstddef>
#include <cstdint>

struct OusterParser;

// a wire format, selected by name from the metadata.
// walks a packet and feeds the parser column by column
struct Profile {
  Profile(OusterParser& parser, size_t packet_size):
    _parser(parser),
    _packet_size(packet_size){}
  virtual ~Profile()=default;
  // returns -1 on wrong size, 0 otherwise
  virtual int parsePacket(const uint8_t* p, size_t size, uint64_t host_ts)=0;
  size_t packetSize() const { return _packet_size; }
protected:
  OusterParser& _parser;
  size_t _packet_size;
};
