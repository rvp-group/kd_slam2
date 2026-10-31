#include "core/packet_logger.h"
#include <stdexcept>

PacketLogger::PacketLogger(int capacity):
  _queue(capacity),
  _dat_buf(4<<20),
  _ts_buf(1<<16) {
  _queue.drop_when_full=true;
}

PacketLogger::~PacketLogger() {
  close();
}

void PacketLogger::open(const std::string& base_filename) {
  // buffers must be set before open, or libstdc++ ignores them
  _dat.rdbuf()->pubsetbuf(_dat_buf.data(), _dat_buf.size());
  _ts.rdbuf()->pubsetbuf(_ts_buf.data(), _ts_buf.size());
  _dat.open(base_filename+".dat", std::ios::binary);
  _ts.open(base_filename+".ts");
  if (!_dat || !_ts)
    throw std::runtime_error("cannot open log files: "+base_filename);
  _writer_th=std::thread(&PacketLogger::_writer, this);
}

void PacketLogger::close() {
  if (!_writer_th.joinable())
    return;
  _queue.setDone();
  _writer_th.join();
  _dat.close();
  _ts.close();
}

void PacketLogger::push(uint64_t ts, int channel, const uint8_t* data, size_t size) {
  Packet p;
  p.ts=ts;
  p.channel=channel;
  p.payload.assign(data, data+size);
  _queue.push(std::move(p));
}

void PacketLogger::_writer() {
  uint64_t offset=0;
  Packet p;
  while (_queue.pop(p)) {
    _dat.write(reinterpret_cast<const char*>(p.payload.data()), p.payload.size());
    // the two files are buffered separately: after a crash a reader
    // must drop the trailing lines with offset+size beyond the .dat size
    _ts << p.ts << ' ' << p.channel << ' ' << offset << ' ' << p.payload.size() << '\n';
    offset+=p.payload.size();
  }
}
