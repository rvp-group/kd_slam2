#include "srrg_boss/serializable.h"
#include "core/device_file.h"
#include "kd_net/json_parser.h"
#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#include <sstream>
#include <stdexcept>

using namespace std;
using namespace kd_net;

void DeviceFile::open() {
  const std::string& base_filename=param_base_filename.constValue();
  if (fd>=0)
    throw std::runtime_error("device file already opened");
  std::ifstream js(base_filename+".json");
  if (!js)
    throw std::runtime_error("cannot open "+base_filename+".json");
  std::stringstream ss;
  ss << js.rdbuf();
  _json=JsonParser::parse(ss.str());
  if (!_json)
    throw std::runtime_error("cannot parse "+base_filename+".json");
  auto& root=*_json->asMap();
  auto ch=root.find("channels");
  if (ch==root.end())
    throw std::runtime_error("no channels in "+base_filename+".json");
  _num_channels=ch->second->asVector()->size();

  _ts.open(base_filename+".ts");
  if (!_ts)
    throw std::runtime_error("cannot open "+base_filename+".ts");

  fd=::open((base_filename+".dat").c_str(), O_RDONLY);
  if (fd<0)
    throw std::runtime_error("cannot open "+base_filename+".dat");
  struct stat sb;
  fstat(fd, &sb);
  _data_size=sb.st_size;
  if (_data_size) {
    void* p=mmap(NULL, _data_size, PROT_READ, MAP_PRIVATE, fd, 0);
    if (p==MAP_FAILED)
      throw std::runtime_error("cannot mmap "+base_filename+".dat");
    madvise(p, _data_size, MADV_SEQUENTIAL);
    _data=(const uint8_t*)p;
  }
  if (on_config)
    on_config(root);
}

void DeviceFile::_spin(int timeout_ms) {
  uint64_t ts;
  int channel;
  size_t offset, size;
  while (spinning && _ts >> ts >> channel >> offset >> size) {
    // after a crash the .ts can run past the .dat
    if (offset+size>_data_size)
      break;
    if (on_data)
      on_data(ts, channel, _data+offset, size);
  }
  spinning=false;
}

void DeviceFile::close() {
  stop();
  if (_data)
    munmap((void*)_data, _data_size);
  _data=nullptr;
  _data_size=0;
  if (fd>=0)
    ::close(fd);
  fd=-1;
  _ts.close();
}

DeviceFile::~DeviceFile() {
  close();
}

static void __attribute__((constructor)) registerDeviceFile() {
  BOSS_REGISTER_CLASS(DeviceFile);
}
