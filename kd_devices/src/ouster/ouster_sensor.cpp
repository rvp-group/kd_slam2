#include "srrg_boss/serializable.h"
#include "ouster/ouster_sensor.h"
#include "kd_net/tiny_http.h"
#include "kd_net/json_parser.h"
#include "core/clock_utils.h"
#include <sys/socket.h>
#include <sys/select.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <thread>
#include <chrono>
#include <unistd.h>
#include <cerrno>
#include <stdexcept>
#include <iostream>

using namespace std;
using namespace kd_net;

static JsonItemBase& getKey(JsonMapItem& m, const std::string& key) {
  auto it=m.find(key);
  if (it==m.end())
    throw std::runtime_error("ouster metadata: missing "+key);
  return *it->second;
}

static int bindUdp(int port) {
  int fd=socket(AF_INET, SOCK_DGRAM, 0);
  if (fd<0)
    throw std::runtime_error("ouster: cannot open udp socket");
  sockaddr_in addr{};
  addr.sin_family=AF_INET;
  addr.sin_addr.s_addr=INADDR_ANY;
  addr.sin_port=htons(port);
  if (bind(fd, (sockaddr*)&addr, sizeof(addr))<0) {
    ::close(fd);
    throw std::runtime_error("ouster: cannot bind udp port "+std::to_string(port));
  }
  return fd;
}

static HTTPResponse httpRequest(const std::string& host, uint16_t port,
                                const std::string& method, const std::string& path,
                                const std::string& body="") {
  HTTPRequest req;
  req.method=method;
  req.path=path;
  req.headers.push_back(std::make_pair("Host", host));
  req.headers.push_back(std::make_pair("Connection", "close"));
  if (body.size()) {
    req.headers.push_back(std::make_pair("Content-Type", "application/json"));
    req.payload.assign(body.begin(), body.end());
  }
  return sendRequest(req, host, port);
}

static std::unique_ptr<JsonItemBase> getMetadata(const std::string& host, uint16_t port) {
  HTTPResponse resp=httpRequest(host, port, "GET", "/api/v1/sensor/metadata");
  if (resp.status!=200)
    throw std::runtime_error("ouster: no metadata from "+host);
  auto meta=JsonParser::parse(std::string(resp.payload.begin(), resp.payload.end()));
  if (!meta)
    throw std::runtime_error("ouster: cannot parse metadata");
  return meta;
}

// the address of our interface that routes to the sensor
static std::string localAddressTo(const std::string& host) {
  sockaddr_in addr{};
  addr.sin_family=AF_INET;
  addr.sin_port=htons(9); // any port, connect on udp sends nothing
  if (inet_pton(AF_INET, host.c_str(), &addr.sin_addr)<=0)
    throw std::runtime_error("ouster: host must be an ip: "+host);
  int fd=socket(AF_INET, SOCK_DGRAM, 0);
  socklen_t len=sizeof(addr);
  bool ok=fd>=0
    && connect(fd, (sockaddr*)&addr, sizeof(addr))==0
    && getsockname(fd, (sockaddr*)&addr, &len)==0;
  if (fd>=0)
    ::close(fd);
  if (!ok)
    throw std::runtime_error("ouster: no route to "+host);
  char buf[INET_ADDRSTRLEN];
  return inet_ntop(AF_INET, &addr.sin_addr, buf, sizeof(buf));
}

// the sensor is configured if running with the requested params
static bool isConfigured(JsonItemBase& meta, const std::string& dest, const std::string& mode) {
  auto& root=*meta.asMap();
  auto& params=*getKey(root, "config_params").asMap();
  auto& info=*getKey(root, "sensor_info").asMap();
  return getKey(info, "status").asString()=="RUNNING"
    && getKey(params, "udp_dest").asString()==dest
    && (mode.empty() || getKey(params, "lidar_mode").asString()==mode);
}

void OusterSensor::open() {
  if (_lidar_fd>=0)
    throw std::runtime_error("ouster already opened");
  const std::string& host=param_host.constValue();
  uint16_t http_port=param_http_port.constValue();
  const std::string& udp_dest=param_udp_dest.constValue();
  const std::string& lidar_mode=param_lidar_mode.constValue();
  std::string dest=udp_dest.empty() ? localAddressTo(host) : udp_dest;
  auto meta=getMetadata(host, http_port);
  if (!isConfigured(*meta, dest, lidar_mode)) {
    std::string body="{\"udp_dest\": \""+dest+"\"";
    if (!lidar_mode.empty())
      body+=", \"lidar_mode\": \""+lidar_mode+"\"";
    body+="}";
    cerr << "ouster: configuring " << body << endl;
    HTTPResponse resp=httpRequest(host, http_port, "POST", "/api/v1/sensor/config", body);
    if (resp.status!=204 && resp.status!=200)
      throw std::runtime_error("ouster: config rejected ("+std::to_string(resp.status)+"): "+body);
    // the sensor reinitializes, wait until it runs with the new params
    bool configured=false;
    for (int i=0; i<60 && !configured; ++i) {
      std::this_thread::sleep_for(std::chrono::seconds(1));
      try {
        meta=getMetadata(host, http_port);
        configured=isConfigured(*meta, dest, lidar_mode);
      } catch (const std::exception&) {
        // not answering while reinitializing
      }
    }
    if (!configured)
      throw std::runtime_error("ouster: not running after configuration");
  }

  // old firmwares lack these: we don't support them
  auto& root=*meta->asMap();
  getKey(root, "beam_intrinsics");
  getKey(root, "lidar_data_format");
  auto& params=*getKey(root, "config_params").asMap();
  int lidar_port=getKey(params, "udp_port_lidar").asInt();
  int imu_port=getKey(params, "udp_port_imu").asInt();

  _lidar_fd=bindUdp(lidar_port);
  try {
    _imu_fd=bindUdp(imu_port);
  } catch (...) {
    ::close(_lidar_fd);
    _lidar_fd=-1;
    throw;
  }

  _config.reset(new JsonMapItem);
  auto channels=std::make_unique<JsonVectorItem>();
  channels->push_back(std::make_unique<JsonSingleItem>("OUSTER_LIDAR"));
  channels->push_back(std::make_unique<JsonSingleItem>("OUSTER_IMU"));
  (*_config)["channels"]=std::move(channels);
  (*_config)["host"]=std::make_unique<JsonSingleItem>(host);
  (*_config)["ouster_metadata"]=std::move(meta);
  if (on_config)
    on_config(*_config);
}

void OusterSensor::_spin(int timeout_ms) {
  static constexpr int BUF_SIZE=1<<16; // max udp datagram
  std::vector<uint8_t> buf(BUF_SIZE);
  const int fds[2]={_lidar_fd, _imu_fd};
  const int max_fd=std::max(_lidar_fd, _imu_fd);
  while (spinning) {
    auto timeout=msec2timeval(timeout_ms);
    fd_set readfds;
    FD_ZERO(&readfds);
    FD_SET(_lidar_fd, &readfds);
    FD_SET(_imu_fd, &readfds);
    int retval=select(max_fd+1, &readfds, NULL, NULL, &timeout);
    if (retval<0) {
      if (errno==EINTR)
        continue;
      throw std::runtime_error("ouster: select error");
    }
    if (retval==0) {
      cerr << "ouster: udp timeout" << endl;
      continue;
    }
    for (int channel=0; channel<2; ++channel) {
      if (!FD_ISSET(fds[channel], &readfds))
        continue;
      ssize_t size=recv(fds[channel], buf.data(), BUF_SIZE, 0);
      struct timespec htime;
      clock_gettime(CLOCK_MONOTONIC, &htime);
      if (size<=0)
        continue;
      if (on_data)
        on_data(timespec2nsec(htime), channel, buf.data(), size);
    }
  }
}

void OusterSensor::close() {
  stop();
  if (_lidar_fd>=0)
    ::close(_lidar_fd);
  if (_imu_fd>=0)
    ::close(_imu_fd);
  _lidar_fd=-1;
  _imu_fd=-1;
}

OusterSensor::~OusterSensor() {
  close();
}

static void __attribute__((constructor)) registerOusterSensor() {
  BOSS_REGISTER_CLASS(OusterSensor);
}
