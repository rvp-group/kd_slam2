#include "core/device_file.h"
#include "ouster/ouster_sensor.h"
#include "ouster/ouster_parser.h"
#include "srrg_system_utils/parse_command_line.h"
#include <arpa/inet.h>
#include <signal.h>
#include <atomic>
#include <fstream>
#include <iostream>
#include <memory>
#include <thread>

using namespace std;

const char* banner[]={
  "ouread: decodes an ouster (dump or live) and prints what it sees",
  "usage: ouread [options] <dump base | sensor ip>",
  0
};

static volatile sig_atomic_t running=true;

static void sigintHandler(int){
  running=false;
}

int main(int argc, char** argv) {
  srrg2_core::ParseCommandLine cmd(argv, banner);
  srrg2_core::ArgumentInt  a_cloud(&cmd, "n", "cloud", "write the n-th cloud as <name>_<n>.xyz (x y z t ring reflectivity, t in ns from scan start)", -1);
  srrg2_core::ArgumentFlag a_imu  (&cmd, "i", "imu",   "print every imu reading");
  cmd.parse();
  if (cmd.lastParsedArgs().size()!=1) {
    cerr << cmd.options() << endl;
    return -1;
  }
  const std::string source=cmd.lastParsedArgs()[0];

  // an ip is a live sensor, anything else a dump
  std::unique_ptr<DeviceBase> dev;
  std::string name;
  in_addr addr;
  if (inet_pton(AF_INET, source.c_str(), &addr)==1) {
    auto sensor=new OusterSensor;
    sensor->param_host.setValue(source);
    dev.reset(sensor);
    name="ouster";
  } else {
    auto file=new DeviceFile;
    file->param_base_filename.setValue(source);
    dev.reset(file);
    name=source.substr(source.find_last_of('/')+1);
  }

  OusterParser parser;
  size_t num_clouds=0;
  dev->on_config=[&](JsonMapItem& config) { parser.configure(config); };
  dev->on_data=[&](uint64_t ts, int channel, const uint8_t* data, size_t size) {
    parser.parse(ts, channel, data, size);
  };
  parser.on_cloud=[&](const OusterCloud& cloud) {
    size_t valid=0;
    uint32_t t_max=0;
    for (const auto& p: cloud.points) {
      if (!p.range)
        continue;
      ++valid;
      t_max=std::max(t_max, p.t);
    }
    cout << "cloud " << num_clouds
         << " frame " << cloud.frame_id
         << " stamp " << cloud.stamp_ns
         << " host " << cloud.host_stamp_ns
         << " size " << cloud.width << "x" << cloud.height
         << " valid " << valid
         << " t_max " << t_max*1e-6 << " ms" << endl;
    if ((int)num_clouds==a_cloud.value()) {
      std::string filename=name+"_"+std::to_string(num_clouds)+".xyz";
      ofstream os(filename);
      for (const auto& p: cloud.points)
        if (p.range)
          os << p.x << " " << p.y << " " << p.z << " " << p.t << " " << (int)p.ring << " " << (int)p.reflectivity << "\n";
      cout << "written " << filename << endl;
    }
    ++num_clouds;
  };
  parser.on_imu=[&](const OusterImu& imu) {
    if (!a_imu.isSet())
      return;
    cout << "imu stamp " << imu.stamp_ns
         << " host " << imu.host_stamp_ns
         << " acc " << imu.accel[0] << " " << imu.accel[1] << " " << imu.accel[2]
         << " gyro " << imu.gyro[0] << " " << imu.gyro[1] << " " << imu.gyro[2] << endl;
  };

  signal(SIGINT, sigintHandler);
  dev->open();
  // spin in a thread, so that ctrl-c can stop a live sensor
  std::atomic<bool> spin_done{false};
  std::thread spin_th([&]{ dev->spin(1000); spin_done=true; });
  while (running && !spin_done)
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  dev->stop();
  spin_th.join();
  dev->close();

  cout << "clouds " << num_clouds
       << " frames " << parser.frames
       << " columns valid/dropped " << parser.valid_columns << "/" << parser.dropped_columns
       << " wrong size packets " << parser.wrong_size_packets << endl;
}
