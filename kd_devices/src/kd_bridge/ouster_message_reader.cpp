#include "srrg_boss/serializable.h"
#include "kd_bridge/ouster_message_reader.h"
#include "kd_bridge/ouster_event.h"
#include "kd_io/slam_message_data.h"
#include <stdexcept>

namespace kd_devices {
  using namespace kd_slam;
  using namespace kd_slam::event;

  OusterMessageReader::OusterMessageReader() {
    message_queue.reset(new MessageQueueBounded(param_capacity.constValue()));
  }

  bool OusterMessageReader::isOpen() const {
    return _run_flag;
  }

  static bool hasChannel(JsonMapItem& config, const std::string& channel) {
    auto it=config.find("channels");
    if (it==config.end())
      return false;
    for (auto& c: *it->second->asVector())
      if (c->asString()==channel)
        return true;
    return false;
  }

  void OusterMessageReader::open() {
    if (_run_flag)
      return;
    auto dev=param_device.constValue();
    if (!dev)
      throw std::runtime_error("OusterMessageReader ["+name()+"]: no device");
    message_queue->capacity=param_capacity.constValue();
    message_queue->drop_when_full=dev->isLive();

    dev->on_config=[this, dev](JsonMapItem& config) {
      try {
        if (!hasChannel(config, "OUSTER_LIDAR") || !hasChannel(config, "OUSTER_IMU"))
          throw std::runtime_error("no OUSTER_LIDAR/OUSTER_IMU channels");
        _parser.configure(config);
      } catch (const std::exception& e) {
        throw std::runtime_error("OusterMessageReader ["+name()+"]: device ["
                                 +dev->name()+"] is not an ouster: "+e.what());
      }
    };
    dev->on_data=[this](uint64_t ts, int channel, const uint8_t* data, size_t size) {
      _parser.parse(ts, channel, data, size);
    };

    _parser.on_cloud=[this](const OusterCloud& cloud) {
      auto msg=std::make_shared<Message_<PointCloudXYZTData> >();
      msg->topic="/ouster/points";
      msg->log_stamp_ns=cloud.stamp_ns;
      msg->header.stamp_ns=cloud.stamp_ns;
      msg->header.frame_id="os_sensor";
      msg->points.reserve(cloud.points.size());
      for (const auto& p: cloud.points) {
        if (!p.range)
          continue;
        msg->points.push_back(PointXYZT{Eigen::Vector3f(p.x, p.y, p.z),
                                        (cloud.stamp_ns+p.t)*1e-9});
      }
      _push(msg, _num_clouds, _dropped_clouds);
    };

    _parser.on_imu=[this](const OusterImu& imu) {
      auto msg=std::make_shared<Message_<ImuData> >();
      msg->topic="/ouster/imu";
      msg->log_stamp_ns=imu.stamp_ns;
      msg->header.stamp_ns=imu.stamp_ns;
      msg->orientation.setIdentity();
      msg->angular_velocity=Eigen::Vector3d(imu.gyro[0], imu.gyro[1], imu.gyro[2])*M_PI/180.;
      msg->linear_acceleration=Eigen::Vector3d(imu.accel[0], imu.accel[1], imu.accel[2])*9.81;
      _push(msg, _num_imus, _dropped_imus);
    };

    dev->open();
    QueueMessageReader::open();
    _run_flag=true;
    _run_th=std::thread(&OusterMessageReader::_run, this);
  }

  void OusterMessageReader::_push(std::shared_ptr<MessageBase> msg, size_t& num, size_t& dropped) {
    int drops=message_queue->num_drops;
    message_queue->push(std::move(msg));
    if (message_queue->num_drops!=drops)
      ++dropped;
    else
      ++num;
    if (!event_sinks.empty()) {
      OusterEvent ev;
      ev.num_imus=_num_imus;
      ev.num_clouds=_num_clouds;
      ev.dropped_imus=_dropped_imus;
      ev.dropped_clouds=_dropped_clouds;
      ev.q_capacity=message_queue->capacity;
      ev.q_size=message_queue->size();
      pushEvent(std::make_shared<OusterEvent>(ev));
    }
  }

  // spins the device until the end of the dump or close()
  void OusterMessageReader::_run() {
    param_device.constValue()->spin(1000);
    message_queue->push(nullptr);
    message_queue->setDone();
  }

  void OusterMessageReader::close() {
    if (!_run_flag)
      return;
    auto dev=param_device.constValue();
    dev->stop();
    // a replay may be blocked on a full queue: drain up to the end marker
    std::shared_ptr<MessageBase> m;
    while (message_queue->pop(m) && m);
    if (_run_th.joinable())
      _run_th.join();
    dev->close();
    dev->on_data=nullptr;
    dev->on_config=nullptr;
    _run_flag=false;
  }

  OusterMessageReader::~OusterMessageReader(){
    close();
  }

  void __attribute__((constructor)) registerTypes() {
    BOSS_REGISTER_CLASS(OusterMessageReader);
  }
}
