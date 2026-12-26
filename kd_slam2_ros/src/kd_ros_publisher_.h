#pragma once
#include <atomic>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include "kd_slam/map/map_frame_collector_impl_.h"
#include "kd_slam/utils/geometry_.h"

namespace kd_slam {

  // [cl/gg] er cacatore pe' rviz: un collector co' la coda sua, un thread suo drena e pubblica. Slam nun aspetta ROS.
  // [cl/gg] KF = marker POINTS (ns "kf", id=ref) ner frame kf_<ref>, frame_locked: rviz li risposta da solo quanno cambiano le TF.
  // [cl/gg] la geometria der KF se rimanda (stesso id = sostituisce) quanno nasce e quanno la mop la rifa'.
  // [claudio] pose dei KF su /tf_static: chi arriva tardi (rviz) se le becca tutte.
  template <typename NodeType_>
  struct KDRosPublisher_ : public map::MapFrameCollector_<NodeType_> {
    using BaseType     = map::MapFrameCollector_<NodeType_>;
    using IsometryType = typename BaseType::IsometryType;
    using EvAdded = typename BaseType::EvAdded;
    using EvKF    = typename BaseType::EvKF;
    using EvOdom  = typename BaseType::EvOdom;
    using EvPGO   = typename BaseType::EvPGO;
    using EvReset = typename BaseType::EvReset;
    using MarkerArray = visualization_msgs::msg::MarkerArray;
    using Marker      = visualization_msgs::msg::Marker;
    using Cloud       = sensor_msgs::msg::PointCloud2;

    std::string map_frame  = "map";
    std::string base_frame = "kd_base";
    float point_size = 0.05f;

    KDRosPublisher_(rclcpp::Node::SharedPtr node_): node(node_) {
      this->keep_geometry = true;  // [cl/gg] i vpoints dei KF ce servono pe' rimandalli
      this->setCapacity(-1);
      auto latched = rclcpp::QoS(1000).reliable().transient_local();  // [claudio] 1000 messaggi tenuti pe' chi arriva tardi
      _kf_pub    = node->create_publisher<MarkerArray>("kd/keyframes", latched);
      _edges_pub = node->create_publisher<MarkerArray>("kd/edges", rclcpp::QoS(1).reliable().transient_local());
      _cloud_pub = node->create_publisher<Cloud>("kd/current", 10);
      _tf        = std::make_shared<tf2_ros::TransformBroadcaster>(node);
      _tf_static = std::make_shared<tf2_ros::StaticTransformBroadcaster>(node);

      this->template registerCallback<EvKF>([this](std::shared_ptr<EvKF> ev) {
        sendKF(ev->kf_ref);
        sendKFPoses();
        sendEdges();
      });
      this->template registerCallback<EvAdded>([this](std::shared_ptr<EvAdded> ev) {
        if (ev->reason != map::FrameAddedMop)
          return;
        for (auto& [ref, kf] : this->_keyframes)  // [cl/gg] la mop ha rifatto un KF? se rimanda
          if (kf->count == ev->count)
            sendKF(ref);
      });
      this->template registerCallback<EvOdom>([this](std::shared_ptr<EvOdom> ev) {
        sendCurrent(ev->pose_global, ev->ts);
      });
      this->template registerCallback<EvPGO>([this](std::shared_ptr<EvPGO> ev) {
        sendKFPoses();
        sendEdges();
      });
      this->template registerCallback<EvReset>([this](std::shared_ptr<EvReset> ev) {
        MarkerArray ma;
        ma.markers.resize(1);
        ma.markers[0].action = Marker::DELETEALL;
        _kf_pub->publish(ma);
        _edges_pub->publish(ma);
      });

      _thread = std::thread([this]() {
        pthread_setname_np(pthread_self(), "ros_pub");
        while (! _done) {
          this->drain();
          std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        this->drain();  // [cl/gg] dopo setDone drain consegna tutto
      });
    }

    ~KDRosPublisher_() {
      setDone();
    }

    void setDone() override {
      BaseType::setDone();
      _done = true;
      if (_thread.joinable())
        _thread.join();
    }

  protected:
    static geometry_msgs::msg::Transform toMsg(const IsometryType& iso_) {
      Eigen::Isometry3f iso = geometry::toIsometry3f(iso_);
      Eigen::Quaternionf q(iso.linear());
      geometry_msgs::msg::Transform t;
      t.translation.x = iso.translation().x();
      t.translation.y = iso.translation().y();
      t.translation.z = iso.translation().z();
      t.rotation.x = q.x();
      t.rotation.y = q.y();
      t.rotation.z = q.z();
      t.rotation.w = q.w();
      return t;
    }

    static geometry_msgs::msg::Point toPoint(const typename BaseType::VectorType& v) {
      geometry_msgs::msg::Point p;
      p.x = v.x();
      p.y = v.y();
      p.z = 0;
      if constexpr (BaseType::Dim == 3)
        p.z = v.z();
      return p;
    }

    void sendKF(int ref) {
      auto it = this->_keyframes.find(ref);
      if (it == this->_keyframes.end() || ! it->second)
        return;
      MarkerArray ma;
      ma.markers.resize(1);
      Marker& m = ma.markers[0];
      m.header.frame_id = "kf_" + std::to_string(ref);
      m.ns = "kf";
      m.id = ref;
      m.type = Marker::POINTS;
      m.action = Marker::ADD;
      m.frame_locked = true;
      m.pose.orientation.w = 1;
      m.scale.x = m.scale.y = point_size;
      // [claudio] colore per KF, a occhio: nun e' la palette der viewer
      m.color.r = 0.3f + 0.7f * ((ref * 37) % 100) / 100.f;
      m.color.g = 0.3f + 0.7f * ((ref * 61) % 100) / 100.f;
      m.color.b = 0.3f + 0.7f * ((ref * 89) % 100) / 100.f;
      m.color.a = 1;
      m.points.reserve(it->second->vpoints.size());
      for (const auto& vp : it->second->vpoints)
        m.points.push_back(toPoint(vp.point));
      _kf_pub->publish(ma);
    }

    // [claudio] lo static broadcaster rimanda tutto er mucchio ogni vorta: O(KF) a PGO, ce sta
    void sendKFPoses() {
      std::vector<geometry_msgs::msg::TransformStamped> tfs;
      tfs.reserve(this->_keyframes.size());
      for (auto& [ref, kf] : this->_keyframes) {
        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = node->now();
        t.header.frame_id = map_frame;
        t.child_frame_id = "kf_" + std::to_string(ref);
        t.transform = toMsg(kf->pose_in_kf);  // [cl/gg] pe' i KF pose_in_kf e' la globale
        tfs.push_back(t);
      }
      _tf_static->sendTransform(tfs);
    }

    void sendEdges() {
      MarkerArray ma;
      ma.markers.resize(1);
      Marker& m = ma.markers[0];
      m.header.frame_id = map_frame;
      m.ns = "edges";
      m.id = 0;
      m.type = Marker::LINE_LIST;
      m.action = Marker::ADD;
      m.pose.orientation.w = 1;
      m.scale.x = point_size * 0.5f;
      m.color.r = m.color.g = m.color.b = 0.8f;
      m.color.a = 1;
      for (auto& [key, f] : this->_factors_map) {
        if (! f->is_enabled)
          continue;
        auto a = this->_keyframes.find(f->from_ref);
        auto b = this->_keyframes.find(f->to_ref);
        if (a == this->_keyframes.end() || b == this->_keyframes.end())
          continue;
        m.points.push_back(toPoint(a->second->pose_in_kf.translation()));
        m.points.push_back(toPoint(b->second->pose_in_kf.translation()));
      }
      _edges_pub->publish(ma);
    }

    // [cl/gg] er frame corrente: TF map -> kd_base co' la posa dell'odometria, nuvola ner frame suo
    void sendCurrent(const IsometryType& pose_global, double ts) {
      rclcpp::Time stamp(static_cast<int64_t>(ts * 1e9));
      geometry_msgs::msg::TransformStamped t;
      t.header.stamp = stamp;
      t.header.frame_id = map_frame;
      t.child_frame_id = base_frame;
      t.transform = toMsg(pose_global);
      _tf->sendTransform(t);
      if (! this->_current)
        return;
      const auto& vps = this->_current->vpoints;
      Cloud c;
      c.header.stamp = stamp;
      c.header.frame_id = base_frame;
      sensor_msgs::PointCloud2Modifier mod(c);
      mod.setPointCloud2FieldsByString(1, "xyz");
      mod.resize(vps.size());
      sensor_msgs::PointCloud2Iterator<float> x(c, "x"), y(c, "y"), z(c, "z");
      for (const auto& vp : vps) {
        auto p = toPoint(vp.point);
        *x = p.x; *y = p.y; *z = p.z;
        ++x; ++y; ++z;
      }
      _cloud_pub->publish(c);
    }

    rclcpp::Node::SharedPtr node;
    rclcpp::Publisher<MarkerArray>::SharedPtr _kf_pub, _edges_pub;
    rclcpp::Publisher<Cloud>::SharedPtr _cloud_pub;
    std::shared_ptr<tf2_ros::TransformBroadcaster> _tf;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> _tf_static;
    std::atomic<bool> _done{false};
    std::thread _thread;
  };

} // namespace kd_slam
