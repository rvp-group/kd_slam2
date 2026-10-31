#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <list>

namespace kd_slam {
  struct DrawableBase {
    int cloud_decimation = 1;

    virtual void update() {}
    virtual Eigen::Isometry3f cameraPose() const { return Eigen::Isometry3f::Identity(); }
    virtual void draw(const Eigen::Matrix4f& projection,
                      const Eigen::Matrix4f& model_pose,
                      const Eigen::Matrix4f& object_pose,
                      const Eigen::Vector3f& light_direction) = 0;
    virtual ~DrawableBase();
    bool show_normals = false;
    float base_point_size=1.f;
  };

  template <typename T_>
  struct Drawable_: public DrawableBase {
    using InstanceType = T_;
    Drawable_(InstanceType instance_): _instance(instance_){}
    InstanceType _instance;
  };

}
