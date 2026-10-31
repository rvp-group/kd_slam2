#pragma once
#include "glfw_viewer.h"
#include <Eigen/Core>
#include "kd_slam/utils/runnable.h"
#include "drawable_base.h"
#include <functional>
namespace kd_slam {

  struct KDViewer : public GLFWViewer {

    template <typename DrawableSLAMType>
    KDViewer(kd_slam::utils::Runnable& runnable_,
             std::shared_ptr<DrawableSLAMType> drawable_):
      _runnable(runnable_),
      _drawable(drawable_){
      DrawableSLAMType::initShaders();
      initCamera();
    }
    
    void initCamera();

    bool handleKey(int key, int cloudcode, int action, int mods) override;
    std::function<void()> on_bundle;
    std::function<void()> on_ct_bundle;
    std::function<void()> on_map_doctor;
    std::function<void()> on_map_save;
    std::function<void()> on_reset;
    std::function<void()> on_ply_save;
    std::function<void()> on_add_pose_noise;
    std::function<void()> on_add_vel_noise;
    std::function<void()> on_ct_bundle_vel_only;
  protected:
    void _drawScene() override;

    kd_slam::utils::Runnable& _runnable;
    std::shared_ptr<DrawableBase> _drawable;

    bool _follow_cam_translation = false;
    bool _follow_cam_rotation = false;
  };

} // namespace kd_slam
