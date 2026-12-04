#pragma once
#include <fstream>
namespace kd_slam {
  namespace slam {

    template <typename Base_>
    bool TrackerProc_<Base_>::canCompute() const {
      return _odom_aligner != nullptr || _motion_model != nullptr;
    }

    template <typename Base_>
    bool TrackerProc_<Base_>::checkCompute() const {
      bool is_gpu = false, is_cpu = false;
      if (_odom_aligner) {
        is_gpu |=  _odom_aligner->isGPU();
        is_cpu |= !_odom_aligner->isGPU();
      }
      return !(is_cpu && is_gpu);
    }

    template <typename Base_>
    bool TrackerProc_<Base_>::isGPU() const {
      if (_odom_aligner)
        return _odom_aligner->isGPU();
      return false;
    }

    template <typename Base_>
    void TrackerProc_<Base_>::reset() {
      Base_::reset();
      _pose_in_kf.setIdentity();
      _map->clear();
      _floating_frame.reset();
      _keyframe.reset();
      _frame_idx = 0;
      _motion_model->reset();
    }

    template <typename Base_>
    void TrackerProc_<Base_>::_push(std::shared_ptr<frame::FrameBase> f) {
      auto ft = std::dynamic_pointer_cast<FrameTree>(f);
      if (ft) {
        addFrame(ft);
      } 
    }

    template <typename Base_>
    void TrackerProc_<Base_>::_onDone() {
      _status = Ready;
      pushEvent(std::make_shared<EventFrameProcessed>(Ready, 0.0, 0.0, 0.0, 0.0));
      return;
    }

    
    template <typename Base_>
    void TrackerProc_<Base_>::syncParams() {
      if (!_param_changed)
        return;
      _tracker_params.min_inlier_ratio      = param_tracker_min_inliers_ratio.constValue();
      _tracker_params.max_kf_trans          = param_tracker_max_kf_trans.constValue();
      _tracker_params.max_kf_rot_rad        = param_tracker_max_kf_rot_deg.constValue() * float(M_PI / 180.);
      _tracker_params.min_overlap           = param_tracker_min_overlap.constValue();
      _tracker_params.min_coverage          = param_tracker_min_coverage.constValue();
      _odom_aligner        = param_odom_aligner.constValue();
      _descriptor_matcher  = param_descriptor_matcher.constValue();
      _motion_model = param_motion_model.constValue();
      if (_motion_model)
        _motion_model->setTracker(this);
      _param_changed = false;
    }

  } // namespace slam
} // namespace kd_slam
