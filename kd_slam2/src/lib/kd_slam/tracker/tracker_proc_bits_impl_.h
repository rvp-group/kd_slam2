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
    void TrackerProc_<Base_>::_push(FramePayloadPtr f) {
      addFrame(f);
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
      _odom_aligner        = param_odom_aligner.constValue();
      _descriptor_matcher  = param_descriptor_matcher.constValue();
      _motion_model = param_motion_model.constValue();
      if (_motion_model)
        _motion_model->setTracker(this);
      _param_changed = false;
    }

  } // namespace slam
} // namespace kd_slam
