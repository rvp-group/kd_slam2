#include "kd_tum_writer_.h"
#include "kd_slam/map/map_frame_collector_impl_.h"
#include "kd_slam/d2/typedefs.h"
#include "kd_slam/d3/typedefs.h"
#include "tum_io.h"

namespace kd_slam {

  template <typename NodeType_>
  KDTumWriter_<NodeType_>::KDTumWriter_():
    BaseType(){}

  template <typename NodeType_>
  void KDTumWriter_<NodeType_>::setDone()  {
    
    if (! output_stream && ! output_stream->good()) {
      cerr << "TumWriter done, no output selected" << endl;
      return;
    }
    cerr << "TumWriter done, writing output" << endl;
    int n_frames=0;
    int prev_kf = -100;
    for (auto& [count, frame]: _frames) {
      int kf_ref=frame->kf_ref;
      bool new_kf=prev_kf!=kf_ref;
      IsometryType global_pose;
      if (! this->globalPose(*frame, global_pose))  // [cl/gg] prima operator[] e null deref: KF che manca = bum
        throw std::runtime_error("TumWriter| frame " + std::to_string(count) + " refers to unknown keyframe " + std::to_string(kf_ref));
      if (! kf_only || kf_ref<=0 || new_kf) {
        TumTraj::writePose(*output_stream, frame->ts, geometry::toIsometry3f(global_pose));
        cerr << "\rwriting " << n_frames << "/" << _frames.size();
        ++n_frames;
      }
      prev_kf=kf_ref;
    }
    cerr << endl << "Done" << endl;

  }

  template struct KDTumWriter_<kd_slam::d2::NodeType>;
  template struct KDTumWriter_<kd_slam::d3::NodeType>;
}
