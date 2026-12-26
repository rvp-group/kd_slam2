#pragma once
#include <Eigen/Geometry>
#include <vector>
#include <cstdint>
#include <cmath>
#include "kd_slam/tree/point_traits_.h"
#include "kd_slam/frame/frame_payload_.h"
#include "kd_slam/utils/tqueue_.h"
#include "kd_slam/utils/time_utils.h"
#include "kd_slam/event/event.h"
#include "srrg_config/configurable.h"
#include "voxel_.h"
#include <thread>

namespace kd_slam {
  namespace mop {

    template <typename Node_>
    struct MopBase_ : public srrg2_core::Configurable, public event::EventPublisher {
      using NodeType=Node_;
      using PointTraits=typename Node_::Traits;
      using PointType  = typename PointTraits::PointType;
      using Scalar     = typename PointType::Scalar;
      using VectorType = typename PointType::VectorType;
      using GeometryTraits = typename PointTraits::GeometryTraits;
      using IsometryType = typename GeometryTraits::IsometryType;
      static constexpr int Dim = VectorType::RowsAtCompileTime;
      static constexpr bool HasTimestamp = PointTraits::HasTimestamp;
      using CoordinateType  = Eigen::Matrix<int, Dim-1, 1>;
      using FCoordinateType = Eigen::Matrix<Scalar, Dim-1, 1>;
      using Voxel=Voxel_<PointTraits>;
      using FramePayloadType = frame::FramePayload_<NodeType>;  // [claudio] mop se magna solo er payload, er Frame je lo tiene vivo (aliasing)

      struct Job {
        std::shared_ptr<FramePayloadType> frame=nullptr;
        IsometryType pose_in_kf=IsometryType::Identity();
      };
      using JobQueue = utils::TQueue_<Job>;
      
      PARAM(srrg2_core::PropertyFloat, merge_threshold, "range difference to merge [m]",            0.05f,  &_params_changed);
      PARAM(srrg2_core::PropertyFloat, remove_ratio,    "replace if hits/(hits+misses) below this", 0.7f,   &_params_changed);
      PARAM(srrg2_core::PropertyInt,   cols,            "depth image columns (azimuth)",            1024,   &_params_changed);
      PARAM(srrg2_core::PropertyInt,   rows,            "depth image rows (elevation, 3D only)",    64,     &_params_changed);
      PARAM(srrg2_core::PropertyFloat, azimuth_min,     "min azimuth [deg]",                        -180.f, &_params_changed);
      PARAM(srrg2_core::PropertyFloat, azimuth_max,     "max azimuth [deg]",                        180.f,  &_params_changed);
      PARAM(srrg2_core::PropertyFloat, elevation_min,   "min elevation [deg] (3D only)",            -22.5f, &_params_changed);
      PARAM(srrg2_core::PropertyFloat, elevation_max,   "max elevation [deg] (3D only)",            22.5f,  &_params_changed);
      PARAM(srrg2_core::PropertyInt, min_hits,          "threshold to consider a voxel",            2,  &_params_changed);
      PARAM(srrg2_core::PropertyFloat, voxel_res,       "resolution of the voxel grid",            0.025,  &_params_changed);
      PARAM(srrg2_core::PropertyInt, polish_cycles,     "now many cycles to accumulate before a polish",            5,  &_params_changed);
      PARAM(srrg2_core::PropertyInt, queue_size,         "size of the queue if 0 threading disabled",  0,  &_params_changed);

      virtual ~MopBase_();

      // fuses src (in s_pose) into dest (in d_pose)
      virtual void mop(std::vector<Voxel>& dest,
                       const IsometryType& d_pose,
                       const std::vector<PointType>& src,
                       const std::vector<VectorType>& src_normals,
                       const IsometryType& s_pose) = 0;

      void reset();
     
      // adds a cloud to the the queue. if it is the first, it starts the proc thread
      void addFrame(std::shared_ptr<FramePayloadType> src,
                    const IsometryType& pose_in_kf);

      // drains the queue, runs a final polish with removal
      // and passes the ownership of the points stored in the lmap to the target ptr if not null
      // returns the delta points (before-after)
      int64_t closeFrame (std::shared_ptr<FramePayloadType> prev,
                          std::shared_ptr<FramePayloadType> next); 

      void syncParams();

      void polish(bool discard=true);

      void waitIdle(){
        if (_pending.capacity>0)
          _waitIdle();
      }

      Scalar merge_threshold=0.05;
      Scalar remove_ratio=0.7; // hits/hits+misses

      // stats of the last mop, filled by the derived classes
      size_t num_adds=0;
      size_t num_merges=0;
      size_t num_replaces=0;
      size_t true_replaces=0;
      double t_proj_cloud=0;
      double t_proj_map=0;
      double t_mop=0;
      double t_polish=0;
      int cycles_elapsed=0; 
     
    protected:
      void _waitIdle();

      // adds a cloud to the the queue. if it is the first, it starts the proc thread
      void _addFrame(std::shared_ptr<FramePayloadType> src,
                    const IsometryType& pose_in_kf);

      // drains the queue, runs a final polish with removal
      // and passes the ownership of the points stored in the lmap to the target ptr if not null
      // returns the delta points (before-after)
      int64_t _closeFrame (std::shared_ptr<FramePayloadType> prev,
                          std::shared_ptr<FramePayloadType> next); 

      void _clearClouds();
      std::shared_ptr<std::vector<Voxel>> _lmap;
      // called by syncParams when the image geometry changes
      virtual void _resizeImages(const CoordinateType& sizes,
                                 const FCoordinateType& amin,
                                 const FCoordinateType& amax) = 0;
      mutable bool _params_changed = true;
      std::thread _proc_thread;  // mop thread
      std::queue<std::shared_ptr<FramePayloadType>> _to_clear;
      JobQueue _pending;
      std::mutex mtx;
      int _in_flight=0;
      int _n_at_open=0;
      std::condition_variable cv_idle;
    };
  }
}
