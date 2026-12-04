#include <iomanip>
#include "kd_slam/utils/time_utils.h"
#include "kd_slam/d3/gravity_factor.h"
#pragma once
namespace kd_slam {
  namespace slam {
    using namespace kd_slam::frame;

    template <typename T_>
    void SLAMProc_<T_>::addFrame(const FrameTreePtr& src_) {
      using namespace std;
      syncParams();
      auto mop=param_mop.constValue();
      if (mop) {
        if (mop->event_sinks.empty() && ! this->event_sinks.empty())
          mop->event_sinks=this->event_sinks;
      }

      BaseType::addFrame(src_);

      if (! _keyframe) {
        addKeyframe();
        onKeyframeChanged(nullptr);
        onCloudAdded(IsometryType::Identity());
        propagateCovarianceAndDistance();
        return;
      }

      auto previous_kf = _keyframe;
     
      auto t0 = utils::getNow();
      PGOFactorPtr f_loop = seekLoops();
      double t_loop = utils::getDurationMs(t0);

      double t_rel = 0;
      if (f_loop) {
        _keyframe=std::static_pointer_cast<Frame>(_map->frame(f_loop->to_ref));
        _pose_in_kf=f_loop->Z_to_from*_pose_in_kf;
        _floating_frame->pose_in_world=_keyframe->pose_in_world*_pose_in_kf;
        _motion_model->onOriginReset(_pose_in_kf);
        pushEvent(std::make_shared<EventOdometry>(_floating_frame->ts,
                                                  _keyframe->ref(),
                                                  Loop,
                                                 _pose_in_kf,
                                                 _floating_frame->pose_in_world,
                                                  f_loop->stats,
                                                  f_loop->coverage,
                                                  f_loop->stats.overlap()));
      } else {
        if (shouldSwitchKeyframe(_pose_in_kf, _odom_aligner->stats)) {
          Scalar reloc_backup=_slam_params.relocalize_thresholds.slack;
          _slam_params.relocalize_thresholds.slack=_pose_in_kf.translation().norm()*reloc_backup;
          t0 = utils::getNow();
          bool relocalize_ok = relocalize();
          _slam_params.relocalize_thresholds.slack=reloc_backup;
          t_rel = utils::getDurationMs(t0);
          if (relocalize_ok) 
            _status = Relocalized;
          else
            addKeyframe();
        }
      }
      if (previous_kf!=_keyframe) {
        onKeyframeChanged(previous_kf);
      }
      onCloudAdded(_pose_in_kf);

      double t_opt = 0;
      Scalar pchi = _pending_chi2;
      if (_solver && _need_optimize) {
        if (_pending_chi2 > this->_optimizer_params.pgo_chi2_threshold) {
          _need_optimize = false;
          t0 = utils::getNow();
          optimize();
          t_opt = utils::getDurationMs(t0);
          _floating_frame->pose_in_world = _keyframe->pose_in_world * _pose_in_kf;
          pushOptimizeEvent(_floating_frame->ts);
          _pending_chi2 = 0;
        }
      }

      double t_prop=0;
      if (previous_kf != _keyframe) {
        t0 = utils::getNow();
        propagateCovarianceAndDistance();
        t_prop=utils::getDurationMs(t0);
      }

      if (! mop &&_floating_frame->points) {
        _floating_frame->points.reset(); 
        _floating_frame->normals.reset();
      }

      pushEvent(std::make_shared<EventFrameProcessed>(_status, _t_align, t_prop, t_loop, t_rel, t_opt, pchi, _floating_frame->ts, n_voxels_total));

    }

    template <typename T_>
    void SLAMProc_<T_>::addKeyframe() {
      using namespace std;
      static constexpr int MAX_FRAMES = MapType::MAX_FRAMES;
      bool fix_frame        = (_keyframe == nullptr);
      auto previous_keyframe = _keyframe;
      _keyframe = _floating_frame;
      _map->addFrame(_keyframe);
      if (_solver) {
        /* velocity*/
        auto var = std::make_shared<SolverVariableType>();
        var->setGraphId(_keyframe->ref());
        var->setEstimate(_keyframe->pose_in_world);
        if (fix_frame)
          var->setStatus(srrg2_solver::VariableBase::Fixed);
        if (!factorGraph()->addVariable(var) ) {
          throw std::runtime_error ("pose variable cant be added to fg");
        }
        _keyframe->solver_variable = var.get();

        int vel_ref = MAX_FRAMES + _keyframe->ref();
        auto vel_var = std::make_shared<SolverVelocityVariableType>();
        vel_var->setGraphId(vel_ref);
        vel_var->setEstimate(_keyframe->velocity);
        if (!factorGraph()->addVariable(vel_var) ) {
          throw std::runtime_error ("vel variable cant be added to fg");
        }
        _keyframe->solver_velocity = vel_var.get();
        vel_var->setStatus(srrg2_solver::VariableBase::Fixed);

        auto prior = std::make_shared<SolverVelocityPriorFactorType>();
        prior->setVariableId(0, vel_ref);
        prior->setMeasurement(_keyframe->velocity);
        prior->setInformationMatrix(
          SolverVelocityPriorFactorType::InformationMatrixType::Identity() * this->_optimizer_params.velocity_prior_info);
        if (!factorGraph()->addFactor(prior) ) {
          throw std::runtime_error ("vel prior cant be added to fg");
        }
        prior->setEnabled(false);
        _keyframe->solver_velocity_prior = prior.get();

        /* gravity */
        if constexpr(HasGravity) {
          if (! _map->solver_gravity) {
            auto g = std::make_shared<srrg2_solver::VariableVector3>();
            _map->solver_gravity=g.get();
            g->setGraphId(2*MAX_FRAMES);
            g->setEstimate(Eigen::Vector3f(0,0,1));
            if (!factorGraph()->addVariable(g) ) {
              throw std::runtime_error ("gravity variable cant be added to fg");
            }
          }
          srrg2_solver::VariableVector3* g_ptr=_map->solver_gravity;
          if (param_use_gravity.constValue() && !_keyframe->gravity.isZero()){
            //cerr << "Added gravity prior: " << _keyframe->gravity.transpose() << endl;
            auto f= std::make_shared<map::GravityFactor>();
            f->setMeasurement(_keyframe->gravity);
            f->setInformationMatrix(_keyframe->gravity_info);
            f->setVariableId(0,var->graphId());
            f->setVariableId(1,g_ptr->graphId());
            _keyframe->solver_gravity_factor=f.get();
            if (!factorGraph()->addFactor(f) ) {
              throw std::runtime_error ("gravity factor cant be added to fg");
            }
            f->compute(true,true);
            _pending_chi2+=f->stats().chi;
            cerr << "gravity" << endl;
          }
        }
      }
      const auto prior_ref   = _motion_model->priorXRef();
      const auto prior_z     = _motion_model->priorZ();
      const auto prior_omega = _motion_model->priorOmega();
      _motion_model->onOriginReset(IsometryType::Identity());
      if (_descriptor_matcher)
        _descriptor_matcher->addDescriptor(_keyframe->descriptor, _keyframe->ref());

      if (previous_keyframe) {
        PGOFactorPtr f_ptr;
        // we rematch only with inliers to get clean stats
        f_ptr = makeFactor(previous_keyframe, _keyframe, Odometry, true, prior_ref, prior_z, prior_omega);
        pushEvent(std::make_shared<EventKeyframeAdded>(_keyframe->ts,
                                                       _keyframe->ref(),
                                                       _keyframe->frame_count,
                                                       _keyframe->pose_in_world,
                                                       f_ptr->stats));
        addFactor(f_ptr);
      } else {
        pushEvent(std::make_shared<EventKeyframeAdded>(_keyframe->ts,
                                                       _keyframe->ref(),
                                                       _keyframe->frame_count,
                                                       _keyframe->pose_in_world,
                                                       ICPStats()));
      }
      _pose_in_kf.setIdentity();
    }

  } // namespace slam
} // namespace kd_slam
