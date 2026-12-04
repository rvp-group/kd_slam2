#pragma once

namespace kd_slam {
  namespace slam {
    using namespace kd_slam::frame;

    template <typename T_>
    bool SLAMProc_<T_>::relocalize() {
      using namespace std;
      Match best;
      EventRelocalize ev_rel(_floating_frame->ts);
      if (_keyframe)
        ev_rel.local_map_refs.push_back(_keyframe->ref());
      for (auto& [ref, frame_base] : _map->frames()) {
        auto frame = static_pointer_cast<Frame>(frame_base);
        if (frame == _keyframe)
          continue;

        // seek for neighbors in graph close inuf
        Match m(_floating_frame, frame);
        m.initFromGraph();
        m.filter(_slam_params.relocalize_thresholds, _odom_aligner->getPoseHessian().inverse());
        if (m.result != MatchOk)
          continue;

        // telemetry, same layout as the loop search
        ev_rel.matches.emplace_back();
        LoopMatch& lm=ev_rel.matches.back();
        lm.ref=ref;
        lm.chi2_spatial=m.chi2_spatial;

        // match them against floating
        m=Match(frame, _floating_frame);
        m.initFromGraph();
        ev_rel.local_map_refs.push_back(ref);
        m.rematch(*_local_aligner, _slam_params.relocalize_thresholds, KDFactorType::Relocalize);

        lm.score=m.score;
        lm.nscore=m.nscore;
        lm.coverage=m.coverage;
        lm.overlap=m.overlap;
        lm.inlier_ratio=m.inlier_ratio;
        lm.match_result=m.result;
        if (m.result!=MatchOk)
          continue;

        auto match_frame=m.fixed_frame;

        // if good try again with between the kf
        // add  a factor between al successful matches the best one will become
        // the new parent

        if (_keyframe) {
          if(!_map->areConnected(match_frame->ref(), _keyframe->ref())) {
            Match m_kf(_keyframe,
                       match_frame, _pose_in_kf*m.pose.inverse());
            m_kf.rematch(*_local_aligner, _slam_params.factor_thresholds, KDFactorType::Relocalize);
            if (m_kf.result == MatchOk || m_kf.result==MatchLoopDegenerate) {
              PGOFactorPtr f_ptr = makeFactor(m_kf, Relocalize);
              addFactor(f_ptr);
            } else {
              m.score=-1;
              m.nscore=-1;
              lm.match_result= (m_kf.result==MatchFailDegenerate)
                ? MatchLoopDegenerate : MatchLoopICPKFFail;
            }
            lm.lambda_t=m_kf.lambda_t_ratio;
            lm.info_t=m_kf.transInfo();
            lm.lambda_r=m_kf.lambda_r_ratio;
          }
        }
        if (m.nscore>best.nscore || (m.nscore==best.nscore && m.score>best.score)) { // [claudio] score breaks ties, e.g. nscore -1
          best=m;
        }
      }
    

      if (best.result != MatchOk
          || (_slam_params.relocalize_thresholds.min_nscore>0 && best.nscore < _slam_params.relocalize_thresholds.min_nscore)) {
        pushEvent(std::make_shared<EventRelocalize>(ev_rel));
        return false;
      }

      // reparent: hook current frame to found keyframe
      _keyframe   = best.fixed_frame;
      _pose_in_kf = best.pose;
      _floating_frame->pose_in_world = _keyframe->pose_in_world * _pose_in_kf;
      _motion_model->onOriginReset(_pose_in_kf);

      pushEvent(std::make_shared<EventRelocalize>(ev_rel));
      pushEvent(std::make_shared<EventOdometry>(_floating_frame->ts,
                                                _keyframe->ref(),
                                                Relocalize,
                                                _pose_in_kf,
                                                _floating_frame->pose_in_world,
                                                best.stats,
                                                best.coverage,
                                                best.overlap));

      return true;
    }

  }
} // kd_slam::slam
