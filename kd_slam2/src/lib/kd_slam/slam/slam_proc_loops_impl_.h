#pragma once

namespace kd_slam {
  namespace slam {
    using namespace kd_slam::frame;

    template <typename T_>
    typename SLAMProc_<T_>::PGOFactorPtr SLAMProc_<T_>::seekLoops() {
      using namespace std;
      if (!_descriptor_matcher)
        return nullptr;

      if (_pose_in_kf.translation().norm()
          <(param_loop_icp_consensus_arm_ratio.constValue()
            *param_loop_icp_consensus_max_translation.constValue())) {
        ++stat_loop_arm_skip;
        return nullptr;
      }
      // 1st pass: spatial chi2 filter
      unordered_map<int, Match> candidates;
      vector<int> all_refs;
      EventLoopSearch ev_loop(_floating_frame->ts());
      filterSpatially(candidates, all_refs, loopThresholds());
      vector<int> allowed_refs;
      allowed_refs.reserve(all_refs.size());
      for (const auto a: all_refs) {
        if (_loop_tainted.count(a)) {
          candidates.erase(a);
          continue;
        }
        allowed_refs.push_back(a);
      }
      
      if (allowed_refs.empty()) {
        pushEvent(std::make_shared<EventLoopSearch>(ev_loop));
        return nullptr;
      }
      std::unordered_map <int,int> ref2idx;
      ev_loop.matches.resize(candidates.size());
      for (size_t i=0; i<allowed_refs.size(); ++i) {
        int ref=allowed_refs[i];
        ev_loop.matches[i].ref=ref;
        ev_loop.matches[i].chi2_spatial=candidates[ref].chi2_spatial;
        ev_loop.matches[i].match_result=MatchDescriptorFail;
        ref2idx[ref]=i;
      }
      stat_loop_spatial += ref2idx.size();

      
      // 2nd pass: descriptor matching
      using QDescriptors = typename DescriptorType::QDescriptors;
      QDescriptors q = _floating_frame->descriptor.buildQDescriptors();


      using DescMatch = typename DescriptorMatcher::Match;
      vector<DescMatch> desc_matches;
      _descriptor_matcher->match(desc_matches, allowed_refs, q);
      if (desc_matches.empty()) {
        pushEvent(std::make_shared<EventLoopSearch>(ev_loop));
        return nullptr;
      }

      auto rotAngle = [](const auto& R) -> Scalar {
        return std::abs(GeometryTraits::angleFromRotation(R));
      };
      
      AlignerBase& aligner = _loop_aligner ? *_loop_aligner : *_local_aligner;
      Match best;

      for (auto& dm : desc_matches) {
        auto& cand       = candidates[dm.ref_match];
        auto& match_kf   = cand.moving_frame;
        auto& loop_match= ev_loop.matches[ref2idx[dm.ref_match]];
        loop_match.descriptor_distance=dm.dist_match;
        ++stat_loop_desc2floating;

        
        // convention: X_a_b = pose of b in frame a.
        // f=floating, k=current kf, m=match kf
        Match km(_keyframe, match_kf);
        const IsometryType X_k_m_graph = km.poseFromGraph();
        const IsometryType X_f_k = _pose_in_kf.inverse();

        Scalar max_graph_rot = param_loop_max_orientation_deg.constValue() * float(M_PI / 180.);
        IsometryType X_m_f_best; // this will contain the transform to feed icp
        Scalar best_rot = std::numeric_limits<Scalar>::max();
        Scalar best_trans = best_rot;

        for (int fc = 0; fc < DescriptorType::NumAxesCanonizations; ++fc) {
          const IsometryType X_m_f = cand.poseFromDescriptors(0, fc).inverse();
          const IsometryType X_m_k = X_m_f * X_f_k;               // chain via floating
          for (int kc = 0; kc < DescriptorType::NumAxesCanonizations; ++kc) {
            const IsometryType X_k_m = km.poseFromDescriptors(kc);
            
            // global check
            if (rotAngle(X_k_m.linear().transpose() * X_k_m_graph.linear()) > max_graph_rot)
              continue;

            // desc consensus check
            const IsometryType D = X_k_m * X_m_k;
            const Scalar r = rotAngle(D.linear());
            if (r < best_rot) {
              best_rot = r;
              best_trans = D.translation().norm();
              X_m_f_best = X_m_f;
            }
          }
        }
        
        loop_match.rotation_delta = best_rot;
        loop_match.translation_delta = best_trans;
        if (best_rot == std::numeric_limits<Scalar>::max()) {
          loop_match.match_result = MatchLoopGraphFail;
          continue;
        }
        if (best_rot > (param_loop_consensus_max_orientation_deg.constValue() * float(M_PI / 180.))
            || best_trans > param_loop_consensus_max_translation.constValue()) {
          loop_match.match_result = MatchLoopConsensusFail;
          continue;
        }
        ++stat_loop_desc_consensus;
        
        // icp 1: floating w.r.t match_kf
        Match float_match(match_kf, _floating_frame, X_m_f_best);
        float_match.rematch(aligner, loopThresholds(), KDFactorType::Loop);
        // std::cerr << "FL| ";
        // float_match.print(std::cerr);
        // std::cerr << endl;
        if (float_match.result!=MatchOk) {
          loop_match.match_result=MatchLoopICPFloatFail;
          loop_match.score=float_match.score;
          loop_match.nscore=float_match.nscore;
          loop_match.coverage=float_match.coverage;
          loop_match.overlap=float_match.overlap;
          loop_match.inlier_ratio=float_match.inlier_ratio;
          continue;
        }
        ++stat_loop_ICP_floating;

        // ICP: _keyframe (moving) vs matchKF (fixed) ---
        Match kf_match(_keyframe, match_kf, _pose_in_kf*float_match.pose.inverse());
        kf_match.desc_distance = dm.dist_match;
        kf_match.rematch(aligner, loopFactorThresholds(), KDFactorType::Loop);

        loop_match.inlier_ratio=kf_match.inlier_ratio;
        loop_match.score=kf_match.score;
        loop_match.nscore=kf_match.nscore;
        loop_match.coverage=kf_match.coverage;
        loop_match.overlap=kf_match.overlap;
        loop_match.lambda_t=kf_match.lambda_t_ratio;
        loop_match.info_t=kf_match.transInfo();
        loop_match.lambda_r=kf_match.lambda_r_ratio;
        loop_match.match_result=kf_match.result;

        // degenerate geometry (icp returns its init) is gated by the factor thresholds
        if (kf_match.result != MatchOk) {
          loop_match.match_result= (kf_match.result==MatchFailDegenerate)
            ? MatchLoopDegenerate : MatchLoopICPKFFail;
          _loop_tainted.insert(kf_match.moving_frame->ref());
          continue;
        }
        ++ stat_loop_ICP_KF;
        // third consensus: check the ICP chain
        IsometryType icp_error=_pose_in_kf*float_match.pose.inverse()*kf_match.pose.inverse();

        Scalar icp_error_rot = GeometryTraits::angleFromRotation(icp_error.linear());
        Scalar icp_error_trans = icp_error.translation().norm();
        cerr << endl << "LOOP: cons_rot = " << icp_error_rot << " const_trans = " << icp_error_trans ;

        if (icp_error_trans>param_loop_icp_consensus_max_translation.constValue()
            || icp_error_rot>(param_loop_icp_consensus_max_orientation_deg.constValue() * float(M_PI / 180.))) {
          loop_match.match_result=MatchLoopICPConsensusFail;
          cerr << " FAIL" << endl;
          continue;
        } else {
          cerr << " ACCEPT" << endl;
        }
          
        
        ++stat_loop_ICP_consensus;
        
        // giorgio: ideona mo i candidati li butto
        // anche se so boni. Se ero meno scemo
        // pensavo a un consenso.
        // nun l'ho fatto. messo in tudu.
        
        if (kf_match.overlap > best.overlap)
          best = kf_match;
      }
       
      pushEvent(std::make_shared<EventLoopSearch>(ev_loop));
      if (best.result != MatchOk) 
        return nullptr;
      ++stat_loop_ICP_OK;
      if (_map->areConnected(_keyframe->ref(), best.moving_frame->ref())) { 
        //cerr << "illegal closure: " << _keyframe->ref() << " - " << best.moving_frame->ref() << " hops: " << best.moving_frame->hops_from_root << endl;
        return nullptr;
      }
      //cerr << "adding closure: " << _keyframe->ref() << " - " << best.moving_frame->ref() << " hops: " << best.moving_frame->hops_from_root << endl;
      auto f_ptr = makeFactor(best, Loop);

      addFactor(f_ptr);
      return f_ptr;
    }

  } // namespace slam
} // namespace kd_slam
