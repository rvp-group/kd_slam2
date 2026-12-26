#pragma once
#include "kd_slam/map/multiview_icp_factor_.h"
#include "kd_slam/map/multiview_cticp_factor_.h"
#include "kd_slam/tree/count_leaf_policy_.h"
#include "kd_slam/tree/node_impl_.h"
#include "kd_slam/tree/tree_impl_.h"
#include "kd_slam/tree/tree_cpu_impl_.h"
#include "srrg_solver/solver_core/factor_base.h"
#include <unordered_map>
namespace kd_slam {
  namespace slam {
    using namespace kd_slam::frame;

        // propagates the covariances from current_keyframe
    template <typename T_>
    void BundlerProc_<T_>::propagateDistance(FramePtr root_frame, double max_distance) {
      if (!root_frame) return;
      for (auto [ref, fr_]: _map->frames()) {
        auto frame = std::dynamic_pointer_cast<Frame>(fr_);
        if (!frame) continue;
        frame->distance_from_root=std::numeric_limits<float>::max();
        frame->hops_from_root=0;
      }
      root_frame->distance_from_root = 0;

      // [cl/gg] costo = distanza metrica tra le pose, i fattori invalidi nun se passano
      auto cost = [](const Frame& src, const Frame& dest, const PGOFactor& f) -> double {
        if (! f.is_valid)
          return std::numeric_limits<double>::max();
        IsometryType delta = src.estimate().inverse()*dest.estimate();
        return delta.translation().norm();
      };
      auto assign = [](const Frame& src, Frame& dest, const PGOFactor&) {
        IsometryType delta = src.estimate().inverse()*dest.estimate();
        dest.distance_from_root  = src.distance_from_root + delta.translation().norm()+1e-3;
        dest.hops_from_root      = src.hops_from_root + 1;
      };
      // [cl/gg] max_distance ancora spento (lo stop vecchio era morto), se accende cor max_cost ar passo 7
      (void) max_distance;
      _map->visit(root_frame->ref(), cost, assign);
    }

    template <typename T_>
    void BundlerProc_<T_>::pruneBundleFactors(std::unordered_map<IndexPair, bool, IndexPairHash>& candidates){
      using OrderedMap=std::map<IndexPair, bool>;
      OrderedMap omap(candidates.begin(), candidates.end());
      candidates.clear();
      int prev_ref=-1;
      for (auto [ip,keep]: omap) {
        if (prev_ref!=ip.from_ref) {
          auto root = std::dynamic_pointer_cast<Frame>(_map->frame(ip.from_ref));
          if (!root)
            continue;
          propagateDistance(root, param_ba_range.constValue());
        }
        prev_ref=ip.from_ref;
        auto f_=_map->frame(ip.to_ref);
        auto f = std::dynamic_pointer_cast<Frame>(f_);
        if (!f)
          continue;
        if (keep || f->distance_from_root > param_ba_range.constValue()) {
          candidates[ip]=keep;
        }
      }
    }
    
    template <typename T_>
    std::unordered_map<IndexPair, bool, IndexPairHash>
    BundlerProc_<T_>::seekBundleFactors() {
      struct TrajectoryPoint:
                public PointWithEigenMember_<typename NodeType::VectorType> {
        int ref=-1;
        int count=-1;
        int degree=0;
      };
      using TrajectoryPointTraits = PointTraits_<TrajectoryPoint>;
      using TrajectoryNode        = kd_slam::Node_<TrajectoryPointTraits>;
      using TrajectoryTree        = TreeCPU_<Tree_<TrajectoryNode>>;


      std::cerr << "cleaning graph" << std::endl;
      std::unordered_map<IndexPair, bool, IndexPairHash> ba_factors;
      std::list<PGOFactorPtr> pose_factors;
      std::list<srrg2_solver::FactorBasePtr> erased_factors;
      for (auto fac_: _map->kdFactors()) {
        auto pose_fac = std::dynamic_pointer_cast<PGOFactor>(fac_);
        if (pose_fac) {
          pose_fac->setEnabled(false);
          pose_factors.push_back(pose_fac);
          IndexPair ip{pose_fac->fromRef(), pose_fac->toRef()};
          if (ip.from_ref > ip.to_ref)
            std::swap(ip.from_ref, ip.to_ref);
          ba_factors[ip] = true;
          continue;
        }
        auto micp_fac = std::dynamic_pointer_cast<MultiViewICPFactor>(fac_);
        if (micp_fac) {
          erased_factors.push_back(micp_fac);
        }
        auto cticp_fac = std::dynamic_pointer_cast<MultiViewCTICPFactor>(fac_);
        if (cticp_fac){ 
          erased_factors.push_back(cticp_fac);
        }
      }
      for (auto fac: erased_factors) {
        _map->removeFactor(fac);  // [cl/gg] leva da grafo e vista insieme
      }
      std::cerr << "removed " << erased_factors.size() << " factors" << std::endl;

      std::cerr << "populating trajectory tree" << std::endl;
      std::vector<TrajectoryPoint> traj_points;
      traj_points.reserve(_map->frames().size());
      for (auto [ref, fr_]: _map->frames()) {
        auto fr = std::dynamic_pointer_cast<Frame>(fr_);
        if (!fr) continue;
        TrajectoryPoint p;
        p.coordinates = fr->estimate().translation();
        p.ref   = ref;
        p.count = fr->frame_count;
        traj_points.push_back(p);
      }

      CountLeafPolicy_<TrajectoryNode> policy;
      policy.max_points = 20;
      TrajectoryTree traj_tree(traj_points, policy);
      std::cerr << "building neighbors" << std::endl;
      for (auto [ref, fr_]: _map->frames()) {
        auto fr = std::dynamic_pointer_cast<Frame>(fr_);
        if (!fr) continue;
        std::vector<size_t> neighbors;
        traj_tree.searchFull(neighbors, fr->estimate().translation(), param_ba_range.constValue());
        for (auto idx: neighbors) {
          const TrajectoryPoint& p = traj_points[idx];
          if (p.ref <= ref) continue;
          IndexPair ip{ref, p.ref};
          if (ba_factors.count(ip)) continue;
          ba_factors[ip] = false;
        }
      }
      return ba_factors;
    }


  } // namespace slam
} // namespace kd_slam
