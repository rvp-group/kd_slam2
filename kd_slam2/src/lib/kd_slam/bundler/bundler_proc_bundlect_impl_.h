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

    template <typename T_>
    void BundlerProc_<T_>::bundleCT() {
      if (_status != Ready) {
        std::cerr << "no bundling, not ready" << std::endl;
        return;
      }
      _status = CTICPBundling;
      saveFrames();

      for (auto [ref, fr_]: _map->frames()) {
        auto frame = std::dynamic_pointer_cast<Frame>(fr_);
        if (!frame) continue;
        if constexpr (MapType::HasGravity) {
          if (frame->solver_gravity_factor)
            frame->solver_gravity_factor->setEnabled(param_use_gravity.constValue());
        }
        if (frame->status() == srrg2_solver::VariableBase::Fixed) {
          frame->solver_velocity_prior->setEnabled(false);
          frame->solver_velocity->setStatus(srrg2_solver::VariableBase::Fixed);
        } else {
          frame->solver_velocity_prior->setEnabled(true);
          auto new_info = frame->solver_velocity_prior->informationMatrix().eval();
          new_info.setIdentity();
          new_info *= this->param_velocity_prior_info.constValue();
          frame->solver_velocity_prior->setInformationMatrix(new_info);
          frame->solver_velocity->setStatus(srrg2_solver::VariableBase::Active);
        }
      }

      auto ba_factors = seekBundleFactors();

      std::cerr << "adding kd_factors" << std::endl;
      int num_added = 0;
      for (auto [ip, force_valid]: ba_factors) {
        auto from_frame = std::dynamic_pointer_cast<Frame>(_map->frame(ip.from_ref));
        auto to_frame   = std::dynamic_pointer_cast<Frame>(_map->frame(ip.to_ref));
        auto fac = std::make_shared<MultiViewCTICPFactor>();  // [cl/gg] shared subito, niente copie de fattori srrg2
        fac->setVariableId(0, ip.from_ref);
        fac->setVariableId(1, from_frame->solver_velocity->graphId());  // [cl/gg] la vel se trova dar puntatore, niente aritmetica
        fac->setVariableId(2, ip.to_ref);
        fac->setVariableId(3, to_frame->solver_velocity->graphId());
        fac->force_valid          = force_valid;
        fac->cticp                = _multi_cticp_aligner.get();
        fac->tree_fixed           = from_frame->tree().get();
        fac->tree_moving          = to_frame->tree().get();
        fac->disable_hit_ratio = force_valid ? -1.f : param_ba_disable_hit_ratio.constValue();
        addFactor(fac);
        ++num_added;
      }
      std::cerr << "added " << num_added << " ba factors" << std::endl;
      optimize();

      for (auto [ref, frame_]: _map->frames()) {
        auto frame = std::dynamic_pointer_cast<Frame>(frame_);
        if (!frame || !frame->_temp_tree) continue;
        frame->_temp_tree->copyNodes(*frame->tree());
        frame->_temp_tree.reset();
        frame->solver_velocity_prior->setEnabled(false);
        frame->solver_velocity->setStatus(srrg2_solver::VariableBase::Fixed);
      }

      _status = Ready;
      pushEvent(std::make_shared<EventFrameProcessed>(Ready, 0.0, 0.0, 0.0, 0.0));
    }


    template <typename T_>
    void BundlerProc_<T_>::bundleCTVelocityOnly() {
      if (_status != Ready) {
        std::cerr << "no bundling, not ready" << std::endl;
        return;
      }
      _status = CTICPBundling;
      saveFrames();

      // fix all poses; activate all velocities regardless of pose status
      for (auto [ref, fr_]: _map->frames()) {
        auto frame = std::dynamic_pointer_cast<Frame>(fr_);
        if (!frame) continue;
        if (frame->status() != srrg2_solver::VariableBase::Fixed)
          frame->setStatus(srrg2_solver::VariableBase::Fixed);
        frame->solver_velocity_prior->setEnabled(true);
        auto new_info = frame->solver_velocity_prior->informationMatrix().eval();
        new_info.setIdentity();
        new_info *= this->param_velocity_prior_info.constValue();
        frame->solver_velocity_prior->setInformationMatrix(new_info);
        frame->solver_velocity->setStatus(srrg2_solver::VariableBase::Active);
      }

      auto ba_factors = seekBundleFactors();
      
      std::cerr << "adding kd_factors (velocity only)" << std::endl;
      int num_added = 0;
      for (auto [ip, force_valid]: ba_factors) {
        auto from_frame = std::dynamic_pointer_cast<Frame>(_map->frame(ip.from_ref));
        auto to_frame   = std::dynamic_pointer_cast<Frame>(_map->frame(ip.to_ref));
        auto fac = std::make_shared<MultiViewCTICPFactor>();  // [cl/gg] shared subito, niente copie de fattori srrg2
        fac->setVariableId(0, ip.from_ref);
        fac->setVariableId(1, from_frame->solver_velocity->graphId());  // [cl/gg] la vel se trova dar puntatore, niente aritmetica
        fac->setVariableId(2, ip.to_ref);
        fac->setVariableId(3, to_frame->solver_velocity->graphId());
        fac->force_valid          = force_valid;
        fac->cticp                = _multi_cticp_aligner.get();
        fac->tree_fixed           = from_frame->tree().get();
        fac->tree_moving          = to_frame->tree().get();
        fac->disable_hit_ratio = force_valid ? 0 : param_ba_disable_hit_ratio.constValue();
        addFactor(fac);
        ++num_added;
      }
      std::cerr << "added " << num_added << " ba factors" << std::endl;
      optimize();

      for (auto [ref, frame_]: _map->frames()) {
        auto frame = std::dynamic_pointer_cast<Frame>(frame_);
        if (!frame || !frame->_temp_tree) continue;
        frame->_temp_tree->copyNodes(*frame->tree());
        frame->_temp_tree.reset();
        frame->solver_velocity_prior->setEnabled(false);
        frame->solver_velocity->setStatus(srrg2_solver::VariableBase::Fixed);
      }

      _status = Ready;
      pushEvent(std::make_shared<EventFrameProcessed>(Ready, 0.0, 0.0, 0.0, 0.0));
    }

  } // namespace slam
} // namespace kd_slam
