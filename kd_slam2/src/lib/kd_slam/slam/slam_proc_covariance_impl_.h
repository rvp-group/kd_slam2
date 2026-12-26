#pragma once

namespace kd_slam {
  namespace slam {
    using namespace kd_slam::frame;


    // propagates the covariances from current_keyframe
    template <typename T_>
    void SLAMProc_<T_>::propagateCovarianceAndDistance() {
      using MatrixType     = PoseHessianType;
      using GeometryTraits = typename NodeType::Traits::GeometryTraits;

      if (!_keyframe) return;
      // root starts with the covariance of the last odom ICP (current frame -> keyframe)
      _keyframe->marginal_covariance.setZero();
      _keyframe->distance_from_root = 0;
      _keyframe->hops_from_root=0;

      const IsometryType root_pose_inv = _keyframe->estimate().inverse();
      const Scalar cond_trans = param_covariance_propagate_trans_cond_diag.constValue();
      const Scalar cond_rot   = param_covariance_propagate_rot_cond_diag.constValue();

      // [cl/gg] costo: 1/lambda_min, i fattori invalidi nun se passano
      auto cost = [](const Frame&, const Frame&, const PGOFactor& f) -> double {
        if (! f.is_valid)
          return std::numeric_limits<double>::max();
        return (Scalar(1)/std::max(f.trans_lambda_min, 1e-3f));
      };

      auto assign = [&](const Frame& src, Frame& dest, const PGOFactor& f) {
        const bool forward = (f.fromRef() == src.ref());
        const IsometryType Z     = forward ? IsometryType(f.measurement())     : f.Z_to_from;
        const MatrixType   omega = forward ? MatrixType(f.informationMatrix()) : f.omega_to_from;
        // 1st order error propagation: Sigma_dest = Sigma_src + Ad(T_root_src)*Sigma_z*Ad(T_root_src)^T
        const IsometryType T_root_src = root_pose_inv * src.estimate();
        const MatrixType   Ad         = GeometryTraits::adjoint(T_root_src);
        const MatrixType   Sigma_z    = omega.inverse();
        constexpr int TDim = NodeType::Dim;
        constexpr int RDim = AlignerBase::PPDim - TDim;
        MatrixType process_noise = MatrixType::Zero();
        process_noise.template block<TDim,TDim>(0,0).diagonal().setConstant(cond_trans);
        process_noise.template block<RDim,RDim>(TDim,TDim).diagonal().setConstant(cond_rot);
        dest.marginal_covariance = src.marginal_covariance + Ad * Sigma_z * Ad.transpose() + process_noise;
        // metric distance: walking distance on graph in meters
        dest.distance_from_root  = src.distance_from_root + Z.translation().norm();
        dest.hops_from_root      = src.hops_from_root + 1;
      };

      _map->visit(_keyframe->ref(), cost, assign);
    }

  }
}
