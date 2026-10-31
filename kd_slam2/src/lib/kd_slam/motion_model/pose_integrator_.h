#pragma once
#include <Eigen/Geometry>
#include "kd_io/slam_message_data.h"
#include "kd_slam/utils/geometry_.h"

namespace kd_slam {
  namespace slam {

    template <int Dim_>
    struct PoseIntegrator_ {
      static constexpr int Dim=Dim_;
      using G=kd_slam::geometry::GeometryTraits_<Dim, double>;
      using IsometryType     = typename G::IsometryType;
      using CovType         = typename G::HessianType;

      double sigma_nominal = 1e-4;
      // used when the odometry carries no twist covariance:
      // variance growth per unit of motion
      double sigma_t = 1e-2;  // [m^2/m] translation
      double sigma_r = 1e-2;  // [rad^2/rad] rotation

      void onOdometry(const OdometryData& odom);
      void onUpdate();
      IsometryType prediction()  const;  // increment since last onUpdate
      IsometryType priorDelta()  const;  // accumulated from last reset
      const CovType& predictionCovariance() const;
      void onOriginReset();
      void reset();

    private:
      bool       _initialized        = false;
      double     _t_prev             = 0.0;

      // all these are in the global frame
      
      IsometryType _pose_at_reset      = IsometryType::Identity();
      // pose from which the odometry integration starts
      IsometryType _pose_at_last_update= IsometryType::Identity();
      
      // prev and current to compute the delta motion to integrate
      IsometryType _pose_prev          = IsometryType::Identity();
      IsometryType _pose_current       = IsometryType::Identity();

      // sigma computed from _pose_at_last_update, starting from sigma_small
      CovType   _sigma              = CovType::Zero();
    };

  } // namespace slam
} // namespace kd_slam
