#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <iostream>

namespace kd_slam{
  namespace slam {

    struct IMUFilter {
      enum Status {InitAcc, Initializing, Tracking};
      static constexpr const char* status2str[]={"InitAcc","Initializing","Tracking"};
      using Vector3f=Eigen::Vector3f;
      using Matrix3f=Eigen::Matrix3f;
      using Vector6f=Eigen::Matrix<float, 6,1>;
      using Vector9f=Eigen::Matrix<float, 9,1>;
      using Isometry3f=Eigen::Isometry3f;
      using Vector15f=Eigen::Matrix<float, 15,1>;
      using Matrix15f=Eigen::Matrix<float, 15,15>;
      using Matrix6f=Eigen::Matrix<float, 6,6>;
      struct State {
        Matrix3f R;
        Vector3f p,v,bg,ba;
        inline void boxplus(const Vector15f& dx);
      };

      //constants
      static const Vector3f g;
  
      //parameters assigned in setup()
      Matrix15f sigma_x_reset; // reset covariance
      Matrix6f  sigma_dX;     // measurement update default cov
      Matrix6f  sigma_ga;     // gyro_acc noise
      Matrix6f  sigma_bias;   // bias random walk
      float     sigma_zupd_v;
      float     v_still_max;
      float     w_still_max;
      double    acc_init_window;     // accel averaging window for the initial orientation [s]
      double    init_window;         // min time in Initializing before Tracking [s]
      float     sigma_tilt_init;     // tilt stddev after the orientation init [rad]
      float     sigma_yaw_init;      // yaw stddev after the orientation init [rad]
      float     sigma_v_init;        // velocity stddev after the orientation init [m/s]
      float     sigma_tilt_tracking; // tilt stddev required to enter Tracking [rad]
      float     gyro_max_rad;
      Matrix3f  sigma_gyro_saturation;
      Matrix3f  sigma_gyro_nominal;
  
      // running variables
      Status status;
      State X;
      Matrix15f sigma_x;    // estimate
      Vector3f w_meas_sum, a_meas_sum;
      int meas_cnt;
      double    init_time=0;
      Vector3f  acc_init_sum;
      int       acc_init_cnt=0;
      double    acc_init_start_ts=-1;
      double prev_update_ts=-1;
      double prev_ts=-1;
      float max_chi2;
      Isometry3f prev_updated_pose=Eigen::Isometry3f::Identity();
      Vector6f updated_delta;
      Vector6f predDelta() const;
      Vector6f updatedDelta() const;
  
      void predict(double ts,
                   const Vector3f& w_meas,
                   const Vector3f& a_meas);

      Vector3f aMean() {
        if (! meas_cnt)
          return Vector3f::Zero();
        return a_meas_sum*(1./meas_cnt)-X.ba;
      }

      Vector3f wMean() {
        if (! meas_cnt)
          return Vector3f::Zero();
        return w_meas_sum*(1./meas_cnt)-X.bg;

      }
      void update(double ts,
                  const Vector6f& delta){
        update(ts, delta, sigma_dX);
      }

      void update(double ts,
                  const Vector6f& delta,
                  const Matrix6f& sigma_z);


      void dynUpdate(double ts,
                     const Vector6f& delta,
                     const Matrix6f&  sigma_z);

      void zeroUpdate(double ts);

      // sets the orientation from the averaged accel, leaves InitAcc
      void initUpdate();

      // per-axis stddev of the roll/pitch error
      float tiltSigma() const;

      void remapCovariance(const Vector3f& dr);
  
      void reset(bool hard);
      void setup();
      IMUFilter();
    };
  }
}
