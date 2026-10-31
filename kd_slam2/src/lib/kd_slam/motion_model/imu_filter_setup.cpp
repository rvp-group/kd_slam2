#include "imu_filter.h"


namespace kd_slam{
  namespace slam {

    void IMUFilter::setup() {
      sigma_ga.setZero();
      sigma_gyro_nominal=Matrix3f::Identity()*1e-3;
      sigma_gyro_saturation=Matrix3f::Identity()*1e-2;
  
      // gyro
      sigma_ga.block<3,3>(0,0)=sigma_gyro_nominal;
      // acc
      sigma_ga.block<3,3>(3,3)=Matrix3f::Identity()*1e-2;
  
      sigma_bias.setZero();
      // gyro
      sigma_bias.block<3,3>(0,0)=Matrix3f::Identity()*1e-10;
      // acc
      sigma_bias.block<3,3>(3,3)=Matrix3f::Identity()*1e-8;

      sigma_dX.setIdentity();
      //r
      sigma_dX.block<3,3>(0,0)*=1e-3;
      //t
      sigma_dX.block<3,3>(3,3)*=1e-2;


      // Sigma_x after reset
      sigma_x_reset.setIdentity();
      //R
      sigma_x_reset.block<3,3>(0,0)*=1;
      //p
      sigma_x_reset.block<3,3>(3,3)*=1e-9;
      //v
      sigma_x_reset.block<3,3>(6,6)*=1e-3;
      //bg
      sigma_x_reset.block<3,3>(9,9)*=1e-6;
      //ba
      sigma_x_reset.block<3,3>(12,12)*=1e-3;

      // zupd params
      v_still_max=0.5;
      w_still_max=0.1;
      // init params
      acc_init_window=0.3;
      init_window=5;
      sigma_tilt_init=5.f/180*M_PI;
      sigma_yaw_init=1;
      sigma_v_init=1;
      sigma_tilt_tracking=1.5f/180*M_PI;
      sigma_zupd_v=1;
      max_chi2=22.5;
      gyro_max_rad=250.f/180*M_PI;
    }

  }
}
