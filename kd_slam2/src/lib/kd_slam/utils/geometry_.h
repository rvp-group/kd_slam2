#pragma once
#include "kd_slam/cuda/cuda_common.h"
#include <Eigen/Geometry>
namespace kd_slam{
  namespace geometry {
  
    /**
       This version of eigen does not deal well with transformations
       had to to my own ISO*point
    */
    template <bool RotateOnly, typename TransformType, typename VectorType>
    __CUDA_EXPORT_INLINE__
    VectorType applyIsometry_(const TransformType& X, const VectorType& p) {
      VectorType returned;
      if constexpr (RotateOnly){
        returned.setZero();
      } else {
        returned=X.translation();
      }
      static constexpr int Dim=VectorType::RowsAtCompileTime;
      for (int r=0; r<Dim; ++r)
        for (int c=0; c<Dim; ++c)
          returned(r)+=X.matrix()(r,c)*p(c);
      return returned;
    }

    template <typename TransformType, typename VectorType>
    __CUDA_EXPORT_INLINE__
    VectorType applyIsometry_(const TransformType& X, const VectorType& p) {
      return applyIsometry_<false>(X, p);
    }

    template <typename TransformType, typename VectorType>
    __CUDA_EXPORT_INLINE__
    VectorType applyRotation_(const TransformType& X, const VectorType& p) {
      return applyIsometry_<true>(X, p);
    }

    template <typename Scalar_, int Dim_, int Mode_>                                                                     
    Eigen::Isometry3f toIsometry3f(const Eigen::Transform<Scalar_, Dim_, Mode_>& iso) {
      if constexpr (Dim_ == 3) {
        return iso.template cast<float>();
      } else {
        Eigen::Isometry3f result = Eigen::Isometry3f::Identity();
        result.linear().template topLeftCorner<2,2>() = iso.linear().template cast<float>();
        result.translation().template head<2>() = iso.translation().template cast<float>();
        return result;
      }
    }

    // [claudio/gg] er contrario de toIsometry3f: in 2D spiana sur pavimento
    template <typename IsometryType_>
    IsometryType_ fromIsometry3f(const Eigen::Isometry3f& iso) {
      using Scalar = typename IsometryType_::Scalar;
      if constexpr (IsometryType_::Dim == 3) {
        return iso.template cast<Scalar>();
      } else {
        IsometryType_ result = IsometryType_::Identity();
        result.linear() = iso.linear().template topLeftCorner<2,2>().template cast<Scalar>();
        result.translation() = iso.translation().template head<2>().template cast<Scalar>();
        return result;
      }
    }
        
    /**
       fast atan2: taylor series of atan, x - x^3/3 + x^5/5 - ...
       octant folding brings z in [0,1],
       atan(z) = pi/4 + atan((z-1)/(z+1)) brings it in [0, tan(pi/8)]
       where 6 terms give ~1e-6 rad
    */
    template <typename Scalar_>
    __CUDA_EXPORT_INLINE__
    Scalar_ fatan2(Scalar_ y, Scalar_ x) {
      constexpr Scalar_ coeffs[]={Scalar_(1.),
                                  Scalar_(-1./3.),
                                  Scalar_(1./5.),
                                  Scalar_(-1./7.),
                                  Scalar_(1./9.),
                                  Scalar_(-1./11.)};
      constexpr int num_coeffs=sizeof(coeffs)/sizeof(Scalar_);

      const Scalar_ ax=x<0 ? -x : x;
      const Scalar_ ay=y<0 ? -y : y;
      const bool swap=ay>ax;

      const Scalar_ mx=swap ? ay : ax;
      if (mx==0)
        return Scalar_(0);

      Scalar_ z=(swap ? ax : ay)/mx;
      Scalar_ offset=0;
      if (z>Scalar_(0.41421356)) { // tan(pi/8)
        z=(z-1)/(z+1);
        offset=Scalar_(M_PI_4);
      }

      // horner on z^2
      const Scalar_ z2=z*z;
      Scalar_ p=coeffs[num_coeffs-1];
      for (int i=num_coeffs-2; i>=0; --i)
        p=p*z2+coeffs[i];

      Scalar_ a=offset+z*p;

      if (swap)
        a=Scalar_(M_PI_2)-a;
      if (x<0)
        a=Scalar_(M_PI)-a;
      if (y<0)
        a=-a;
      return a;
    }

    template <typename Scalar_>
    using Vector3_=Eigen::Matrix<Scalar_,3,1>;

    template <typename Scalar_>
    using Matrix3_=Eigen::Matrix<Scalar_,3,3>;

    template <int Dim_, typename Scalar_>
    struct GeometryTraits_;

  }
}
