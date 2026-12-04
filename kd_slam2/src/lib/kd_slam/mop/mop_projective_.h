#pragma once
#include "mop_base_.h"
#include "depth_image_.h"

namespace kd_slam {
  namespace mop {

    // v2: projects the cloud, then a single pass on the map voxels:
    // misses, and in-band voxels collapse into the first one of the pixel
    template <typename Node_>
    struct MopProjective_ : public MopBase_<Node_> {
      using Base = MopBase_<Node_>;
      using typename Base::PointTraits;
      using typename Base::PointType;
      using typename Base::Scalar;
      using typename Base::VectorType;
      using typename Base::IsometryType;
      using typename Base::CoordinateType;
      using typename Base::FCoordinateType;
      using typename Base::Voxel;
      using Base::HasTimestamp;

      struct DepthCell2 {
        using Scalar=typename PointType::Scalar;
        int32_t vox_idx=-1; // of_floating
        int32_t reference_idx=-1; // merge accumulator, negative=not assigned
        Scalar  range=-1; // of floating
      };
      using DepthImage2=DepthImage_<PointTraits, DepthCell2>;

      void mop(std::vector<Voxel>& ref,
               const IsometryType& ref_pose,
               const std::vector<PointType>& src,
               const std::vector<VectorType>& src_normals,
               const IsometryType& s_pose) override;

      DepthImage2 img2;
      std::vector<int32_t> adds;

    protected:
      void _resizeImages(const CoordinateType& sizes,
                         const FCoordinateType& amin,
                         const FCoordinateType& amax) override;
    };
  }
}
