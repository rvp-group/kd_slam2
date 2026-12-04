#pragma once
#include "mop_base_.h"
#include "depth_image_.h"

namespace kd_slam {
  namespace mop {

    // v1: projects map and cloud in two images, compares them pixel by pixel
    template <typename Node_>
    struct MopVoxel_ : public MopBase_<Node_> {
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

      struct DepthCell {
        using Scalar=typename PointType::Scalar;
        int32_t vox_idx=-1; // negative=not assigned
        Scalar range=0;
      };
      using DepthImage=DepthImage_<PointTraits, DepthCell>;
      using IPairVector = std::vector<std::pair<size_t, size_t>>;

      void mop(std::vector<Voxel>& dest,
               const IsometryType& d_pose,
               const std::vector<PointType>& src,
               const std::vector<VectorType>& src_normals,
               const IsometryType& s_pose) override;

      DepthImage s_img;
      DepthImage d_img;
      IPairVector merges; // indices of the cloud points falling in the same bin
      IPairVector replaces;
      std::vector<int32_t> adds;

    protected:
      void _resizeImages(const CoordinateType& sizes,
                         const FCoordinateType& amin,
                         const FCoordinateType& amax) override;
    };
  }
}
