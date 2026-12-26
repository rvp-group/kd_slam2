// [claudio/gg] er mescer de base: VPoint dentro, mesh fori. voxelizza e se fa la fratta sua
//              (CountLeafPolicy_, solo max_points), poi er figlio ce fa la mesh. la fratta
//              de slam (TreeGenerator_) qui nun c'entra: quella e' tarata sui punti crudi.
#pragma once
#include <vector>
#include "srrg_config/configurable.h"
#include "kd_io/vpoints_ply_file_.h"
#include "kd_mesh/vpoint_tree.h"

namespace kd_mesh {

  // [claudio/gg] la mesh che sputa: vertici VPoint + trianguli, come la scrive kd_io
  struct Mesh {
    std::vector<VPoint>         vertices;
    std::vector<kd_io::PlyFace> triangles;
  };

  struct MesherBase : public srrg2_core::Configurable {
    PARAM(srrg2_core::PropertyFloat, voxel_res,    "voxel resolution [m]; 0 = no voxelization", 0.f,  nullptr);
    PARAM(srrg2_core::PropertyFloat, normal_angle, "max angle between normals [deg]",           45.f, nullptr);
    PARAM(srrg2_core::PropertyInt,   max_points,   "max points per tree leaf (speed only)",     20,   nullptr);

    // [claudio/gg] vpoints se li magna: voxelizzati e permutati dall'arbero
    bool compute(Mesh& mesh, std::vector<VPoint>& vpoints);

    virtual ~MesherBase() = default;

  protected:
    float cosNormal() const;

    // [claudio/gg] er lavoro vero: lo fa er figlio, sull'arbero gia' fatto
    virtual bool meshImpl(Mesh& mesh, const std::vector<VPoint>& vpoints, const VTree& tree) = 0;
  };

} // namespace kd_mesh
