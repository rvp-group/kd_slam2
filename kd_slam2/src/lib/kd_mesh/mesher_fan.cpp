#include <cmath>
#include <iostream>
#include "srrg_boss/serializable.h"
#include "kd_mesh/mesher_fan.h"
#include "kd_mesh/kd_leaf_mesh_common_.h"  // [claudio/gg] fanFaces, finche' er comune nun se leva

namespace kd_mesh {

  bool MesherFan::meshImpl(Mesh& mesh, const std::vector<VPoint>& vpoints, const VTree& tree) {
    const float max_gap = param_gap_angle.constValue() * M_PI / 180.;
    std::set<Face> faces = fanFaces(vpoints, tree, param_radius.constValue(), cosNormal(), max_gap);
    std::cerr << "mesher_fan: faces " << faces.size() << std::endl;

    // [claudio/gg] uscita: li stessi vpoints (nell'ordine dell'arbero) cor colore fisso + facce
    mesh.vertices = vpoints;
    for (auto& vp : mesh.vertices) {
      vp.rgba[0] = vp.rgba[1] = vp.rgba[2] = 200;
      vp.rgba[3] = 255;
    }
    mesh.triangles.reserve(faces.size());
    for (const auto& f : faces)
      mesh.triangles.push_back({int32_t(f[0]), int32_t(f[1]), int32_t(f[2])});
    return true;
  }

  // [claudio/gg] la factory: er facile se registra da solo quanno se carica la lib
  void __attribute__((constructor)) registerMesherFan() {
    BOSS_REGISTER_CLASS(MesherFan);
  }

} // namespace kd_mesh
