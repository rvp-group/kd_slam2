#include "kd_ply_writer_.h"
#include "kd_io/vpoints_ply_file_.h"
#include "kd_slam/map/map_frame_collector_impl_.h"
#include "kd_slam/d2/typedefs.h"
#include "kd_slam/d3/typedefs.h"
#include <fstream>
#include <iostream>

namespace kd_slam {

  template <typename NodeType_>
  KDPlyWriter_<NodeType_>::KDPlyWriter_():
    BaseType(){
    this->keep_geometry = true;  // [cl/gg] i vpoints dei KF ce servono fino a setDone
  }

  // [cl/gg] KF in ordine de ref, pose globali (pe' i KF pose_in_kf e' la globale, EvPGO l'aggiorna).
  // [claudio/gg] formato: vedi VPointsPlyFile_; li punti vanno ner file in streaming, senza copia.
  template <typename NodeType_>
  void KDPlyWriter_<NodeType_>::setDone() {
    if (filename.empty())
      return;
    kd_io::VPointsPlyFile_<typename Tree_<NodeType_>::VPoint> ply(filename);
    if (! ply.good()) {
      std::cerr << "PlyWriter| cannot open " << filename << std::endl;
      return;
    }
    size_t npts = 0;
    for (auto& [ref, kf] : _keyframes) {
      for (const auto& vp : kf->vpoints)
        ply.append(vp, kf->pose_in_kf);
      npts += kf->vpoints.size();
    }
    if (! ply.close())
      std::cerr << "PlyWriter| error writing " << filename << std::endl;
    std::cerr << "PlyWriter| " << npts << " points to " << filename << std::endl;
  }

  template struct KDPlyWriter_<kd_slam::d2::NodeType>;
  template struct KDPlyWriter_<kd_slam::d3::NodeType>;

} // namespace kd_slam
