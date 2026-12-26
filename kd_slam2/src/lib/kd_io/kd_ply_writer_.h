#pragma once
#include <string>
#include "kd_slam/map/map_frame_collector_.h"

namespace kd_slam {

  // [cl/gg] er ply e' un collector: se tiene la geometria dei KF dagli eventi e a setDone la scrive.
  // [cl/gg] prima stava drento ar core (MapOwner::writePLY) e leggeva la mappa dar thread der viewer.
  template <typename NodeType_>
  struct KDPlyWriter_ : public map::MapFrameCollector_<NodeType_> {
    KDPlyWriter_();
    using NodeType     = NodeType_;
    using IsometryType = typename NodeType_::IsometryType;
    using VectorType   = typename NodeType_::VectorType;
    using BaseType     = map::MapFrameCollector_<NodeType_>;
    using BaseType::_keyframes;
    std::string filename;  // [cl/gg] vota = nun scrive gnente
    void setDone() override;
  };

} // namespace kd_slam
