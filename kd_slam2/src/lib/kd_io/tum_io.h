#pragma once
#include <iostream>
#include <map>
#include <string>
#include <Eigen/Geometry>

namespace kd_slam {

  // [claudio/gg] er TUM: legge, interpola, scrive. solo 3D, chi sta in 2D se arangia da se'
  struct TumTraj {
    using Isometry3f = Eigen::Isometry3f;

    struct Sample {
      bool ok=false;
      Isometry3f pose=Isometry3f::Identity();
      Isometry3f delta=Isometry3f::Identity(); // moto ner intervallo che comincia a ts
      double dt=0;                             // quanto dura, 0 si nun s'e' interpolato
    };

    std::map<double, Isometry3f> poses;

    // noi ragionamo a inizio scan, certe GT (VBR) stanno a mezzo:
    // la posa che loro chiameno t pe' noi e' lo scan partito a t+offset
    void read(const std::string& filename, double time_offset=0.);

    // ok=false si ts casca fori o in un buco piu' largo de gap_max
    // sotto dt_min nun interpola, se pija la posa prima
    Sample interpolate(double ts, double gap_max, double dt_min) const;

    static void writePose(std::ostream& os, double ts, const Isometry3f& T);
  };

}
