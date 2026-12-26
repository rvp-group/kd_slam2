// [claudio/gg] er supporto de 'n nodo: l'elevation map ner frame der piano, piu' le righe dei tagli dei padri
//   e er poligono. nun e' 'na policy: se fa DOPO, sur arbero finito e potato, dar range contiguo der nodo.
//   (prima stava in mesh_leaf_policy_.h; er codice de computeSupport/findSegments e' de gg, spostato.)
#pragma once
#include <vector>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include "kd_mesh/vpoint_tree.h"

namespace kd_mesh {

  // [claudio/gg] li gate der supporto e la griglia
  struct SupportParams {
    int   min_points = 50;    // sotto, er nodo manco ce prova
    float res        = 0.05f; // lato della cella [m]
    float low        = 1e-3f; // piatto: autovalore piu' piccolo sotto [m^2]
    float high       = 1e-2f; // piatto: l'antri due sopra [m^2]
    float ratio      = 0.1f;  // piatto: piu' piccolo / medio sotto
    float cone_deg   = 60.f;  // cono delle normali intorno alla normale der piano [deg]
    float zerr       = 0.2f;  // normali storte max / du' facce min (frazione)
    float zgap       = 0.5f;  // spessore max in z [m]
    int   fill       = 0;     // tappabuchi: N passate, -1 finche' ce n'e', 0 spento
    bool  rows       = true;  // [claudio] righe dai tagli (la preview le vo', la TSDF no, tranne pe' tappa')
  };

  struct Support {
    using Vector2 = Eigen::Vector2f;

    // [claudio/gg] 'na cella: z (max, soma), normale soma, peso (soma dei support_size)
    struct Cell {
      float s = -100;
      float s_sum = 0;
      Eigen::Vector3f n_sum = Eigen::Vector3f::Zero();
      int n = 0;
      bool invented = false;  // [claudio/gg] cella tappata da fillHoles, l'etichetta sta addosso alla cella
      void add(float s_new, const Eigen::Vector3f& n_new, int w) {
        s = std::max(s, s_new);
        n_sum += n_new * float(w);
        s_sum += s_new * float(w);
        n += w;
      }
    };

    // [claudio] er taglio de 'n antenato: (media, direzione) der nodo, in frame mondo
    struct Cut {
      int idx = -1;
      Eigen::Vector3f mean = Eigen::Vector3f::Zero();
      Eigen::Vector3f direction = Eigen::Vector3f::Zero();
    };

    struct Segment {
      Eigen::Vector3f dir = Eigen::Vector3f::Zero();
      Eigen::Vector3f p0 = Eigen::Vector3f::Zero();
      int split_idx = -1;
      int surf_idx = -1;
      bool side = false;
      // [claudio] er pezzo de riga coperto dalla griglia: p0+dir*s_start .. p0+dir*s_end
      float s_start = 0;
      float s_end = 0;
      int n_cells = 0; // celle piene a meno de eps dalla riga (0 = riga che nun tocca er supporto)
    };

    // [claudio] er poligono ner piano (xy der frame). seg: er lato da 'sto vertice ar prossimo sta sulla
    //           riga segments[seg]; -1 = lato der rettangolo de partenza
    struct PolyVertex {
      Vector2 p = Vector2::Zero();
      int seg = -1;
    };

    int idx = -1;
    size_t idx_start = 0, idx_end = 0;
    Eigen::Vector3f mean = Eigen::Vector3f::Zero();
    Eigen::Vector3f eigenvalues = Eigen::Vector3f::Zero();
    Eigen::Matrix3f eigenvectors = Eigen::Matrix3f::Identity();
    bool is_flat = false;
    bool is_flipped = false;
    bool is_normal_broken = false;
    bool is_two_sided = false;
    bool is_zcluttered = false;
    bool is_surface = false;

    int rows = 0, cols = 0;
    float res = 0;
    std::vector<Cell> cells;
    Eigen::Isometry3f proj = Eigen::Isometry3f::Identity(); // world in mesh
    Eigen::Isometry3f wp = Eigen::Isometry3f::Identity();   // world pose
    Eigen::Vector3f lower_corner = Eigen::Vector3f::Zero(); // lower point in the mesh
    std::vector<Segment> segments;
    std::vector<PolyVertex> polygon;

    // [claudio] media, autosistema e gate de piatto dar range [s, e)
    void fillStats(const VPoint* points, size_t s, size_t e, const SupportParams& p);

    bool computeSupport(const VPoint* points, float res_, float zerr_max, float zgap_max, float ncos);

    // [claudio/gg] cuts: li tagli dei padri. eps: quanto lontano dalla riga 'na cella conta come coperta [m]
    void findSegments(float min_sin, float eps, const std::vector<Cut>& cuts);

    // [claudio/gg] er giardiniere (Sutherland-Hodgman) sur rettangolo della griglia allargato de margin
    void findPolygon(float margin);

    // [claudio/gg] er tappabuchi: celle vote dentro er poligono, a passate (max_passes <= 0: finche' ce n'e')
    int fillHoles(int max_passes);

    // [claudio] la cella (r, c) ner frame der piano, e in mondo
    Eigen::Vector3f cellLocal(int r, int c) const {
      const Cell& cell = cells[r * cols + c];
      return lower_corner + Eigen::Vector3f((r + 0.5f) * res, (c + 0.5f) * res, cell.s_sum / cell.n);
    }

    Eigen::Vector3f cellPoint(int r, int c) const {
      return wp* cellLocal(r, c);
    }
    
    Eigen::Vector3f cellNormal(int r, int c) const {
      return wp.linear() * cells[r * cols + c].n_sum.normalized();
    }
  };

} // namespace kd_mesh
