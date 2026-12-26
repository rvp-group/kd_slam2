// [claudio/gg] marching cubes sur reticolo globale de lato h: dichiarazioni, er corpo sta in marching_cubes.cpp.
#pragma once
#include <array>
#include <cstdint>
#include <unordered_map>
#include <vector>
#include <Eigen/Core>

namespace kd_mesh {

  struct MCMesh {
    float h = 0.04f;
    std::vector<Eigen::Vector3f> vertices;
    std::vector<std::array<int32_t, 3>> triangles;
    std::unordered_map<uint64_t, int32_t> edge_vertex;  // [claudio/gg] spigolo globale -> indice der vertice
  };

  // [claudio/gg] er vertice sullo spigolo e der cubo, fatto 'na vorta sola
  int32_t edgeVertex(MCMesh& mesh, const std::array<int, 3>& cube, int e, const float values[8]);

  // [claudio/gg] un cubo: values[v] = f ner vertice v (ordine de kMCVertexOffset), tutti definiti
  void marchCube(MCMesh& mesh, const std::array<int, 3>& cube, const float values[8]);

  struct BrickGrid;

  // [claudio/gg] la MC sulla griglia a mattoni: ogni angolo co' peso > min_weight fa da origine der cubo suo,
  //   si l'otto angoli ce so' se marcia. l'angoli che sforano er mattone se prendono dai vicini.
  void marchBricks(MCMesh& mesh, const BrickGrid& grid, float min_weight);

  // [claudio/gg] munna: componenti connesse (union-find sui vertici condivisi), via quelle sotto min_tri
  //   triangoli; i vertici che nun servono piu' se compattano. ritorna le componenti buttate.
  size_t dropSmallComponents(MCMesh& mesh, int min_tri, size_t& dropped_tri);

} // namespace kd_mesh
