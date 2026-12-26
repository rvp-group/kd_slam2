// [claudio/gg] scratchpad: marching cubes sur reticolo globale de lato h.
//              er cubo (ix,iy,iz) va da (ix,iy,iz)*h a (ix+1,iy+1,iz+1)*h.
//              lo spigolo der reticolo e' (vertice basso, asse): due cubi vicini se lo spartiscono,
//              quindi er punto sopra se fa 'na vorta sola e la mesh se cuce da sola.
//              chi chiama se segna li cubi gia' fatti e je passa solo cubi co' tutti e 8 li valori definiti.
#include "kd_mesh/marching_cubes.h"
#include "kd_mesh/marching_cubes_tables_.h"
#include <cmath>
#include <iostream>
#include "kd_mesh/brick_grid.h"

namespace kd_mesh {

  // [claudio/gg] er vertice sullo spigolo e der cubo: interpolazione lineare dove f passa pe' zero.
  //              lo spigolo se chiama cor vertice basso e l'asse, cosi' e' lo stesso da tutti i cubi.
  int32_t edgeVertex(MCMesh& mesh, const std::array<int, 3>& cube, int e, const float values[8]) {
    int a = kMCEdgeVertices[e][0];
    int b = kMCEdgeVertices[e][1];
    int low = a;
    int axis = 0;
    for (int d = 0; d < 3; ++d) {
      if (kMCVertexOffset[a][d] != kMCVertexOffset[b][d]) {
        axis = d;
        if (kMCVertexOffset[b][d] < kMCVertexOffset[a][d])
          low = b;
      }
    }
    uint64_t key = BrickGrid::packKey(cube[0] + kMCVertexOffset[low][0],
                                      cube[1] + kMCVertexOffset[low][1],
                                      cube[2] + kMCVertexOffset[low][2], axis);
    auto it = mesh.edge_vertex.find(key);
    if (it != mesh.edge_vertex.end())
      return it->second;

    Eigen::Vector3f pa, pb;
    for (int d = 0; d < 3; ++d) {
      pa(d) = (cube[d] + kMCVertexOffset[a][d]) * mesh.h;
      pb(d) = (cube[d] + kMCVertexOffset[b][d]) * mesh.h;
    }
    float t = values[a] / (values[a] - values[b]);
    int32_t idx = int32_t(mesh.vertices.size());
    mesh.vertices.push_back(pa + t * (pb - pa));
    mesh.edge_vertex[key] = idx;
    return idx;
  }

  // [claudio/gg] un cubo: values[v] = f ner vertice v (ordine de kMCVertexOffset), tutti definiti.
  //              bit v = 1 si f <= 0 (de dietro). l'ordine dei trianguli lo giramo (b,a,c) perche'
  //              la tabella de Bloyd je da' la normale verso f negativa, e noi la volemo verso f positiva
  //              (la parte de la normale delle foje). verificato sulla sfera.
  void marchCube(MCMesh& mesh, const std::array<int, 3>& cube, const float values[8]) {
    int index = 0;
    for (int v = 0; v < 8; ++v) {
      if (values[v] <= 0)
        index |= 1 << v;
    }
    if (kMCEdgeFlags[index] == 0)
      return;
    for (int k = 0; kMCTriangles[index][k] != -1; k += 3) {
      int32_t a = edgeVertex(mesh, cube, kMCTriangles[index][k], values);
      int32_t b = edgeVertex(mesh, cube, kMCTriangles[index][k + 1], values);
      int32_t c = edgeVertex(mesh, cube, kMCTriangles[index][k + 2], values);
      mesh.triangles.push_back({b, a, c});
    }
  }


  void marchBricks(MCMesh& mc, const BrickGrid& grid, float min_weight) {
    constexpr int B = BrickGrid::B;
    mc.h = grid.h;
    for (const auto& b : grid.bricks)
      for (int x = 0; x < B; ++x)
        for (int y = 0; y < B; ++y)
          for (int z = 0; z < B; ++z) {
            if (b.w[(x * B + y) * B + z] <= min_weight) continue;
            float values[8];
            bool all_defined = true;
            for (int v = 0; v < 8 && all_defined; ++v) {
              const int lx = x + kMCVertexOffset[v][0], ly = y + kMCVertexOffset[v][1], lz = z + kMCVertexOffset[v][2];
              const int nbi = b.nb[13 + (lx >> 3) * 9 + (ly >> 3) * 3 + (lz >> 3)];  // [claudio/gg] vista 3x3x3, solo in avanti
              if (nbi < 0) { all_defined = false; break; }
              const BrickGrid::Brick& o = grid.bricks[nbi];
              const int c = ((lx & 7) * B + (ly & 7)) * B + (lz & 7);
              if (o.w[c] <= min_weight) { all_defined = false; break; }
              values[v] = o.wd[c] / o.w[c];
            }
            if (all_defined)
              marchCube(mc, {b.bx * B + x, b.by * B + y, b.bz * B + z}, values);
          }
  }

  size_t dropSmallComponents(MCMesh& mc, int min_tri, size_t& dropped_tri) {
    dropped_tri = 0;
    if (min_tri <= 0) return 0;
    std::vector<int32_t> parent(mc.vertices.size());
    for (size_t i = 0; i < parent.size(); ++i) parent[i] = i;
    auto root = [&](int32_t x) {
      while (parent[x] != x) x = parent[x] = parent[parent[x]];
      return x;
    };
    for (const auto& t : mc.triangles)
      for (int k = 1; k < 3; ++k) {
        const int32_t a = root(t[0]), b = root(t[k]);
        if (a != b) parent[a] = b;
      }
    std::vector<int32_t> count(mc.vertices.size(), 0);
    for (const auto& t : mc.triangles) ++count[root(t[0])];
    size_t n_comp = 0, n_dropped = 0;
    for (size_t i = 0; i < count.size(); ++i)
      if (count[i]) { ++n_comp; n_dropped += count[i] < min_tri; }
    std::vector<int32_t> remap(mc.vertices.size(), -1);
    std::vector<Eigen::Vector3f> vertices;
    std::vector<std::array<int32_t, 3>> triangles;
    for (const auto& t : mc.triangles) {
      if (count[root(t[0])] < min_tri) { ++dropped_tri; continue; }
      std::array<int32_t, 3> nt;
      for (int k = 0; k < 3; ++k) {
        if (remap[t[k]] < 0) { remap[t[k]] = vertices.size(); vertices.push_back(mc.vertices[t[k]]); }
        nt[k] = remap[t[k]];
      }
      triangles.push_back(nt);
    }
    mc.vertices.swap(vertices);
    mc.triangles.swap(triangles);
    std::cerr << "components: " << n_comp << "  dropped " << n_dropped << " (" << dropped_tri << " triangles)" << std::endl;
    return n_dropped;
  }

} // namespace kd_mesh
