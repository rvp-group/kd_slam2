// [claudio/gg] la cucitura a celle de bordo (idea de gg): l'anelli de celle de bordo de ogni supporto,
//   un arbero kd solo co' quelle, e da ogni cella searchFull: er compagno e' la cella de bordo de 'n antro
//   supporto piu' vicina. poi la cerniera lungo l'anelli. nun sa gnente de tagli: va pe' vicinanza.
#pragma once
#include <vector>
#include "kd_mesh/mesher_base.h"
#include "kd_mesh/support.h"

namespace kd_mesh {

  // [claudio/gg] li spigoli tra 'na cella piena e una vota (o fori griglia), orientati co' la piena a mancina
  //   (giro antiorario nella raster, r = x, c = y), incatenati: la fila delle celle lungo l'anello, in ordine.
  std::vector<std::vector<int>> borderLoops(const Support& sup);

  // [claudio/gg] cuciture, passo 1: chi se cuce co' chi. pe' ogni supporto: le celle sue, si so' de bordo.
  struct StitchSupport {
    std::vector<int32_t> vidx;  // cella -> vertice nella mesh (-1 si nun disegnata)
    std::vector<char> border;   // cella -> 1 si sta in un anello de bordo
    std::vector<char> matched;  // cella de bordo -> 1 si ha trovato un compagno de la'
    std::vector<int> partner_sup, partner_cell;  // cella de bordo -> er compagno piu' vicino (supporto, cella)
    std::vector<float> partner_d2;
    std::vector<std::vector<int>> loops;         // l'anelli ordinati, pe' lo zipper
    std::vector<int> loop_of, loop_pos;          // cella de bordo -> quale anello e a che posto
  };

  struct StitchTable {
    std::vector<StitchSupport> supports;

    // [claudio] er supporto novo: celle de bordo dagli anelli
    void add(const Support& sup, const std::vector<std::vector<int>>& loops, const std::vector<int32_t>& vidx);

    // [claudio/gg] l'arbero sulle sole celle de bordo e searchFull da ogni cella; le accoppiate se fanno verdi
    void match(Mesh& mesh, float radius);

    // [claudio/gg] cuciture, passo 2: la cerniera lungo l'anelli, tra i tratti cor medesimo compagno
    void zip(Mesh& mesh);
  };

} // namespace kd_mesh
