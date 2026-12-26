#pragma once
#include <cstring>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include "kd_io/vpoints_ply_file_.h"

namespace kd_io {

  // [claudio/gg] legge un ply binario little endian in VPoint, le property per nome e in qualunque ordine:
  //              x y z nx ny nz red green blue alpha support_size; quelle che mancano: colore 0, peso 1;
  //              quelle che nun conosce se saltano. tipi: float uchar uint int. facce: solo trianguli
  //              (list uchar int), lette si triangles nun e' nullo. er resto: eccezione.
  template <typename VPoint_>
  void readVPointsPLY(const std::string& filename, std::vector<VPoint_>& vpoints,
                      std::vector<PlyFace>* triangles = nullptr) {
    constexpr int Dim = decltype(VPoint_::point)::RowsAtCompileTime;
    static const std::vector<std::string> kFields = {"x", "y", "z", "nx", "ny", "nz",
                                                     "red", "green", "blue", "alpha", "support_size"};
    struct Property { int field; char type; int size; };
    std::ifstream is(filename, std::ios::binary);
    if (! is)
      throw std::runtime_error("readVPointsPLY| cannot open " + filename);
    std::string line, element;
    std::getline(is, line);
    if (line != "ply")
      throw std::runtime_error("readVPointsPLY| not a ply: " + filename);
    size_t num_vertices = 0, num_faces = 0;
    int stride = 0;
    std::vector<Property> props;
    while (std::getline(is, line) && line != "end_header") {
      std::istringstream ls(line);
      std::string word, type, name;
      ls >> word;
      if (word == "comment" || word == "obj_info")
        continue;
      if (word == "format") {
        if (line != "format binary_little_endian 1.0")
          throw std::runtime_error("readVPointsPLY| unsupported format: " + line);
      } else if (word == "element") {
        ls >> element;
        if (element == "vertex")
          ls >> num_vertices;
        else if (element == "face")
          ls >> num_faces;
        else
          throw std::runtime_error("readVPointsPLY| unsupported element: " + line);
      } else if (word == "property" && element == "vertex") {
        ls >> type >> name;
        Property p;
        if (type == "float" || type == "float32")     { p.type = 'f'; p.size = 4; }
        else if (type == "uchar" || type == "uint8")  { p.type = 'B'; p.size = 1; }
        else if (type == "uint" || type == "uint32")  { p.type = 'I'; p.size = 4; }
        else if (type == "int" || type == "int32")    { p.type = 'i'; p.size = 4; }
        else throw std::runtime_error("readVPointsPLY| unsupported property: " + line);
        p.field = -1;
        for (size_t k = 0; k < kFields.size(); ++k)
          if (name == kFields[k])
            p.field = k;
        props.push_back(p);
        stride += p.size;
      } else if (word == "property" && element == "face") {
        std::string list, count_type, index_type;
        ls >> list >> count_type >> index_type;
        if (list != "list" || (count_type != "uchar" && count_type != "uint8")
            || (index_type != "int" && index_type != "int32"))
          throw std::runtime_error("readVPointsPLY| unsupported face property: " + line);
      } else {
        throw std::runtime_error("readVPointsPLY| unsupported header line: " + line);
      }
    }

    vpoints.resize(num_vertices);
    std::vector<char> row(stride);
    for (auto& vp : vpoints) {
      if (! is.read(row.data(), stride))
        throw std::runtime_error("readVPointsPLY| truncated file: " + filename);
      float v[11] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1};
      const char* src = row.data();
      for (const auto& p : props) {
        if (p.field >= 0) {
          if (p.type == 'f')      { float x;    std::memcpy(&x, src, 4); v[p.field] = x; }
          else if (p.type == 'B') { uint8_t x;  std::memcpy(&x, src, 1); v[p.field] = x; }
          else if (p.type == 'I') { uint32_t x; std::memcpy(&x, src, 4); v[p.field] = x; }
          else                    { int32_t x;  std::memcpy(&x, src, 4); v[p.field] = x; }
        }
        src += p.size;
      }
      for (int d = 0; d < Dim; ++d) {
        vp.point(d)  = v[d];
        vp.normal(d) = v[3 + d];
      }
      for (int c = 0; c < 4; ++c)
        vp.rgba[c] = uint8_t(v[6 + c]);
      vp.support_size = uint32_t(v[10]);
    }

    if (! triangles)
      return;
    triangles->resize(num_faces);
    for (auto& t : *triangles) {
      uint8_t n = 0;
      is.read((char*) &n, 1);
      if (n != 3)
        throw std::runtime_error("readVPointsPLY| only triangles: " + filename);
      if (! is.read((char*) t.data(), sizeof(t)))
        throw std::runtime_error("readVPointsPLY| truncated file: " + filename);
    }
  }

} // namespace kd_io
