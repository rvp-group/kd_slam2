#pragma once
#include <array>
#include <cstdint>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace kd_io {

  using PlyFace = std::array<int32_t, 3>;

  // [claudio/gg] un ply de VPoint in streaming. formato unico, binario little endian:
  //              x y z nx ny nz (float) red green blue alpha (uchar) support_size (uint), in 2D z=0;
  //              facce: list uchar int. all'apertura l'header c'ha i conteggi a 0 e un commento
  //              de riempimento; prima li vertici, poi le facce, in append; a close (o ner distruttore)
  //              se riscrive l'header coi conteggi veri, lungo uguale. vertice dopo 'na faccia: eccezione.
  template <typename VPoint_>
  class VPointsPlyFile_ {
  public:
    static constexpr int Dim = decltype(VPoint_::point)::RowsAtCompileTime;

    VPointsPlyFile_(const std::string& filename, const std::vector<std::string>& comments = {}):
      _os(filename, std::ios::binary), _comments(comments) {
      _header_size = header(0, 0).size() + kPadding;
      writeHeader();
    }
    ~VPointsPlyFile_() { close(); }

    bool good() const { return _os.good(); }

    void append(const VPoint_& vp) {
      if (_num_faces)
        throw std::runtime_error("VPointsPlyFile_| vertex after a face");
      float xyz[6] = {float(vp.point.x()), float(vp.point.y()), 0.f,
                      float(vp.normal.x()), float(vp.normal.y()), 0.f};
      if constexpr (Dim == 3) {
        xyz[2] = float(vp.point.z());
        xyz[5] = float(vp.normal.z());
      }
      _os.write((const char*) xyz, sizeof(xyz));
      _os.write((const char*) vp.rgba, 4);
      _os.write((const char*) &vp.support_size, sizeof(vp.support_size));
      ++_num_vertices;
    }

    // [claudio/gg] er vertice portato co' iso (pe' er KF ner monno), senza copia der vettore
    template <typename IsometryType_>
    void append(VPoint_ vp, const IsometryType_& iso) {
      vp.point  = iso * vp.point;
      vp.normal = iso.linear() * vp.normal;
      append(vp);
    }

    void append(const PlyFace& f) {
      const uint8_t three = 3;
      _os.write((const char*) &three, 1);
      _os.write((const char*) f.data(), sizeof(f));
      ++_num_faces;
    }

    bool close() {
      if (! _os.is_open())
        return true;
      _os.seekp(0);
      writeHeader();
      bool ok = _os.good();
      _os.close();
      return ok;
    }

  private:
    static constexpr size_t kPadding = 64;  // [claudio/gg] abbasta pe' du' conteggi da 20 cifre

    std::string header(size_t num_vertices, size_t num_faces) const {
      std::ostringstream h;
      h << "ply\n";
      h << "format binary_little_endian 1.0\n";
      for (const auto& c : _comments)
        h << "comment " << c << "\n";
      h << "element vertex " << num_vertices << "\n";
      h << "property float x\n";
      h << "property float y\n";
      h << "property float z\n";
      h << "property float nx\n";
      h << "property float ny\n";
      h << "property float nz\n";
      h << "property uchar red\n";
      h << "property uchar green\n";
      h << "property uchar blue\n";
      h << "property uchar alpha\n";
      h << "property uint support_size\n";
      h << "element face " << num_faces << "\n";
      h << "property list uchar int vertex_indices\n";
      return h.str();
    }

    // [claudio/gg] header + commento de riempimento, sempre lungo _header_size + "end_header\n"
    void writeHeader() {
      std::string h = header(_num_vertices, _num_faces);
      const size_t fill = _header_size - h.size();  // [claudio/gg] >= "comment \n", vedi kPadding
      h += "comment " + std::string(fill - 9, ' ') + "\nend_header\n";
      _os.write(h.data(), h.size());
    }

    std::ofstream _os;
    std::vector<std::string> _comments;
    size_t _header_size = 0;
    size_t _num_vertices = 0;
    size_t _num_faces = 0;
  };

} // namespace kd_io
