#include <Eigen/Geometry>
#include <iostream>
#include <iomanip>
#include <fstream>
#include <sstream>

using namespace std;

int main(int argc, char** argv) {
  if (argc<2) {
    cerr << "no file provided" << endl;
    return -1;
  }
  ifstream fs(argv[1]);
  while (fs.good()){
    char buf[1024];
    fs.getline(buf,1024);
    istringstream is(buf);
    string ts;
    is >> ts;
    Eigen::Vector3f t;
    is >> t.x() >> t.y() >> t.z();
    Eigen::Quaternionf q;
    is >> q.x() >> q.y() >> q.z() >> q.w();
    auto R=q.toRotationMatrix();
    cout << ts   
         << " " << t.transpose()
         << " " << R.row(0)
         << " " << R.row(1)
         << " " << R.row(2)
         << endl;
  }
}
