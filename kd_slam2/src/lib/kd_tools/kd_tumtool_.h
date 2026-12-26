#pragma once
#include "kd_io/tum_io.h"
#include "instances_2d.h"
#include "instances_3d.h"
#include "srrg_config/configurable.h"
#include "srrg_config/property_configurable.h"
#include "kd_slam/event/event_dispatcher.h"
#include "kd_slam/frame/frame_consumer_base.h"
#include "kd_slam/tree/tree_generator_.h"
#include "kd_slam/utils/runnable.h"
#include "srrg_property/property_eigen.h"
#include "kd_slam/map/map_align_utils_.h"
#include "kd_slam/utils/index_pair.h"
#include "kd_slam/tree/tree_convert_.h"
#include "kd_slam/mop/depth_image_.h"
#include <Eigen/Eigenvalues>


namespace kd_slam {

  using namespace srrg2_core;
  using namespace kd_slam;
  using namespace kd_slam::frame;
  using namespace kd_slam::event;

  // [claudio/gg] chi campa de un TUM e de na bag: pija li scan, li mette ndo' dice er TUM
  //              (uno ogni odom_range metri), je fa l'arbero e le normali, si serve li raddrizza.
  //              a la fine finalize() fa quello che dice mode: relazioni, calura, o via la dinamica
  template <typename NodeType_>
  struct KDTumTool_ : public kd_slam::event::EventPublisher,
                      public srrg2_core::Configurable,
                      public kd_slam::frame::FrameConsumerBase_<NodeType_>,
                      public kd_slam::utils::Runnable {
    using NodeType           = NodeType_;
    using Scalar             = typename NodeType::Scalar;
    using PointTraits        = typename NodeType::Traits;
    static constexpr int Dim = NodeType_::Dim;
    using GeometryTraits     = typename PointTraits::GeometryTraits;
    using PayloadPtr         = kd_slam::frame::FramePayloadPtr_<NodeType_>;
    using IsometryType       = typename GeometryTraits::IsometryType;
    using PointType          = typename PointTraits::PointType;
    using VectorType         = typename PointType::VectorType;
    using VPoint             = typename Tree_<NodeType>::VPoint;
    using VelocityVectorType = typename Tree_<NodeType>::VelocityVectorType;
    using GeneratorType      = TreeGenerator_<NodeType>;
    using AlignerBase        = typename kd_slam::map::Map_<NodeType_>::AlignerBase;
    using CoordinateType     = Eigen::Matrix<int, Dim-1, 1>;
    using FCoordinateType    = Eigen::Matrix<Scalar, Dim-1, 1>;

    PARAM(srrg2_core::PropertyConfigurable_<GeneratorType>, generator, "tree generator",   nullptr, &_param_changed);
    PARAM(srrg2_core::PropertyFloat, odom_range,      "travel between two keyframes [m]; 0=all scans",   2.0, &_param_changed);
    PARAM(srrg2_core::PropertyFloat, time_interp_min, "time_tol [s] for doing interpolation (below that the lower bound is taken)",   0.01, &_param_changed);
    PARAM(srrg2_core::PropertyFloat, time_gap_max,    "time_gap [s] for dropping frames that would fall in a too large gap of the gt",   2., &_param_changed);
    PARAM(srrg2_core::PropertyBool,  deskew,          "deskews the scans with the velocity of the tum",   0, &_param_changed);
    PARAM(srrg2_core::PropertyConfigurable_<AlignerBase>,       odom_aligner,       "odom aligner",   nullptr, &_param_changed);
    PARAM(srrg2_core::PropertyConfigurable_<AlignerBase>,       match_aligner,       "match aligner",   nullptr, &_param_changed);
    PARAM(srrg2_core::PropertyFloat,       loop_range,      "max distance between two keyframes in a loop [m]",   2.0, &_param_changed);
    PARAM(srrg2_core::PropertyFloat,       min_overlap,     "min overlap between scans to consider the match valid [0,1]",   0.3, &_param_changed);
    PARAM(srrg2_core::PropertyFloat,       max_pp,          "max_perturbation at the end of ICP if below that icp not converged",   1e-2, &_param_changed);
    PARAM(srrg2_core::PropertyFloat,       min_eratio,      "ratio between min and max evals of translational part. if below that, the solution is underdetermined",   0.1, &_param_changed);
    PARAM(srrg2_core::PropertyFloat,       proj_max_viol_ratio,      "discard if viol/(cons+viol) > than this",   0.2, &_param_changed);
    PARAM(srrg2_core::PropertyFloat,       range_cons_threshold, "reprojection threshold for consensus",   0.1, &_param_changed);
    PARAM(srrg2_core::PropertyInt,   cols,            "depth image columns (azimuth)",            1024,   &_param_changed);
    PARAM(srrg2_core::PropertyInt,   rows,            "depth image rows (elevation, 3D only)",    128,     &_param_changed);
    PARAM(srrg2_core::PropertyFloat, azimuth_min,     "min azimuth [deg]",                        -180.f, &_param_changed);
    PARAM(srrg2_core::PropertyFloat, azimuth_max,     "max azimuth [deg]",                        180.f,  &_param_changed);
    PARAM(srrg2_core::PropertyFloat, elevation_min,   "min elevation [deg] (3D only)",            -45.f, &_param_changed);
    PARAM(srrg2_core::PropertyFloat, elevation_max,   "max elevation [deg] (3D only)",            45.f,  &_param_changed);
    PARAM(srrg2_core::PropertyFloat, max_map_t,       "max translation [m] to be an error",            0.3f,  &_param_changed);
    PARAM(srrg2_core::PropertyFloat, proj_min_inside_ratio,   "fraction of b reprojected in a at seed",            0.5f,  &_param_changed);
    PARAM(srrg2_core::PropertyString, rel_filename,   "filename where to dump the relations",     "",  &_param_changed);
    PARAM(srrg2_core::PropertyInt,   dump_ply,   "0: no dump, 1: dump broken, 2: dump_all",     0,  &_param_changed);
    PARAM(srrg2_core::PropertyBool,  dump_map_ply,   "dumps a single ply of the tum with colors encoding the error",     0,  &_param_changed);
    PARAM(srrg2_core::PropertyInt,  mode,           "rel=0, heat=1, polish=2, raw_dump=3",     0,  &_param_changed);
    PARAM(srrg2_core::PropertyFloat, voxel_res,      "voxel resolution [m] of the output ply; 0=disable (3D only)",     0.f,  &_param_changed);
    PARAM(srrg2_core::PropertyFloat, normal_angle,   "max angle between normals in an output voxel [deg]",     45.f,  &_param_changed);

    struct Heat {
      int seen=0;
      int viol=0;
      Scalar sum_dr=0.f;
    };

    struct FrameIn {
      PayloadPtr payload;
      IsometryType pose_in;
      VelocityVectorType vel_in=VelocityVectorType::Zero();
      std::vector<Heat> heat;

      // raddrizza punti, normali e arbero co vel_in, e poi l'azzera: du' vorte nun se po'
      void applyVelocitiesInPlace();
    };

    TumTraj tum_traj;
    std::vector<FrameIn> frames;

    void finalize();
    void _push(PayloadPtr p) override;

    struct ProjResult{
      int cons=0;
      int viol=0;
      int occl=0;
      int a_inside=0;
      int b_inside=0;
    };

    struct FrameRel {
      enum Status {OK, NoOverlap, NoConvergence, Underdetermined, ICPFail, ProjFail};
      Status status;
      IsometryType delta_in=IsometryType::Identity();
      IsometryType delta_est=IsometryType::Identity();
      int icp_iters=-1;
      bool has_rev=false;
      bool has_est=false;  // l'ICP ha dato quarcosa de bono da scrive
      ProjResult proj_est;
      ProjResult proj_in;
      ProjResult proj_in_rev;  // ar contrario: from visto da to
      typename AlignerBase::Stats stats;
      VelocityVectorType vel_est=VelocityVectorType::Zero();
    };

    std::map<IndexPair, FrameRel> relations;  


    struct DepthCell {
      int vox_idx=-1;
      Scalar range=0;
    };

    void seekCandidateRelations();
    void validateRelations();
    void validateSelfConsistency();
    void printSummary(std::ostream& os) const;
    void writeRelHeader() const;
    void writeRel(int count, const IndexPair& idx, const FrameRel& r, const std::string& ply_base="") const;
    void dumpMap() const;
    using DepthImage=kd_slam::mop::DepthImage_<PointTraits, DepthCell>;
    ProjResult projCheck(std::vector<VPoint>& merged_cloud,
                         FrameIn& a,
                         FrameIn& b,
                         const IsometryType& iso,
                         const VelocityVectorType& v);

    static void applyPointVelocities(std::vector<PointType>& points,
                                     std::vector<VectorType>& normals,
                                     PayloadPtr payload,
                                     const VelocityVectorType& v);

    static const char* FrameRelStatusStr[];
    std::ostream* _os_rel=&std::cerr;
    std::ofstream _os_file;
    Scalar _d_theta=0.;
    CoordinateType  sizes;
    FCoordinateType amin, amax;
    void syncParams();

    double _dist=0;
    IsometryType _prev_pose=IsometryType::Identity();
    bool _param_changed=true;
  };
}
