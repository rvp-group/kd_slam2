#pragma once
#include <limits>
#include <srrg_solver/solver_core/factor_graph.h>
#include "kd_slam/icp/tree_aligner_base_.h"
#include "kd_slam/frame/frame_payload_.h"
#include "kd_slam/tree/tree_blob_.h"
#include "kd_slam/descriptor/extractor_.h"
#include "kd_slam/descriptor/matcher_.h"
#include "kd_slam/utils/index_pair.h"  
#include "kd_slam/icp/icp_.h"
#include "kd_slam/cticp/cticp_.h"
#include "kd_slam/tree/node_traits_.h"
#include "kd_slam/mop/voxel_.h"
#include "map_common.h"
#include "map_traits_.h"
#include "multiview_icp_factor_.h"
#include "multiview_cticp_factor_.h"

namespace kd_slam {
  namespace map {
    using namespace kd_slam::icp;
    using namespace kd_slam::frame;

    template <typename Node_>
    struct SLAM_;
    
    // [cl/gg] la mappa E' er grafo der solver: i frame so' variabili, i pgo so' factors.
    // [cl/gg] frames() e kdFactors() so' viste shallow, er proprietario e' er FactorGraph.
    template <typename Node_>
    struct Map_: public srrg2_solver::FactorGraph {
      static constexpr int  MAX_FRAMES=1000000;
      
      using NodeType        = Node_;
      using Scalar          = typename NodeType::Scalar;
      static constexpr int  ExtractorLevel = NodeTraits_<Node_>::ExtractorLevel;
      using TreeBaseType    = Tree_<NodeType>;
      using AlignerBase     = TreeAlignerBase_<NodeType>;
      using ICPStats        = typename AlignerBase::Stats;
      using IsometryType    = typename AlignerBase::IsometryType;
      using PoseHessianType = typename AlignerBase::PoseHessianType;
      using FramePayload    = frame::FramePayload_<NodeType>;     // [cl/gg]
      using FramePayloadPtr = std::shared_ptr<FramePayload>;      // [cl/gg]
      using VelocityVectorType = typename NodeType::GeometryTraits::VelocityVectorType;
      using DescriptorExtractor = descriptor::Extractor_<TreeCPU_<TreeBaseType>, ExtractorLevel>;
      using DescriptorType                 = typename DescriptorExtractor::DescriptorType;
      using PerturbationPoseType           = typename AlignerBase::PerturbationPoseType;
      
      using SolverVariableType             = typename MapTraits_<Node_>::SolverVariableType;
      using SolverPGOFactorType            = typename MapTraits_<Node_>::SolverPGOFactorType;
      using SolverVelocityVariableType     = typename MapTraits_<Node_>::SolverVelocityVariableType;
      using SolverVelocityPriorFactorType  = typename MapTraits_<Node_>::SolverVelocityPriorFactorType;
      using SolverGravityVariableType      = typename MapTraits_<Node_>::SolverGravityVariableType;
      using SolverGravityFactorType        = typename MapTraits_<Node_>::SolverGravityFactorType;
      using Voxel                          =Voxel_<typename NodeType::Traits>;

      SolverGravityVariableType*           solver_gravity=nullptr;
      static constexpr bool HasGravity     = MapTraits_<Node_>::HasGravity;
      using PointTraits                    = typename Node_::Traits;

      using srrg2_solver::FactorGraph::addFactor;
      // [cl/gg] er Frame E' la variabile de posa: pose_in_world e' diventato estimate()/setEstimate().
      // [cl/gg] er payload (albero, punti, imu...) se lo tiene lui, FrameTree_ e' morto.
      struct Frame : public SolverVariableType {
        using InformationMatrixType = PoseHessianType;
        using PayloadPtr = std::unique_ptr<FramePayload>;
        PayloadPtr     payload;
        DescriptorType descriptor;
        VelocityVectorType velocity=VelocityVectorType::Zero();
        Eigen::Vector3f gravity=Eigen::Vector3f::Zero();
        Eigen::Matrix3f gravity_info=Eigen::Matrix3f::Zero();
        static constexpr int Dim = Node_::Dim;
        mutable InformationMatrixType marginal_covariance;
        mutable Scalar marginal_determinant;
        mutable Scalar distance_from_root;
        mutable int    hops_from_root = 0;
        bool imu_R_good = false;
        Eigen::Matrix<Scalar, Dim, Dim> imu_R = Eigen::Matrix<Scalar, Dim, Dim>::Identity();
        int frame_count=-1;
        SolverVelocityVariableType*    solver_velocity       = nullptr;
        SolverVelocityPriorFactorType* solver_velocity_prior = nullptr;
        SolverGravityFactorType*       solver_gravity_factor = nullptr;
        // [cl/gg] pe' la factory de boss: un Frame vuoto, er payload se riempie dopo
        Frame(): payload(new FramePayload) {}

        // [cl/gg] er Frame se pija er payload e se lo tiene (unique_ptr, nun se presta)
        Frame(PayloadPtr p,
              const DescriptorType& desc,
              const IsometryType& piw,
              const int fc=-1):
          payload(std::move(p)),
          descriptor(desc),
          frame_count(fc)
        {
          this->setEstimate(piw);
        }

        // [cl/gg] er ref e' l'id ner grafo, -1 se er frame ancora nun c'e' entrato
        int ref() const {return this->graphId();}

        // [cl/gg] ognuno se serializza pe' i cazzi sua: la variabile de base, poi la robba KD.
        // [cl/gg] l'albero va in un blob (boss lo butta ner .d), vel/prior/gravita' so' puntatori risolti da boss.
        // [cl/gg] er descrittore nun se sarva, se ricarcola.
        void serialize(srrg2_core::ObjectData& odata, srrg2_core::IdContext& context) override;
        void deserialize(srrg2_core::ObjectData& odata, srrg2_core::IdContext& context) override;

        // [cl/gg] qua i puntati so' gia' letti: se ce stanno se pijano i valori.
        void deserializeComplete() override;

        // [cl/gg] accessor ar payload, traslocati da FrameTree_
        double ts() const {return payload->ts;}
        std::shared_ptr<TreeBaseType>&       tree()       {return payload->tree;}
        const std::shared_ptr<TreeBaseType>& tree() const {return payload->tree;}
        std::shared_ptr<std::vector<typename NodeType::PointType>>&  points()  {return payload->points;}
        std::shared_ptr<std::vector<typename NodeType::VectorType>>& normals() {return payload->normals;}
        std::shared_ptr<std::vector<Voxel>>&      voxels()  {return payload->voxels;}
        const std::map<double, ImuData>&      imus()       const {return payload->imus;}
        const std::map<double, OdometryData>& odometries() const {return payload->odometries;}
        const IsometryType& T_base_imu() const {return payload->T_base_imu;}
        bool isGPU() const {return payload->isGPU();}

        
        void save() {
          if (! tree()) return;
          if (_temp_tree)
            throw std::runtime_error("already saved");
          _temp_tree=tree()->clone();  
        }

        void restore() {
          if (! _temp_tree) 
            throw std::runtime_error("no backup");
          if (tree() && _temp_tree) {
            _temp_tree->copyNodes(*tree());
            _temp_tree.reset();
          }
        }
        
        void applyVelocity() {
          using GT=typename NodeType::GeometryTraits;
          if (velocity!=VelocityVectorType::Zero() && tree()) {
            tree()->applyVelocitiesInPlace(velocity);
            if constexpr(PointTraits::HasTimestamp) {
              if (points()) {
                for (auto& p: (*points())) {
                  GT::applyVelocities(velocity,
                                      PointTraits::coordinates(p),
                                      PointTraits::stamp(p)-tree()->_ts_start);
                }
              }
            }
          } 
          velocity.setZero();
          if (solver_velocity_prior)
            solver_velocity_prior->setMeasurement(velocity);
       }
        
        std::shared_ptr<TreeBaseType> _temp_tree;
        TreeBlobReference_<NodeType> _tree_blob;  // [cl/gg] solo de passaggio pe' boss
      };
      
      using FramePtr = std::shared_ptr<Frame>;

      // [claudio] puntatore ar payload che tiene vivo er Frame (aliasing): pe' chi lo usa da n'antro thread (mop)
      static FramePayloadPtr payloadPtr(const FramePtr& f) {
        if (! f)
          return nullptr;
        return FramePayloadPtr(f, f->payload.get());
      }

      // [cl/gg] er pgo de KD E' er fattore der solver: Z_from_to = measurement(), omega_from_to = informationMatrix()
      struct PGOFactor : public SolverPGOFactorType {
        using InformationMatrixType = PoseHessianType;
        KDFactorType    type = Odometry;
        bool            is_valid = true;
        float           trans_lambda_min = 0;
        ICPStats        stats;
        Scalar          coverage;
        IsometryType    Z_to_from;
        PoseHessianType omega_to_from;
        Scalar          det_from_to;
        Scalar          det_to_from;
        // [cl/gg] scritti a mano, si nun ce stanno se rompe
        int fromRef() const {return this->variableId(0);}
        int toRef()   const {return this->variableId(1);}

        // [cl/gg] er fattore de base, poi i campi KD. Le stats ICP nun se sarvano, er resto se ricarcola.
        void serialize(srrg2_core::ObjectData& odata, srrg2_core::IdContext& context) override;
        void deserialize(srrg2_core::ObjectData& odata, srrg2_core::IdContext& context) override;
        void deserializeComplete() override;
      };
      using PGOFactorPtr = std::shared_ptr<PGOFactor>;

      using MultiViewICPFactor      = MultiViewICPFactor_<Node_>;     // [cl/gg] fusi cor fattore der solver
      using MultiViewICPFactorPtr   = std::shared_ptr<MultiViewICPFactor>;
      using MultiViewCTICPFactor    = MultiViewCTICPFactor_<Node_>;   // [cl/gg]
      using MultiViewCTICPFactorPtr = std::shared_ptr<MultiViewCTICPFactor>;

      // [cl/gg] viste shallow: solo i frame, solo i fattori de KD (pgo e multiview), ordinati per graphId
      using FrameMap = std::map<int, FramePtr>;
      struct KDFactorCompare {
        bool operator()(const srrg2_solver::FactorBasePtr& a, const srrg2_solver::FactorBasePtr& b) const {
          return a->graphId() < b->graphId();
        }
      };
      using KDFactorSet = std::set<srrg2_solver::FactorBasePtr, KDFactorCompare>;

      inline FrameMap&       frames()       {return _frames;}
      inline const FrameMap& frames() const {return _frames;}
      inline KDFactorSet&       kdFactors()       {return _kd_factors;}
      inline const KDFactorSet& kdFactors() const {return _kd_factors;}

      inline FramePtr frame(int ref) const {
        auto it = _frames.find(ref);
        if (it == _frames.end())
          return nullptr;
        return it->second;
      }

      bool areConnected(int a_ref, int b_ref);

      void clear() override;
      void addFrame(FramePtr frame);
      bool addFactor(PGOFactorPtr f);
      bool addFactor(MultiViewICPFactorPtr f);
      bool addFactor(MultiViewCTICPFactorPtr f);
      using srrg2_solver::FactorGraph::removeFactor;
      bool removeFactor(srrg2_solver::FactorBase* f) override;  // [cl/gg] leva pure dalla vista

      // [cl/gg] id: sotto MAX_FRAMES solo i frame (addFrame), tutto er resto (vel, gravita', fattori) da MAX_FRAMES in su.
      // [cl/gg] nascondeno quelli de srrg2 (nun so' virtuali): chi aggiunge passa da qua, mai da factorGraph().
     bool addVariable(srrg2_solver::VariableBasePtr v);

      // [cl/gg] visita: Dijkstra + passata piatta, solo Frame e PGO, due lambda e niente virtual. Vedi map_visit_.h
      template <typename CostFn_, typename AssignFn_>
      void visit(int root_ref, CostFn_&& cost_fn, AssignFn_&& assign_fn,
                 double max_cost = std::numeric_limits<double>::max());

      void read(const std::string& filename, bool is_gpu);
      void write(const std::string& filename);
      
    protected:
      void _addFrame(FramePtr frame);

      template <typename KDFactorType_>
      bool _addKDFactor(KDFactorType_ f);

      int  nextId();  //prossimo libero per le var non frame
      FrameMap    _frames;
      KDFactorSet _kd_factors;

    };

  } // namespace map
} // namespace kd_slam

#include "map_visit_.h"
