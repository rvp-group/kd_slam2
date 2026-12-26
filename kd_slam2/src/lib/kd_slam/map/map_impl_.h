#pragma once
#include "map_.h"
#include <srrg_boss/deserializer.h>
#include <srrg_boss/serializer.h>

namespace kd_slam {
  namespace map {
    using namespace srrg2_core;

    // [cl/gg] Frame: la variabile de base, poi la robba KD. L'albero in un blob (boss lo butta ner .d),
    // [cl/gg] vel/prior/gravita' so' puntatori risolti da boss. Er descrittore nun se sarva, se ricarcola.
    template <typename Node_>
    void Map_<Node_>::Frame::serialize(ObjectData& odata, IdContext& context) {
      SolverVariableType::serialize(odata, context);
      odata.setDouble("ts", ts());
      odata.setInt("frame_count", frame_count);
      odata.setPointer("solver_velocity", solver_velocity);
      odata.setPointer("solver_velocity_prior", solver_velocity_prior);
      if constexpr(HasGravity)
        odata.setPointer("solver_gravity_factor", solver_gravity_factor);
      if (! tree())
        return;
      using TreeCPUType = TreeCPU_<TreeBaseType>;
      std::shared_ptr<TreeCPUType> cpu = std::dynamic_pointer_cast<TreeCPUType>(tree());
      if (! cpu)
        cpu = std::make_shared<TreeCPUType>(*tree());  // [cl/gg] da gpu, come faceva saveMap
      auto blob = new TreeBlob_<NodeType>;
      Tree_CPUfromCPU_(blob->tree, *cpu);
      _tree_blob.set(blob);
      auto blob_data = new ObjectData;
      _tree_blob.setId(-1);
      _tree_blob.serialize(*blob_data, context);
      odata.setField("tree", blob_data);
    }

    template <typename Node_>
    void Map_<Node_>::Frame::deserialize(ObjectData& odata, IdContext& context) {
      SolverVariableType::deserialize(odata, context);
      payload->ts = odata.getDouble("ts");
      frame_count = odata.getInt("frame_count");
      odata.getReference("solver_velocity").bind(solver_velocity);
      odata.getReference("solver_velocity_prior").bind(solver_velocity_prior);
      if constexpr(HasGravity)
        odata.getReference("solver_gravity_factor").bind(solver_gravity_factor);
      if (auto blob_data = odata.getField("tree")) {
        _tree_blob.deserialize(blob_data->getObject(), context);
        auto blob = _tree_blob.getShared();
        if (blob) {
          tree() = std::make_shared<TreeCPU_<TreeBaseType>>(blob->tree);  // [cl/gg] copy ctor = ricarcola le foglie, come er vecchio load
          _tree_blob.set(0);
        }
      }
    }

    template <typename Node_>
    void Map_<Node_>::Frame::deserializeComplete() {
      SolverVariableType::deserializeComplete();  // [cl/gg] nun se sa mai
      // [cl/gg] velocity NO: e' la parte ancora da applica'. L'arbero s'e' sarvato gia' deskewato,
      // [cl/gg] la stima de solver_velocity e' er totale: copiarla qua la applicherebbe du' vorte. Resta zero.
      if constexpr(HasGravity) {
        if (solver_gravity_factor) {
          gravity      = solver_gravity_factor->measurement();
          gravity_info = solver_gravity_factor->informationMatrix();
        }
      }
    }

    // [cl/gg] PGOFactor: er fattore de base, poi i campi KD. Le stats ICP nun se sarvano, er resto se ricarcola.
    template <typename Node_>
    void Map_<Node_>::PGOFactor::serialize(ObjectData& odata, IdContext& context) {
      SolverPGOFactorType::serialize(odata, context);
      odata.setInt("type", (int) type);
      odata.setBool("is_valid", is_valid);
      odata.setFloat("trans_lambda_min", trans_lambda_min);
      odata.setFloat("coverage", coverage);
    }

    template <typename Node_>
    void Map_<Node_>::PGOFactor::deserialize(ObjectData& odata, IdContext& context) {
      SolverPGOFactorType::deserialize(odata, context);
      type             = (KDFactorType) odata.getInt("type");
      is_valid         = odata.getBool("is_valid");
      trans_lambda_min = odata.getFloat("trans_lambda_min");
      coverage         = odata.getFloat("coverage");
    }

    template <typename Node_>
    void Map_<Node_>::PGOFactor::deserializeComplete() {
      SolverPGOFactorType::deserializeComplete();
      using GeometryTraits = typename NodeType::Traits::GeometryTraits;
      Z_to_from     = this->measurement().inverse();
      omega_to_from = GeometryTraits::transformOmega(this->informationMatrix(), this->measurement());
      det_from_to   = this->informationMatrix().determinant();
      det_to_from   = omega_to_from.determinant();
    }

    template <typename Node_>
    void Map_<Node_>::clear() {
      srrg2_solver::FactorGraph::clear();
      _frames.clear();
      _kd_factors.clear();
    }

    template <typename Node_>
    int Map_<Node_>::nextId() {
      if (! variables().size() ||
          variables().size()==_frames.size()) {
        return MAX_FRAMES;
      }
      return _variables.container().rbegin()->first+1;
    }

    template <typename Node_>
    bool Map_<Node_>::addVariable(srrg2_solver::VariableBasePtr v) {
      v->setGraphId(nextId());
      return srrg2_solver::FactorGraph::addVariable(v);
    }

    // [cl/gg] er ref novo e' l'urtimo + 1, come in FrameGraph. L'id lo da' KD, mai srrg2 (guardia sur -1)
    template <typename Node_>
    void Map_<Node_>::_addFrame(FramePtr frame) {
      int new_ref = 0;
      if (! _frames.empty())
        new_ref = _frames.rbegin()->first + 1;
      if (new_ref >= MAX_FRAMES)
        throw std::runtime_error("Map| addFrame, out of frame ids");
      frame->setGraphId(new_ref);
      if (! srrg2_solver::FactorGraph::addVariable(frame))
        throw std::runtime_error("Map| addFrame, solver refused the variable");
      _frames[new_ref] = frame;
    }

        // [cl/gg] er ref novo e' l'urtimo + 1, come in FrameGraph. L'id lo da' KD, mai srrg2 (guardia sur -1)
    template <typename Node_>
    void Map_<Node_>::addFrame(FramePtr frame) {
      if (frame->graphId() != -1)
        throw std::runtime_error("Map| addFrame, frame not detached");
      _addFrame(frame);
    }

    template <typename Node_>
    bool Map_<Node_>::areConnected(int a_ref, int b_ref) {
      auto a = frame(a_ref);
      if (! a)
        throw std::runtime_error("Map| areConnected, no frame");
      // [cl/gg] qualificato: FactorGraph::factors() nasconne l'overload per variabile dell'interfaccia
      for (auto& vf : srrg2_solver::FactorGraphInterface::factors(a.get())) {
        srrg2_solver::FactorBase* f = vf.second;
        for (int i = 0; i < f->numVariables(); ++i) {
          if (f->variableId(i) == b_ref)
            return true;
        }
      }
      return false;
    }

    template <typename Node_>
    bool Map_<Node_>::addFactor(PGOFactorPtr f)  {
      if (f->graphId() != -1)
        throw std::runtime_error("Map| addFactor, factor not detached");
      return _addKDFactor(f);
    }

    template <typename Node_>
    bool Map_<Node_>::addFactor(MultiViewICPFactorPtr f) {
      if (f->graphId() != -1)
        throw std::runtime_error("Map| addFactor, factor not detached");
      return _addKDFactor(f);
    }

    
    template <typename Node_>
    bool Map_<Node_>::addFactor(MultiViewCTICPFactorPtr f) {
      if (f->graphId() != -1)
        throw std::runtime_error("Map| addFactor, factor not detached");
      return _addKDFactor(f);
    }

    template <typename Node_>
    template <typename KDFactorType_>
    bool Map_<Node_>::_addKDFactor(KDFactorType_ f) {
      int from_ref = f->fromRef();
      int to_ref   = f->toRef();
      if (from_ref == to_ref)
        throw std::runtime_error("Map| addFactor, from==to");
      if (! frame(from_ref) || ! frame(to_ref))
        throw std::runtime_error("Map| addFactor, non existing frame");
      if (! srrg2_solver::FactorGraph::addFactor(f)) {
        std::string error_msg("Map| error in adding factor to solver. Type: ");
        throw std::runtime_error(error_msg+f->className());
      }
      _kd_factors.insert(f);
      return true;
    }


    // [cl/gg] da qualunque parte entri (shared o raw) passa de qua: prima la vista, poi er grafo
    template <typename Node_>
    bool Map_<Node_>::removeFactor(srrg2_solver::FactorBase* f) {
      auto it = _factors.container().find(f->graphId());
      if (it != _factors.container().end())
        _kd_factors.erase(it->second);
      return srrg2_solver::FactorGraph::removeFactor(f);
    }

    template <typename Node_>
    void Map_<Node_>::read(const std::string& filename, bool is_gpu) {
      clear();
      Deserializer des;
      des.setFilePath(filename);
      SerializablePtr o;
      while ((o = des.readObjectShared())) {
        FramePtr fr=std::dynamic_pointer_cast<Frame>(o);
        if (fr) {
          _addFrame(fr);
          if (is_gpu) {
            fr->tree() = Tree_toCompute(fr->tree(), is_gpu);
          }
          continue;
        }
        VariableBasePtr v=std::dynamic_pointer_cast<VariableBase>(o);
        if (v) {
          srrg2_solver::FactorGraph::addVariable(v);
          continue;
        }
        PGOFactorPtr pgof=std::dynamic_pointer_cast<PGOFactor>(o);
        if (pgof) {
          _addKDFactor(pgof);
          continue;
        }
        MultiViewICPFactorPtr mvf=std::dynamic_pointer_cast<MultiViewICPFactor>(o);
        if (mvf) {
          _addKDFactor(mvf);
          continue;
        }
        
        MultiViewCTICPFactorPtr mvcf=std::dynamic_pointer_cast<MultiViewCTICPFactor>(o);
        if (mvcf) {
          _addKDFactor(mvcf);
          continue;
        }
        
        srrg2_solver::FactorBasePtr fp=std::dynamic_pointer_cast<srrg2_solver::FactorBase>(o);
        if (fp) {
          srrg2_solver::FactorGraph::addFactor(fp);
          continue;
        }
      }
    }
    
    template <typename Node_>
    void Map_<Node_>::write(const std::string& filename) {
      Serializer ser;
      ser.setFilePath(filename);
      ser.setBinaryPath(filename+".d/<classname>.<nameAttribute>.<id>.<ext>");
      for (auto v_it: variables()){
        ser.writeObject(*v_it.second);
      }
      for (auto f_it: factors()){
        ser.writeObject(*f_it.second);
      }
    }


  }
}
