#pragma once
#include <functional>
#include <fstream>
#include <thread>
#include <dlfcn.h>

#include "srrg_system_utils/parse_command_line.h"
#include "srrg_system_utils/system_utils.h"
#include "srrg_property/property_container_manager.h"
#include "srrg_config/configurable_manager.h"
#include "kd_slam/frame/frame_queue_bounded.h"
#include "kd_io/tree_loader_.h"
#include "kd_slam/d2/typedefs.h"
#include "kd_slam/d3/typedefs.h"
#include "kd_slam/event/event.h"
#include "kd_slam/event/event_queue.h"
#include "kd_viewer/kd_viewer.h"
#include "kd_viewer/drawable_kd_slam_.h"
#include "kd_slam/event/event_logger.h"
#include "kd_io/kd_tum_writer_.h"
#include "kd_io/kd_ply_writer_.h"

namespace kd_slam {
  namespace apps {

    // Base AppTraits: common types, parameterised on NodeType and ProcType.
    // Each app defines its own AppTraits_ by aliasing or extending this.
    template <typename NodeType_, typename ProcType_>
    struct AppTraitsBase_ {
      using NodeType       = NodeType_;
      using ProcType       = ProcType_;
      using FramePayload   = kd_slam::frame::FramePayload_<NodeType>;  // [claudio/gg]
      using TUMWriterType  = kd_slam::KDTumWriter_<NodeType>;
      using PLYWriterType  = kd_slam::KDPlyWriter_<NodeType>;
      using LoggerType     = kd_slam::event::EventLogger;
      using GLDrawableType = kd_slam::slam::DrawableKDSlam_<NodeType>;
      using LoaderType     = kd_slam::TreeLoader_<NodeType>;
    };

    template <typename AppTraits>
    struct KDAppRunner_ {
      using ProcType       = typename AppTraits::ProcType;
      using LoaderType     = typename AppTraits::LoaderType;
      using GLDrawableType = typename AppTraits::GLDrawableType;

      std::shared_ptr<GLDrawableType> drawable;
      std::shared_ptr<KDViewer>       viewer;

      std::function<void()> on_map_save = [](){};

      // connects the event sinks to proc and loader
      void setup(std::shared_ptr<ProcType>    proc,
                 std::shared_ptr<LoaderType>  loader,
                 const std::list<kd_slam::event::EventSinkPtr>& sinks) {
        drawable = nullptr;
        viewer= nullptr;
        for (auto& s : sinks) {
          proc->event_sinks.push_back(s);
          
          auto d = std::dynamic_pointer_cast<GLDrawableType>(s);
          if (! drawable && d ) {
            drawable = d;
            viewer = std::make_shared<KDViewer>(*proc, drawable);
          }
        }
        if (loader)
          loader->event_sinks=sinks;
      }

      // spins: kd runs on an own thread
      // if a viewer is there spins on the viewer loop (in the main thread)
      
      void run(std::shared_ptr<ProcType>   proc,
               std::shared_ptr<LoaderType> loader,
               std::function<void()>       proc_loop) {
        if (viewer) {
          viewer->on_map_save = on_map_save;
        }
        std::thread proc_thread(proc_loop);
        if (viewer) {
          viewer->loop();
        }
        proc_thread.join();
        proc->setDone();
        if (loader)
          loader->join();
        cerr << "Compute over" << endl;
        on_map_save();
      }
    };

  } // namespace apps

} // namespace kd_slam
