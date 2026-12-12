// =====================================================================================
//
// ChModuleMulticore.i
// Create the Python and C# wrappers for the Chrono::Multicore module.
//
// ATTENTION:
// Must be included from another SWIG interface file which defines the module.
//
// =====================================================================================

// Turn on the documentation of members, for more intuitive IDE typing
%feature("autodoc", "1");
%feature("flatnested", "1");

// Turn on the exception handling to intercept C++ exceptions
%include "exception.i"

%exception {
  try {
    $action
  } catch (const std::exception& e) {
    SWIG_exception(SWIG_RuntimeError, e.what());
  }
}

// For optional casting of polimorphic objects:
%include "../chrono_cast.i"
%include "../chrono_ignore_operators.i"

// For supporting shared pointers:
%include <std_shared_ptr.i>

%{
#define SWIG_FILE_WITH_INIT

#include "chrono/physics/ChSystem.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/collision/multicore/ChCollisionSystemMulticore.h"

#include "chrono_multicore/ChApiMulticore.h"
#include "chrono_multicore/physics/ChSystemMulticore.h"

using namespace chrono;
%}

// Undefine ChApi and other macros that otherwise SWIG gives a syntax error
#define CH_MULTICORE_API
#define CH_VSG_API
#define ChApi
#define EIGEN_MAKE_ALIGNED_OPERATOR_NEW

%include "std_string.i"
%include "std_vector.i"
%include "typemaps.i"

%template(vector_double) std::vector<double>;

%shared_ptr(chrono::ChSystemSMC)
%shared_ptr(chrono::ChSystemMulticore)
%shared_ptr(chrono::ChSystemMulticoreNSC)
%shared_ptr(chrono::ChSystemMulticoreSMC)
%shared_ptr(chrono::Ch3DOFContainer)
%shared_ptr(chrono::ChParticleContainer)
%shared_ptr(chrono::ChFluidContainer)
#ifdef CHRONO_VSG
%shared_ptr(chrono::ChAABB)  // as in ChGeometry.i, which would pull in all geometry classes
%shared_ptr(chrono::ChMulticoreVisualizationVSG)
#endif

// Import only what the Chrono::Multicore classes use: the wrapper code refers to every class seen here,
// so their headers must be included above. ChSystem.i comes before any file that imports it without a
// module name (SWIG reads each file once, and ChSystemMulticore would lose its base class).
%import(module="pychrono.core") "chrono_swig/interface/core/ChClassFactory.i"
%import(module="pychrono.core") "chrono_swig/interface/core/ChVector3.i"
%import(module="pychrono.core") "chrono_swig/interface/core/ChObject.i"
%import(module="pychrono.core") "chrono_swig/interface/core/ChPhysicsItem.i"
%import(module="pychrono.core") "chrono_swig/interface/core/ChSystem.i"
%import(module="pychrono.core") "chrono_swig/interface/core/ChSystemSMC.i"
%import(module="pychrono.core") "chrono_swig/interface/core/ChBody.i"
%import(module="pychrono.core") "../../../chrono/collision/ChCollisionSystem.h"
%import(module="pychrono.core") "chrono_swig/interface/core/ChCollisionSystemMulticore.i"
#ifdef CHRONO_VSG
%import(module="pychrono.core") "chrono_swig/interface/core/ChColor.i"
%import(module="pychrono.core") "chrono_swig/interface/core/ChColormap.i"
%import(module="pychrono.core") "../../../chrono/geometry/ChAABB.h"
%import(module="pychrono.vsg3d") "chrono_swig/interface/vsg/ChVisualSystemVSG.i"
%import(module="pychrono.vsg3d") "chrono_swig/interface/vsg/ChInstancedShapesVSG.i"
%import(module="pychrono.vsg3d") "chrono_swig/interface/vsg/ChForceNetworkVSG.i"
#endif

%include "ChMulticoreMath.i"
%include "ChSettingsMulticore.i"
%include "Ch3DOFContainer.i"
%include "ChSystemMulticore.i"
#ifdef CHRONO_VSG
%include "ChMulticoreVisualizationVSG.i"
#endif
