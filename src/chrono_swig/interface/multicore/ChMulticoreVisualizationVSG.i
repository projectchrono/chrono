%{
#include "chrono_multicore/visualization/ChMulticoreVisualizationVSG.h"

using namespace chrono;
using namespace chrono::vsg3d;
%}

// Keep Python callbacks for the body colors and visibility alive while the plugin holds them (Python only)
%include "chrono_swig/interface/core/ChPythonDirector.i"
%ChKeepPythonDirector(chrono::vsg3d::ChInstancedShapesVSG::ColorCallback)
%ChKeepPythonDirector(chrono::vsg3d::ChInstancedShapesVSG::VisibilityCallback)

// Plugin hooks, called by the VSG visual system
%ignore chrono::ChMulticoreVisualizationVSG::OnAttach;
%ignore chrono::ChMulticoreVisualizationVSG::OnInitialize;
%ignore chrono::ChMulticoreVisualizationVSG::OnBindAssets;
%ignore chrono::ChMulticoreVisualizationVSG::OnRender;

// Takes a std::function; select bodies with SetBodySelection instead
%ignore chrono::ChMulticoreVisualizationVSG::SetBodySelector;

// Parse the header file to generate wrappers
%include "../../../chrono_multicore/visualization/ChMulticoreVisualizationVSG.h"
