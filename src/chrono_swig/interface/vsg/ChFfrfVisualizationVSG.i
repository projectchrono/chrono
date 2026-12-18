%{
#include "chrono/fea/ChFfrfBody.h"
#include "chrono/fea/ChFfrfReduction.h"
#include "chrono_vsg/plugins/ChFfrfVisualizationVSG.h"

using namespace chrono;
using namespace chrono::vsg3d;
%}

// Parse the header file to generate wrappers
%include "../../../chrono_vsg/plugins/ChFfrfVisualizationVSG.h"
