%{
#include "chrono_multicore/ChMulticoreDefines.h"
#include "chrono_multicore/ChSettings.h"

using namespace chrono;
%}

// Enums used only inside Chrono::Multicore
%ignore chrono::SystemType;
%ignore chrono::BilateralType;
%ignore chrono::LoggingLevel;

// The settings belong to a Chrono::Multicore system (see ChSystemMulticore::GetSettings)
%ignore chrono::collision_settings::collision_settings;
%ignore chrono::solver_settings::solver_settings;
%ignore chrono::settings_container::settings_container;

// Set by the solver, not by the user
%ignore chrono::solver_settings::local_solver_mode;

// Parse the header files to generate wrappers
%include "../../../chrono_multicore/ChMulticoreDefines.h"
%include "../../../chrono_multicore/ChSettings.h"
