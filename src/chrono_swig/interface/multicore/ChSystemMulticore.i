%{
#include "chrono_multicore/physics/ChSystemMulticore.h"

using namespace chrono;
%}

// Internal data and the steps of the Chrono::Multicore time step
%ignore chrono::ChSystemMulticore::data_manager;
%ignore chrono::ChSystemMulticore::current_threads;
%ignore chrono::ChSystemMulticore::ClearForceVariables;
%ignore chrono::ChSystemMulticore::Update;
%ignore chrono::ChSystemMulticore::UpdateBilaterals;
%ignore chrono::ChSystemMulticore::UpdateLinks;
%ignore chrono::ChSystemMulticore::UpdateOtherPhysics;
%ignore chrono::ChSystemMulticore::UpdateRigidBodies;
%ignore chrono::ChSystemMulticore::UpdateShafts;
%ignore chrono::ChSystemMulticore::UpdateMotorLinks;
%ignore chrono::ChSystemMulticore::Update3DOFBodies;
%ignore chrono::ChSystemMulticore::RecomputeThreads;
%ignore chrono::ChSystemMulticore::AddMaterialSurfaceData;
%ignore chrono::ChSystemMulticore::UpdateMaterialSurfaceData;
%ignore chrono::ChSystemMulticore::SetMaterialCompositionStrategy;
%ignore chrono::ChSystemMulticoreNSC::AssembleSystem;
%ignore chrono::ChSystemMulticoreNSC::SolveSystem;

// Overrides reached through the ChSystem wrappers, which call them virtually. Wrapping them again would
// pull the shaft, link and load classes (and their headers) into this module.
%ignore chrono::ChSystemMulticore::AddBody;
%ignore chrono::ChSystemMulticore::AddShaft;
%ignore chrono::ChSystemMulticore::AddLink;
%ignore chrono::ChSystemMulticore::AddOtherPhysicsItem;
%ignore chrono::ChSystemMulticoreNSC::SetContactContainer;
%ignore chrono::ChSystemMulticoreSMC::SetContactContainer;

// The containers of 3-DOF particles are not wrapped
%ignore chrono::ChSystemMulticoreNSC::Add3DOFContainer;

#ifdef SWIGCSHARP
// SWIG generates these as new virtual methods that hide ChSystem.GetContactMethod (warning CS0114)
%csmethodmodifiers chrono::ChSystemMulticoreNSC::GetContactMethod "public override";
%csmethodmodifiers chrono::ChSystemMulticoreSMC::GetContactMethod "public override";
#endif

// Parse the header file to generate wrappers
%include "../../../chrono_multicore/physics/ChSystemMulticore.h"
