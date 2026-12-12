%{
#include "chrono_multicore/physics/Ch3DOFContainer.h"

using namespace chrono;
%}

// Containers are created through their derived classes
%ignore chrono::Ch3DOFContainer::Ch3DOFContainer;

// Steps of the Chrono::Multicore time step, called by the system
%ignore chrono::Ch3DOFContainer::Update3DOF;
%ignore chrono::Ch3DOFContainer::Setup3DOF;
%ignore chrono::Ch3DOFContainer::Initialize;
%ignore chrono::Ch3DOFContainer::ComputeInvMass;
%ignore chrono::Ch3DOFContainer::ComputeMass;
%ignore chrono::Ch3DOFContainer::GenerateSparsity;
%ignore chrono::Ch3DOFContainer::Build_D;
%ignore chrono::Ch3DOFContainer::Build_b;
%ignore chrono::Ch3DOFContainer::Build_E;
%ignore chrono::Ch3DOFContainer::PreSolve;
%ignore chrono::Ch3DOFContainer::ComputeDOF;
%ignore chrono::Ch3DOFContainer::InnerSolve;
%ignore chrono::Ch3DOFContainer::Project;
%ignore chrono::Ch3DOFContainer::UpdateRhs;
%ignore chrono::Ch3DOFContainer::UpdatePosition;
%ignore chrono::Ch3DOFContainer::PostSolve;
%ignore chrono::Ch3DOFContainer::GetNumConstraints;
%ignore chrono::Ch3DOFContainer::GetNumNonZeros;
%ignore chrono::ChFluidContainer::Density_Fluid;
%ignore chrono::ChFluidContainer::Normalize_Density_Fluid;

// Internal data, in types that are not wrapped (Eigen vectors, short2) or used only by the solver
%ignore chrono::Ch3DOFContainer::start_row;
%ignore chrono::Ch3DOFContainer::contact_forces;
%ignore chrono::Ch3DOFContainer::gamma_old;
%ignore chrono::Ch3DOFContainer::family;
%ignore chrono::ChFluidContainer::start_boundary;
%ignore chrono::ChFluidContainer::start_density;
%ignore chrono::ChFluidContainer::start_viscous;
%ignore chrono::ChFluidContainer::shear_tensor;
%ignore chrono::ChFluidContainer::shear_trace;
%ignore chrono::ChFluidContainer::density;
%ignore chrono::ChParticleContainer::start_boundary;
%ignore chrono::ChParticleContainer::start_contact;

// Parse the header file to generate wrappers
%include "../../../chrono_multicore/physics/Ch3DOFContainer.h"
