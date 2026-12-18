//////////////////////////////////////////////////
//
//   ChFfrf.i
//
//   Floating frame of reference (FFRF) bodies and reduction, included by ChModuleFea.i.
//   Mesh reduction, online body and copied diagnostics, recovery of node poses,
//   beam wrenches and solid stresses, component I/O, VTK and CSV history. Raw
//   element operators are outside this workflow. BuildFromMatrices, the full M
//   and K and ChFfrfNastranLoader need sparse-matrix conversion. The contact law
//   for boundary nodes, ChContactForcePhysicalSMC, is in the core module.
//
///////////////////////////////////////////////////

// Argument and return types of the reduction (retained node indices).
%template(vector_uint) std::vector<unsigned int>;

// ChFfrfReduction and its result.
// ChSparseMatrix has no wrapper: skip the full sparse operators and the matrix entry point.
%ignore chrono::fea::ChFfrfReductionResult::M;
%ignore chrono::fea::ChFfrfReductionResult::K;
%ignore chrono::fea::ChFfrfReduction::BuildFromMatrices;
%ignore chrono::fea::ChFfrfNastranLoader;
// Recover exposes physical outputs. Raw per-element operators stay internal.
%ignore chrono::fea::ChFfrfReductionResult::beam_recovery;
%ignore chrono::fea::ChFfrfReductionResult::solid_recovery;
%ignore chrono::fea::ChFfrfReductionResult::surface;
%ignore chrono::fea::ChFfrfBeamRecovery;
%ignore chrono::fea::ChFfrfTetrahedron;
%ignore chrono::fea::ChFfrfSolidRecovery;
%ignore chrono::fea::ChFfrfRecoveredState::nodes;
%ignore chrono::fea::ChFfrfRecoveredState::beams;
%ignore chrono::fea::ChFfrfRecoveredState::solids;

// Return owned elements using the existing frame and dynamic-vector proxies.
// An indexed read can avoid copying an entire recovered mesh.
%extend chrono::fea::ChFfrfRecoveredState {
    size_t GetNumNodes() const { return $self->nodes.size(); }
    size_t GetNumBeams() const { return $self->beams.size(); }
    size_t GetNumSolids() const { return $self->solids.size(); }
    chrono::ChFrame<> GetNode(size_t i) const { return $self->nodes.at(i); }
    chrono::fea::ChFfrfRecoveredBeam GetBeam(size_t i) const { return $self->beams.at(i); }
    chrono::ChVectorDynamic<> GetSolid(size_t i) const { return $self->solids.at(i); }
    %pythoncode %{
        nodes = property(lambda self: tuple(self.GetNode(i) for i in range(self.GetNumNodes())))
        beams = property(lambda self: tuple(self.GetBeam(i) for i in range(self.GetNumBeams())))
        solids = property(lambda self: tuple(self.GetSolid(i) for i in range(self.GetNumSolids())))
    %}
}

%include "../../../chrono/fea/ChFfrfReduction.h"

// ChFfrfBody.
// Evaluate() returns a reference to a buffer that the next evaluation of a changed state
// overwrites. Python receives an owned copy instead, so a stored result never changes or dangles.
%typemap(out) const chrono::fea::ChFfrfBody::Evaluation& {
  $result = SWIG_NewPointerObj(new chrono::fea::ChFfrfBody::Evaluation(*$1),
                               $descriptor(chrono::fea::ChFfrfBody::Evaluation*), SWIG_POINTER_OWN);
}
%typemap(out) const chrono::fea::ChFfrfBody::EvaluationStatistics& {
    $result = SWIG_NewPointerObj(new chrono::fea::ChFfrfBody::EvaluationStatistics(*$1),
                                 $descriptor(chrono::fea::ChFfrfBody::EvaluationStatistics*), SWIG_POINTER_OWN);
}
%apply unsigned long long { uint64_t };
%typemap(out) const chrono::fea::ChFfrfReducedModel& {
    $result = SWIG_NewPointerObj(new chrono::fea::ChFfrfReducedModel(*$1),
                                 $descriptor(chrono::fea::ChFfrfReducedModel*), SWIG_POINTER_OWN);
}
// Clone and serialization throw by design.
%ignore chrono::fea::ChFfrfBody::Clone;
%ignore chrono::fea::ChFfrfBody::ArchiveOut;
%ignore chrono::fea::ChFfrfBody::ArchiveIn;
// Checkpoint and solver interface overrides: the ChPhysicsItem wrappers of the core module already dispatch to them.
%ignore chrono::fea::ChFfrfBody::SaveInternalState;
%ignore chrono::fea::ChFfrfBody::LoadInternalState;
%ignore chrono::fea::ChFfrfBody::IntStateGather;
%ignore chrono::fea::ChFfrfBody::IntStateScatter;
%ignore chrono::fea::ChFfrfBody::IntStateGatherAcceleration;
%ignore chrono::fea::ChFfrfBody::IntStateScatterAcceleration;
%ignore chrono::fea::ChFfrfBody::IntStateGatherReactions;
%ignore chrono::fea::ChFfrfBody::IntStateScatterReactions;
%ignore chrono::fea::ChFfrfBody::IntStateIncrement;
%ignore chrono::fea::ChFfrfBody::IntStateGetIncrement;
%ignore chrono::fea::ChFfrfBody::IntLoadResidual_F;
%ignore chrono::fea::ChFfrfBody::IntLoadResidual_F_applied;
%ignore chrono::fea::ChFfrfBody::IntLoadResidual_Mv;
%ignore chrono::fea::ChFfrfBody::IntLoadLumpedMass_Md;
%ignore chrono::fea::ChFfrfBody::IntLoadResidual_CqL;
%ignore chrono::fea::ChFfrfBody::IntLoadConstraint_C;
%ignore chrono::fea::ChFfrfBody::IntLoadConstraint_Ct;
%ignore chrono::fea::ChFfrfBody::IntToDescriptor;
%ignore chrono::fea::ChFfrfBody::IntFromDescriptor;
%ignore chrono::fea::ChFfrfBody::InjectVariables;
%ignore chrono::fea::ChFfrfBody::InjectConstraints;
%ignore chrono::fea::ChFfrfBody::InjectKRMMatrices;
%ignore chrono::fea::ChFfrfBody::LoadConstraintJacobians;
%ignore chrono::fea::ChFfrfBody::LoadKRMMatrices;
// The same for the bounding box; here its type, ChAABB, is not known and would be returned as an opaque pointer.
%ignore chrono::fea::ChFfrfBody::GetTotalAABB;
%feature("notabstract") chrono::fea::ChFfrfBody;

%include "../../../chrono/fea/ChFfrfBody.h"
%include "../../../chrono/fea/ChFfrfHistoryWriter.h"

// Embedded fields borrow storage from their owning value. Preserve in-place
// model edits and keep chained reads such as body.Evaluate().q valid.
%pythoncode %{
    from pychrono.core import _ch_keep_parent_alive
    for _cls, _fields in (
        (Evaluation, "q qd z conv force constraint constraint_rate R B Mz mass jac stiffness"),
        (ChFfrfRecoveredBeam, "end_a end_b rotation_a rotation_b"),
        (ChFfrfReducedModel, "boundary_reference boundary_rotations Mbar Kbar Rbar Gamma M0 C H"),
        (ChFfrfReductionResult, "model reference_center reference_positions reference_rotations Psi "
                                "boundary_indices node_dof_offsets fixed_interface_eigenvalues"),
    ):
        for _name in _fields.split():
            setattr(_cls, _name, _ch_keep_parent_alive(getattr(_cls, _name)))
    del _cls, _fields, _name
%}
