System Descriptor and Solvers {#system_descriptor_solvers}
==========================

This manual describes how the physics items of a ChSystem pass their variables and constraints to a solver through the system descriptor (ChSystemDescriptor), and what solvers, constraint classes, and physics items must do to keep them consistent.
It is written for developers who implement a new solver, a new constraint class (ChConstraint), or a new physics item with constraints.

[TOC]

# Overview {#descriptor_overview}

A solver does not work with physics items. It works with three kinds of objects that the items insert in the system descriptor:

- **Variables** (ChVariables): one block per item that has coordinates, such as a body, an FEA node, or a shaft. A block holds the item's mass, applied force, and velocity-level state.
- **Constraints** (ChConstraint): one object per scalar constraint equation, with its Jacobian row `Cq_i`, right-hand side `b_i`, compliance `cfm_i`, and Lagrange multiplier `l_i`.
- **KRM blocks** (ChKRMBlock): the stiffness, damping, and mass matrices of items such as FEA elements and loads.

Together they define the linear system

<pre>
| H   Cq' | |  q |   |  f |
| Cq  -E  | | -l | = | -b |
</pre>

where `H` combines the mass, damping, and stiffness matrices with the factors set by the integrator, and `E` is the diagonal matrix of the compliance terms `cfm_i`. For NSC contacts, the multipliers also satisfy complementarity conditions (unilateral constraints, friction cones, boxes), which the variational inequality (VI) solvers enforce.

Before each step, and before the analyses that need the system matrices, `ChSystem::DescriptorPrepareInject()` rebuilds the descriptor:

1. `ChSystemDescriptor::BeginInsertion()` clears the lists of variables, constraints, and KRM blocks.
2. Every item inserts its constraints (`InjectConstraints`), variables (`InjectVariables`), and KRM blocks (`InjectKRMMatrices`).
3. `ChSystemDescriptor::EndInsertion()` marks the decoupled constraints (see [Constraint states](@ref descriptor_states)) and numbers the active variables and constraints.

Each linear solve then runs `ChSystem::StateSolveCorrection()`: the items copy their parts of the residuals and of the multipliers into their variables and constraints (`IntToDescriptor`), the Jacobians and the KRM matrices are loaded if the solver needs the matrix, the solver runs `Setup()` (when the integrator asks for it) and `Solve()`, and the items read the results back (`IntFromDescriptor`).

The insertion happens after `ChSystem::ManageSleepingBodies()`, so the variables of fixed and sleeping bodies are already inactive when the descriptor is rebuilt.

# Numbering {#descriptor_numbering}

`EndInsertion()` numbers the active variables and the active constraints in the order of the descriptor lists, and stores each offset in the variable or constraint (`GetOffset()`).
This numbering is the same as the numbering of the system vectors: the velocity-level state vector for the variables, and the constraint (multiplier) vector for the constraints.
It holds because each item inserts exactly the constraints it reports in `GetNumConstraints()`, all of them active, in the order of its constraint offset (`GetOffset_L()`).

Code outside the solvers relies on this. For example, `ChSystem::LoadConstraint_Cqv()` writes the product of each constraint Jacobian with a vector at the descriptor offset of the constraint, directly into a system-level vector.
Therefore:

- A row must never be removed from the descriptor, or skipped by a solver in a way that changes the numbering.
- The active flag of a constraint (`ChConstraint::SetActive()`, or its `disabled`, `redundant`, and `broken` flags) must not change while its item still counts it. An item that switches constraints on and off changes its own count as well, as ChLinkLock and ChLinkMateGeneric do through their masks, so that the next `Setup()` assigns new offsets.

# Constraint states {#descriptor_states}

Besides the normal case, a solver must handle two kinds of constraints in the descriptor list.

**Inactive constraints** (`IsActive()` returns false) are disabled, broken, redundant, not valid (missing variables), or in FREE mode. They are not part of the system: they have no row and no offset.
They can be anywhere in the list, so a loop over the constraints must cover the whole list and test `IsActive()`. It must never assume that the first `CountActiveConstraints()` entries are the active ones.

**Decoupled constraints** (`IsDecoupled()` returns true) are active, but none of their variables is active. Examples are a joint between two fixed bodies, or a contact between a body that was put to sleep and a fixed body.
Their Jacobian row is empty, so their Schur complement `Cq_i M^-1 Cq_i'` is zero and their row in the system matrix is zero.
A decoupled constraint keeps its row, so that the numbering does not change, but it takes no part in the solution: its multiplier is zero.
`EndInsertion()` sets the flag at every insertion from `ChConstraint::HasActiveVariables()`, so a constraint becomes decoupled when its bodies are fixed or put to sleep, and coupled again when one of them is released or wakes up.

The descriptor functions treat a decoupled constraint as a constraint with a unit compliance and a zero right-hand side, so that its row reads `l_i = 0` and the system stays nonsingular:

- the assembled system: `BuildSystemMatrix()`, `PasteComplianceMatrixInto()`, `BuildBiVector()`, `BuildDiVector()`, `BuildDiagonalVector()`, and `BuildDiagonalVectorLower()`;
- the matrix-free products: `SystemProduct()`, `SystemProductLower()`, `SchurComplementProduct()`, and `SchurComplementRHS()`;
- `SchurComplementUpdateConstraints()` sets the multipliers of decoupled constraints to zero and their Schur complement to 1;
- `ComputeFeasibilityViolation()` skips inactive and decoupled constraints.

# Implementing a new solver {#descriptor_new_solver}

A solver derives from ChSolver, usually through ChIterativeSolverVI (VI solvers such as PSOR, APGD, Barzilai-Borwein, ADMM), ChDirectSolverLS (sparse direct solvers), or ChIterativeSolverLS (Krylov solvers such as MINRES and GMRES). It implements `Setup()` and `Solve()`, and reports in `SolveRequiresMatrix()` whether `Solve()` needs the Jacobians and KRM matrices loaded.

Use the descriptor functions whenever possible. They follow the numbering and treat inactive and decoupled constraints as described above:

- a solver that assembles the system matrix uses `BuildSystemMatrix()` and writes its solution back with `FromVectorToUnknowns()`, as the direct solvers do;
- a matrix-free solver uses `SystemProduct()`, or the Schur complement functions (`SchurComplementUpdateConstraints()`, `SchurComplementProduct()`, `SchurComplementRHS()`, `SchurComplementIncrementVariables()`) together with `ConstraintsProject()`, as APGD and Barzilai-Borwein do.

A solver that reads the constraint data directly (`GetRightHandSide()`, `GetComplianceTerm()`, `GetSchurComplement()`, `ComputeJacobianTimesState()`, `IncrementState()`) and updates one constraint at a time, as PSOR, PJacobi, and ChSolverLumpedPSOR do, must also:

- loop over the whole constraint list and skip the constraints that are not active;
- skip the decoupled constraints and leave their multipliers at zero. Call `SchurComplementUpdateConstraints()` at the start of the solve, which zeroes these multipliers, or zero them in the solver if it computes its own Schur complements (ChSolverLumpedPSOR does, from a lumped mass matrix, and would otherwise divide by zero);
- keep the rows of each contact together. An NSC contact inserts its normal and two tangential constraints next to each other, all in FRICTION mode, and a contact with rolling friction adds its three rolling constraints after them. The `Project()` function of the normal (or rolling normal) constraint projects the three multipliers of its group together, so the three rows must be updated with the same scaling. `SchurComplementUpdateConstraints(true)` gives them a common Schur complement: the average of their Schur complements without the compliance terms, plus the largest of their compliance terms. Taking the largest compliance term, rather than its average, keeps a row with a large compliance term (such as the normal row of a compliant contact) from being over-relaxed, which would keep PSOR from converging. All rows of a contact are decoupled together, since they share the same variables.

Solvers that work on the Schur complement (PSOR, PJacobi, APGD, Barzilai-Borwein) need `SupportsSchurComplement()` to return true: either there are no KRM blocks with stiffness or damping, or an inverse mass matrix was provided with `SetMassInverse()`. ADMM works on the full system and has no such limit.

The multipliers of a decoupled constraint are zero after the solve, so the reaction that its item reports is zero.

# Implementing a new constraint class {#descriptor_new_constraint}

Derive the class from ChConstraintTwo, ChConstraintThree, ChConstraintNgeneric, or ChConstraintTwoTuples (with tuples derived from ChConstraintTuple_1vars, ChConstraintTuple_2vars, or ChConstraintTuple_3vars).
These classes implement `HasActiveVariables()` from their variables. A class that derives from ChConstraint directly must override `HasActiveVariables()`: with the default implementation, which returns true, the constraint is never decoupled, and a constraint between fixed bodies leaves a zero row in the system matrix (a singular matrix for the direct solvers).

The Jacobian functions of a constraint (`UpdateAuxiliary()`, `ComputeJacobianTimesState()`, `IncrementState()`, `PasteJacobianInto()`, and the others) skip the blocks of inactive variables, as the existing classes do.

# Implementing a new physics item {#descriptor_new_item}

- Insert in `InjectConstraints()` exactly the constraints that the item reports in `GetNumConstraints()`, in the order of its constraint offset, and use the same order in `IntToDescriptor()`, `IntFromDescriptor()`, and the `IntLoad*` and `IntState*` functions.
- To switch constraints on and off during a simulation, change the item's count as well, so that `Setup()` assigns new offsets. Do not call `ChConstraint::SetActive()` on a constraint that the item still counts.
- Constraints whose bodies may be fixed or put to sleep need no special code: the descriptor decouples them and gives them a zero multiplier.

# Known limits {#descriptor_limits}

- `ChSystem::RemoveRedundantConstraints()` marks the redundant rows of the constraints as redundant (inactive). Links derived from ChLinkMateGeneric then drop these rows from their masks, but other links (for example ChLinkRevolute and ChLinkUniversal) keep counting them. After the call, the descriptor offsets of the constraints that follow such a link no longer match the system constraint vector, which affects the code that relies on the numbering, such as `ChSystem::LoadConstraint_Cqv()`.
