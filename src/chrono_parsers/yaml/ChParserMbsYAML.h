// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2025 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Authors: Radu Serban
// =============================================================================

#ifndef CH_PARSER_MBS_YAML_H
#define CH_PARSER_MBS_YAML_H

#include <vector>
#include <unordered_map>

#include "chrono_parsers/yaml/ChParserYAML.h"

#include "chrono/core/ChRealtimeStep.h"
#include "chrono/functions/ChFunction.h"
#include "chrono/utils/ChBodyGeometry.h"
#include "chrono/input_output/ChOutput.h"

#include "chrono/physics/ChSystem.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChNodeXYZ.h"
#include "chrono/physics/ChJoint.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChLinkRSDA.h"
#include "chrono/physics/ChLinkMotorLinear.h"
#include "chrono/physics/ChLinkMotorRotation.h"

#ifdef CHRONO_FEA
    #include "chrono/fea/ChMesh.h"
    #include "chrono/fea/ChNodeFEAxyz.h"
    #include "chrono/fea/ChNodeFEAxyzrot.h"
    #include "chrono/fea/ChBeamSection.h"
    #include "chrono/fea/ChMaterialFEA.h"
#endif

namespace chrono {
namespace parsers {

/// @addtogroup parsers_module
/// @{

// -----------------------------------------------------------------------------

class ChParserMbsYAML;

/// Base class for an external controller to apply loads on a body.
/// A load controller must have a corresponding specification in the model YAML file.
/// A derived controller object can be attached for any given instance of a model created from the model YAML file.
/// Attached controllers are processed and loads applied to the associated bodies in ChParserMbsYAML::DoStepDynamics.
class ChLoadController {
  public:
    virtual ~ChLoadController() {}

    virtual void Initialize(const ChParserMbsYAML& parser, int model_instance) {}
    virtual void Synchronize(double time) {}
    virtual void Advance(double time_step) {}

    virtual ChVector3d GetLoad() const = 0;
};

/// List of load controller names and their associated loads.
typedef std::unordered_map<std::string, ChVector3d> LoadControllerLoads;

/// Base class for an external controller to actuate a ChLinkMotor.
/// A motor controller must have a corresponding specification in the model YAML file.
/// A derived controller object can be attached for any given instance of a model created from the model YAML file.
/// Attached controllers are processed and actuations applied to the associated motors in
/// ChParserMbsYAML::DoStepDynamics.
class ChMotorController {
  public:
    virtual ~ChMotorController() {}

    virtual void Initialize(const ChParserMbsYAML& parser, int model_instance) {}
    virtual void Synchronize(double time) {}
    virtual void Advance(double time_step) {}

    virtual double GetActuation() const = 0;
};

/// List of motor controller names and their associated loads.
typedef std::unordered_map<std::string, double> MotorControllerActuations;

// -----------------------------------------------------------------------------

/// Parser for YAML specification files for Chrono models and simulations.
/// The parser caches model information and simulation settings from a YAML input file and then allows populating an MBS
/// Chrono system and setting solver and simulation parameters.
class ChApiParsers ChParserMbsYAML : public ChParserYAML {
  public:
    ChParserMbsYAML(bool verbose = false);
    ChParserMbsYAML(const std::string& yaml_filename, bool verbose = false);
    ~ChParserMbsYAML();

    /// Return true if a YAML solver file has been loaded.
    bool HasSolverData() const { return m_solver_loaded; }

    /// Return true if a YAML model file has been loaded.
    bool HasModelData() const { return m_model_loaded; }

    // --------------

    /// Load the specified MBS simulation input YAML file.
    virtual void LoadFile(const std::string& yaml_filename);

    /// Load the simulation, output, and visualization settings from the specified YAML node.
    virtual void LoadSimData(const YAML::Node& yaml) override;

    /// Load the MBS model from the specified YAML node.
    virtual void LoadModelData(const YAML::Node& yaml);

    /// Load the solver parameters from the specified YAML node.
    virtual void LoadSolverData(const YAML::Node& yaml);

    /// Create and return a Chrono system configured from cached simulation parameters.
    /// If no YAML simulation file was loaded, this function returns a ChSystemNSC with default settings.
    std::shared_ptr<ChSystem> CreateSystem();

    /// Set solver and integrator settings from cached values.
    /// If no YAML simulation file was loaded, this function is a no-op.
    void SetSimulationParameters(ChSystem& sys);

    // --------------

    double GetTimestep() const { return m_sim.integrator.time_step; }
    double GetEndtime() const { return m_sim.end_time; }
    bool EnforceRealtime() const { return m_sim.enforce_realtime; }
    const ChVector3d& GetGravitationalAcceleration() const { return m_sim.gravity; }
    VisualizationType GetVisualizationType() const { return m_vis_type; }

    // --------------

    /// Populate the given system with the cached Chrono components.
    /// An instance of the underlying Chrono model can be created at the specified frame (relative to the global frame),
    /// with all Chrono object names using the specified prefix. Throws an error if no YAML model file was loaded.
    int Populate(ChSystem& sys, const ChFramed& model_frame = ChFramed(), const std::string& model_prefix = "");

    /// Remove from the specified system the Chrono objects from the specified instance.
    void Depopulate(ChSystem& sys, int instance_index);

    /// Return the number of instances created from the YAML model file.
    int GetNumInstances() const { return m_crt_instance + 1; }

    /// Find and return the body with specified name, in the current model instance.
    std::shared_ptr<ChBodyAuxRef> FindBodyByName(const std::string& name) const;

    /// Find and return the body with specified name, in the given model instance.
    std::shared_ptr<ChBodyAuxRef> FindBodyByName(const std::string& name, int model_instance) const;

    /// Find and return bodies with given base name from all model instances.
    std::vector<std::shared_ptr<ChBodyAuxRef>> FindBodiesByName(const std::string& name) const;

    /// Find and return the motor with specified name, in the current model instance.
    std::shared_ptr<ChLinkMotor> FindMotorByName(const std::string& name) const;

    /// Find and return the motor with specified name, in the given model instance.
    std::shared_ptr<ChLinkMotor> FindMotorByName(const std::string& name, int model_instance) const;

    /// Find and return motors with given base name from all model instances.
    std::vector<std::shared_ptr<ChLinkMotor>> FindMotorsByName(const std::string& name) const;

#ifdef CHRONO_FEA

    /// Find and return the FEA mesh with specified name, in the current model instance.
    std::shared_ptr<fea::ChMesh> FindMeshByName(const std::string& name) const;

    /// Find and return the FEA mesh with specified name, in the given model instance.
    std::shared_ptr<fea::ChMesh> FindMeshByName(const std::string& name, int model_instance) const;

    /// Find and return FEA meshes with given base name from all model instances.
    std::vector<std::shared_ptr<fea::ChMesh>> FindMeshesByName(const std::string& name) const;

    /// Find the XYZ node with given index in the FEA mesh with specified name, in the current model instance.
    /// The node index is 0-based. Throws an error if there is no such node or if it is not an XYZ node.
    std::shared_ptr<fea::ChNodeFEAxyz> FindNodeXYZ(const std::string& mesh_name, int node_index) const;

    /// Find the XYZ node with given index in the FEA mesh with specified name, in the given model instance.
    std::shared_ptr<fea::ChNodeFEAxyz> FindNodeXYZ(const std::string& mesh_name, int node_index, int model_instance) const;

    /// Find the XYZrot node with given index in the FEA mesh with specified name, in the current model instance.
    /// The node index is 0-based. Throws an error if there is no such node or if it is not an XYZrot node.
    std::shared_ptr<fea::ChNodeFEAxyzrot> FindNodeXYZrot(const std::string& mesh_name, int node_index) const;

    /// Find the XYZrot node with given index in the FEA mesh with specified name, in the given model instance.
    std::shared_ptr<fea::ChNodeFEAxyzrot> FindNodeXYZrot(const std::string& mesh_name, int node_index, int model_instance) const;

#endif

    // --------------

    /// Attach the external controller for the load controller with given name.
    /// This function can be called only after the MBS model was loaded and the model specification must include
    /// parameters for a load controller with specified name.
    void AttachLoadController(std::shared_ptr<ChLoadController> controller, const std::string& name, int model_instance);

    /// Attach the external controller for the motor controller with given name.
    /// This function can be called only after the MBS model was loaded, the model specification must include
    /// parameters for a motor with specified name, and that motor was set as externally actuated.
    void AttachMotorController(std::shared_ptr<ChMotorController> controller, const std::string& name, int model_instance);

    /// Advance dynamics of the multibody system.
    /// - load controllers (if any are attached) are synchronized and their dynamics advanced in time;
    /// - the dynamics of the underlying Chrono system is advanced in time;
    /// - soft real-time is enforced if requested in the simulation YAML file.
    void DoStepDynamics();

    /// Apply loads generated by the load controllers in the given list.
    /// Notes:
    /// - controller loads are automatically set in ChParserMbsYAML::DoStepDynamics if controllers have been added with
    ///   ChParserMbsYAML::AttachLoadController.
    /// - this function provides an alternative mechanism for applying controller loads (for arbitrary controllers, not
    ///   necessarily derived from ChLoadController).
    void ApplyLoadControllerLoads(const LoadControllerLoads& controller_loads);

    /// Apply actuations generated by the motor controllers in the given list.
    /// Notes:
    /// - controller actuations are automatically set in ChParserMbsYAML::DoStepDynamics if controllers have been added
    ///   with ChParserMbsYAML::AttachMotorController.
    /// - this function provides an alternative mechanism for applying controller actuations (for arbitrary controllers,
    ///   not necessarily derived from ChMotorController).
    void ApplyMotorControllerActuations(const MotorControllerActuations& controller_loads);

    /// Write simulation output results at the current time.
    virtual void WriteOutput(int frame, double time) override;

    /// Get the model components included in output (from all model instances populated so far).
    const ChAssembly::Components& GetOutputComponents() const { return m_output_components; }

  private:
    /// Solver parameters.
    struct SolverParams {
        SolverParams();
        void PrintInfo() const;

        ChSolver::Type type;
        bool lock_sparsity_pattern;
        bool use_sparsity_pattern_learner;
        double tolerance;
        bool enable_diagonal_preconditioner;
        int max_iterations;
        double overrelaxation_factor;
        double sharpness_factor;
        bool warm_start;
    };

    /// Integrator parameters.
    struct IntegratorParams {
        IntegratorParams();
        void PrintInfo() const;

        ChTimestepper::Type type;
        double time_step;
        double rtol;
        double atol_states;
        double atol_multipliers;
        int max_iterations;
        bool use_stepsize_control;
        bool use_modified_newton;
    };

    /// Simulation and run-time visualization parameters.
    struct SimParams {
        SimParams();
        void PrintInfo() const;

        ChVector3d gravity;

        ChContactMethod contact_method;

        int num_threads_chrono;
        int num_threads_collision;
        int num_threads_eigen;
        int num_threads_pardiso;

        double end_time;
        bool enforce_realtime;

        SolverParams solver;
        IntegratorParams integrator;
    };

    /// Internal specification of a body.
    struct BodyParams {
        BodyParams();
        void PrintInfo(const std::string& name) const;

        std::vector<std::shared_ptr<ChBodyAuxRef>> body;  ///< underlying Chrono bodies (one per instance)
        ChVector3d pos;                                   ///< body position (relative to instance frame)
        ChQuaterniond rot;                                ///< body orientation (relative to instance frame)
        ChVector3d lin_vel;                               ///< initial linear velocity of the body reference frame (in the model frame)
        ChVector3d ang_vel;                               ///< initial angular velocity (in the body reference frame)
        bool is_fixed;                                    ///< indicate if body fixed relative to global frame
        double mass;                                      ///< body mass
        ChFramed com;                                     ///< centroidal frame (relative to body frame)
        ChVector3d inertia_moments;                       ///< moments of inertia (relative to centroidal frame)
        ChVector3d inertia_products;                      ///< products of inertia (relative to centroidal frame)
        std::shared_ptr<utils::ChBodyGeometry> geometry;  ///< visualization and collision geometry
    };

    /// Internal specification of the limit at one end of the range of a joint coordinate.
    struct JointStopParams {
        JointStopParams();
        void PrintInfo(const std::string& label) const;

        bool is_active;    ///< indicate if the coordinate is limited at this end
        double value;      ///< limit value (angle or displacement)
        double cushion;    ///< width of the compliant zone before the limit (0: no compliance)
        double stiffness;  ///< stiffness in the compliant zone
        double damping;    ///< damping in the compliant zone
    };

    /// Internal specification of the motion limits of one coordinate of a joint.
    /// The coordinate describes the motion of body1 relative to body2, measured from the configuration at which the joint
    /// is created.
    struct JointLimitParams {
        /// Joint coordinates that can be limited: translations along the axes of the joint frame, rotation about the Z axis
        /// of the joint frame, and angle between the X axes of the joint frames on the two bodies (cone angle).
        enum class Coordinate { X, Y, Z, RZ, CONE };

        void PrintInfo() const;

        /// Set these limits in the given joint.
        void Apply(ChLinkLock& link) const;

        Coordinate coordinate;  ///< limited coordinate
        std::string name;       ///< description of the limited coordinate
        JointStopParams lower;  ///< limit at the lower end of the range
        JointStopParams upper;  ///< limit at the upper end of the range
    };

    /// Internal specification of a joint.
    struct JointParams {
        JointParams();
        void PrintInfo(const std::string& name) const;

        std::vector<std::shared_ptr<ChJoint>> joint;  ///< underlying Chrono joints (one per instance)
        ChJoint::Type type;                           ///< joint type
        std::string body1;                            ///< identifier of 1st body
        std::string body2;                            ///< identifier of 2nd body
        ChFramed frame;                               ///< joint frame (relative to instance frame)
        std::shared_ptr<ChJoint::BushingData> bdata;  ///< bushing data
        std::vector<JointLimitParams> limits;         ///< motion limits (kinematic joints only)
        bool is_kinematic;                            ///< indicate if kinematic joint or bushing
    };

    /// Internal specification of a distance constraint.
    struct DistanceConstraintParams {
        DistanceConstraintParams();
        void PrintInfo(const std::string& name) const;

        std::vector<std::shared_ptr<ChLinkDistance>> dist;  ///< underlying Chrono constraints (one per instance)
        std::string body1;                                  ///< identifier of 1st body
        std::string body2;                                  ///< identifier of 2nd body
        ChVector3d point1;                                  ///< point on body1 (relative to instance frame)
        ChVector3d point2;                                  ///< point on body2 (relative to instance frame)
    };

    /// Internal specification of a TsdaParams.
    struct TsdaParams {
        TsdaParams();
        void PrintInfo(const std::string& name) const;

        std::vector<std::shared_ptr<ChLinkTSDA>> tsda;    ///< underlying Chrono TSDAs (one per instance)
        std::string body1;                                ///< identifier of 1st body
        std::string body2;                                ///< identifier of 2nd body
        ChVector3d point1;                                ///< point on body1 (relative to instance frame)
        ChVector3d point2;                                ///< point on body2 (relative to instance frame)
        double free_length;                               ///< TSDA free (rest) length
        std::shared_ptr<ChLinkTSDA::ForceFunctor> force;  ///< force functor
        std::shared_ptr<utils::ChTSDAGeometry> geometry;  ///< (optional) visualization geometry
    };

    /// Internal specification of an RSDA.
    struct RsdaParams {
        RsdaParams();
        void PrintInfo(const std::string& name) const;

        std::vector<std::shared_ptr<ChLinkRSDA>> rsda;      ///< underlying Chrono RSDAs (one per instance)
        std::string body1;                                  ///< identifier of 1st body
        std::string body2;                                  ///< identifier of 2nd body
        ChVector3d pos;                                     ///< RSDA position (relative to instance frame)
        ChVector3d axis;                                    ///< RSDA action axis (relative to instance frame)
        double free_angle;                                  ///< RSDA free (rest) angle
        std::shared_ptr<ChLinkRSDA::TorqueFunctor> torque;  ///< torque functor
    };

    /// Body load type.
    enum class BodyLoadType { FORCE, TORQUE };

    /// Internal specification of a body load (applied force or torque).
    struct BodyLoadParams {
        BodyLoadParams();
        void PrintInfo(const std::string& name) const;

        std::vector<std::shared_ptr<ChLoadCustom>> load;  ///< underlying Chrono body load (one per instance)
        BodyLoadType type;                                ///< load type: FORCE or TORQUE
        std::string body;                                 ///< name of body to which the load is applied
        bool local_load;                                  ///< is load provided in local frame?
        bool local_point;                                 ///< is point provided in local frame?
        ChVector3d value;                                 ///< load value (force or torque)
        ChVector3d point;                                 ///< force application point
        std::shared_ptr<ChFunction> modulation;           ///< load modulation as function of time
    };

    /// Motor type.
    enum class MotorType { LINEAR, ROTATION };

    /// Motor actuation type.
    enum class MotorActuation {
        POSITION,  ///< position-level (displacement or angle)
        SPEED,     ///< velocity-level (linear or angular speed)
        FORCE,     ///< force-level (force or torque)
        NONE
    };

    /// Internal specification of a motor (linear or rotational).
    struct MotorParams {
        MotorParams();
        void PrintInfo(const std::string& name) const;

        std::vector<std::shared_ptr<ChLinkMotor>> motor;  ///< underlying Chrono linear motors (one per instance)
        MotorType type;                                   ///< motor type: LINEAR or ROTATION
        ChLinkMotorLinear::GuideConstraint guide;         ///< motor guide type (for a LINEAR motor)
        ChLinkMotorRotation::SpindleConstraint spindle;   ///< motor spindle type (for a ROTATION motor)
        std::string body1;                                ///< identifier of 1st body
        std::string body2;                                ///< identifier of 2nd body
        ChVector3d pos;                                   ///< motor position (relative to instance frame)
        ChVector3d axis;                                  ///< motor action axis (relative to instance frame)
        MotorActuation actuation_type;                    ///< actuation type (motor type)
        std::shared_ptr<ChFunction> actuation_function;   ///< actuation function
        bool has_controller;                              ///< true if using a controller
    };

#ifdef CHRONO_FEA

    /// FEA element material type.
    enum class FEAMaterialType { BEAM_ANCF, HEXA_ANCF, SHELL_ANCF, SHELL_KIRCHHOFF, SHELL_REISSNER };

    //// TODO - additional beam section types

    /// FEA beam section type.
    enum class FEABeamSectionType { EULER_SIMPLE, ANCF_CABLE, COSSERAT, TIMOSHENKO };

    /// FEA beam type.
    enum class FEABeamType { EULER, ANCF_CABLE, ANCF_3243, ANCF_3333, IGA, TIMOSHENKO };

    /// FEA constraint types.
    enum class FEAConstraintType { NODE_FRAME, NODESLOPE_FRAME, NODE_NODE, NODE_FACE };

    /// Internal specification of an FEA beam.
    struct FEABeamParams {
        FEABeamParams();
        void PrintInfo(const std::string& name) const;

        FEABeamType type;                          ///< FEA beam element type
        ChVector3d start;                          ///< beam start point
        ChVector3d end;                            ///< beam end point
        ChVector3d up;                             ///< beam up direction (Y axis of the cross-section)
        int num_elements;                          ///< number of elements along beam
        int spline_order;                          ///< spline order (IGA only)
        ChVector2d section_dimensions;             ///< cross-section dimensions, along its Y and Z axes (ANCF_3243 and ANCF_3333 only)
        double struct_damping;                     ///< structural damping coefficient (ANCF_3243 and ANCF_3333 only)
        std::string velocity_body;                 ///< body whose rigid motion defines the initial velocities (empty: use lin_vel and ang_vel)
        ChVector3d lin_vel;                        ///< initial linear velocity of the start point (in the model frame)
        ChVector3d ang_vel;                        ///< initial angular velocity (in the model frame)
        ChVisualShapeFEA::Settings visualization;  ///< run-time visualization settings
        bool output_all_nodes;                     ///< include all beam nodes in output
        std::vector<int> output_nodes;             ///< beam nodes included in output (1-based indices)

        std::vector<std::shared_ptr<fea::ChMesh>> mesh;  ///< underlying Chrono FEA meshes (one per instance)

        std::shared_ptr<fea::ChBeamSection> section;   ///< beam section (if used by the FEA element type)
        std::vector<std::shared_ptr<fea::ChBeamSection>> node_sections;  ///< sections at the beam nodes (for a tapered beam)
        std::shared_ptr<fea::ChMaterialFEA> material;  ///< beam material (if used by the FEA element type)
    };

    /// Internal specification of FEA constraints.
    struct FEAConstraintParams {
        FEAConstraintParams();
        void PrintInfo(const std::string& name) const;

        std::vector<std::vector<std::shared_ptr<ChLinkBase>>> links;  ///< underlying Chrono constraints (one set per instance)

        FEAConstraintType type;             ///< constraint type
        std::pair<std::string, int> node1;  ///< node specification
        std::pair<std::string, int> node2;  ///< node specification (for NODE_NODE)
        std::pair<std::string, int> face;   ///< face specification (for NODE_FACE)
        std::string body;                   ///< body (for NODE_FRAME and NODESLOPE_FRAME)
        bool lock_rotation;                 ///< also constrain the relative rotation (for NODE_FRAME and NODE_NODE)
        ChVector3d direction;               ///< direction of a NODESLOPE_FRAME constraint (in body frame)
    };

#endif

    /// Wrapper for a load controllers.
    struct LoadController {
        int model_instance;                            ///< model instance containing the loaded body
        std::shared_ptr<ChLoadController> controller;  ///< externally-provided controller
    };

    /// Wrapper for a motor controllers.
    struct MotorController {
        int model_instance;                             ///< model instance containing the actuated motor
        std::shared_ptr<ChLinkMotor> motor;             ///< actuated motor
        std::shared_ptr<ChMotorController> controller;  ///< externally-provided controller
    };

  private:
    void LoadBodies(const YAML::Node& bodies);
    void LoadJoints(const YAML::Node& joints);
    void LoadConstraints(const YAML::Node& constraints);
    void LoadTSDAs(const YAML::Node& tsdas);
    void LoadRSDAs(const YAML::Node& rsdas);
    void LoadBodyLoads(const YAML::Node& loads);
    void LoadControllers(const YAML::Node& controllers);
    void LoadMotors(const YAML::Node& motors);
#ifdef CHRONO_FEA
    void LoadFEABeams(const YAML::Node& fea);
    void LoadFEAShells(const YAML::Node& fea);
    void LoadFEAConstraints(const YAML::Node& fea);
#endif

  private:
    /// Load and return bushing data from the specified node.
    std::shared_ptr<ChJoint::BushingData> ReadBushingData(const YAML::Node& bd);

    /// Load and return the motion limits of a joint of the given type from the specified node.
    std::vector<JointLimitParams> ReadJointLimits(const YAML::Node& a, ChJoint::Type type);

    /// Load and return the motion limits of one joint coordinate from the specified node.
    JointLimitParams ReadCoordinateLimits(const YAML::Node& a, JointLimitParams::Coordinate coordinate, const std::string& name);

    /// Load and return the limit at one end of the range of a joint coordinate from the specified node.
    JointStopParams ReadJointStop(const YAML::Node& a, bool is_angle);

    /// Load and return a joint type from the specified node.
    ChJoint::Type ReadJointType(const YAML::Node& a);

    /// Load and return joint coordinate system from the specified node.
    ChFramed ReadJointFrame(const YAML::Node& a);

    /// Load and return a TSDA geometry structure from the specified node.
    std::shared_ptr<utils::ChTSDAGeometry> ReadTSDAGeometry(const YAML::Node& d);

    /// Load and return a TSDA functor object from the specified node.
    /// The TSDA free length is also set if the particular functor type defines it.
    std::shared_ptr<ChLinkTSDA::ForceFunctor> ReadTSDAFunctor(const YAML::Node& td, double& free_length);

    /// Load and return an RSDA functor object.
    /// The TSDA free angle is also set if the particular functor type defines it.
    std::shared_ptr<ChLinkRSDA::TorqueFunctor> ReadRSDAFunctor(const YAML::Node& td, double& free_angle);

    /// Load and return the body load type from the specified node.
    BodyLoadType ReadBodyLoadType(const YAML::Node& a);

    /// Load and return the motor type from the specified node.
    MotorType ReadMotorType(const YAML::Node& a);

    /// Load and return a motor actuation type from the specified node.
    MotorActuation ReadMotorActuationType(const YAML::Node& a);

    /// Load and return a linear motor guide constraint type from the specified node.
    ChLinkMotorLinear::GuideConstraint ReadMotorGuideType(const YAML::Node& a);

    /// Load and return a rotation motor spindle constraint type from the specified node.
    ChLinkMotorRotation::SpindleConstraint ReadMotorSpindleType(const YAML::Node& a);

#ifdef CHRONO_FEA

    /// Load and return the FEA element material type from the specified node.
    FEAMaterialType ReadFEAMaterialType(const YAML::Node& a);

    /// Load and return the FEA beam section type from the specified node.
    FEABeamSectionType ReadFEABeamSectionType(const YAML::Node& a);

    /// Load and return the FEA beam type from the specified node.
    FEABeamType ReadFEABeamType(const YAML::Node& a);

    /// Load and return the FEA constraint type from the specified node.
    FEAConstraintType ReadFEAConstraintType(const YAML::Node& a);

    /// Find the node with given (0-based) index in the FEA mesh with specified name, in the given model instance.
    std::shared_ptr<fea::ChNodeFEAbase> FindNode(const std::string& mesh_name, int node_index, int model_instance) const;

    /// Set the velocities of the nodes of an FEA mesh to those of a rigid motion.
    /// The motion is given by the velocity of a reference point and the angular velocity, all expressed in the absolute frame.
    static void SetRigidMotion(fea::ChMesh& mesh, const ChVector3d& point, const ChVector3d& lin_vel, const ChVector3d& ang_vel);

    /// Create the constraints between an FEA node and a frame (a body or another FEA node).
    /// The node keeps its current position relative to the frame and, if requested, also its orientation.
    static std::vector<std::shared_ptr<ChLinkBase>> ConnectNode(std::shared_ptr<fea::ChNodeFEAbase> node, std::shared_ptr<ChBodyFrame> frame, bool lock_rotation);

    /// Create the constraints for a NODE_NODE constraint in the current model instance.
    std::vector<std::shared_ptr<ChLinkBase>> ConnectNodes(const std::string& name, const FEAConstraintParams& params) const;

    /// Create the visualization assets for the FEA meshes in the last model instance.
    void CreateFEAVisualizationAssets();

#endif

    /// Set Chrono solver parameters.
    void SetSolver(ChSystem& sys, const SolverParams& params, int num_threads_pardiso);

    /// Set Chrono integrator parameters.
    void SetIntegrator(ChSystem& sys, const IntegratorParams& params);

    /// Return motor actuation type as a string.
    static std::string GetMotorActuationTypeString(MotorActuation type);

  private:
    SimParams m_sim;  ///< solver and integrator parameters

    std::unordered_map<std::string, BodyParams> m_body_params;                     ///< bodies
    std::unordered_map<std::string, JointParams> m_joint_params;                   ///< joints
    std::unordered_map<std::string, DistanceConstraintParams> m_distcnstr_params;  ///< distance constraints
    std::unordered_map<std::string, TsdaParams> m_tsda_params;                     ///< TSDA force elements
    std::unordered_map<std::string, RsdaParams> m_rsda_params;                     ///< RSDA force elements
    std::unordered_map<std::string, BodyLoadParams> m_bodyload_params;             ///< body loads
    std::unordered_map<std::string, BodyLoadParams> m_load_controller_params;      ///< external body load controllers
    std::unordered_map<std::string, MotorParams> m_motor_params;                   ///< motors
#ifdef CHRONO_FEA
    std::unordered_map<std::string, FEABeamParams> m_beam_params;                  ///< FEA beams
    std::unordered_map<std::string, FEAConstraintParams> m_fea_constraint_params;  ///< FEA constraints

    std::vector<std::shared_ptr<fea::ChMaterialFEA>> m_fea_materials;  ///< list of FEA materials
    std::vector<std::shared_ptr<fea::ChBeamSection>> m_beam_sections;  ///< list of FEA beam sections
#endif

    std::unordered_map<std::string, LoadController> m_load_controllers;
    std::unordered_map<std::string, MotorController> m_motor_controllers;

    std::shared_ptr<ChSystem> m_sys;
    ChRealtimeStepTimer m_rt_timer;

    VisualizationType m_vis_type;  ///< body visualization type

    ChAssembly::Components m_output_components;  ///< output data

    bool m_loaded;         ///< YAML simulation file loaded
    bool m_solver_loaded;  ///< YAML solver file loaded
    bool m_model_loaded;   ///< YAML model file loaded
    int m_crt_instance;    ///< index of last instance created

    friend class ChParserVehicleYAML;
    friend class ChParserFsiYAML;
    friend class ChParserWheelRigYAML;
};

/// @} parsers_module

}  // end namespace parsers
}  // namespace chrono

#endif
