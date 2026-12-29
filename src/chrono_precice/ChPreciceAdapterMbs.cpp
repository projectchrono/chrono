// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2026 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Authors: Radu Serban
// =============================================================================

#include <algorithm>
#include <unordered_map>

#include "chrono_precice/ChPreciceAdapterMbs.h"

#ifdef CHRONO_HAS_HDF5
    #include "chrono/input_output/ChUtilsHDF5.h"
#endif

using std::cout;
using std::cerr;
using std::endl;

namespace chrono {
namespace ch_precice {

ChPreciceAdapterMbs::ChPreciceAdapterMbs(const std::string& precice_config_filename, std::shared_ptr<ChSystem> sys, double time_step, bool verbose)
    : ChPreciceAdapter(precice_config_filename, "model_MBS", verbose),
      m_sys(sys),
      m_time_step(time_step),
      m_enforce_realtime(false),
      m_has_added_mass(false),
      m_added_mass_from_file(false),
      m_added_mass_frame(ChLoadHydrodynamics::AddedMassFrame::INERTIAL) {}

#if defined(CHRONO_PARSERS) && defined(CHRONO_HAS_YAML)

ChPreciceAdapterMbs::ChPreciceAdapterMbs(const std::string& precice_config_filename, const std::string& input_filename, bool verbose)
    : ChPreciceAdapter(precice_config_filename, "", verbose),
      m_has_added_mass(false),
      m_added_mass_from_file(false),
      m_added_mass_frame(ChLoadHydrodynamics::AddedMassFrame::INERTIAL) {
    // Create the MBS from the YAML specification file
    parsers::ChParserMbsYAML parser(input_filename, m_verbose);
    m_model_name = parser.GetName();
    m_sys = parser.CreateSystem();
    m_time_step = parser.GetTimestep();
    parser.Populate(*m_sys);

    // Extract information from parsed YAML files
    m_enforce_realtime = parser.EnforceRealtime();
    m_output_settings = parser.GetOutputSettings();
    #ifdef CHRONO_VSG
    m_vis_settings = parser.GetVisualizationSettings();
    #endif
    if (parser.GetFrameAcceleration())
        SetFrameAcceleration(parser.GetFrameAccelerationDirection(), parser.GetFrameAcceleration());

    // Read common preCICE participant configuration (participant name, file handler, and coupling interfaces)
    ReadParticipantConfigurationYAML(input_filename);

    // Read MBS-specific preCICE configuration (coupling physics items)
    YAML::Node yaml = YAML::LoadFile(input_filename);
    ChAssertAlways(yaml["precice_adapter_config"]);
    auto config = yaml["precice_adapter_config"];

    // - read information on coupling bodies and check that they are defined in the MBS
    if (config["bodies"])
        LoadBodiesYAML(config["bodies"], parser);

    #ifdef CHRONO_FEA
    // - read information on FEA meshes and check that they are defined in the MBS
    if (config["meshes"])
        LoadMeshesYAML(config["meshes"], parser);

    // - include in output the FEA mesh nodes selected in the MBS model (beam 'output_nodes')
    m_output_data.mesh_nodes = parser.GetOutputComponents().mesh_nodes;
    #endif

    // - if expected, look for specification of (baseline) added mass blocks.
    //   With dynamic added mass, a baseline is optional: if none is provided, a zero baseline is used and the
    //   added mass consists only of the increments received over the coupling interface.
    if (m_use_added_mass) {
        if (config["added_mass"]) {
            LoadAddedMassYAML(config["added_mass"], parser);
            m_has_added_mass = true;
        } else if (!m_use_dynamic_added_mass) {
            cerr << "Added mass enabled, but no YAML specification provided." << endl;
            throw std::runtime_error("Added mass enabled, but no YAML specification provided");
        }
    }

    if (m_verbose) {
        cout << "\n-------------------------------------------------\n" << endl;
    }
}

void ChPreciceAdapterMbs::LoadBodiesYAML(const YAML::Node& bodies, const parsers::ChParserMbsYAML& parser) {
    ChAssertAlways(bodies.IsSequence());
    for (int i = 0; i < bodies.size(); i++) {
        ChAssertAlways(bodies[i]["name"]);
        auto body_name = bodies[i]["name"].as<std::string>();
        auto body = parser.FindBodyByName(body_name);
        if (!body) {
            cerr << "No body named '" << body_name << "' was found in the MBS" << endl;
            throw std::runtime_error("Interface body not present in MBS");
        }
        if (bodies[i]["points"]) {
            auto points_file = bodies[i]["points"].as<std::string>();
            auto points_ext = std::filesystem::path(points_file).extension().string();
            if (points_ext == ".obj" || points_ext == ".OBJ") {
                auto mesh = ChTriangleMeshConnected::CreateFromWavefrontFile(m_file_handler.GetFilename(points_file), false, false);
                AddCouplingBody(body, mesh->GetCoordsVertices());
            } else if (points_ext == ".stl" || points_ext == ".STL") {
                auto mesh = ChTriangleMeshConnected::CreateFromSTLFile(m_file_handler.GetFilename(points_file), false);
                AddCouplingBody(body, mesh->GetCoordsVertices());
            } else {
                auto points = ReadPoints(m_file_handler.GetFilename(points_file));
                AddCouplingBody(body, points);
            }
        } else {
            AddCouplingBody(body, std::vector<ChVector3d>());
        }
    }
}

void ChPreciceAdapterMbs::LoadMeshesYAML(const YAML::Node& meshes, const parsers::ChParserMbsYAML& parser) {
    #ifdef CHRONO_FEA
    ChAssertAlways(meshes.IsSequence());
    for (int i = 0; i < meshes.size(); i++) {
        ChAssertAlways(meshes[i]["name"]);
        auto mesh_name = meshes[i]["name"].as<std::string>();
        auto fea_meshes = parser.FindMeshesByName(mesh_name);
        if (fea_meshes.empty()) {
            cerr << "No FEA mesh named '" << mesh_name << "' was found in the MBS" << endl;
            throw std::runtime_error("Interface FEA mesh not present in MBS");
        }
        for (const auto& fea_mesh : fea_meshes)
            AddCouplingFEAMesh(fea_mesh);
    }
    #endif
}

void ChPreciceAdapterMbs::LoadAddedMassYAML(const YAML::Node& added_mass, const parsers::ChParserMbsYAML& parser) {
    // Optional points about which the added mass coefficients are given (one per coupling body, in the body reference frame)
    if (added_mass["reference_points"]) {
        auto points = added_mass["reference_points"];
        ChAssertAlways(points.IsSequence());
        ChAssertAlways(points.size() == m_coupling_bodies.size());
        std::vector<ChVector3d> ref_points;
        for (size_t ib = 0; ib < points.size(); ib++) {
            ChAssertAlways(points[ib]["name"]);
            ChAssertAlways(points[ib]["name"].as<std::string>() == m_coupling_bodies[ib]->body->GetName());
            ChAssertAlways(points[ib]["location"]);
            ref_points.push_back(ReadVector(points[ib]["location"]));
        }
        SetAddedMassReferencePoints(ref_points);
    }

    if (added_mass["h5_filename"]) {
        if (added_mass["frame"]) {
            cerr << "Added mass read from an HDF5 file is always expressed in inertial axes; 'frame' cannot be specified." << endl;
            throw std::runtime_error("Invalid added mass YAML specification");
        }
        auto h5_filename = added_mass["h5_filename"].as<std::string>();
        SetAddedMassBlocks(h5_filename);
        return;
    }

    if (added_mass["blocks"]) {
        // Optional axes in which the added mass blocks are expressed
        if (added_mass["frame"]) {
            auto frame = ChToUpper(added_mass["frame"].as<std::string>());
            if (frame == "INERTIAL")
                SetAddedMassFrame(ChLoadHydrodynamics::AddedMassFrame::INERTIAL);
            else if (frame == "BODY")
                SetAddedMassFrame(ChLoadHydrodynamics::AddedMassFrame::BODY);
            else {
                cerr << "Unknown added mass frame '" << added_mass["frame"].as<std::string>() << "'. Use INERTIAL or BODY." << endl;
                throw std::runtime_error("Invalid added mass YAML specification");
            }
        }

        ChAssertAlways(added_mass["density"]);
        auto rho = added_mass["density"].as<double>();
        auto blocks = added_mass["blocks"];
        ChAssertAlways(blocks.IsSequence());
        auto num_bodies = m_coupling_bodies.size();
        ChAssertAlways(blocks.size() == num_bodies);
        if (m_verbose)
            cout << "Read added mass blocks" << endl;
        m_added_mass_blocks.clear();
        for (size_t ib = 0; ib < num_bodies; ib++) {
            ChAssertAlways(blocks[ib]["name"]);
            auto body_name = blocks[ib]["name"].as<std::string>();
            ChAssertAlways(body_name == m_coupling_bodies[ib]->body->GetName());
            ChAssertAlways(blocks[ib]["data"]);
            auto data = blocks[ib]["data"];
            ChAssertAlways(data.IsSequence());
            ChAssertAlways(data.size() == 6);
            ChMatrixDynamic<> M(6, num_bodies * 6);
            for (int i = 0; i < data.size(); i++) {
                ChAssertAlways(data[i].IsSequence());
                ChAssertAlways(data[i].size() == 6 * num_bodies);
                for (int j = 0; j < data[i].size(); j++)
                    M(i, j) = data[i][j].as<double>();
            }
            M *= rho;
            m_added_mass_blocks.push_back(M);
            if (m_verbose) {
                cout << "- body '" << body_name << "' - read " << M.rows() << "x" << M.cols() << " block" << endl;
                cout << M << endl;
            }
        }
        return;
    }

    cerr << "Added mass enabled, but no valid YAML specification provided." << endl;
    throw std::runtime_error("Added mass enabled, but no valid YAML specification provided");
}

#endif

// -----------------------------------------------------------------------------

void ChPreciceAdapterMbs::AddCouplingBody(std::shared_ptr<ChBodyAuxRef> body, const std::vector<ChVector3d>& points) {
    auto c_body = chrono_types::make_shared<CouplingBody>();
    c_body->index = (int)m_coupling_bodies.size();
    c_body->body = body;
    c_body->points = points;
    c_body->init_body_frame = body->GetFrameRefToAbs();
    c_body->accumulator_index = body->AddAccumulator();
    m_coupling_bodies.push_back(c_body);

    m_output_data.bodies.push_back(body);
}

#ifdef CHRONO_FEA
void ChPreciceAdapterMbs::AddCouplingFEAMesh(std::shared_ptr<fea::ChMesh> fea_mesh) {
    auto c_mesh = chrono_types::make_shared<CouplingFEAMesh>();
    c_mesh->index = (int)m_coupling_fea.size();
    c_mesh->mesh = fea_mesh;

    // Create a force accumulator on each mesh node and collect the nodes with position degrees of freedom
    auto accumulators = fea_mesh->AddAccumulators();
    const auto& nodes = fea_mesh->GetNodes();
    for (size_t i = 0; i < nodes.size(); i++) {
        if (accumulators[i] == fea::ChMesh::NO_ACCUMULATOR)
            continue;
        CouplingFEANode c_node;
        c_node.node_xyz = std::dynamic_pointer_cast<fea::ChNodeFEAxyz>(nodes[i]);
        c_node.node_xyzrot = std::dynamic_pointer_cast<fea::ChNodeFEAxyzrot>(nodes[i]);
        c_node.init_pos = c_node.GetPos();
        c_node.accumulator_index = accumulators[i];
        c_mesh->nodes.push_back(c_node);
    }

    if (m_verbose)
        cout << m_prefix1 << "Add coupling FEA mesh '" << fea_mesh->GetName() << "' with " << c_mesh->nodes.size() << " nodes" << endl;

    m_coupling_fea.push_back(c_mesh);
}
#endif

void ChPreciceAdapterMbs::SetAddedMassBlocks(const std::string& h5_filename) {
    if (!m_use_added_mass) {
        if (m_verbose)
            cout << m_prefix1 << "No added mass requested via the preCICE configuration file. Ignoring." << endl;
        return;
    }

#ifdef CHRONO_HAS_HDF5
    try {
        H5::H5File h5_file(m_file_handler.GetFilename(h5_filename), H5F_ACC_RDONLY);
        auto rho = ReadDouble(h5_file, "simulation_parameters/rho");
        if (m_verbose)
            cout << "Read added mass blocks" << endl;
        m_added_mass_blocks.clear();
        auto num_bodies = m_coupling_bodies.size();
        for (size_t i = 0; i < num_bodies; i++) {
            auto data_name = "body" + std::to_string(i + 1) + "/hydro_coeffs/added_mass/inf_freq";
            auto M = ReadMatrix(h5_file, data_name);
            M *= rho;
            m_added_mass_blocks.push_back(M);
            if (m_verbose) {
                cout << "- body " << i + 1 << " - read " << M.rows() << "x" << M.cols() << " block" << endl;
                cout << M << endl;
            }
        }
    } catch (const H5::Exception& e) {
        cerr << "Unable to open/read HDF5 file." << endl;
        cerr << "  HDF5 error: " << e.getDetailMsg() << endl;
        throw std::runtime_error("Unable to open/read HDF5 file");
    }
    m_has_added_mass = true;
    m_added_mass_from_file = true;
#else
    cerr << "No HDF5 support enabled. Cannot read added mass information from HDF5 file." << endl;
    throw std::runtime_error("No HDF5 support enabled. Cannot read added mass information from HDF5 file");
#endif
}

void ChPreciceAdapterMbs::SetAddedMassBlocks(const std::vector<ChMatrixDynamic<>>& blocks) {
    if (!m_use_added_mass) {
        if (m_verbose)
            cout << m_prefix1 << "No added mass requested via the preCICE configuration file. Ignoring." << endl;
        return;
    }
    m_added_mass_blocks = blocks;
    m_has_added_mass = true;
    m_added_mass_from_file = false;
}

void ChPreciceAdapterMbs::SetAddedMassFrame(ChLoadHydrodynamics::AddedMassFrame frame) {
    m_added_mass_frame = frame;
}

void ChPreciceAdapterMbs::SetAddedMassReferencePoints(const std::vector<ChVector3d>& points) {
    m_added_mass_ref_points = points;
}

// -----------------------------------------------------------------------------

size_t ChPreciceAdapterMbs::GetNumFsiBodies() const {
    return m_coupling_bodies.size();
}

void ChPreciceAdapterMbs::CheckRotationalData(CouplingMeshType mesh_type, CouplingDataType data_type, const std::string& direction) const {
    if (mesh_type != CouplingMeshType::FEA_MESH_NODES && mesh_type != CouplingMeshType::FEA_MESH_POINTS)
        return;
#ifdef CHRONO_FEA
    if (mesh_type == CouplingMeshType::FEA_MESH_NODES && FeaNodesHaveRotations())
        return;
#endif
    if (m_verbose)
        cout << "FAIL" << endl;
    cerr << "\nERROR: Invalid Chrono MBS " << direction << " data type (" << GetCouplingDataTypeAsString(data_type) << ") on FEA mesh. ";
    cerr << "This data can be exchanged only if all nodes of the coupling FEA meshes have rotational degrees of freedom (e.g., Euler, Timoshenko, and IGA beams)." << endl;
    throw std::runtime_error("Invalid Chrono MBS " + direction + " data type");
}

void ChPreciceAdapterMbs::InitializeParticipant() {
    // For each interface mesh:
    // - check that coupling meshes have dimension 2 or 3 (as reported by preCICE)
    // - check that coupling data have dimension consistent with the mesh dimension (as reported by preCICE)
    // - set mesh vertices (depending on mesh type and dimension)
    // - register mesh with preCICE
    if (m_verbose)
        cout << m_prefix1 << "Check and register coupling meshes" << endl;

    for (const auto& mesh_name : GetCouplingMeshNames()) {
        auto mesh_dim = GetCouplingMeshDimensions(mesh_name);
        ChAssertAlways(mesh_dim == 3 || mesh_dim == 2);
        auto& mesh_info = m_coupling_meshes[mesh_name];

        if (m_verbose)
            cout << m_prefix2 << "mesh: '" << mesh_name << "'" << endl;

        // Check consistency of mesh dimension and read data dimension
        for (const auto& data_name : GetReadDataNamesOnMesh(mesh_name)) {
            if (!GetCouplingDataUsed(mesh_name, data_name)) {
                if (m_verbose)
                    cout << m_prefix2 << "  skip unreferenced data block `" << data_name << "`" << endl;
                continue;
            }
            if (m_verbose)
                cout << m_prefix2 << "  read data: '" << data_name << "' ... ";
            auto data_type = GetCouplingDataType(mesh_name, data_name);
            auto data_dim = GetCouplingDataDimensions(mesh_name, data_name);
            switch (data_type) {
                case CouplingDataType::FORCES:
                    // Forces must have the same dimension as the coupling mesh
                    ChAssertAlways(data_dim == mesh_dim);
                    break;
                case CouplingDataType::TORQUES:
                    // Torques can only be applied to rigid bodies and to FEA nodes with rotational degrees of freedom
                    CheckRotationalData(mesh_info.type, data_type, "read");
                    // Torques must be 3D for a 3D mesh and 1D for a 2D mesh
                    ChAssertAlways((mesh_dim == 3 && data_dim == 3) || (mesh_dim == 2 && data_dim == 1));
                    break;
                case CouplingDataType::POSITIONS:
                case CouplingDataType::ROTATIONS:
                case CouplingDataType::DISPLACEMENTS:
                case CouplingDataType::LINEAR_VELOCITIES:
                case CouplingDataType::ANGULAR_VELOCITIES:
                case CouplingDataType::LINEAR_ACCELERATIONS:
                case CouplingDataType::ANGULAR_ACCELERATIONS:
                    if (m_verbose)
                        cout << "FAIL" << endl;
                    cerr << "\nERROR: Invalid Chrono MBS read data type (" << GetCouplingDataTypeAsString(data_type) << ")" << endl;
                    throw std::runtime_error("Invalid Chrono MBS read data type");
            }
            if (m_verbose)
                cout << "OK" << endl;
        }

        // Check consistency of mesh dimension and write data dimension
        for (const auto& data_name : GetWriteDataNamesOnMesh(mesh_name)) {
            if (!GetCouplingDataUsed(mesh_name, data_name)) {
                if (m_verbose)
                    cout << m_prefix2 << "  skip unreferenced data block `" << data_name << "`" << endl;
                continue;
            }
            if (m_verbose)
                cout << m_prefix2 << "  write data: '" << data_name << "' ... ";
            auto data_type = GetCouplingDataType(mesh_name, data_name);
            auto data_dim = GetCouplingDataDimensions(mesh_name, data_name);
            switch (data_type) {
                case CouplingDataType::POSITIONS:
                case CouplingDataType::DISPLACEMENTS:
                case CouplingDataType::LINEAR_VELOCITIES:
                case CouplingDataType::LINEAR_ACCELERATIONS:
                    // Positions, displacement, velocities, and accelerations must have the same dimension as the coupling mesh
                    ChAssertAlways(data_dim == mesh_dim);
                    break;
                case CouplingDataType::ROTATIONS:
                case CouplingDataType::ANGULAR_VELOCITIES:
                case CouplingDataType::ANGULAR_ACCELERATIONS:
                    // Rotational data is available only for body reference frames and FEA nodes with rotational degrees of freedom
                    if (mesh_info.type == CouplingMeshType::GENERIC || mesh_info.type == CouplingMeshType::RIGID_BODY_POINTS) {
                        if (m_verbose)
                            cout << "FAIL" << endl;
                        cerr << "\nERROR: Invalid Chrono MBS write data type (" << GetCouplingDataTypeAsString(data_type) << ")" << endl;
                        throw std::runtime_error("Invalid Chrono MBS write data type");
                    }
                    CheckRotationalData(mesh_info.type, data_type, "write");
                    // Rotational data must be 3D for a 3D mesh and 1D for a 2D mesh
                    ChAssertAlways((mesh_dim == 3 && data_dim == 3) || (mesh_dim == 2 && data_dim == 1));
                    break;
                case CouplingDataType::FORCES:
                case CouplingDataType::TORQUES:
                    if (m_verbose)
                        cout << "FAIL" << endl;
                    cerr << "\nERROR: Invalid Chrono MBS write data type (" << GetCouplingDataTypeAsString(data_type) << ")" << endl;
                    throw std::runtime_error("Invalid Chrono MBS write data type");
            }
            if (m_verbose)
                cout << "OK" << endl;
        }

        // Set mesh vertices, based on mesh type
        std::vector<ChVector3d> vertices;
        switch (mesh_info.type) {
            case CouplingMeshType::RIGID_BODY_REFS: {
                for (const auto& c_body : m_coupling_bodies)
                    vertices.push_back(c_body->body->GetFrameRefToAbs().GetPos());
                break;
            }
            case CouplingMeshType::RIGID_BODY_POINTS: {
                for (const auto& c_body : m_coupling_bodies) {
                    ChAssertAlways(!c_body->points.empty());
                    for (const auto& pos_loc : c_body->points) {
                        ChVector3d pos_abs = c_body->init_body_frame.TransformPointLocalToParent(pos_loc);
                        vertices.push_back(pos_abs);
                    }
                }
                break;
            }
            case CouplingMeshType::FEA_MESH_NODES: {
#ifdef CHRONO_FEA
                ChAssertAlways(!m_coupling_fea.empty());
                for (const auto& c_mesh : m_coupling_fea) {
                    for (const auto& c_node : c_mesh->nodes)
                        vertices.push_back(c_node.init_pos);
                }
                break;
#else
                throw std::runtime_error("CouplingMeshType::FEA_MESH_NODES requires the Chrono::FEA module");
#endif
            }
            case CouplingMeshType::FEA_MESH_POINTS: {
                //// TODO
                ////break;
                throw std::runtime_error("CouplingMeshType::FEA_MESH_POINTS not yet implemented");
            }
        }

        // Register coupling mesh with preCICE, taking into account mesh dimension
        RegisterMesh(mesh_name, vertices);

#ifdef CHRONO_FEA
        // Register the connectivity of FEA node coupling meshes (used by mappings such as nearest-projection)
        if (mesh_info.type == CouplingMeshType::FEA_MESH_NODES)
            RegisterFeaMeshEdges(mesh_name);
#endif
    }

    // Handle added mass info (applied via a Chrono ChLoadHydrodynamics)
    auto num_bodies = m_coupling_bodies.size();

    // 1. if using dynamic added mass but no baseline blocks were provided, use a zero baseline;
    //    the added mass then consists only of the increments communicated via preCICE.
    if (m_use_dynamic_added_mass && !m_has_added_mass) {
        m_added_mass_blocks.resize(num_bodies);
        for (auto& block : m_added_mass_blocks)
            block.setZero(6, 6 * num_bodies);
        m_has_added_mass = true;
    }

    // 2. if we have added mass blocks, create the ChHydrodynamicsLoad object.
    //    ChLoadHydrodynamics expects coefficients about the origins of the body reference frames. Coefficients given
    //    about other points are shifted, at the initial body orientations; the same shifts are applied to the added
    //    mass increments. Coefficients from a hydrodynamics file are always expressed in inertial axes.
    if (m_has_added_mass) {
        ChAssertAlways(m_added_mass_blocks.size() == num_bodies);
        if (!m_added_mass_ref_points.empty() && m_added_mass_ref_points.size() != num_bodies) {
            cerr << "\nERROR: " << m_added_mass_ref_points.size() << " added mass reference points specified for " << num_bodies << " coupling bodies." << endl;
            throw std::runtime_error("Incorrect number of added mass reference points");
        }
        if (m_added_mass_from_file && m_added_mass_frame != ChLoadHydrodynamics::AddedMassFrame::INERTIAL) {
            cerr << "\nERROR: Added mass read from a hydrodynamics file is expressed in inertial axes." << endl;
            throw std::runtime_error("Invalid added mass frame");
        }
        m_added_mass_shifts.assign(num_bodies, ChMatrix66d::Identity());
        if (!m_added_mass_ref_points.empty()) {
            for (size_t i = 0; i < num_bodies; i++)
                m_added_mass_shifts[i] = ChLoadHydrodynamics::ComputeShiftTransformation(*m_coupling_bodies[i]->body, m_added_mass_ref_points[i], m_added_mass_frame);
        }
        auto blocks = m_added_mass_blocks;
        ChLoadHydrodynamics::ShiftBlocks(blocks, m_added_mass_shifts);

        ChBodyAddedMassBlocks body_blocks;
        for (size_t i = 0; i < num_bodies; i++)
            body_blocks.push_back({m_coupling_bodies[i]->body, blocks[i]});
        m_hydro_load = chrono_types::make_shared<ChLoadHydrodynamics>(body_blocks);
        m_hydro_load->SetAddedMassFrame(m_added_mass_frame);
        m_hydro_load->SetVerbose(m_verbose);
        m_sys->Add(m_hydro_load);
    }

    // Allocate space for checkpoint
    if (m_verbose)
        cout << m_prefix1 << "Set up checkpointing" << endl;

    m_sys->Setup();
    auto np = m_sys->GetNumCoordsPosLevel();
    auto nv = m_sys->GetNumCoordsVelLevel();
    m_checkpoint.time = m_sys->GetChTime();
    m_checkpoint.x.setZero(np, m_sys.get());
    m_checkpoint.v.setZero(nv, m_sys.get());

#ifdef CHRONO_VSG
    // Enable runtime visualization
    if (m_visualize && m_vis_settings.render) {
        if (m_verbose)
            cout << m_prefix1 << "Set up run-time visualization" << endl;

        m_vsg = chrono_types::make_shared<vsg3d::ChVisualSystemVSG>();
        m_vsg->AttachSystem(m_sys.get());
        m_vsg->SetWindowTitle("Chrono preCICE MBS participant - " + m_participant_name);
        m_vsg->AddCamera(m_vis_settings.camera_location, m_vis_settings.camera_target);
        m_vsg->SetWindowSize(1280, 800);
        m_vsg->SetWindowPosition(100, 100);
        m_vsg->SetCameraVertical(m_vis_settings.camera_vertical);
        m_vsg->SetCameraAngleDeg(40.0);
        m_vsg->SetLightIntensity(1.0f);
        m_vsg->SetLightDirection(-CH_PI_4, CH_PI_4);
        m_vsg->EnableShadows(m_vis_settings.enable_shadows);
        m_vsg->ToggleAbsFrameVisibility();
        m_vsg->Initialize();
    }
#endif
}

// -----------------------------------------------------------------------------

void ChPreciceAdapterMbs::OnWriteCheckpoint(double time) {
    double sys_time;
    m_sys->StateGather(m_checkpoint.x, m_checkpoint.v, sys_time);
    assert(time == sys_time);
    m_checkpoint.time = time;
}

void ChPreciceAdapterMbs::OnReadCheckpoint(double time) {
    ChAssertAlways(m_checkpoint.time == time);
    m_sys->StateScatter(m_checkpoint.x, m_checkpoint.v, m_checkpoint.time, UpdateFlags::UPDATE_ALL);
}

// -----------------------------------------------------------------------------

void ChPreciceAdapterMbs::OnReadData() {
    for (auto& c_body : m_coupling_bodies) {
        c_body->body->EmptyAccumulator(c_body->accumulator_index);
    }
#ifdef CHRONO_FEA
    for (auto& c_mesh : m_coupling_fea) {
        for (auto& c_node : c_mesh->nodes) {
            if (c_node.node_xyz)
                c_node.node_xyz->EmptyAccumulator(c_node.accumulator_index);
            else
                c_node.node_xyzrot->EmptyAccumulator(c_node.accumulator_index);
        }
    }
#endif

    for (const auto& [mesh_name, mesh_info] : m_coupling_meshes) {
        switch (mesh_info.type) {
            case CouplingMeshType::RIGID_BODY_REFS:
                ReadBodyRefData(mesh_name, mesh_info);
                break;
            case CouplingMeshType::RIGID_BODY_POINTS:
                ReadBodyMeshData(mesh_name, mesh_info);
                break;
            case CouplingMeshType::FEA_MESH_NODES:
#ifdef CHRONO_FEA
                ReadFeaNodeData(mesh_name, mesh_info);
#endif
                break;
            case CouplingMeshType::FEA_MESH_POINTS:
                //// TODO
                break;
        }
    }
}

void ChPreciceAdapterMbs::OnWriteData() {
    for (auto& [mesh_name, mesh_info] : m_coupling_meshes) {
        switch (mesh_info.type) {
            case CouplingMeshType::RIGID_BODY_REFS:
                WriteBodyRefData(mesh_name, mesh_info);
                break;
            case CouplingMeshType::RIGID_BODY_POINTS:
                WriteBodyMeshData(mesh_name, mesh_info);
                break;
            case CouplingMeshType::FEA_MESH_NODES:
#ifdef CHRONO_FEA
                WriteFeaNodeData(mesh_name, mesh_info);
#endif
                break;
            case CouplingMeshType::FEA_MESH_POINTS:
                //// TODO
                break;
        }
    }
}

void ChPreciceAdapterMbs::ReadBodyRefData(const std::string& mesh_name, const CouplingMeshInfo& mesh_info) {
    for (const auto& data_name : m_data_read[mesh_name]) {
        const auto& data_info = mesh_info.data.at(data_name);
        if (!data_info.used)
            continue;
        auto data_type = data_info.type;
        const auto& data_values = data_info.values;
        auto data_dim = GetCouplingDataDimensions(mesh_name, data_name);
        assert(data_values.size() == data_dim * m_coupling_bodies.size());
        switch (data_type) {
            case CouplingDataType::FORCES: {
                assert(data_dim == GetCouplingMeshDimensions(mesh_name));
                size_t i_data = 0;
                for (auto& c_body : m_coupling_bodies) {
                    ChVector3d force_abs;
                    if (data_dim == 2) {
                        force_abs.x() = data_values[i_data + 0];
                        force_abs.y() = data_values[i_data + 1];
                        force_abs.z() = 0;
                        i_data += 2;
                    } else {
                        force_abs.x() = data_values[i_data + 0];
                        force_abs.y() = data_values[i_data + 1];
                        force_abs.z() = data_values[i_data + 2];
                        i_data += 3;
                    }
                    c_body->body->AccumulateForce(c_body->accumulator_index, force_abs, c_body->body->GetFrameRefToAbs().GetPos(), false);
                    if (m_verbose)
                        cout << m_prefix2 << "body: " << c_body->body->GetName() << " | force:  " << force_abs << endl;
                }
                break;
            }
            case CouplingDataType::TORQUES: {
                assert((GetCouplingMeshDimensions(mesh_name) == 3 && data_dim == 3) || (GetCouplingMeshDimensions(mesh_name) == 2 && data_dim == 1));
                size_t i_data = 0;
                for (auto& c_body : m_coupling_bodies) {
                    ChVector3d torque_abs;
                    if (data_dim == 1) {
                        torque_abs.x() = 0;
                        torque_abs.y() = 0;
                        torque_abs.z() = data_values[i_data + 0];
                        i_data += 1;
                    } else {
                        torque_abs.x() = data_values[i_data + 0];
                        torque_abs.y() = data_values[i_data + 1];
                        torque_abs.z() = data_values[i_data + 2];
                        i_data += 3;
                    }
                    c_body->body->AccumulateTorque(c_body->accumulator_index, torque_abs, false);
                    if (m_verbose)
                        cout << m_prefix2 << "body: " << c_body->body->GetName() << " | torque: " << torque_abs << endl;
                }
                break;
            }
            default:
                cerr << "\nERROR: Invalid Chrono MBS read data type (" << GetCouplingDataTypeAsString(data_type) << ")" << endl;
                throw std::runtime_error("Invalid Chrono MBS read data type");
        }
    }
}

void ChPreciceAdapterMbs::WriteBodyRefData(const std::string& mesh_name, CouplingMeshInfo& mesh_info) {
    for (const auto& data_name : m_data_write[mesh_name]) {
        auto& data_info = mesh_info.data[data_name];
        if (!data_info.used)
            continue;
        auto data_type = data_info.type;
        auto& data_values = data_info.values;
        auto data_dim = GetCouplingDataDimensions(mesh_name, data_name);
        assert(data_values.size() == data_dim * m_coupling_bodies.size());
        switch (data_type) {
            case CouplingDataType::POSITIONS: {
                assert(data_dim == GetCouplingMeshDimensions(mesh_name));
                size_t i_data = 0;
                for (auto& c_body : m_coupling_bodies) {
                    const auto& pos_abs = c_body->body->GetFrameRefToAbs().GetPos();
                    if (data_dim == 2) {
                        data_values[i_data + 0] = pos_abs.x();
                        data_values[i_data + 1] = pos_abs.y();
                        i_data += 2;
                    } else {
                        data_values[i_data + 0] = pos_abs.x();
                        data_values[i_data + 1] = pos_abs.y();
                        data_values[i_data + 2] = pos_abs.z();
                        i_data += 3;
                    }
                    if (m_verbose)
                        cout << m_prefix2 << "body: " << c_body->body->GetName() << " | pos:  " << pos_abs << endl;
                }
                break;
            }
            case CouplingDataType::ROTATIONS: {
                // Note: RotVecFromQuat gives a rotation angle in [-2*pi, 2*pi].
                //       A complete implementation would require proper 2*pi wrap handling which would take care of cases such as a continuously rotating body.
                //// TODO
                assert((GetCouplingMeshDimensions(mesh_name) == 3 && data_dim == 3) || (GetCouplingMeshDimensions(mesh_name) == 2 && data_dim == 1));
                size_t i_data = 0;
                for (auto& c_body : m_coupling_bodies) {
                    const auto& rot_abs = c_body->body->GetFrameRefToAbs().GetRot();
                    auto rotvec_abs = RotVecFromQuat(rot_abs);
                    if (data_dim == 1) {
                        data_values[i_data + 0] = rotvec_abs.z();
                        i_data += 1;
                    } else {
                        data_values[i_data + 0] = rotvec_abs.x();
                        data_values[i_data + 1] = rotvec_abs.y();
                        data_values[i_data + 2] = rotvec_abs.z();
                        i_data += 3;
                    }
                    if (m_verbose)
                        cout << m_prefix2 << "body: " << c_body->body->GetName() << " | rot dir:  " << rotvec_abs.GetNormalized() << " rot angle: " << rotvec_abs.Length() << endl;
                }
                break;
            }
            case CouplingDataType::DISPLACEMENTS: {
                assert(data_dim == GetCouplingMeshDimensions(mesh_name));
                size_t i_data = 0;
                for (auto& c_body : m_coupling_bodies) {
                    auto displ_abs = c_body->body->GetFrameRefToAbs().GetPos() - c_body->init_body_frame.GetPos();
                    if (data_dim == 2) {
                        data_values[i_data + 0] = displ_abs.x();
                        data_values[i_data + 1] = displ_abs.y();
                        i_data += 2;
                    } else {
                        data_values[i_data + 0] = displ_abs.x();
                        data_values[i_data + 1] = displ_abs.y();
                        data_values[i_data + 2] = displ_abs.z();
                        i_data += 3;
                    }
                    if (m_verbose)
                        cout << m_prefix2 << "body: " << c_body->body->GetName() << " | displacement:  " << displ_abs << endl;
                }
                break;
            }
            case CouplingDataType::LINEAR_VELOCITIES: {
                assert(data_dim == GetCouplingMeshDimensions(mesh_name));
                size_t i_data = 0;
                for (auto& c_body : m_coupling_bodies) {
                    const auto& lin_vel_abs = c_body->body->GetFrameRefToAbs().GetPosDt();
                    if (data_dim == 2) {
                        data_values[i_data + 0] = lin_vel_abs.x();
                        data_values[i_data + 1] = lin_vel_abs.y();
                        i_data += 2;
                    } else {
                        data_values[i_data + 0] = lin_vel_abs.x();
                        data_values[i_data + 1] = lin_vel_abs.y();
                        data_values[i_data + 2] = lin_vel_abs.z();
                        i_data += 3;
                    }
                    if (m_verbose)
                        cout << m_prefix2 << "body: " << c_body->body->GetName() << " | lin_vel:  " << lin_vel_abs << endl;
                }
                break;
            }
            case CouplingDataType::ANGULAR_VELOCITIES: {
                assert((GetCouplingMeshDimensions(mesh_name) == 3 && data_dim == 3) || (GetCouplingMeshDimensions(mesh_name) == 2 && data_dim == 1));
                size_t i_data = 0;
                for (auto& c_body : m_coupling_bodies) {
                    const auto& ang_vel_abs = c_body->body->GetAngVelParent();
                    if (data_dim == 1) {
                        data_values[i_data + 0] = ang_vel_abs.z();
                        i_data += 1;
                    } else {
                        data_values[i_data + 0] = ang_vel_abs.x();
                        data_values[i_data + 1] = ang_vel_abs.y();
                        data_values[i_data + 2] = ang_vel_abs.z();
                        i_data += 3;
                    }
                    if (m_verbose)
                        cout << m_prefix2 << "body: " << c_body->body->GetName() << " | ang_vel:  " << ang_vel_abs << endl;
                }
                break;
            }
            case CouplingDataType::LINEAR_ACCELERATIONS: {
                assert(data_dim == GetCouplingMeshDimensions(mesh_name));
                size_t i_data = 0;
                for (auto& c_body : m_coupling_bodies) {
                    // Acceleration of the body reference frame origin (evaluated from the body COM frame)
                    const auto& ref_pos_com = c_body->body->GetFrameRefToCOM().GetPos();
                    auto lin_acc_abs = c_body->body->PointAccelerationLocalToParent(ref_pos_com);
                    if (data_dim == 2) {
                        data_values[i_data + 0] = lin_acc_abs.x();
                        data_values[i_data + 1] = lin_acc_abs.y();
                        i_data += 2;
                    } else {
                        data_values[i_data + 0] = lin_acc_abs.x();
                        data_values[i_data + 1] = lin_acc_abs.y();
                        data_values[i_data + 2] = lin_acc_abs.z();
                        i_data += 3;
                    }
                    if (m_verbose)
                        cout << m_prefix2 << "body: " << c_body->body->GetName() << " | lin_acc:  " << lin_acc_abs << endl;
                }
                break;
            }
            case CouplingDataType::ANGULAR_ACCELERATIONS: {
                assert((GetCouplingMeshDimensions(mesh_name) == 3 && data_dim == 3) || (GetCouplingMeshDimensions(mesh_name) == 2 && data_dim == 1));
                size_t i_data = 0;
                for (auto& c_body : m_coupling_bodies) {
                    auto ang_acc_abs = c_body->body->GetAngAccParent();
                    if (data_dim == 1) {
                        data_values[i_data + 0] = ang_acc_abs.z();
                        i_data += 1;
                    } else {
                        data_values[i_data + 0] = ang_acc_abs.x();
                        data_values[i_data + 1] = ang_acc_abs.y();
                        data_values[i_data + 2] = ang_acc_abs.z();
                        i_data += 3;
                    }
                    if (m_verbose)
                        cout << m_prefix2 << "body: " << c_body->body->GetName() << " | ang_acc:  " << ang_acc_abs << endl;
                }
                break;
            }
            default:
                cerr << "\nERROR: Invalid Chrono MBS write data type (" << GetCouplingDataTypeAsString(data_type) << ")" << endl;
                throw std::runtime_error("Invalid Chrono MBS write data type");
        }
    }
}

void ChPreciceAdapterMbs::ReadBodyMeshData(const std::string& mesh_name, const CouplingMeshInfo& mesh_info) {
    for (const auto& data_name : m_data_read[mesh_name]) {
        const auto& data_info = mesh_info.data.at(data_name);
        if (!data_info.used)
            continue;
        auto data_type = data_info.type;
        const auto& data_values = data_info.values;
        auto data_dim = GetCouplingDataDimensions(mesh_name, data_name);
        assert(data_values.size() == data_dim * GetNumVertices(mesh_name));
        switch (data_type) {
            case CouplingDataType::FORCES: {
                assert(data_dim == GetCouplingMeshDimensions(mesh_name));
                size_t i_data = 0;
                for (auto& c_body : m_coupling_bodies) {
                    for (const auto& pos_loc : c_body->points) {
                        ChVector3d force_abs;
                        if (data_dim == 2) {
                            force_abs.x() = data_values[i_data + 0];
                            force_abs.y() = data_values[i_data + 1];
                            force_abs.z() = 0;
                            i_data += 2;
                        } else {
                            force_abs.x() = data_values[i_data + 0];
                            force_abs.y() = data_values[i_data + 1];
                            force_abs.z() = data_values[i_data + 2];
                            i_data += 3;
                        }
                        ChVector3d pos_abs = c_body->body->GetFrameRefToAbs().TransformPointLocalToParent(pos_loc);
                        c_body->body->AccumulateForce(c_body->accumulator_index, force_abs, pos_abs, false);
                    }
                }
                break;
            }
            case CouplingDataType::TORQUES: {
                assert((GetCouplingMeshDimensions(mesh_name) == 3 && data_dim == 3) || (GetCouplingMeshDimensions(mesh_name) == 2 && data_dim == 1));
                size_t i_data = 0;
                for (auto& c_body : m_coupling_bodies) {
                    for ([[maybe_unused]] const auto& pos_loc : c_body->points) {
                        ChVector3d torque_abs;
                        if (data_dim == 1) {
                            torque_abs.x() = 0;
                            torque_abs.y() = 0;
                            torque_abs.z() = data_values[i_data + 0];
                            i_data += 1;
                        } else {
                            torque_abs.x() = data_values[i_data + 0];
                            torque_abs.y() = data_values[i_data + 1];
                            torque_abs.z() = data_values[i_data + 2];
                            i_data += 3;
                        }
                        c_body->body->AccumulateTorque(c_body->accumulator_index, torque_abs, false);
                    }
                }
                break;
            }
            default:
                cerr << "\nERROR: Invalid Chrono MBS read data type (" << GetCouplingDataTypeAsString(data_type) << ")" << endl;
                throw std::runtime_error("Invalid Chrono MBS read data type");
        }
    }
}

void ChPreciceAdapterMbs::WriteBodyMeshData(const std::string& mesh_name, CouplingMeshInfo& mesh_info) {
    for (const auto& data_name : m_data_write[mesh_name]) {
        auto& data_info = mesh_info.data[data_name];
        if (!data_info.used)
            continue;
        auto data_type = data_info.type;
        auto& data_values = data_info.values;
        auto data_dim = GetCouplingDataDimensions(mesh_name, data_name);
        assert(data_values.size() == data_dim * GetNumVertices(mesh_name));
        switch (data_type) {
            case CouplingDataType::POSITIONS: {
                assert(data_dim == GetCouplingMeshDimensions(mesh_name));
                size_t i_data = 0;
                for (auto& c_body : m_coupling_bodies) {
                    for (const auto& pos_loc : c_body->points) {
                        ChVector3d pos_abs = c_body->body->GetFrameRefToAbs().TransformPointLocalToParent(pos_loc);
                        if (data_dim == 2) {
                            data_values[i_data + 0] = pos_abs.x();
                            data_values[i_data + 1] = pos_abs.y();
                            i_data += 2;
                        } else {
                            data_values[i_data + 0] = pos_abs.x();
                            data_values[i_data + 1] = pos_abs.y();
                            data_values[i_data + 2] = pos_abs.z();
                            i_data += 3;
                        }
                    }
                }
                break;
            }
            case CouplingDataType::DISPLACEMENTS: {
                assert(data_dim == GetCouplingMeshDimensions(mesh_name));
                size_t i_data = 0;
                for (auto& c_body : m_coupling_bodies) {
                    for (const auto& pos_loc : c_body->points) {
                        ChVector3d displ_abs = c_body->body->GetFrameRefToAbs().TransformPointLocalToParent(pos_loc) - c_body->init_body_frame.TransformPointLocalToParent(pos_loc);
                        if (data_dim == 2) {
                            data_values[i_data + 0] = displ_abs.x();
                            data_values[i_data + 1] = displ_abs.y();
                            i_data += 2;
                        } else {
                            data_values[i_data + 0] = displ_abs.x();
                            data_values[i_data + 1] = displ_abs.y();
                            data_values[i_data + 2] = displ_abs.z();
                            i_data += 3;
                        }
                    }
                }
                break;
            }
            case CouplingDataType::LINEAR_VELOCITIES: {
                assert(data_dim == GetCouplingMeshDimensions(mesh_name));
                size_t i_data = 0;
                for (auto& c_body : m_coupling_bodies) {
                    for (const auto& pos_loc : c_body->points) {
                        // Points are expressed in the body reference frame; evaluate from the body COM frame
                        auto pos_com = c_body->body->GetFrameRefToCOM().TransformPointLocalToParent(pos_loc);
                        ChVector3d vel_abs = c_body->body->PointSpeedLocalToParent(pos_com);
                        if (data_dim == 2) {
                            data_values[i_data + 0] = vel_abs.x();
                            data_values[i_data + 1] = vel_abs.y();
                            i_data += 2;
                        } else {
                            data_values[i_data + 0] = vel_abs.x();
                            data_values[i_data + 1] = vel_abs.y();
                            data_values[i_data + 2] = vel_abs.z();
                            i_data += 3;
                        }
                    }
                }
                break;
            }
            case CouplingDataType::LINEAR_ACCELERATIONS: {
                assert(data_dim == GetCouplingMeshDimensions(mesh_name));
                size_t i_data = 0;
                for (auto& c_body : m_coupling_bodies) {
                    for (const auto& pos_loc : c_body->points) {
                        // Points are expressed in the body reference frame; evaluate from the body COM frame
                        auto pos_com = c_body->body->GetFrameRefToCOM().TransformPointLocalToParent(pos_loc);
                        ChVector3d acc_abs = c_body->body->PointAccelerationLocalToParent(pos_com);
                        if (data_dim == 2) {
                            data_values[i_data + 0] = acc_abs.x();
                            data_values[i_data + 1] = acc_abs.y();
                            i_data += 2;
                        } else {
                            data_values[i_data + 0] = acc_abs.x();
                            data_values[i_data + 1] = acc_abs.y();
                            data_values[i_data + 2] = acc_abs.z();
                            i_data += 3;
                        }
                    }
                }
                break;
            }
            default:
                cerr << "\nERROR: Invalid Chrono MBS write data type (" << GetCouplingDataTypeAsString(data_type) << ")" << endl;
                throw std::runtime_error("Invalid Chrono MBS write data type");
        }
    }
}

// -----------------------------------------------------------------------------

#ifdef CHRONO_FEA

bool ChPreciceAdapterMbs::FeaNodesHaveRotations() const {
    for (const auto& c_mesh : m_coupling_fea) {
        for (const auto& c_node : c_mesh->nodes) {
            if (!c_node.node_xyzrot)
                return false;
        }
    }
    return true;
}

void ChPreciceAdapterMbs::RegisterFeaMeshEdges(const std::string& mesh_name) {
    // preCICE ignores connectivity on meshes for which no mapping requires it
    if (!m_participant->requiresMeshConnectivityFor(mesh_name))
        return;

    // Vertices of an FEA_MESH_NODES coupling mesh are the coupling nodes of all coupling FEA meshes, in order
    const auto& vertex_ids = m_coupling_meshes[mesh_name].vertex_ids;
    std::vector<int> edges;
    size_t num_skipped = 0;
    size_t offset = 0;
    for (const auto& c_mesh : m_coupling_fea) {
        // Map the mesh nodes in the coupling interface to their preCICE vertex IDs
        std::unordered_map<const fea::ChNodeFEAbase*, int> vertex_of_node;
        for (size_t i = 0; i < c_mesh->nodes.size(); i++) {
            const auto& c_node = c_mesh->nodes[i];
            const fea::ChNodeFEAbase* node = c_node.node_xyz.get();
            if (!node)
                node = c_node.node_xyzrot.get();
            vertex_of_node[node] = vertex_ids[offset + i];
        }
        offset += c_mesh->nodes.size();

        // Add one edge for each 2-node element with both nodes in the coupling interface
        for (const auto& element : c_mesh->mesh->GetElements()) {
            if (element->GetNumNodes() != 2) {
                num_skipped++;
                continue;
            }
            auto v0 = vertex_of_node.find(element->GetNode(0).get());
            auto v1 = vertex_of_node.find(element->GetNode(1).get());
            if (v0 == vertex_of_node.end() || v1 == vertex_of_node.end()) {
                num_skipped++;
                continue;
            }
            edges.push_back(v0->second);
            edges.push_back(v1->second);
        }
    }

    m_participant->setMeshEdges(mesh_name, edges);

    if (m_verbose) {
        cout << m_prefix1 << "Coupling mesh '" << mesh_name << "': registered " << edges.size() / 2 << " edges";
        if (num_skipped > 0)
            cout << " (" << num_skipped << " elements without connectivity)";
        cout << endl;
    }
}

void ChPreciceAdapterMbs::ReadFeaNodeData(const std::string& mesh_name, const CouplingMeshInfo& mesh_info) {
    for (const auto& data_name : m_data_read[mesh_name]) {
        const auto& data_info = mesh_info.data.at(data_name);
        if (!data_info.used)
            continue;
        auto data_type = data_info.type;
        const auto& data_values = data_info.values;
        auto data_dim = GetCouplingDataDimensions(mesh_name, data_name);
        assert(data_values.size() == data_dim * GetNumVertices(mesh_name));
        switch (data_type) {
            case CouplingDataType::FORCES: {
                assert(data_dim == GetCouplingMeshDimensions(mesh_name));
                size_t i_data = 0;
                for (auto& c_mesh : m_coupling_fea) {
                    for (auto& c_node : c_mesh->nodes) {
                        ChVector3d force_abs;
                        if (data_dim == 2) {
                            force_abs.x() = data_values[i_data + 0];
                            force_abs.y() = data_values[i_data + 1];
                            force_abs.z() = 0;
                            i_data += 2;
                        } else {
                            force_abs.x() = data_values[i_data + 0];
                            force_abs.y() = data_values[i_data + 1];
                            force_abs.z() = data_values[i_data + 2];
                            i_data += 3;
                        }
                        if (c_node.node_xyz)
                            c_node.node_xyz->AccumulateForce(c_node.accumulator_index, force_abs);
                        else
                            c_node.node_xyzrot->AccumulateForce(c_node.accumulator_index, force_abs, c_node.node_xyzrot->GetPos(), false);
                    }
                }
                break;
            }
            case CouplingDataType::TORQUES: {
                assert((GetCouplingMeshDimensions(mesh_name) == 3 && data_dim == 3) || (GetCouplingMeshDimensions(mesh_name) == 2 && data_dim == 1));
                size_t i_data = 0;
                for (auto& c_mesh : m_coupling_fea) {
                    for (auto& c_node : c_mesh->nodes) {
                        ChVector3d torque_abs;
                        if (data_dim == 1) {
                            torque_abs.x() = 0;
                            torque_abs.y() = 0;
                            torque_abs.z() = data_values[i_data + 0];
                            i_data += 1;
                        } else {
                            torque_abs.x() = data_values[i_data + 0];
                            torque_abs.y() = data_values[i_data + 1];
                            torque_abs.z() = data_values[i_data + 2];
                            i_data += 3;
                        }
                        // All nodes have rotational degrees of freedom (checked at initialization)
                        c_node.node_xyzrot->AccumulateTorque(c_node.accumulator_index, torque_abs, false);
                    }
                }
                break;
            }
            default:
                cerr << "\nERROR: Invalid Chrono MBS read data type (" << GetCouplingDataTypeAsString(data_type) << ")" << endl;
                throw std::runtime_error("Invalid Chrono MBS read data type");
        }
    }
}

void ChPreciceAdapterMbs::WriteFeaNodeData(const std::string& mesh_name, CouplingMeshInfo& mesh_info) {
    for (const auto& data_name : m_data_write[mesh_name]) {
        auto& data_info = mesh_info.data[data_name];
        if (!data_info.used)
            continue;
        auto data_type = data_info.type;
        auto& data_values = data_info.values;
        auto data_dim = GetCouplingDataDimensions(mesh_name, data_name);
        assert(data_values.size() == data_dim * GetNumVertices(mesh_name));
        size_t i_data = 0;
        for (const auto& c_mesh : m_coupling_fea) {
            for (const auto& c_node : c_mesh->nodes) {
                ChVector3d value;
                switch (data_type) {
                    case CouplingDataType::POSITIONS:
                        value = c_node.GetPos();
                        break;
                    case CouplingDataType::DISPLACEMENTS:
                        value = c_node.GetPos() - c_node.init_pos;
                        break;
                    case CouplingDataType::LINEAR_VELOCITIES:
                        value = c_node.GetPosDt();
                        break;
                    case CouplingDataType::LINEAR_ACCELERATIONS:
                        value = c_node.GetPosDt2();
                        break;
                    // For the rotational data, all nodes have rotational degrees of freedom (checked at initialization)
                    case CouplingDataType::ROTATIONS:
                        value = RotVecFromQuat(c_node.node_xyzrot->GetRot());
                        break;
                    case CouplingDataType::ANGULAR_VELOCITIES:
                        value = c_node.node_xyzrot->GetAngVelParent();
                        break;
                    case CouplingDataType::ANGULAR_ACCELERATIONS:
                        value = c_node.node_xyzrot->GetAngAccParent();
                        break;
                    default:
                        cerr << "\nERROR: Invalid Chrono MBS write data type (" << GetCouplingDataTypeAsString(data_type) << ")" << endl;
                        throw std::runtime_error("Invalid Chrono MBS write data type");
                }
                if (data_dim == 1) {
                    // Rotational data on a 2D mesh
                    data_values[i_data + 0] = value.z();
                    i_data += 1;
                } else if (data_dim == 2) {
                    data_values[i_data + 0] = value.x();
                    data_values[i_data + 1] = value.y();
                    i_data += 2;
                } else {
                    data_values[i_data + 0] = value.x();
                    data_values[i_data + 1] = value.y();
                    data_values[i_data + 2] = value.z();
                    i_data += 3;
                }
            }
        }
    }
}

#endif

// -----------------------------------------------------------------------------

void ChPreciceAdapterMbs::OnReadDataAM(const std::vector<ChMatrix66d>& blocks) {
    auto num_bodies = m_coupling_bodies.size();
    ChAssertAlways(blocks.size() == num_bodies);
    assert(m_has_added_mass);

    // The received blocks are increments to the self (diagonal) blocks, accumulated over all participants that
    // send added mass. Add them to the baseline self blocks, which are never modified, so that the result does
    // not depend on previous updates (e.g., when a time window is repeated in an implicit coupling scheme).
    // The body-to-body coupling (off-diagonal) blocks are not updated and keep their baseline values.
    // The increments are given about the same points as the baseline, so the sum is shifted with the same transformation.
    std::vector<ChMatrix66d> self_blocks(num_bodies);
    for (size_t i = 0; i < num_bodies; i++) {
        ChMatrix66d A_ii = m_added_mass_blocks[i].block(0, 6 * i, 6, 6) + blocks[i];
        self_blocks[i] = m_added_mass_shifts[i].transpose() * A_ii * m_added_mass_shifts[i];
    }

    m_hydro_load->UpdateBodyAddedMassBlocks(self_blocks);
}

// -----------------------------------------------------------------------------

double ChPreciceAdapterMbs::GetSolverTimeStep(double max_time_step) const {
    return std::min(m_time_step, max_time_step);
}

void ChPreciceAdapterMbs::AdvanceParticipant(double time, double time_step) {
    ChAssertAlways(time == m_sys->GetChTime());

    // Generate output (if enabled)
    Output(time);

    // Render (if enabled)
    Render(time);

    // Execute pre-step callbacks, advance system dynamics, execute post-step callbacks
    if (m_beforestep_callback)
        m_beforestep_callback->OnStepDynamics(time, time_step);

    m_sys->DoStepDynamics(time_step);

    if (m_afterstep_callback)
        m_afterstep_callback->OnStepDynamics(time, time_step);

    // Enforce soft real-time
    if (m_enforce_realtime)
        m_rt_timer.Spin(time_step);
}

ChVector3d ChPreciceAdapterMbs::GetSolverGravity() const {
    return m_sys->GetGravitationalAcceleration();
}

void ChPreciceAdapterMbs::SetSolverGravity(const ChVector3d& gravity) {
    m_sys->SetGravitationalAcceleration(gravity);
}

// -----------------------------------------------------------------------------

void ChPreciceAdapterMbs::OnWriteOutput(int frame, double time) {
    m_output_db->Write(frame, time, m_output_data);
}

}  // end namespace ch_precice
}  // namespace chrono
