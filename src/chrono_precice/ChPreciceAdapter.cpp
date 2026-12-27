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
#include <cctype>

#include "chrono/core/ChDataPath.h"
#include "chrono/utils/ChUtils.h"
#ifdef CHRONO_HAS_YAML
    #include "chrono/input_output/ChUtilsYAML.h"
#endif

#include "chrono/input_output/ChOutputASCII.h"
#include "chrono/input_output/ChOutputCSV.h"
#ifdef CHRONO_HAS_HDF5
    #include "chrono/input_output/ChOutputHDF5.h"
#endif

#include "chrono_precice/ChPreciceAdapter.h"

using std::cout;
using std::cerr;
using std::endl;

namespace chrono {
namespace ch_precice {

// Name prefixes identifying the meshes used for exchanging added mass information.
// A receiving participant provides one or more meshes with names starting with "SolidAddedMass" (one per input
// channel, unless several data blocks are read on the same mesh) and a sending participant provides one mesh with a
// name starting with "FluidAddedMass".
static const std::string AM_mesh_prefix_read = "SolidAddedMass";
static const std::string AM_mesh_prefix_write = "FluidAddedMass";

static bool StartsWith(const std::string& name, const std::string& prefix) {
    return name.rfind(prefix, 0) == 0;
}

static bool IsAddedMassMesh(const std::string& mesh_name) {
    return StartsWith(mesh_name, AM_mesh_prefix_read) || StartsWith(mesh_name, AM_mesh_prefix_write);
}

ChPreciceAdapter::ChPreciceAdapter(const std::string& precice_config_filename, const std::string& model_name, bool verbose)
    : m_precice_config_filename(precice_config_filename),
      m_model_name(model_name),
      m_participant(nullptr),
      m_use_added_mass(false),
      m_use_dynamic_added_mass(false),
      m_coupling_read_time(CouplingReadTime::WINDOW_START),
      m_interfaces_created(false),
      m_participant_created(false),
      m_initialized(false),
      m_verbose(verbose),
      m_visualize(false),
      m_output(false),
      m_output_dir("."),
      m_gravity(VNULL),
      m_gravity_set(false),
      m_frame_acc_dir(VECT_X),
      m_frame_acc(nullptr) {
    // Parse the preCICE XML configuration file, cache mesh and data information, and check if using added mass
    ParseXML();
}

void ChPreciceAdapter::SetFrameAcceleration(const ChVector3d& direction, std::shared_ptr<ChFunction> acceleration) {
    ChAssertAlways(direction.Length() > 0);
    m_frame_acc_dir = direction.GetNormalized();
    m_frame_acc = acceleration;
}

ChVector3d ChPreciceAdapter::GetSolverGravity() const {
    throw std::runtime_error("A prescribed frame acceleration is not supported by this preCICE participant");
}

void ChPreciceAdapter::SetSolverGravity(const ChVector3d& gravity) {
    throw std::runtime_error("A prescribed frame acceleration is not supported by this preCICE participant");
}

void ChPreciceAdapter::ApplyFrameAcceleration(double time) {
    // Cache the solver gravity at the first call, before any effective gravity is set
    if (!m_gravity_set) {
        m_gravity = GetSolverGravity();
        m_gravity_set = true;
    }

    SetSolverGravity(m_gravity - m_frame_acc->GetVal(time) * m_frame_acc_dir);
}

void ChPreciceAdapter::SetOutputDir(const std::string& out_dir) {
    m_output_dir = out_dir;

    auto p = std::filesystem::path(m_output_dir);
    if (!exists(p) || !is_directory(p)) {
        cerr << "\nERROR: The specified path " << m_output_dir << " is not a valid directory." << endl;
        throw std::runtime_error("Invalid directory");
    }
}

void ChPreciceAdapter::SetOutputSettings(const ChOutput::Settings& settings) {
    m_output_settings = settings;
}

void ChPreciceAdapter::SetOutputSettings(ChOutput::Format format, ChOutput::Mode mode, double output_fps) {
    m_output_settings.format = format;
    m_output_settings.mode = mode;
    m_output_settings.fps = output_fps;
}

#ifdef CHRONO_VSG
void ChPreciceAdapter::SetVisualizationSettings(const ChVisualSystem::Settings& settings) {
    m_vis_settings = settings;
}

void ChPreciceAdapter::SetVisualizationSettings(double render_fps,
                                                CameraVerticalDir camera_vertical,
                                                const ChVector3d& camera_location,
                                                const ChVector3d& camera_target,
                                                bool enable_shadows,
                                                bool write_images,
                                                const std::string& image_dir,
                                                const std::string& image_type) {
    m_vis_settings.render_fps = render_fps;
    m_vis_settings.camera_vertical = camera_vertical;
    m_vis_settings.camera_location = camera_location;
    m_vis_settings.camera_target = camera_target;
    m_vis_settings.enable_shadows = enable_shadows;
    m_vis_settings.render = true;
    m_vis_settings.write_images = write_images;
    m_vis_settings.image_dir = image_dir;
    m_vis_settings.image_type = image_type;
}
#endif

// -----------------------------------------------------------------------------

#ifdef CHRONO_HAS_YAML

static std::string ToUpper(std::string in) {
    std::transform(in.begin(), in.end(), in.begin(), [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
    return in;
}

static ChPreciceAdapter::CouplingMeshType ReadCouplingMeshType(const YAML::Node& a) {
    auto type = ChToUpper(a.as<std::string>());
    if (type == "GENERIC")
        return ChPreciceAdapter::CouplingMeshType::GENERIC;
    if (type == "RIGID_BODY_REFS")
        return ChPreciceAdapter::CouplingMeshType::RIGID_BODY_REFS;
    if (type == "RIGID_BODY_POINTS")
        return ChPreciceAdapter::CouplingMeshType::RIGID_BODY_POINTS;
    if (type == "FEA_MESH_NODES")
        return ChPreciceAdapter::CouplingMeshType::FEA_MESH_NODES;
    if (type == "FEA_MESH_POINTS")
        return ChPreciceAdapter::CouplingMeshType::FEA_MESH_POINTS;

    cerr << "\nERROR: Unknown mesh type: " << a.as<std::string>() << endl;
    throw std::runtime_error("Invalid mesh type");
}

static ChPreciceAdapter::CouplingReadTime ReadCouplingReadTime(const YAML::Node& a) {
    auto type = ChToUpper(a.as<std::string>());
    if (type == "WINDOW_START")
        return ChPreciceAdapter::CouplingReadTime::WINDOW_START;
    if (type == "WINDOW_END")
        return ChPreciceAdapter::CouplingReadTime::WINDOW_END;

    cerr << "\nERROR: Unknown coupling read time: " << a.as<std::string>() << endl;
    throw std::runtime_error("Invalid coupling read time");
}

static ChPreciceAdapter::CouplingDataType ReadCouplingDataType(const YAML::Node& a) {
    auto type = ChToUpper(a.as<std::string>());
    if (type == "GENERIC")
        return ChPreciceAdapter::CouplingDataType::GENERIC;
    if (type == "POSITIONS")
        return ChPreciceAdapter::CouplingDataType::POSITIONS;
    if (type == "ROTATIONS")
        return ChPreciceAdapter::CouplingDataType::ROTATIONS;
    if (type == "DISPLACEMENTS")
        return ChPreciceAdapter::CouplingDataType::DISPLACEMENTS;
    if (type == "LINEAR_VELOCITIES")
        return ChPreciceAdapter::CouplingDataType::LINEAR_VELOCITIES;
    if (type == "ANGULAR_VELOCITIES")
        return ChPreciceAdapter::CouplingDataType::ANGULAR_VELOCITIES;
    if (type == "LINEAR_ACCELERATIONS")
        return ChPreciceAdapter::CouplingDataType::LINEAR_ACCELERATIONS;
    if (type == "ANGULAR_ACCELERATIONS")
        return ChPreciceAdapter::CouplingDataType::ANGULAR_ACCELERATIONS;
    if (type == "FORCES")
        return ChPreciceAdapter::CouplingDataType::FORCES;
    if (type == "TORQUES")
        return ChPreciceAdapter::CouplingDataType::TORQUES;

    cerr << "\nERROR: Unknown data type: " << a.as<std::string>() << endl;
    throw std::runtime_error("Invalid data type");
}

std::string ChPreciceAdapter::ReadParticipantNameYAML(const std::string& input_filename) {
    YAML::Node yaml = YAML::LoadFile(input_filename);
    ChAssertAlways(yaml["precice_adapter_config"]);
    auto config = yaml["precice_adapter_config"];
    ChAssertAlways(config["participant_name"]);
    return config["participant_name"].as<std::string>();
}

void ChPreciceAdapter::ReadParticipantConfigurationYAML(const std::string& input_filename) {
    // Read YAML input file and search for preCICE adapter configuration
    YAML::Node yaml = YAML::LoadFile(input_filename);
    ChAssertAlways(yaml["precice_adapter_config"]);
    auto config = yaml["precice_adapter_config"];

    // Read participant name from the YAML configuration
    ChAssertAlways(config["participant_name"]);
    m_participant_name = config["participant_name"].as<std::string>();

    // Read configuration of data file specification
    m_file_handler.SetReferenceDirectory(input_filename);
    m_file_handler.Read(config);

    // Set angle units
    m_use_degrees = true;
    if (config["angle_degrees"])
        m_use_degrees = config["angle_degrees"].as<bool>();

    // Point in the coupling time window at which data from other participants is read
    if (config["read_data_time"])
        m_coupling_read_time = ReadCouplingReadTime(config["read_data_time"]);

    // Read mesh interfaces and data names for writing and reading from the YAML configuration, and initialize the data maps for each mesh/data pair
    ChAssertAlways(config["interfaces"]);
    auto interfaces = config["interfaces"];
    ChAssertAlways(interfaces.IsSequence());

    for (size_t i = 0; i < interfaces.size(); i++) {
        ChAssertAlways(interfaces[i]["mesh_name"]);
        auto mesh_name = interfaces[i]["mesh_name"].as<std::string>();
        auto mesh_type = CouplingMeshType::GENERIC;
        if (interfaces[i]["mesh_type"])
            mesh_type = ReadCouplingMeshType(interfaces[i]["mesh_type"]);

        CouplingMeshInfo mesh_info;
        mesh_info.type = mesh_type;
        mesh_info.vertex_ids = std::vector<int>();  // initialize empty vector

        if (interfaces[i]["write_data"]) {
            auto write_data = interfaces[i]["write_data"];
            ChAssertAlways(write_data.IsSequence());
            for (size_t j = 0; j < write_data.size(); j++) {
                ChAssertAlways(write_data[j]["name"]);
                auto data_name = write_data[j]["name"].as<std::string>();
                auto data_type = CouplingDataType::GENERIC;
                if (write_data[j]["type"])
                    data_type = ReadCouplingDataType(write_data[j]["type"]);
                m_data_write[mesh_name].push_back(data_name);
                mesh_info.data[data_name].type = data_type;                // set data type
                mesh_info.data[data_name].used = false;                    // initialize as not referenced
                mesh_info.data[data_name].values = std::vector<double>();  // initialize empty vector
            }
        }

        if (interfaces[i]["read_data"]) {
            auto read_data = interfaces[i]["read_data"];
            ChAssertAlways(read_data.IsSequence());
            for (size_t j = 0; j < read_data.size(); j++) {
                ChAssertAlways(read_data[j]["name"]);
                auto data_name = read_data[j]["name"].as<std::string>();
                auto data_type = CouplingDataType::GENERIC;
                if (read_data[j]["type"])
                    data_type = ReadCouplingDataType(read_data[j]["type"]);
                m_data_read[mesh_name].push_back(data_name);
                mesh_info.data[data_name].type = data_type;                // set data type
                mesh_info.data[data_name].used = false;                    // initialize as not referenced
                mesh_info.data[data_name].values = std::vector<double>();  // initialize empty vector
            }
        }
        m_coupling_meshes.insert({mesh_name, mesh_info});
    }

    m_interfaces_created = (interfaces.size() > 0);

    //// TODO : add checks for validity of the configuration (e.g., check that mesh names and data names are consistent with those declared in the preCICE configuration file, etc.)
}

#endif

// -----------------------------------------------------------------------------

void ChPreciceAdapter::AddCouplingMeshInterface(const std::string& mesh_name,
                                                CouplingMeshType data_type,
                                                const std::vector<std::string>& data_write_names,
                                                const std::vector<std::string>& data_read_names) {
    CouplingMeshInfo mesh_info;
    mesh_info.type = data_type;
    mesh_info.vertex_ids = std::vector<int>();  // initialize empty vector

    for (const auto& data_name : data_write_names) {
        m_data_write[mesh_name].push_back(data_name);
        mesh_info.data[data_name].used = false;                    // initialize as not referenced
        mesh_info.data[data_name].values = std::vector<double>();  // initialize empty vector
    }
    for (const auto& data_name : data_read_names) {
        m_data_read[mesh_name].push_back(data_name);
        mesh_info.data[data_name].used = false;                    // initialize as not referenced
        mesh_info.data[data_name].values = std::vector<double>();  // initialize empty vector
    }
    m_coupling_meshes.insert({mesh_name, mesh_info});

    m_interfaces_created = true;
}

// -----------------------------------------------------------------------------

void ChPreciceAdapter::RegisterMesh(const std::string& mesh_name, const std::vector<ChVector3d>& positions) {
    assert(m_participant_created);
    assert(m_interfaces_created);

    auto mesh_dim = m_participant->getMeshDimensions(mesh_name);
    ChAssertAlways(mesh_dim == 2 || mesh_dim == 3);

    std::vector<double> pos_vec;
    for (const auto& pos : positions) {
        pos_vec.push_back(pos.x());
        pos_vec.push_back(pos.y());
        if (mesh_dim == 3)
            pos_vec.push_back(pos.z());
    }

    RegisterMesh(mesh_name, pos_vec);
}

void ChPreciceAdapter::RegisterMesh(const std::string& mesh_name, const std::vector<double>& positions) {
    assert(m_participant_created);
    assert(m_interfaces_created);

    int mesh_dim = m_participant->getMeshDimensions(mesh_name);
    ChAssertAlways(mesh_dim == 2 || mesh_dim == 3);
    ChAssertAlways(positions.size() % mesh_dim == 0);

    size_t num_vertices = positions.size() / mesh_dim;
    m_coupling_meshes[mesh_name].vertex_ids.resize(num_vertices);
    m_participant->setMeshVertices(mesh_name, positions, m_coupling_meshes[mesh_name].vertex_ids);

    // Resize the vectors of values for all data associated with this mesh.
    // Data dimension is the number of values per vertex for the data, which is determined by preCICE based on the configuration file
    // (e.g., scalar data has dimension 1, vector data has dimension equal to mesh dimension, etc.)
    for (auto& [data_name, data_info] : m_coupling_meshes[mesh_name].data) {
        if (!data_info.used)
            continue;
        int data_dim = GetCouplingDataDimensions(mesh_name, data_name);
        data_info.values.resize(num_vertices * data_dim);
    }

    if (m_verbose) {
        cout << m_prefix1 << "Register mesh '" << mesh_name << "'" << endl;
        cout << m_prefix2 << "dimension:        " << mesh_dim << endl;
        cout << m_prefix2 << "num. vertices:    " << GetNumVertices(mesh_name) << endl;
        cout << m_prefix2 << "mesh type:        " << GetCouplingMeshTypeAsString(mesh_name) << endl;
        cout << m_prefix2 << "read interfaces:  ";
        for (auto& data_name : GetReadDataNamesOnMesh(mesh_name)) {
            if (!GetCouplingDataUsed(mesh_name, data_name))
                continue;
            cout << "'" << data_name << "' (" << GetCouplingDataDimensions(mesh_name, data_name) << "," << GetCouplingDataTypeAsString(mesh_name, data_name) << ")  ";
        }
        cout << endl;
        cout << m_prefix2 << "write interfaces: ";
        for (auto& data_name : GetWriteDataNamesOnMesh(mesh_name)) {
            if (!GetCouplingDataUsed(mesh_name, data_name))
                continue;
            cout << "'" << data_name << "' (" << GetCouplingDataDimensions(mesh_name, data_name) << "," << GetCouplingDataTypeAsString(mesh_name, data_name) << ")  ";
        }
        cout << endl;
    }
}

ChPreciceAdapter::CouplingMeshType ChPreciceAdapter::GetCouplingMeshType(const std::string& mesh_name) const {
    return m_coupling_meshes.at(mesh_name).type;
}

std::string ChPreciceAdapter::GetCouplingMeshTypeAsString(const std::string& mesh_name) const {
    auto type = GetCouplingMeshType(mesh_name);
    switch (type) {
        case CouplingMeshType::GENERIC:
            return "GENERIC";
        case CouplingMeshType::RIGID_BODY_REFS:
            return "RIGID_BODY_REFS";
        case CouplingMeshType::RIGID_BODY_POINTS:
            return "RIGID_BODY_POINTS";
        case CouplingMeshType::FEA_MESH_NODES:
            return "FEA_MESH_NODES";
        case CouplingMeshType::FEA_MESH_POINTS:
            return "FEA_MESH_POINTS";
    }
    return "UNKNOWN";
}

ChPreciceAdapter::CouplingDataType ChPreciceAdapter::GetCouplingDataType(const std::string& mesh_name, const std::string& data_name) const {
    return m_coupling_meshes.at(mesh_name).data.at(data_name).type;
}

bool ChPreciceAdapter::GetCouplingDataUsed(const std::string& mesh_name, const std::string& data_name) const {
    return m_coupling_meshes.at(mesh_name).data.at(data_name).used;
}

std::string ChPreciceAdapter::GetCouplingDataTypeAsString(CouplingDataType type) {
    switch (type) {
        case CouplingDataType::GENERIC:
            return "GENERIC";
        case CouplingDataType::POSITIONS:
            return "POSITIONS";
        case CouplingDataType::ROTATIONS:
            return "ROTATIONS";
        case CouplingDataType::DISPLACEMENTS:
            return "DISPLACEMENTS";
        case CouplingDataType::LINEAR_VELOCITIES:
            return "LINEAR_VELOCITIES";
        case CouplingDataType::ANGULAR_VELOCITIES:
            return "ANGULAR_VELOCITIES";
        case CouplingDataType::LINEAR_ACCELERATIONS:
            return "LINEAR_ACCELERATIONS";
        case CouplingDataType::ANGULAR_ACCELERATIONS:
            return "ANGULAR_ACCELERATIONS";
        case CouplingDataType::FORCES:
            return "FORCES";
        case CouplingDataType::TORQUES:
            return "TORQUES";
    }
    return "UNKNOWN";
}

std::string ChPreciceAdapter::GetCouplingDataTypeAsString(const std::string& mesh_name, const std::string& data_name) const {
    auto type = GetCouplingDataType(mesh_name, data_name);
    return GetCouplingDataTypeAsString(type);
}

int ChPreciceAdapter::GetCouplingMeshDimensions(const std::string& mesh_name) const {
    assert(m_participant_created);
    return m_participant->getMeshDimensions(mesh_name);
}

int ChPreciceAdapter::GetCouplingDataDimensions(const std::string& mesh_name, const std::string& data_name) const {
    assert(m_participant_created);
    return m_participant->getDataDimensions(mesh_name, data_name);
}

double ChPreciceAdapter::GetMaxTimeStepSize() const {
    return m_participant->getMaxTimeStepSize();
}

const std::string& ChPreciceAdapter::GetParticipantName() const {
    assert(m_participant_created);
    return m_participant_name;
}

std::vector<std::string> ChPreciceAdapter::GetCouplingMeshNames() const {
    assert(m_participant_created);

    std::vector<std::string> mesh_names;
    for (const auto& imap : m_coupling_meshes)
        mesh_names.push_back(imap.first);
    return mesh_names;
}

std::vector<std::string> ChPreciceAdapter::GetReadDataNamesOnMesh(const std::string& mesh_name) const {
    assert(m_participant_created);
    auto it = m_data_read.find(mesh_name);
    if (it == m_data_read.end())
        return {};  // no read data on this mesh
    return it->second;
}

std::vector<std::string> ChPreciceAdapter::GetWriteDataNamesOnMesh(const std::string& mesh_name) const {
    assert(m_participant_created);
    auto it = m_data_write.find(mesh_name);
    if (it == m_data_write.end())
        return {};  // no write data on this mesh
    return it->second;
}

size_t ChPreciceAdapter::GetNumVertices(const std::string& mesh_name) {
    assert(m_participant_created);
    return m_coupling_meshes[mesh_name].vertex_ids.size();
}

// -----------------------------------------------------------------------------

bool ChPreciceAdapter::MustWriteInitialData() {
    assert(m_participant_created);
    return m_participant->requiresInitialData();
}

bool ChPreciceAdapter::IsCouplingOngoing() {
    assert(m_participant_created);
    return m_participant->isCouplingOngoing();
}

bool ChPreciceAdapter::IsTimeWindowComplete() {
    assert(m_participant_created);
    return m_participant->isTimeWindowComplete();
}

// -----------------------------------------------------------------------------

void ChPreciceAdapter::InitializeSimulation(int process_index, int process_size) {
    assert(!m_initialized);

    // Set prefix strings for verbose output
    m_prefix1 = "[" + m_participant_name + "] ";
    m_prefix2 = std::string(m_prefix1.size(), ' ');

    if (m_verbose)
        cout << m_prefix1 << "Initialization" << endl;

    // Disable output if not supported
    if (m_output_settings.format == ChOutput::Format::NONE)
        m_output = false;

    // Disable visualization if not supported; otherwise, create image directory as needed
#ifdef CHRONO_VSG
    if (!m_vis_settings.render)
        m_visualize = false;
    else if (m_vis_settings.write_images) {
        m_vis_settings.image_dir = m_output_dir + "/images";
        if (!CreateOutputDirectory(std::filesystem::path(m_vis_settings.image_dir))) {
            std::cerr << "\nERROR: Cannot create image output directory " << m_vis_settings.image_dir << std::endl;
            throw std::runtime_error("Could not create image output directory");
        }
    }
#else
    m_visualize = false;
#endif

    // Create the preCICE participant
    assert(m_participant == nullptr);
    m_participant = std::make_unique<precice::Participant>(m_participant_name, m_precice_config_filename, process_index, process_size);
    m_participant_created = true;

    // Check mesh and data consistency
    ProcessXML();

    // Check the requested coupling read time against the declared coupling scheme
    ValidateCouplingReadTime();

    // If this participant exchanges dynamic added mass, create and register the necessary data exchange meshes
    if (!m_AM_meshes.empty())
        RegisterMeshAM();

    // Initialize the concrete Chrono preCICE participant
    InitializeParticipant();

    // Write initial data if required
    if (m_participant->requiresInitialData()) {
        WriteData();
    }

    // Initialize the preCICE participant and set up connections to other participants
    m_participant->initialize();

    m_initialized = true;
}

void ChPreciceAdapter::RunSimulation() {
    assert(m_interfaces_created);
    assert(m_initialized);

    double time = 0;
    while (IsCouplingOngoing()) {
        // Write checkpoint if required
        WriteCheckpoint(time);

        // Agree on time step size
        double max_time_step = GetMaxTimeStepSize();
        double time_step = std::min(max_time_step, GetSolverTimeStep(max_time_step));

        // Read data, advance participant solver, write data, then advance preCICE coupling
        if (!m_AM_read_channels.empty())
            ReadDataAM();
        ReadData();

        // With a prescribed frame acceleration, set the effective gravity for this step
        if (m_frame_acc)
            ApplyFrameAcceleration(time);

        if (m_verbose)
            cout << m_prefix1 << "Advance from " << time << " by " << time_step << endl;
        AdvanceParticipant(time, time_step);

        if (!m_AM_write_channels.empty())
            WriteDataAM();
        WriteData();

        m_participant->advance(time_step);

        // Read checkpoint if required; if no checkpoint was read, advance time
        if (!ReadCheckpoint(time))
            time += time_step;
    }
}

void ChPreciceAdapter::FinalizeSimulation() {
    assert(m_initialized);

    if (m_verbose)
        cout << m_prefix1 << "Shutdown" << endl;
    FinalizeParticipant();
    m_participant->finalize();
}

// -----------------------------------------------------------------------------

void ChPreciceAdapter::ValidateCouplingReadTime() const {
    bool read_at_end = (m_coupling_read_time == CouplingReadTime::WINDOW_END);

    // Reading at the end of the window is valid only if, in every coupling scheme involving this participant, this
    // participant runs after its partner, i.e., it is listed as 'second' in a serial scheme. Without a serial
    // ordering, no participant is guaranteed to have produced data for the current window by the time another one
    // reads it. With several schemes (e.g., one per fluid participant coupled to a solid participant), all of them
    // must satisfy this condition, since the same read time applies to all data read by this participant.
    int num_schemes = 0;    // number of schemes involving this participant
    int num_second = 0;     // number of serial schemes in which this participant is listed as 'second'
    std::string offending;  // description of a scheme that does not allow reading at the end of the window
    for (const auto& scheme : m_coupling_schemes) {
        if (std::find(scheme.participants.begin(), scheme.participants.end(), m_participant_name) == scheme.participants.end())
            continue;
        num_schemes++;
        if (scheme.serial && scheme.second == m_participant_name) {
            num_second++;
        } else if (offending.empty()) {
            if (!scheme.serial)
                offending = "coupling-scheme:" + scheme.type + " (no serial ordering)";
            else
                offending = "coupling-scheme:" + scheme.type + " with '" + scheme.second + "' listed as 'second'";
        }
    }

    bool second_in_all = (num_schemes > 0 && num_second == num_schemes);

    if (read_at_end && !second_in_all) {
        cerr << "\nERROR: read_data_time = WINDOW_END is only valid for a participant listed as 'second' in a "
             << "serial coupling scheme (coupling-scheme:serial-explicit or coupling-scheme:serial-implicit), "
             << "in every scheme it is part of. ";
        if (num_schemes == 0)
            cerr << "Participant '" << m_participant_name << "' is not part of any coupling scheme in '" << m_precice_config_filename << "'.";
        else
            cerr << "Participant '" << m_participant_name << "' is part of " << offending << ".";
        cerr << " No data for the current time window is available to it." << endl;
        throw std::runtime_error("read_data_time = WINDOW_END is only valid for a participant listed as 'second' in all its serial schemes");
    }

    if (!read_at_end && second_in_all && m_verbose) {
        cout << m_prefix1 << "WARNING: this participant is 'second' in all its serial coupling schemes but reads "
             << "data at the start of the time window, so the data it consumes lags the other participants "
             << "by one window. Set 'read_data_time: WINDOW_END' to consume data produced in the current "
             << "window instead." << endl;
    }
}

// -----------------------------------------------------------------------------

void ChPreciceAdapter::ParseXML() {
    if (m_verbose)
        cout << "Parse preCICE XML configuration file `" << m_precice_config_filename << "'" << endl;

    // Read the XML file into a vector
    std::ifstream file(m_precice_config_filename);
    if (!file.good()) {
        cerr << "\nERROR: Cannot read preCICE configuration file: " + m_precice_config_filename << endl;
        throw std::runtime_error("Cannot read preCICE configuration file.");
    }
    std::vector<char> buffer((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
    buffer.push_back('\0');
    file.close();

    // Create the XML document and parse the buffer using the XML file parsing library
    auto xml_doc = chrono_types::make_unique<rapidxml::xml_document<>>();
    xml_doc->parse<0>(&buffer[0]);

    // Find the root node
    auto root_node = xml_doc->first_node("precice-configuration");
    if (!root_node) {
        cerr << "\nERROR: Invalid preCICE configuration file: " + m_precice_config_filename;
        cerr << ". Missing <precice-configuration> XML node" << endl;
        throw std::runtime_error("Invalid preCICE configuration file.");
    }

    // Loop over all nodes and extract defined meshes; check for meshes for added mass
    if (m_verbose)
        cout << "  Meshes and data" << endl;

    for (auto m_node = root_node->first_node(); m_node; m_node = m_node->next_sibling()) {
        if (std::string(m_node->name()) != "mesh")
            continue;

        std::string mesh_name = m_node->first_attribute("name")->value();
        if (m_verbose)
            cout << "    mesh: '" << mesh_name << "' | data: ";

        for (auto d_node = m_node->first_node(); d_node; d_node = d_node->next_sibling()) {
            if (std::string(d_node->name()) != "use-data")
                continue;

            std::string data_name = d_node->first_attribute("name")->value();
            if (m_verbose)
                cout << "'" << data_name << "' ";

            m_defined_meshes[mesh_name].push_back(data_name);
        }

        if (m_verbose)
            cout << endl;

        if (IsAddedMassMesh(mesh_name))
            m_use_added_mass = true;
    }

    // Loop over all nodes and extract participant information; check if any participant provides an added mass mesh
    if (m_verbose)
        cout << "  Participants" << endl;

    for (auto p_node = root_node->first_node(); p_node; p_node = p_node->next_sibling()) {
        if (std::string(p_node->name()) != "participant")
            continue;

        std::string participant_name = p_node->first_attribute("name")->value();
        if (m_verbose)
            cout << "    participant: '" << participant_name << "' | provides meshes: ";

        // Search through participant provide-mesh sub-nodes and check for dynamic added mass
        for (auto m_node = p_node->first_node(); m_node; m_node = m_node->next_sibling()) {
            if (std::string(m_node->name()) != "provide-mesh")
                continue;

            std::string mesh_name = m_node->first_attribute("name")->value();
            if (m_verbose)
                cout << "'" << mesh_name << "' ";

            if (m_use_added_mass && IsAddedMassMesh(mesh_name))
                m_use_dynamic_added_mass = true;
        }

        // Cache information from write-data and read-data participant sub-nodes
        MeshDataNames provided_meshes;
        for (auto d_node = p_node->first_node(); d_node; d_node = d_node->next_sibling()) {
            if (std::string(d_node->name()) != "write-data" && std::string(d_node->name()) != "read-data")
                continue;
            auto data_name = d_node->first_attribute("name")->value();
            auto mesh_name = d_node->first_attribute("mesh")->value();
            provided_meshes[mesh_name].push_back(data_name);
        }
        m_provided_meshes[participant_name] = provided_meshes;

        if (m_verbose)
            cout << endl;
    }

    // Loop over all nodes and extract all coupling schemes. A configuration with more than two participants declares
    // either several bi-coupling schemes (each with a 'participants' node listing 'first' and 'second') or a single
    // coupling-scheme:multi (with one 'participant' node per participant). A serial scheme runs its participants one
    // after the other within each time window, so the one listed as 'second' can consume data the 'first' produced in
    // the current window (see CouplingReadTime). The schemes involving this participant are only known once the
    // participant name is set; they are checked in ValidateCouplingReadTime.
    for (auto c_node = root_node->first_node(); c_node; c_node = c_node->next_sibling()) {
        std::string node_name(c_node->name());
        if (!StartsWith(node_name, "coupling-scheme:"))
            continue;

        CouplingSchemeInfo scheme;
        scheme.type = node_name.substr(std::string("coupling-scheme:").size());
        scheme.serial = StartsWith(scheme.type, "serial");

        if (auto p_node = c_node->first_node("participants")) {
            auto first_attr = p_node->first_attribute("first");
            auto second_attr = p_node->first_attribute("second");
            if (first_attr && second_attr) {
                scheme.first = first_attr->value();
                scheme.second = second_attr->value();
                scheme.participants = {scheme.first, scheme.second};
            }
        }
        for (auto p_node = c_node->first_node("participant"); p_node; p_node = p_node->next_sibling("participant")) {
            if (auto name_attr = p_node->first_attribute("name"))
                scheme.participants.push_back(name_attr->value());
        }

        m_coupling_schemes.push_back(scheme);
    }

    if (m_verbose) {
        cout << "  Coupling schemes" << endl;
        if (m_coupling_schemes.empty())
            cout << "    none declared" << endl;
        for (const auto& scheme : m_coupling_schemes) {
            cout << "    " << scheme.type << " | ";
            if (!scheme.first.empty())
                cout << "first: '" << scheme.first << "' | second: '" << scheme.second << "'" << endl;
            else {
                cout << "participants: ";
                for (const auto& name : scheme.participants)
                    cout << "'" << name << "' ";
                cout << endl;
            }
        }

        if (m_use_added_mass) {
            cout << "  Use added mass: YES ";
            cout << (m_use_dynamic_added_mass ? "(dynamic)" : "(static)") << endl;
        } else
            cout << "  Use added mass: NO" << endl;
    }
}

void ChPreciceAdapter::ProcessXML() {
    if (m_verbose)
        cout << m_prefix1 << "Check consistency with preCICE XML file ... ";

    auto provided_meshes = m_provided_meshes.find(m_participant_name);
    if (provided_meshes == m_provided_meshes.end()) {
        if (m_verbose)
            cout << "FAILED" << endl;
        cerr << "\nERROR: Participant '" << m_participant_name << "' is not defined in '" << m_precice_config_filename << "'" << endl;
        throw std::runtime_error("Participant not defined in preCICE configuration file");
    }

    // Check that participant has all provided meshes
    // Mark data on each mesh as used (referenced) or not
    for (const auto& mesh : provided_meshes->second) {
        const auto& mesh_name = mesh.first;
        const auto& data_names = mesh.second;

        // Collect the added mass meshes and data channels of this participant; these are not treated by the concrete
        // participant. Each data block on a mesh with the receiving (sending) prefix is an input (output) channel.
        if (IsAddedMassMesh(mesh_name)) {
            m_AM_meshes.push_back({mesh_name, {}});
            bool read = StartsWith(mesh_name, AM_mesh_prefix_read);
            for (const auto& data_name : data_names) {
                AddedMassChannel channel{m_AM_meshes.size() - 1, data_name, {}};
                if (read)
                    m_AM_read_channels.push_back(channel);
                else
                    m_AM_write_channels.push_back(channel);
            }
            continue;
        }

        // Check that the participant is configured to provide this mesh
        auto coupling_mesh = m_coupling_meshes.find(mesh_name);
        if (coupling_mesh == m_coupling_meshes.end()) {
            if (m_verbose)
                cout << "FAILED" << endl;
            cerr << "\nERROR: Participant '" << m_participant_name << "' does not specify mesh '" << mesh_name << "' marked as provided" << endl;
            throw std::runtime_error("Participant does not specify a required mesh");
        }

        // Mark data that is actually used/referenced in the preCICE configuration file
        for (const auto& data_name : data_names) {
            auto coupling_data = coupling_mesh->second.data.find(data_name);
            if (coupling_data != coupling_mesh->second.data.end())
                coupling_data->second.used = true;
        }
    }

    // A participant either receives added mass (from any number of sending participants) or sends added mass
    // (to a single receiving participant), but not both.
    if (!m_AM_read_channels.empty() && !m_AM_write_channels.empty()) {
        if (m_verbose)
            cout << "FAILED" << endl;
        cerr << "\nERROR: Participant '" << m_participant_name << "' both reads data on a '" << AM_mesh_prefix_read << "*' mesh and writes data on a '"
             << AM_mesh_prefix_write << "*' mesh. A participant can either receive or send added mass, but not both." << endl;
        throw std::runtime_error("Participant cannot both receive and send added mass");
    }
    if (m_AM_write_channels.size() > 1) {
        if (m_verbose)
            cout << "FAILED" << endl;
        cerr << "\nERROR: Participant '" << m_participant_name << "' writes " << m_AM_write_channels.size() << " added mass data blocks. "
             << "A participant that sends added mass must write exactly one data block on one '" << AM_mesh_prefix_write << "*' mesh." << endl;
        throw std::runtime_error("Participant writes more than one added mass data block");
    }

    if (m_verbose)
        cout << "OK" << endl;

    // Report information
    if (m_verbose) {
        cout << m_prefix1 << "Coupling meshes and data" << endl;
        for (auto& [mesh_name, mesh_info] : m_coupling_meshes) {
            cout << m_prefix2 << "mesh: '" << mesh_name << "'" << endl;
            for (auto& [data_name, data_info] : mesh_info.data) {
                cout << m_prefix2 << "  data: '" << data_name << "'" << endl;
                cout << m_prefix2 << "    type: " << GetCouplingDataTypeAsString(data_info.type) << endl;
                cout << m_prefix2 << "    used: " << data_info.used << endl;
            }
        }
        if (m_use_dynamic_added_mass) {
            cout << m_prefix1 << "Dynamic added mass" << endl;
            if (m_AM_read_channels.empty() && m_AM_write_channels.empty())
                cout << m_prefix2 << "  not exchanged by this participant" << endl;
            for (const auto& channel : m_AM_read_channels)
                cout << m_prefix2 << "  read:  '" << channel.data_name << "' on mesh '" << m_AM_meshes[channel.mesh_index].name << "'" << endl;
            for (const auto& channel : m_AM_write_channels)
                cout << m_prefix2 << "  write: '" << channel.data_name << "' on mesh '" << m_AM_meshes[channel.mesh_index].name << "'" << endl;
        }
    }
}

// -----------------------------------------------------------------------------

void ChPreciceAdapter::WriteData() {
    // Let the concrete class prepare write data
    if (m_verbose)
        cout << m_prefix1 << "Prepare write data" << endl;
    OnWriteData();

    std::string msg = m_prefix1 + "Write data\n";
    for (auto& [mesh_name, mesh_info] : m_coupling_meshes) {
        for (const auto& data_name : m_data_write[mesh_name]) {
            if (!GetCouplingDataUsed(mesh_name, data_name))
                continue;
            auto data_dim = std::to_string(GetCouplingDataDimensions(mesh_name, data_name));
            msg += m_prefix2 + mesh_name + ":" + data_name + " (" + data_dim + "," + GetCouplingDataTypeAsString(mesh_name, data_name) + ")\n";
            WriteDataBlock(mesh_name, data_name, mesh_info.data[data_name].values);
        }
        if (m_verbose)
            cout << msg;
    }
}

void ChPreciceAdapter::ReadData() {
    // Sample either at the beginning of the current time window or at its end. Note that the offset is
    // measured from the beginning of the current step and must span the remaining window, not the
    // negotiated solver step: a participant that sub-steps within a window would otherwise sample
    // part-way through it.
    double read_time = (m_coupling_read_time == CouplingReadTime::WINDOW_END) ? GetMaxTimeStepSize() : 0.0;

    std::string msg = m_prefix1 + "Read data\n";
    for (auto& [mesh_name, mesh_info] : m_coupling_meshes) {
        for (const auto& data_name : m_data_read[mesh_name]) {
            if (!GetCouplingDataUsed(mesh_name, data_name))
                continue;
            auto data_dim = std::to_string(GetCouplingDataDimensions(mesh_name, data_name));
            msg += m_prefix2 + mesh_name + ":" + data_name + " (" + data_dim + "," + GetCouplingDataTypeAsString(mesh_name, data_name) + ")\n";
            ReadDataBlock(mesh_name, data_name, read_time);
        }
        if (m_verbose)
            cout << msg;
    }

    // Let concrete class process read data
    if (m_verbose)
        cout << m_prefix1 << "Process read data" << endl;
    OnReadData();
}

void ChPreciceAdapter::WriteOutput(int frame, double time) {
    // Create the output DB if needed
    if (!m_output_db) {
        switch (m_output_settings.format) {
            case ChOutput::Format::ASCII:
                m_output_db = chrono_types::make_unique<ChOutputASCII>(m_output_dir, "mbs_results", m_output_settings.mode);
                break;
            case ChOutput::Format::CSV:
                m_output_db = chrono_types::make_unique<ChOutputCSV>(m_output_dir, "mbs_results");
                break;
            case ChOutput::Format::HDF5:
#ifdef CHRONO_HAS_HDF5
                m_output_db = chrono_types::make_unique<ChOutputHDF5>(m_output_dir, "mbs_results", m_output_settings.mode);
                break;
#else
                return;
#endif
            case ChOutput::Format::NONE:
                break;
        }
    }

    // Let the concrete participant write output
    OnWriteOutput(frame, time);
}

// -----------------------------------------------------------------------------

void ChPreciceAdapter::Output(double time) {
    static int output_frame = 0;
    if (m_output) {
        if (time >= output_frame / m_output_settings.fps) {
            WriteOutput(output_frame, time);
            output_frame++;
        }
    }
}

void ChPreciceAdapter::Render(double time) {
#ifdef CHRONO_VSG
    static int render_frame = 0;
    if (m_visualize && m_vis_settings.render && m_vsg->Run()) {
        if (time >= render_frame / m_vis_settings.render_fps) {
            m_vsg->Render();
            if (m_vis_settings.write_images) {
                std::ostringstream filename;
                filename << m_vis_settings.image_dir << "/img_" << std::setw(5) << std::setfill('0') << render_frame + 1 << "." << m_vis_settings.image_type;
                m_vsg->WriteImageToFile(filename.str());
            }
            render_frame++;
        }
    }
#endif
}

// -----------------------------------------------------------------------------

void ChPreciceAdapter::SetDataBlock(const std::string& mesh_name, const std::string& data_name, const std::vector<double>& data) {
    auto it_mesh = m_coupling_meshes.find(mesh_name);
    assert(it_mesh != m_coupling_meshes.end());
    auto& mesh_info = it_mesh->second.data;

    auto it_data = mesh_info.find(data_name);
    assert(it_data != mesh_info.end());
    it_data->second.values = data;
}

void ChPreciceAdapter::WriteDataBlock(const std::string& mesh_name, const std::string& data_name) {
    const auto& vertex_ids = m_coupling_meshes[mesh_name].vertex_ids;
    const auto& data_info = m_coupling_meshes[mesh_name].data[data_name];
    m_participant->writeData(mesh_name, data_name, vertex_ids, data_info.values);
}

void ChPreciceAdapter::WriteDataBlock(const std::string& mesh_name, const std::string& data_name, const std::vector<double>& data) {
    SetDataBlock(mesh_name, data_name, data);
    WriteDataBlock(mesh_name, data_name);
}

void ChPreciceAdapter::ReadDataBlock(const std::string& mesh_name, const std::string& data_name, double relative_read_time) {
    const auto& vertex_ids = m_coupling_meshes[mesh_name].vertex_ids;
    auto& data_info = m_coupling_meshes[mesh_name].data[data_name];
    m_participant->readData(mesh_name, data_name, vertex_ids, relative_read_time, data_info.values);
}

const std::vector<double>& ChPreciceAdapter::GetDataBlock(const std::string& mesh_name, const std::string& data_name) const {
    auto it_mesh = m_coupling_meshes.find(mesh_name);
    assert(it_mesh != m_coupling_meshes.end());
    auto& mesh_info = it_mesh->second.data;

    auto it_data = mesh_info.find(data_name);
    assert(it_data != mesh_info.end());
    return it_data->second.values;
}

const std::vector<double>& ChPreciceAdapter::ReadDataBlock(const std::string& mesh_name, const std::string& data_name) {
    ReadDataBlock(mesh_name, data_name, 0);
    return GetDataBlock(mesh_name, data_name);
}

// -----------------------------------------------------------------------------

bool ChPreciceAdapter::WriteCheckpoint(double time) {
    assert(m_participant_created);
    if (m_participant->requiresWritingCheckpoint()) {
        if (m_verbose)
            cout << m_prefix1 << "Write checkpoint at time = " << time << endl;
        OnWriteCheckpoint(time);
        return true;
    }
    return false;
}

bool ChPreciceAdapter::ReadCheckpoint(double time) {
    assert(m_participant_created);
    if (m_participant->requiresReadingCheckpoint()) {
        if (m_verbose)
            cout << m_prefix1 << "Read checkpoint for time = " << time << endl;
        OnReadCheckpoint(time);
        return true;
    }
    return false;
}

// -----------------------------------------------------------------------------

std::vector<double> ChPreciceAdapter::SetVerticesToData(const std::vector<ChVector2d>& vertices) {
    std::vector<double> data;
    data.reserve(vertices.size() * 2);
    for (const auto& v : vertices) {
        data.push_back(v.x());
        data.push_back(v.y());
    }
    return data;
}

std::vector<double> ChPreciceAdapter::SetVerticesToData(const std::vector<ChVector3d>& vertices) {
    std::vector<double> data;
    data.reserve(vertices.size() * 3);
    for (const auto& v : vertices) {
        data.push_back(v.x());
        data.push_back(v.y());
        data.push_back(v.z());
    }
    return data;
}

// -----------------------------------------------------------------------------

std::vector<ChVector3d> ChPreciceAdapter::ReadPoints(const std::string& filename) {
    // Open input file stream
    std::ifstream ifile;
    std::string line;
    try {
        ifile.exceptions(std::ios::failbit | std::ios::badbit | std::ios::eofbit);
        ifile.open(filename);
    } catch (const std::exception&) {
        cerr << "\nERROR: Cannot open input file '" << filename << "'" << endl;
        throw std::invalid_argument("Cannot open input file");
    }

    // Read number of points
    std::getline(ifile, line);
    std::istringstream iss(line);
    size_t num_points;
    iss >> num_points;

    // Read points
    std::vector<ChVector3d> points;
    for (size_t i = 0; i < num_points; i++) {
        std::getline(ifile, line);
        std::istringstream jss(line);
        double x, y, z;
        jss >> x >> y >> z;
        points.push_back(ChVector3d(x, y, z));
    }

    return points;
}

// -----------------------------------------------------------------------------

size_t ChPreciceAdapter::GetNumFsiBodies() const {
    if (m_AM_meshes.empty())
        return 0;

    cerr << "\nERROR: GetNumFsiBodies must be implemented by a participant that exchanges dynamic added mass." << endl;
    throw std::runtime_error("GetNumFsiBodies must be implemented by a participant that exchanges dynamic added mass");
}

void ChPreciceAdapter::RegisterMeshAM() {
    size_t num_bodies = GetNumFsiBodies();
    ChAssertAlways(num_bodies > 0);
    size_t num_vertices = 36 * num_bodies;

    std::vector<double> coords(3 * num_vertices);
    for (size_t i_body = 0; i_body < num_bodies; i_body++) {
        for (size_t i_row = 0; i_row < 6; i_row++) {
            for (size_t i_col = 0; i_col < 6; i_col++) {
                size_t i_vertex = i_body * 36 + i_row * 6 + i_col;
                coords[3 * i_vertex + 0] = i_body;
                coords[3 * i_vertex + 1] = i_row;
                coords[3 * i_vertex + 2] = i_col;
            }
        }
    }

    // Register the same pseudo-mesh vertices on every added mass mesh provided by this participant
    for (auto& mesh : m_AM_meshes) {
        mesh.vertex_ids.resize(num_vertices);
        m_participant->setMeshVertices(mesh.name, coords, mesh.vertex_ids);
    }

    // Allocate the data vectors for all channels; each entry of an added mass block is a scalar
    for (auto* channels : {&m_AM_read_channels, &m_AM_write_channels}) {
        for (auto& channel : *channels) {
            const auto& mesh_name = m_AM_meshes[channel.mesh_index].name;
            if (m_participant->getDataDimensions(mesh_name, channel.data_name) != 1) {
                cerr << "\nERROR: Added mass data '" << channel.data_name << "' on mesh '" << mesh_name << "' must be scalar data." << endl;
                throw std::runtime_error("Added mass data must be scalar data");
            }
            channel.values.resize(num_vertices);
        }
    }
}

void ChPreciceAdapter::OnReadDataAM(const std::vector<ChMatrix66d>& blocks) {
    if (!m_AM_read_channels.empty()) {
        cerr << "\nERROR: OnReadDataAM not implemented." << endl;
        throw std::runtime_error("OnReadDataAM not implemented");
    }
}

void ChPreciceAdapter::OnWriteDataAM(std::vector<ChMatrix66d>& blocks) {
    if (!m_AM_write_channels.empty()) {
        cerr << "\nERROR: OnWriteDataAM not implemented." << endl;
        throw std::runtime_error("OnWriteDataAM not implemented");
    }
}

void ChPreciceAdapter::ReadDataAM() {
    if (m_verbose)
        cout << m_prefix1 << "Read AM data" << endl;

    // Sample at the same point in the time window as the other read data, so that the added-mass
    // coefficients and the forces evaluated with them refer to the same instant.
    double read_time = (m_coupling_read_time == CouplingReadTime::WINDOW_END) ? GetMaxTimeStepSize() : 0.0;

    // Sum the increments received from all input channels (one per participant sending added mass)
    size_t num_bodies = GetNumFsiBodies();
    std::vector<ChMatrix66d> blocks(num_bodies, ChMatrix66d::Zero());

    for (auto& channel : m_AM_read_channels) {
        const auto& mesh = m_AM_meshes[channel.mesh_index];
        m_participant->readData(mesh.name, channel.data_name, mesh.vertex_ids, read_time, channel.values);
        if (m_verbose)
            cout << m_prefix2 << "data: '" << channel.data_name << "' on mesh '" << mesh.name << "'" << endl;

        int i = 0;
        for (size_t i_body = 0; i_body < num_bodies; i_body++) {
            for (size_t i_row = 0; i_row < 6; i_row++) {
                for (size_t i_col = 0; i_col < 6; i_col++) {
                    blocks[i_body](i_row, i_col) += channel.values[i++];
                }
            }
        }
    }

    OnReadDataAM(blocks);
}

void ChPreciceAdapter::WriteDataAM() {
    if (m_verbose)
        cout << m_prefix1 << "Write AM data" << endl;

    size_t num_bodies = GetNumFsiBodies();
    std::vector<ChMatrix66d> blocks(num_bodies, ChMatrix66d::Zero());

    OnWriteDataAM(blocks);

    assert(m_AM_write_channels.size() == 1);
    auto& channel = m_AM_write_channels[0];
    const auto& mesh = m_AM_meshes[channel.mesh_index];

    int i = 0;
    for (size_t i_body = 0; i_body < num_bodies; i_body++) {
        for (size_t i_row = 0; i_row < 6; i_row++) {
            for (size_t i_col = 0; i_col < 6; i_col++) {
                channel.values[i++] = blocks[i_body](i_row, i_col);
            }
        }
    }

    m_participant->writeData(mesh.name, channel.data_name, mesh.vertex_ids, channel.values);
}

}  // end namespace ch_precice
}  // namespace chrono
