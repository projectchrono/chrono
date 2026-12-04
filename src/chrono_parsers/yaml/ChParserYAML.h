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

#ifndef CH_PARSER_YAML_H
#define CH_PARSER_YAML_H

#include "chrono_parsers/ChApiParsers.h"

#include "chrono/assets/ChVisualSystem.h"
#include "chrono/input_output/ChUtilsYAML.h"
#include "chrono/physics/ChSystem.h"

namespace chrono {
namespace parsers {

/// @addtogroup parsers_module
/// @{

/// Base class for all YAML parsers.
class ChApiParsers ChParserYAML {
  public:
    /// Type of a Chrono YAML specification file, as declared by its `type` key.
    /// `CUSTOM` marks a file that is not consumed by any of the Chrono YAML parsers but is instead read
    /// by application code. An unrecognized `type` value is also reported as `CUSTOM`, with a warning.
    enum class YamlFileType { MBS, SPH, TDPF, FSI, VEHICLE, WHEEL_RIG, TIRE_STATIC_RIG, CUSTOM };

    ChParserYAML();
    virtual ~ChParserYAML() {}

    /// Set verbose terminal output (default: false).
    void SetVerbose(bool verbose) { m_verbose = verbose; }

    /// Set root output directory (default: ".").
    /// The specified directory must exist. If run-time visualization images are saved, they are written to an `images`
    /// subdirectory, created here.
    virtual void SetOutputDir(const std::string& out_dir);

    /// Return the name of the YAML model.
    const std::string& GetName() const { return m_name; }

    // Output settings

    /// Return true if generating output.
    virtual bool OutputEnabled() const { return m_output_settings.format != ChOutput::Format::NONE; }

    /// Return all output settings.
    const ChOutput::Settings& GetOutputSettings() const { return m_output_settings; }

    /// Return the output type.
    ChOutput::Format GetOutputFormat() const { return m_output_settings.format; }

    /// Return the output mode.
    ChOutput::Mode GetOutputMode() const { return m_output_settings.mode; }

    /// Return the output frequency.
    virtual double GetOutputFPS() const { return m_output_settings.fps; }

    // Run-time visualization settings

    /// Return true if visualization is enabled.
    virtual bool VisualizationEnabled() const { return m_vis_settings.render; }

    /// Return all visualization settings.
    const ChVisualSystem::Settings& GetVisualizationSettings() const { return m_vis_settings; }

    double GetRenderFPS() const { return m_vis_settings.render_fps; }
    CameraVerticalDir GetCameraVerticalDir() const { return m_vis_settings.camera_vertical; }
    const ChVector3d& GetCameraLocation() const { return m_vis_settings.camera_location; }
    const ChVector3d& GetCameraTarget() const { return m_vis_settings.camera_target; }
    bool EnableShadows() const { return m_vis_settings.enable_shadows; }
    bool WriteImages() const { return m_vis_settings.write_images; }
    const std::string& GetImageDir() const { return m_vis_settings.image_dir; }

    // Prescribed frame acceleration

    /// Return the magnitude of the prescribed frame acceleration as a function of time (empty if none).
    /// A frame acceleration is specified in the optional `frame_acceleration` object of the `simulation` settings
    /// (MBS, SPH, and FSI simulation files).
    std::shared_ptr<ChFunction> GetFrameAcceleration() const { return m_frame_acc; }

    /// Return the direction of the prescribed frame acceleration.
    const ChVector3d& GetFrameAccelerationDirection() const { return m_frame_acc_dir; }

    /// Load simulation settings for this parser from the specified YAML node.
    /// This function reads settings common to all Chrono YAML parsers (run-time visualization and output).
    /// A derived class must also read any additional parser-specific simulation settings.
    virtual void LoadSimData(const YAML::Node& yaml);

    /// Write simulation output results at the current time.
    /// This base class implementation creates and initializes the output database. Derived classes must
    virtual void WriteOutput(int frame, double time);

    /// Peek in the specified YAML file and read the declared file type.
    /// Throws a runtime error if the file does not exist or does not contain a `type` key. An unrecognized
    /// `type` value is not an error: it is reported as YamlFileType::CUSTOM, with a warning.
    static YamlFileType ReadYamlFileType(const std::string& yaml_filename);

    // Common utility functions

    /// Generate output at the current frame.
    /// This function ensures that output occurs at the specified frequency.
    virtual void Output(double time);

    /// Render the current frame using the specified visual system if run-time visualization is available and enabled.
    /// Returns `false` if the visual system must shut down.
    /// This function ensures that frames are rendered at the specified frequency.
    /// If requested, snapshots are saved to disk.
    virtual bool Render(ChVisualSystem& vis, double time);

  protected:
    /// Print the name of the output file(s) generated by this parser.
    /// Called from SetOutputDir in verbose mode, if output is enabled. This base class implementation reports the
    /// single file written through the output DB. A derived class that generates different output files should
    /// override this function.
    virtual void PrintOutputFileInfo() const;

    /// Print the given label followed by the name of the output file with the specified stem.
    void PrintOutputFileName(const std::string& label, const std::string& file_stem) const;

    /// Read the optional prescribed frame acceleration from the given `simulation` YAML node.
    /// The `frame_acceleration` object provides a `direction` vector and a `function` (a ChFunction specification,
    /// with any angles in degrees) for the magnitude of the acceleration.
    void ReadFrameAcceleration(const YAML::Node& sim);

    /// Read the YAML file type from the given node.
    /// The value is matched case-insensitively against the recognized types. An unrecognized value is
    /// reported as YamlFileType::CUSTOM, with a warning naming the offending value.
    static YamlFileType ReadYamlFileType(const YAML::Node& a);

    std::string m_name;  ///< name of the YAML model
    bool m_verbose;      ///< verbose terminal output (default: false)
    bool m_use_degrees;  ///< all angles given in degrees (default: true)

    ChVisualSystem::Settings m_vis_settings;  ///< visualization settings

    ChOutput::Settings m_output_settings;   ///< output settings
    std::string m_output_dir;               ///< root output directory
    std::shared_ptr<ChOutput> m_output_db;  ///< output database

    ChYamlFileHandler m_file_handler;  ///< handler for data file paths

    ChVector3d m_frame_acc_dir;               ///< direction of the prescribed frame acceleration
    std::shared_ptr<ChFunction> m_frame_acc;  ///< magnitude of the prescribed frame acceleration (if any)
};

/// @} parsers_module

}  // end namespace parsers
}  // namespace chrono

#endif
