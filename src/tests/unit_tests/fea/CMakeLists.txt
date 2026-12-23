set(TESTS
    utest_FEA_ANCFCable
    utest_FEA_ANCFbeam_3333
    utest_FEA_ANCFbeam_Twist
    utest_FEA_ANCFbeam_Orientation
    utest_FEA_IGABeam
    utest_FEA_ANCFShell_Iso
    utest_FEA_ANCFShell_Ort
    utest_FEA_ANCFShell_OrtGrav
    utest_FEA_ANCFshell_Orientation
    utest_FEA_ANCFshell_Layers
    utest_FEA_EASBrickIso
    utest_FEA_EASBrickIso_Grav
    utest_FEA_EASBrickMooneyR_Grav
    utest_FEA_ANCFConstraints
    utest_FEA_ANCFContact
    utest_FEA_ANCF_PreIntPlate
    utest_FEA_ANCF_Translation
    utest_FEA_compute_contact_mesh
    utest_FEA_beams_static
	utest_FEA_ANCFbeam_3243_Formulation
	utest_FEA_ANCFbeam_3333_Formulation
	utest_FEA_ANCFbeam_ShearFactors
	utest_FEA_ANCFshell_3423_Formulation
	utest_FEA_ANCFshell_3443_Formulation
	utest_FEA_ANCFshell_3833_Formulation
	utest_FEA_ANCFhexa_3843_Formulation
    utest_FEA_ANCFhexa_3813_9
    utest_FEA_ANCFhexa_3813_9_Orientation
    utest_FEA_node_accumulators
    utest_FEA_stiffness_matrix
    utest_FEA_ffrf
)

if(CH_ENABLE_MODULE_FEA_MULTIPHYSICS)
  set(TESTS ${TESTS}
    utest_FEA_domain_deformation
  )
endif()

if(CH_ENABLE_MODULE_PARDISO_MKL)
  set(TESTS ${TESTS}
    utest_FEA_constraints
  )
endif()

set(LIBS Chrono_core)
if(CH_ENABLE_MODULE_PARDISO_MKL)
    list(APPEND LIBS Chrono_pardisomkl)
endif()

message(STATUS "Add unit test programs for FEA module")
build_utests(YES "${TESTS}" "fea" "${LIBS}")
