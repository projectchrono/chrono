SET(TESTS
    pyutest_FEA_ffrf
)

set(LIBS Chrono_core)

MESSAGE(STATUS "Add PyChrono unit test programs for FEA module")
build_pyutests(YES "${TESTS}" "${LIBS}")
