# SPDX-License-Identifier: MIT
# Enable Chrono::Modal for component mode synthesis (CMS).
# Eigenvalue solvers and bundled Spectra are provided by Chrono core.

ENV CMAKE_OPTIONS="${CMAKE_OPTIONS} \
    -DCH_ENABLE_MODULE_MODAL=ON"
