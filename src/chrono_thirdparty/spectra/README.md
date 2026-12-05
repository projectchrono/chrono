Spectra
=======

Header-only C++ library for large-scale eigenvalue problems, built on Eigen.

- Upstream: https://github.com/yixuan/spectra (documentation at https://spectralib.org)
- Version: 1.2.0 (tag `v1.2.0`, commit `6841bcbacaa0f0a8446210314e682057a084be4e`)
- License: Mozilla Public License 2.0 (see `LICENSE`)

This directory holds an unmodified copy of the upstream `include/Spectra` directory and of the upstream `LICENSE`
file. Chrono uses it privately, in the implementation of `ChGeneralizedEigenSolverLanczos`. No installed Chrono
header includes it, so Spectra is needed only to build Chrono and is not installed.

To update, replace the `Spectra` directory with the `include/Spectra` directory of a new upstream release and update
the version above.
