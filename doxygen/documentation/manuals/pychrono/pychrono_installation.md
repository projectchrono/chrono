Install PyChrono {#pychrono_installation}
==========================

There are two options for installing PyChrono on your computer. 
The first one uses a prebuilt conda packages and is the recommended way. 
The second one is for users who need to build the full library from the C++ source.


## A) Install precompiled Python modules

We provide precompiled PyChrono modules that can be installed in Python in a single step. PyChrono modules are available both for the latest released code, as well as for the latest version of the code in the git *main* branch.  Conda packages are made available for Linux, Windows and MacOS, and for different versions of Python3.

![Anaconda-Server Badge](https://anaconda.org/projectchrono/pychrono/badges/latest_release_date.svg)
![Anaconda-Server Badge](https://anaconda.org/projectchrono/pychrono/badges/platforms.svg)
![Anaconda-Server Badge](https://anaconda.org/projectchrono/pychrono/badges/license.svg)
![Anaconda-Server Badge](https://anaconda.org/projectchrono/pychrono/badges/downloads.svg)

To install a PyChrono conda module, do the following:

1. Install the [Anaconda](https://www.anaconda.com/download/) Python distribution. <br>

2. We strongly recommend using a dedicated conda environment and installing the desired Python distribution, necessary dependencies, and PyChrono package under that environment.

   To create a `chrono` environment with Python 3.12, use:

   ```
   conda create -n chrono python=3.12
   ```   
   Then activate that environment:
   ```
   conda activate chrono
   ```
   so that all subsequent conda commands occur within that environment.

3. Decide which version of the Chrono code you want: the latest development code or a release. The [PyChrono Anaconda Repository](https://anaconda.org/projectchrono/pychrono/files) lists the available packages under three labels:
   - `main`: packages built from the Chrono development code (the git *main* branch). Their version is the upcoming Chrono version followed by `.dev` and the number of commits in the history of the commit they were built from, e.g. `11.0.0.dev20346`, and their build string ends with the commit hash, e.g. `py312h98ab86c_gabd95a69b4`.
   - `release`: packages built from a Chrono release, with the release version, e.g. `10.0.0`.
   - `prerelease`: packages built from a Chrono pre-release, e.g. `11.0.0beta2` for the pre-release `11.0.0-beta.2`.

   The packages for each platform are in their own folder (`linux-64`, `linux-aarch64`, `win-64`, `osx-arm64`), and the build string starts with the Python version (`py312` for Python 3.12). conda picks the package that matches your platform and Python version.

4. Install the PyChrono conda package. We recommend the latest development code, which has the latest features and bug fixes:

   ```
   conda install projectchrono::pychrono -c conda-forge
   ```

   To install the latest release instead, run

   ```
   conda install projectchrono/label/release::pychrono -c conda-forge
   ```

   and use `projectchrono/label/prerelease` in the same way for the latest pre-release. To install a specific version, add it to the package name, for example:

   ```
   conda install projectchrono/label/release::pychrono=10.0.0 -c conda-forge
   conda install projectchrono::pychrono=11.0.0.dev20346 -c conda-forge
   ```

<div class="ce-warning">
cascade, vsg3d and ROS modules are not yet available in the conda version of PyChrono. To use them you might need to "Build Python modules from the C++ API"
</div>




## B) Build Python modules from the C++ API

Advanced users that use the entire Chrono C++ API can build PyChrono from scratch. 
This is the preferred way to have the most updated PyChrono, but it is more complicated.
Do this:

1. install [the Chrono API](@ref tutorial_install_chrono) with C++ source code and build it,
2. install [Python](http://www.python.org) (only Python version 3.2 or greater is supported). 
   Or, if you have hard disk space, better install a full stack like [Anaconda](https://www.anaconda.com/download/)
3. build the PyChrono module, following [these instructions](@ref module_python_installation)

<div class="ce-info">
**AMD GPUs (ROCm):** If your machine has AMD Instinct or Radeon GPUs and you use **PyTorch ROCm** (or another ROCm ML stack) alongside Chrono, you can still build **CPU PyChrono** without the NVIDIA CUDA toolkit. See the repository file **`docs/README_AMD_GPU.md`** for workflows (CPU vs HIP/FSI), **Eigen3** / **SWIG** prerequisites, and **`ROCR_VISIBLE_DEVICES`** on multi-GPU hosts.
</div>

<div class="ce-warning">
When building PyChrono from the C++ source, the PYTHONPATH environment variable must be edited to include the path to the bin/ directory in the Chrono build tree.
For example:
```
export PYTHONPATH=$HOME/chrono_build/bin
```
</div>

## Tips

<div class="ce-info">
We suggest you use a specialized IDE editor that nicely handles the Python language (syntax highlighting, intellisense, etc.). 
The default IDE installed with most Python distributions is IDLE which is sufficient only for simpler tasks. 
Our best pick is **Spyder**, the IDE that comes together with the [Anaconda](https://www.anaconda.com/download/) Python distribution. 
Other free options are [Visual Studio Code](https://code.visualstudio.com/) or the [Python add-on for Visual Studio](https://marketplace.visualstudio.com/items?itemName=ms-python.python).
</div>


