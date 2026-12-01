## Getting started

All dependencies come from the `vcpkg` git submodule, which CMake uses as its toolchain, so clone with submodules:

```bash
git clone --recurse-submodules https://github.com/Arpad-H/ARAP_Visualizer
cd ARAP_Visualizer
# already cloned without submodules? run: git submodule update --init
```

The first configure builds every dependency from source (about 15 minutes on a 6-core laptop). Later configures reuse vcpkg's binary cache and take seconds. You need CMake 3.20 or newer and a C++20 compiler. On Linux, vcpkg may ask you to install some system packages (X11/OpenGL development headers) on the first run.

Always build the **Release** configuration: an unoptimized build makes the ARAP solvers 50–150× slower.

### Linux / macOS

```bash
cmake -S . -B build                  # CMAKE_BUILD_TYPE defaults to Release
cmake --build build --config Release -j
./build/ARAP-Visualizer
```

### Windows (Visual Studio 2022 or newer)

```powershell
cmake -S . -B build
cmake --build build --config Release
.\build\Release\ARAP-Visualizer.exe
```

The Visual Studio generator ignores `CMAKE_BUILD_TYPE`: without `--config Release`, `cmake --build` produces an unoptimized Debug build.

The program finds the `assets/` folder from any working directory: the build records the source tree's `assets/` path, and an `assets/` folder next to the executable also works. To use a different folder, set the `ARAP_ASSET_DIR` environment variable.

## Different ARAP classes

The ```EigenARAPModel``` class is our custom ARAP implementation without any additional libraries (excpet Eigen and some standard c++ stuff). 
The ```SRARAPDeformer``` implements an ARAP variant for smooth rotation.
The ```ARAPModel``` class is our reference ARAP implementation using ```libigl```. 

## How to use the project

You can select different rendering styles from the menu.
When left clicking on (or close to a vertex), you can select it and by clicking on another position right after, you can move it there.
Pressing 'r' clears the state and moves everything back to the original position.

Further, the used ARAP variant can be specified in this way ```./ARAP-Visalizer arap``` with ```arap``` being the libgl test implementation, ```eigen``` being our implementation, ```sr``` being the smooth rotation ARAP variant and ```ae``` being the additional edges ARAP variant. IMPORTANT NOTE: when nothing is specified, it will default to ```arap```.

There is also an evaluation mode, which can be triggered by running ```./ARAP-Visualizer --eval```. It prints the RMSE and max error between the ground truth implementation and our implemenation and saves two output frames. The graphical interface is disabled in this mode.

You can further add a ```--no-gt``` flag to compute execution time, volume preservation, isometric error (change in edge length) and conformal error (angle preservation) between the gt mesh and the deformed mesh.

## Credits
3D Models were taken from this repository: https://github.com/brown-cs-224/ARAP-Stencil