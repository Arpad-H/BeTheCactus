## Getting started

To build and run the project on Ubuntu, execute the following commands in your terminal:

```bash
mkdir build
cd build
cmake ..
cmake --build .
./ARAP-Visualizer
```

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