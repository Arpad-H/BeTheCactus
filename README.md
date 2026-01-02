## Getting started

To build and run the project on Ubuntu, execute the following commands in your terminal:

```bash
mkdir build
cd build
cmake ..
cmake --build .
./ARAP-Visualizer
```

## How to use the project

You can select different rendering styles from the menu.
When left clicking on (or close to a vertex), you can select it and by clicking on another position right after, you can move it there.
Pressing 'r' clears the state and moves everything back to the original position.

There is also an evaluation mode, which can be triggered by running ```./ARAP-Visualizer --eval```. It prints the RMSE and max error between the ground truth implementation and our implemenation.