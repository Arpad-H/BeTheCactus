#pragma once

#include <string>

// Headless preparation of character meshes (--mesh). Reports what the solver sees of a mesh: its
// vertices after joining equal positions, whether it is closed and in one piece, its size and the
// shape of its triangles (ARAP can spike at thin ones). Optionally remeshes it with even triangles
// or simplifies it (libigl's qslim), turns it about the vertical axis, scales it to a height and
// saves it with its vertices in solver order: vertex k of the saved file is solver vertex k, the id
// that binding files use. Its normals are smooth, except at edges sharper than 60 degrees. The input is a
// mesh file, or a shape file (.txt) that describes a body as blended spheres and capsules, which is meshed
// with marching cubes.
struct MeshToolOptions {
    std::string input;    // a mesh, or a shape file (.txt); a path, or a file name in the assets folder
    std::string output;   // save the result here (.obj); empty: only the report
    int vertices = 0;     // > 0: simplify to at most this many vertices (qslim, keeps detail, thin triangles)
    int remesh = 0;       // > 0: remesh with even triangles to about this many vertices (for driving)
    float turn = 0.0f;    // degrees about the vertical axis, +Z towards +X (90 turns a mesh facing -X to face +Z)
    float height = 0.0f;  // > 0: scale uniformly to this height, standing on y = 0, centred on the vertical axis
};

// Returns the exit code: 0, or 1 if the input cannot be read, it cannot be simplified or remeshed, or
// the output cannot be written or does not load back with the same vertices.
int runMeshTool(const MeshToolOptions& options);
