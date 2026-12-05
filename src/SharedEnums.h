//
// Created by quint on 1/8/2026.
//

#ifndef ARAP_VISUALIZER_SHAREDENUMS_H
#define ARAP_VISUALIZER_SHAREDENUMS_H
enum ShadingModel {
    FLAT,
    SHADED,
    NONE,
};
enum VertexSelectionMode {
    NOSELECTION,
    MOVABLE,
    LOCKED,
    DESELECT,
};
// Painting the motion-capture binding: what a box selection does to the vertices in the box.
enum class BindingTool {
    None,
    Assign,   // add them to the chosen group
    Lock,     // lock them
    Release,  // take them out of the groups and the locked set
    Pivot,    // the chosen group turns about their centre (one box, then the tool turns off)
};
#endif //ARAP_VISUALIZER_SHAREDENUMS_H