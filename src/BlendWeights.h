#pragma once

// How linear blend skinning (LBSModel.h) gets its weights from the handles. The ARAP variants have none.
// Neither is better for every character: see "Comparing ARAP with LBS" in the README.
enum class BlendWeights {
    Bounded,   // bounded biharmonic weights: smooth everywhere, also at a handle's edge
    Harmonic,  // harmonic weights: they fall off faster beside a handle, with a kink at its edge
};
