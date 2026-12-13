#pragma once

#include <cstdint>
#include <vector>

// A framebuffer that is not on the screen, with the window's antialiasing, whose image can be read back.
// --film draws into it, because a hidden window has no pixels of its own.
class OffscreenTarget {
public:
    OffscreenTarget(int width, int height, int samples);
    ~OffscreenTarget();
    OffscreenTarget(const OffscreenTarget&) = delete;
    OffscreenTarget& operator=(const OffscreenTarget&) = delete;

    bool complete() const { return m_Complete; }
    void bind() const;  // everything is drawn into it from now on
    // The image drawn so far: RGB, rows from top to bottom. Afterwards this target is bound again.
    std::vector<uint8_t> pixels() const;

private:
    int m_Width, m_Height;
    unsigned int m_Framebuffer = 0, m_Color = 0, m_Depth = 0;  // multisampled
    unsigned int m_Resolved = 0, m_ResolvedColor = 0;          // one sample per pixel, to read from
    bool m_Complete = false;
};
