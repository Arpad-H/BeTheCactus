#include <GL/glew.h>

#include "OffscreenTarget.h"

#include <algorithm>

OffscreenTarget::OffscreenTarget(int width, int height, int samples) : m_Width(width), m_Height(height) {
    GLint most = 0;
    glGetIntegerv(GL_MAX_SAMPLES, &most);
    samples = std::min(samples, static_cast<int>(most));

    glGenFramebuffers(1, &m_Framebuffer);
    glBindFramebuffer(GL_FRAMEBUFFER, m_Framebuffer);
    glGenRenderbuffers(1, &m_Color);
    glBindRenderbuffer(GL_RENDERBUFFER, m_Color);
    glRenderbufferStorageMultisample(GL_RENDERBUFFER, samples, GL_RGBA8, width, height);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, m_Color);
    glGenRenderbuffers(1, &m_Depth);
    glBindRenderbuffer(GL_RENDERBUFFER, m_Depth);
    glRenderbufferStorageMultisample(GL_RENDERBUFFER, samples, GL_DEPTH24_STENCIL8, width, height);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, m_Depth);
    m_Complete = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;

    glGenFramebuffers(1, &m_Resolved);
    glBindFramebuffer(GL_FRAMEBUFFER, m_Resolved);
    glGenRenderbuffers(1, &m_ResolvedColor);
    glBindRenderbuffer(GL_RENDERBUFFER, m_ResolvedColor);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_RGBA8, width, height);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, m_ResolvedColor);
    m_Complete = m_Complete && glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
    glBindRenderbuffer(GL_RENDERBUFFER, 0);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

OffscreenTarget::~OffscreenTarget() {
    glDeleteFramebuffers(1, &m_Framebuffer);
    glDeleteFramebuffers(1, &m_Resolved);
    glDeleteRenderbuffers(1, &m_Color);
    glDeleteRenderbuffers(1, &m_Depth);
    glDeleteRenderbuffers(1, &m_ResolvedColor);
}

void OffscreenTarget::bind() const { glBindFramebuffer(GL_FRAMEBUFFER, m_Framebuffer); }

std::vector<uint8_t> OffscreenTarget::pixels() const {
    glBindFramebuffer(GL_READ_FRAMEBUFFER, m_Framebuffer);
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, m_Resolved);
    glBlitFramebuffer(0, 0, m_Width, m_Height, 0, 0, m_Width, m_Height, GL_COLOR_BUFFER_BIT, GL_NEAREST);
    glBindFramebuffer(GL_READ_FRAMEBUFFER, m_Resolved);
    const std::size_t row = static_cast<std::size_t>(m_Width) * 3;
    std::vector<uint8_t> flipped(row * m_Height), image(flipped.size());
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(0, 0, m_Width, m_Height, GL_RGB, GL_UNSIGNED_BYTE, flipped.data());
    for (int y = 0; y < m_Height; ++y)
        std::copy_n(flipped.begin() + static_cast<std::ptrdiff_t>(row * y), row,
                    image.begin() + static_cast<std::ptrdiff_t>(row * (m_Height - 1 - y)));
    bind();
    return image;
}
