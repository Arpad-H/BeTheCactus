#pragma once

#include <cstdint>
#include <string>
#include <vector>

// Writes an RGB image (3 bytes per pixel, rows from top to bottom) as a PNG file; false if it cannot.
bool writePng(const std::string& utf8Path, int width, int height, const std::vector<uint8_t>& rgb);
