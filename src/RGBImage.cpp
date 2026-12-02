#include "RGBImage.h"
#include "Color.h"
#include "assert.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <fstream>


RGBImage::RGBImage(unsigned int Width, unsigned int Height) {
    m_Height = Height;
    m_Width = Width;
    m_Image = new Color[m_Width * m_Height];
}

RGBImage::~RGBImage() {
    delete[] this->m_Image;
}

void RGBImage::setPixelColor(unsigned int x, unsigned int y, const Color& c) {
    m_Image[m_Width * y + x] = c;

}

const Color& RGBImage::getPixelColor(unsigned int x, unsigned int y) const {
    return m_Image[m_Width * y + x];
}

unsigned int RGBImage::width() const {
    return m_Width;
}

unsigned int RGBImage::height() const {
    return m_Height;
}

// //modifizirte texture load funktion basierend auf Texture.cpp. laden von texturen ohne 
// erstellung von Texture objekten, Vor allem zum laden von sprites in imgui


unsigned char RGBImage::convertColorChannel(float v) {
    float f2 = std::fmax(0.0, std::fmin(1.0, v));
    return floor(f2 == 1.0 ? 255 : f2 * 256.0);
    //return v*255;

}

bool RGBImage::saveToDisk(const char* Filename) {

    FILE* file = fopen(Filename, "wb");
    if (file == nullptr) {
        std::cerr << "Fehler beim �ffnen der Datei zum Schreiben." << std::endl;
        return false;
    }

    // Little-endian byte of a 32-bit header field (explicit truncation instead of a narrowing conversion)
    auto byteOf = [](unsigned int v) { return static_cast<unsigned char>(v & 0xFFu); };

    // BMP-Dateiheader schreiben
    unsigned int fileSize = 54 + 3 * m_Width * m_Height;
    unsigned char fileHeader[14] = {
            'B', 'M',             // Dateityp (Bitmap)
            byteOf(fileSize), byteOf(fileSize >> 8), byteOf(fileSize >> 16), byteOf(fileSize >> 24), // Dateigr��e
            0, 0, 0, 0,           // Reserviert
            54, 0, 0, 0           // Offset zum Bild-Datenbereich
    };

    unsigned char infoHeader[40] = {
            40, 0, 0, 0,          // Info-Headergr��e
            byteOf(m_Width), byteOf(m_Width >> 8), byteOf(m_Width >> 16), byteOf(m_Width >> 24), // Bildbreite
            byteOf(-m_Height), byteOf(-m_Height >> 8), byteOf(-m_Height >> 16), byteOf(-m_Height >> 24), // Bildh�he
            1, 0,                // Farbebenen (immer 1)
            24, 0,               // Bittiefe (24-Bit RGB)
            0, 0, 0, 0,          // Keine Kompression
            0, 0, 0, 0,          // Bildgr��e (wird sp�ter berechnet)
            0, 0, 0, 0,          // X-Aufl�sung
            0, 0, 0, 0           // Y-Aufl�sung
    };

    // Bildgr��e im Header aktualisieren
    infoHeader[20] = 3 * m_Width;
    infoHeader[21] = 3 * m_Width >> 8;
    infoHeader[22] = 3 * m_Width >> 16;
    infoHeader[23] = 3 * m_Width >> 24;

    // Dateiheader und Info-Header in die Datei schreiben
    fwrite(fileHeader, 1, 14, file);
    fwrite(infoHeader, 1, 40, file);

    // Bildpixel in die Datei schreiben
    for (unsigned int y = 0; y < m_Height; y++) {
        for (unsigned int x = 0; x < m_Width; x++) {
            const Color& pixelColor = getPixelColor(x, y);
            unsigned char r = convertColorChannel(pixelColor.R);
            unsigned char g = convertColorChannel(pixelColor.G);
            unsigned char b = convertColorChannel(pixelColor.B);
            fputc(b, file);
            fputc(g, file);
            fputc(r, file);
        }
    }

    // Datei schlie�en
    fclose(file);
    return true;
}