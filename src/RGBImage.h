//
// Created by quint on 12/8/2025.
//

#ifndef ARAP_VISUALIZER_RGBIMAGE_H
#define ARAP_VISUALIZER_RGBIMAGE_H


#include <iostream>
class Color;

class RGBImage
{
public:
    RGBImage( unsigned int Width, unsigned Height);
    ~RGBImage();
    void setPixelColor( unsigned int x, unsigned int y, const Color& c);
    const Color& getPixelColor( unsigned int x, unsigned int y) const;
    bool saveToDisk( const char* Filename);
    unsigned int width() const;
    unsigned int height() const;
    static bool loadFromDisk( const char* Filename,  unsigned int& width,  unsigned int& height,  unsigned char*& data);
    static unsigned char convertColorChannel( float f);
protected:
    Color* m_Image;
    unsigned int m_Height;
    unsigned int m_Width;


};


#endif //ARAP_VISUALIZER_RGBIMAGE_H