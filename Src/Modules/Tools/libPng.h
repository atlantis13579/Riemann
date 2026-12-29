
#pragma once

// https://github.com/miloyip/svpng

#include <algorithm>
#include <cmath>
#include <stdio.h>
#include <float.h>
#include <vector>

class LibPNG
{
private:
    static void svpng(FILE* fp, unsigned int w, unsigned int h, const unsigned char* img, int alpha)
    {
        static const unsigned t[] = { 0, 0x1db71064, 0x3b6e20c8, 0x26d930ac, 0x76dc4190, 0x6b6b51f4, 0x4db26158, 0x5005713c,
        /* CRC32 Table */    0xedb88320, 0xf00f9344, 0xd6d6a3e8, 0xcb61b38c, 0x9b64c2b0, 0x86d3d2d4, 0xa00ae278, 0xbdbdf21c };
        unsigned int a = 1;
        unsigned int b = 0;
        unsigned int c = 0;
        const unsigned int p = w * (alpha ? 4u : 3u) + 1u;
        unsigned int i = 0;
    #define SVPNG_PUT(u) fputc(u, fp)
    #define SVPNG_U8A(ua, l) for (i = 0; i < l; i++) \
    { \
        SVPNG_PUT((ua)[i]); \
    }
    #define SVPNG_U32(u) do { \
        SVPNG_PUT((u) >> 24); \
        SVPNG_PUT(((u) >> 16) & 255); \
        SVPNG_PUT(((u) >> 8) & 255); \
        SVPNG_PUT((u) & 255); \
    } while(0)
    #define SVPNG_U8C(u) do { \
        SVPNG_PUT(u); \
        c ^= (u); \
        c = (c >> 4) ^ t[c & 15]; \
        c = (c >> 4) ^ t[c & 15]; \
    } while(0)
    #define SVPNG_U8AC(ua, l) for (i = 0; i < l; i++) \
    { \
        SVPNG_U8C((ua)[i]); \
    }
    #define SVPNG_U16LC(u) do { \
        SVPNG_U8C((u) & 255); \
        SVPNG_U8C(((u) >> 8) & 255); \
    } while(0)
    #define SVPNG_U32C(u) do { \
        SVPNG_U8C((u) >> 24); \
        SVPNG_U8C(((u) >> 16) & 255); \
        SVPNG_U8C(((u) >> 8) & 255); \
        SVPNG_U8C((u) & 255); \
    } while(0)
    #define SVPNG_U8ADLER(u) do { \
        SVPNG_U8C(u); \
        a = (a + (u)) % 65521; \
        b = (b + a) % 65521; \
    } while(0)
    #define SVPNG_BEGIN(s, l) do { \
        SVPNG_U32(l); \
        c = ~0U; \
        SVPNG_U8AC(s, 4); \
    } while(0)
    #define SVPNG_END() SVPNG_U32(~c)
        SVPNG_U8A("\x89PNG\r\n\32\n", 8);
        SVPNG_BEGIN("IHDR", 13);
        SVPNG_U32C(w);
        SVPNG_U32C(h);
        SVPNG_U8C(8);
        SVPNG_U8C(alpha ? 6 : 2);
        SVPNG_U8AC("\0\0\0", 3);
        SVPNG_END();

        const size_t totalRawBytes = (size_t)h * (size_t)p;
        const size_t maxBlockSize = 65535u;
        const size_t numBlocks = totalRawBytes == 0 ? 1u : (totalRawBytes + maxBlockSize - 1u) / maxBlockSize;
        const unsigned int idatSize = (unsigned int)(2u + numBlocks * 5u + totalRawBytes + 4u);

        SVPNG_BEGIN("IDAT", idatSize);
        SVPNG_U8AC("\x78\1", 2);

        size_t remaining = totalRawBytes;
        size_t blockRemaining = 0;
        for (unsigned int y = 0; y < h; ++y)
        {
            for (unsigned int col = 0; col < p; ++col)
            {
                if (blockRemaining == 0)
                {
                    const unsigned int chunkLen = (unsigned int)std::min(remaining, maxBlockSize);
                    const unsigned int isFinal = (remaining <= maxBlockSize) ? 1u : 0u;
                    SVPNG_U8C(isFinal);
                    SVPNG_U16LC(chunkLen);
                    SVPNG_U16LC(~chunkLen);
                    blockRemaining = chunkLen;
                }
                const unsigned char byteVal = (col == 0) ? 0u : *img++;
                SVPNG_U8ADLER(byteVal);
                --blockRemaining;
                --remaining;
            }
        }
        if (totalRawBytes == 0)
        {
            SVPNG_U8C(1u);
            SVPNG_U16LC(0u);
            SVPNG_U16LC(~0u);
        }

        SVPNG_U32C((b << 16) | a);
        SVPNG_END();
        SVPNG_BEGIN("IEND", 0);
        SVPNG_END();
    }

    inline static int toInt(float x)
    {
        if (!std::isfinite(x) || x <= 0.0f)
        {
            return 0;
        }
        if (x >= 1.0f)
        {
            return 255;
        }
        return int(x * 255.0f + 0.5f);
    }

public:
    static void WritePNG(const char* filename, float* ptr, int w, int h)
    {
        if (filename == nullptr || ptr == nullptr || w <= 0 || h <= 0)
        {
            return;
        }
        FILE* fp = fopen(filename, "wb");
        if (fp == nullptr)
        {
            return;
        }
        float fmin = FLT_MAX;
        float fmax = -FLT_MAX;
        const size_t pixelCount = (size_t)w * (size_t)h;
        for (size_t i = 0; i < pixelCount; ++i)
        {
            if (std::isfinite(ptr[i]))
            {
                if (ptr[i] > fmax)
                {
                    fmax = ptr[i];
                }
                if (ptr[i] < fmin)
                {
                    fmin = ptr[i];
                }
            }
        }
        const float range = fmax - fmin;
        std::vector<unsigned char> rgb;
        rgb.resize(pixelCount * 3u);
        for (size_t i = 0; i < pixelCount; ++i)
        {
            unsigned char* p = &rgb[3u * i];
            const float x = (std::isfinite(range) && range > 1.0e-12f && std::isfinite(ptr[i]))
                ? (ptr[i] - fmin) / range
                : 0.0f;
            const unsigned char v = (unsigned char)toInt(x);
            p[0] = v;
            p[1] = v;
            p[2] = v;
        }
        svpng(fp, (unsigned int)w, (unsigned int)h, &rgb[0], 0);
        fclose(fp);
    }

    static void WritePNG(const char* filename, unsigned char* rgb, int w, int h)
    {
        if (filename == nullptr || rgb == nullptr || w <= 0 || h <= 0)
        {
            return;
        }
        FILE* fp = fopen(filename, "wb");
        if (fp == nullptr)
        {
            return;
        }
        svpng(fp, (unsigned int)w, (unsigned int)h, rgb, 0);
        fclose(fp);
    }

    static void WritePNG(const char* filename, float* ptr, int w, int h, float fmin, float fmax)
    {
        if (filename == nullptr || ptr == nullptr || w <= 0 || h <= 0)
        {
            return;
        }
        FILE* fp = fopen(filename, "wb");
        if (fp == nullptr)
        {
            return;
        }
        const size_t pixelCount = (size_t)w * (size_t)h;
        const float range = fmax - fmin;
        std::vector<unsigned char> rgb;
        rgb.resize(pixelCount * 3u);
        for (size_t i = 0; i < pixelCount; ++i)
        {
            float x = ptr[i];
            if (!std::isfinite(x) || x <= fmin || range <= 1.0e-12f)
            {
                x = 0.0f;
            }
            else if (x >= fmax)
            {
                x = 1.0f;
            }
            else
            {
                x = (x - fmin) / range;
            }
            unsigned char* p = &rgb[3u * i];
            const unsigned char v = (unsigned char)toInt(x);
            p[0] = v;
            p[1] = v;
            p[2] = v;
        }
        svpng(fp, (unsigned int)w, (unsigned int)h, &rgb[0], 0);
        fclose(fp);
    }
};
