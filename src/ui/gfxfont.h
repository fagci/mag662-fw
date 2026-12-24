#ifndef _GFXFONT_H_
#define _GFXFONT_H_

// to use fonts w/o cleanup
#define PROGMEM

#include <stdint.h>

typedef struct {           // Data stored PER GLYPH
  // Resident bitmaps are below 1K; dimensions/advance <=15, offsets -16..15.
  uint32_t bitmapOffset : 10;
  uint32_t width : 4, height : 4;
  uint32_t xAdvance : 4;
  int32_t xOffset : 5, yOffset : 5;
} GFXglyph;

typedef struct {       // Data stored for FONT AS A WHOLE:
  uint8_t *bitmap;     // Glyph bitmaps, concatenated
  GFXglyph *glyph;     // Glyph array
  uint8_t first, last; // ASCII extents
  uint8_t yAdvance;    // Newline distance (y axis)
} GFXfont;

#endif // _GFXFONT_H_
