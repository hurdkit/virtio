/* Deterministic test-pattern rendering into the framebuffer backing.
   Harness-only (virtio-gpu binary): the console module blits its own
   glyphs and does not use this file. */

#include <stdint.h>
#include <string.h>

#include "virtio-gpu.h"

/* B8G8R8X8 byte order in memory: blue, green, red, unused. */
#define GPU_PXRA(b, g, r) \
  ((uint32_t) (b) | ((uint32_t) (g) << 8) | ((uint32_t) (r) << 16))

/* Fill the whole frame with a deterministic pattern: a solid background,
   a centered contrasting rectangle, diagonal stripes in each quadrant,
   and a one-pixel white border.  Every pixel is a pure function of its
   coordinates, so a screendump can be checked pixel-exactly. */
void
vgpu_render_test_pattern (struct vgpu *g)
{
  uint32_t x, y;

  if (!g->fb || g->fb_bytes == 0 || g->stride == 0)
    return;
  for (y = 0; y < g->height; y++)
    {
      uint32_t *row = (uint32_t *) ((uint8_t *) g->fb + (size_t) y * g->stride);
      for (x = 0; x < g->width; x++)
        {
          uint32_t px;
          int border = (x == 0 || y == 0 || x + 1 == g->width
                        || y + 1 == g->height);
          int center = (x >= g->width / 4 && x < 3 * g->width / 4
                        && y >= g->height / 4 && y < 3 * g->height / 4);
          int stripe = ((x + y) % 64) < 8;

          if (border)
            px = GPU_PXRA (0xff, 0xff, 0xff);
          else if (center)
            px = GPU_PXRA (0x00, 0x80, 0xff);
          else if (stripe)
            px = GPU_PXRA (0x00, 0xff, 0x00);
          else
            px = GPU_PXRA (0x10, 0x10, 0x40);
          row[x] = px;
        }
    }
}
