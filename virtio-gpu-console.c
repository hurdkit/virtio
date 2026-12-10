/* virtio-gpu console-client display backend (plan Stage B, Option B).
 *
 * A loadable console-client module (driver name "virtio_gpu", file
 * virtio_gpu.so.<version> in the console module dir) implementing
 * display_ops against a virtio-gpu scanout resource, alongside the
 * stock vga/fb backends.  No console-client core changes: text VT
 * rendering, scrollback and switching are reused wholesale; this
 * module only supplies pixels.
 *
 * Mode comes from GET_DISPLAY_INFO (device config), not multiboot
 * framebuffer params.  Glyphs are blitted from the same BDF font fb.c
 * uses into the DMA backing store; `update` issues
 * TRANSFER_TO_HOST_2D + RESOURCE_FLUSH for the dirty rect accumulated
 * since the last update (full frame on scroll/resize/clear).
 *
 * Lifetime: the scanout resource stays created+attached for the
 * module's life (start..fini); the backing is never detached while
 * the display is registered.  All display_ops calls are serialized
 * by the console client (display.h synchronization note), so no
 * locking is needed here beyond the device layer's own. */

#include <argp.h>
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <hurd/console.h>

#include "driver.h"
#include "bdf.h"

#include "virtio-gpu.h"

/* The device engine (virtio-gpu-dev.c) references these globals; the
   harness binary defines them, the loadable module must define its
   own or dlopen fails with an undefined symbol before the driver
   lookup even runs.  Verbose stays off in module context (no CLI). */
int vgpu_verbose;
int vgpu_force_takeover;

/* Cell size in pixels: the fb backend's fixed 8x16 BDF cell.  The
   virtio font is the same vga-system.bdf the fb backend loads. */
#define VGPU_FONT_W 8
#define VGPU_FONT_H 16
#ifndef DEFAULT_VGA_FONT_DIR
#define DEFAULT_VGA_FONT_DIR "/usr/share/hurd/"
#endif
#define VGPU_FONT_FILE DEFAULT_VGA_FONT_DIR "vga-system.bdf"

/* B8G8R8X8 pixel pack (blue in low byte), matching the harness format. */
#define VGPU_PX(r, g, b) \
  ((uint32_t) (b) | ((uint32_t) (g) << 8) | ((uint32_t) (r) << 16))

static const uint32_t vgpu_ansi_colour[8] = {
  0x000000, 0xaa0000, 0x00aa00, 0xaa5500,
  0x0000aa, 0x00aaaa, 0xaaaaaa, 0xaaaaaa
};
static const uint32_t vgpu_ansi_colour_bold[8] = {
  0x555555, 0xff5555, 0x55ff55, 0xffff55,
  0x5555ff, 0x55ffff, 0xff55ff, 0xffffff
};

/* One recorded cell: what the backing pixels at this position
   represent.  Lets the cursor block be restored exactly and keeps
   scroll consistent without a client repaint. */
struct vgpu_refcell {
  wchar_t chr;
  uint32_t fg, bg;          /* 0xRRGGBB */
  int used;
};

struct vgpu_display {
  struct vgpu *gpu;
  bdf_font_t font;
  /* Per-instance options parsed in init(), consumed in start().
     Stored on the handle (not file statics): the framework inits all
     drivers before starting any, so statics would let a second
     instance overwrite the first's slot/font. */
  const char *opt_font_file;
  const char *opt_device_slot;
  uint32_t cols, rows;      /* physical text matrix: gpu pixels / cell */
  /* Virtual-console size as reported by set_dimension (clamped to the
     physical matrix).  Writes/scrolls bound against this, not the
     physical size, so a smaller vcon never renders outside its area. */
  uint32_t vcols, vrows;
  /* Per-cell record over the physical matrix, indexed
     [row * cols + col]: what each backing cell represents, so the
     cursor block can be restored and scroll stays consistent
     without needing a client repaint.  fg/bg are 0xRRGGBB. */
  struct vgpu_refcell *refmatrix;
  uint32_t cur_col, cur_row;
  int cur_visible;
  int cursor_drawn;         /* cursor block currently inverted on screen */
  /* Dirty pixel rect since last update (device coordinates).
     dirty_valid distinguishes "nothing dirty" from a rect genuinely
     starting at (0,0); dirty_full means the whole frame. */
  int dirty_valid;
  int dirty_full;
  uint32_t dirty_x0, dirty_y0, dirty_x1, dirty_y1; /* x1/y1 exclusive */
};

static unsigned char vgpu_question_mark[32] = {
  0x7E, 0xC3, 0x99, 0x99, 0xF9, 0xF3, 0xF3, 0xE7,
  0xFF, 0xE7, 0xE7, 0x7E, 0, 0, 0, 0
};
static struct bdf_glyph vgpu_qmark = {
  .name = "missing",
  .encoding = 0,
  .internal_encoding = 0,
  .bbox = { 8, 12, 0, 0 },
  .bitmap = vgpu_question_mark,
};

static struct bdf_glyph *
vgpu_find_glyph (bdf_font_t font, int ch)
{
  struct bdf_glyph *gl = bdf_find_glyph (font, ch, 0);

  if (!gl)
    gl = bdf_find_glyph (font, -1, ch);
  return gl ?: &vgpu_qmark;
}

static void
vgpu_mark_dirty (struct vgpu_display *d, uint32_t x0, uint32_t y0,
                 uint32_t x1, uint32_t y1)
{
  if (d->dirty_full)
    return;
  if (x1 <= x0 || y1 <= y0)
    return;
  if (!d->dirty_valid)
    {
      d->dirty_valid = 1;
      d->dirty_x0 = x0; d->dirty_y0 = y0;
      d->dirty_x1 = x1; d->dirty_y1 = y1;
    }
  else
    {
      if (x0 < d->dirty_x0) d->dirty_x0 = x0;
      if (y0 < d->dirty_y0) d->dirty_y0 = y0;
      if (x1 > d->dirty_x1) d->dirty_x1 = x1;
      if (y1 > d->dirty_y1) d->dirty_y1 = y1;
    }
}

static void
vgpu_clear_dirty (struct vgpu_display *d)
{
  d->dirty_valid = 0;
  d->dirty_full = 0;
  d->dirty_x0 = d->dirty_y0 = d->dirty_x1 = d->dirty_y1 = 0;
}

static void
vgpu_mark_cell_dirty (struct vgpu_display *d, uint32_t col, uint32_t row)
{
  vgpu_mark_dirty (d, col * VGPU_FONT_W, row * VGPU_FONT_H,
                   (col + 1) * VGPU_FONT_W, (row + 1) * VGPU_FONT_H);
}

static void
vgpu_blit_cell (struct vgpu_display *d, uint32_t col, uint32_t row,
                int ch, uint32_t fg, uint32_t bg)
{
  struct bdf_glyph *gl = vgpu_find_glyph (d->font, ch);
  uint32_t *fb = d->gpu->fb;
  uint32_t stride_px = d->gpu->stride / 4;
  uint32_t x0 = col * VGPU_FONT_W, y0 = row * VGPU_FONT_H;
  int row_bytes = (gl->bbox.width + 7) / 8;
  int w, h;

  for (h = 0; h < VGPU_FONT_H; h++)
    {
      const uint8_t *rowp = NULL;
      uint32_t *dst;

      if (h < gl->bbox.height && gl->bitmap)
        rowp = gl->bitmap + (size_t) h * row_bytes;
      /* Row offset must advance with h: y0 is the cell top (first
         pixel row) of the FONT_H-tall cell, each glyph row is one
         backing-scanline below the previous.  (An earlier version
         omitted +h and every row overwrote pixel row 0, so text
         rendered as its blank top row.) */
      dst = fb + (y0 + h) * stride_px + x0;

      /* Fetch each pixel bit across the row bytes (MSB-first per
         BDF).  Glyphs wider than the cell (e.g. 16px unifont CJK in
         an 8px cell) show their leftmost columns; narrower glyphs
         pad with background.  Reading only byte 0 (the old code)
         garbled wide glyphs. */
      for (w = 0; w < VGPU_FONT_W; w++)
        {
          int ink = 0;

          if (rowp && w < gl->bbox.width)
            ink = (rowp[w >> 3] >> (7 - (w & 7))) & 1;
          dst[w] = ink ? fg : bg;
        }
    }
}

static void
vgpu_hide_cursor (struct vgpu_display *d)
{
  struct vgpu_refcell *rc;

  if (!d->cursor_drawn || !d->refmatrix)
    return;
  if (d->cur_row >= d->rows || d->cur_col >= d->cols)
    {
      d->cursor_drawn = 0;
      return;
    }
  rc = &d->refmatrix[d->cur_row * d->cols + d->cur_col];
  if (rc->used)
    vgpu_blit_cell (d, d->cur_col, d->cur_row, (int) rc->chr,
                    VGPU_PX((rc->fg >> 16) & 0xff, (rc->fg >> 8) & 0xff,
                            rc->fg & 0xff),
                    VGPU_PX((rc->bg >> 16) & 0xff, (rc->bg >> 8) & 0xff,
                            rc->bg & 0xff));
  else
    vgpu_blit_cell (d, d->cur_col, d->cur_row, ' ',
                    VGPU_PX((vgpu_ansi_colour[7] >> 16) & 0xff,
                            (vgpu_ansi_colour[7] >> 8) & 0xff,
                            vgpu_ansi_colour[7] & 0xff),
                    VGPU_PX(0, 0, 0));
  vgpu_mark_cell_dirty (d, d->cur_col, d->cur_row);
  d->cursor_drawn = 0;
}

static void
vgpu_draw_cursor (struct vgpu_display *d)
{
  if (d->cursor_drawn || !d->cur_visible || !d->refmatrix)
    return;
  if (d->cur_row >= d->vrows || d->cur_col >= d->vcols)
    return;
  /* Inverted block: swap fg/bg of the recorded cell (fb.c XORs a
     glyph instead; inversion reads the same and needs no glyph). */
  {
    struct vgpu_refcell *rc =
      &d->refmatrix[d->cur_row * d->cols + d->cur_col];
    int ch = rc->used ? (int) rc->chr : ' ';
    uint32_t fg = rc->used ? rc->bg : 0x000000;
    uint32_t bg = rc->used ? rc->fg : vgpu_ansi_colour[7];

    vgpu_blit_cell (d, d->cur_col, d->cur_row, ch,
                    VGPU_PX((fg >> 16) & 0xff, (fg >> 8) & 0xff,
                            fg & 0xff),
                    VGPU_PX((bg >> 16) & 0xff, (bg >> 8) & 0xff,
                            bg & 0xff));
  }
  vgpu_mark_cell_dirty (d, d->cur_col, d->cur_row);
  d->cursor_drawn = 1;
}

static error_t
vgpu_disp_set_cursor_pos (void *handle, uint32_t col, uint32_t row)
{
  struct vgpu_display *d = handle;

  /* Restore the old cell first, then record and redraw at the new
     position (deferred to update for the visible effect, but the
     backing is updated here so a following update presents both). */
  vgpu_hide_cursor (d);
  d->cur_col = col;
  d->cur_row = row;
  vgpu_draw_cursor (d);
  return 0;
}

static error_t
vgpu_disp_set_cursor_status (void *handle, uint32_t state)
{
  struct vgpu_display *d = handle;

  d->cur_visible = !!state;
  if (state)
    vgpu_draw_cursor (d);
  else
    vgpu_hide_cursor (d);
  return 0;
}

static error_t
vgpu_disp_scroll (void *handle, int delta)
{
  struct vgpu_display *d = handle;
  struct vgpu *g = d->gpu;
  int lines = delta < 0 ? -delta : delta;
  size_t bytes_per_line = (size_t) g->stride * VGPU_FONT_H;
  size_t block;

  if (lines <= 0 || (uint32_t) lines > d->vrows)
    return ENOTSUP;
  if (g->queue_poisoned)
    return EIO;

  /* Hide the cursor first: the memmove below would otherwise smear
     the inverted block across the scrolled rows. */
  vgpu_hide_cursor (d);
  if (delta > 0)
    {
      block = bytes_per_line * (d->vrows - (uint32_t) lines);
      memmove (g->fb, (uint8_t *) g->fb + bytes_per_line * lines, block);
    }
  else
    {
      block = bytes_per_line * (d->vrows - (uint32_t) lines);
      memmove ((uint8_t *) g->fb + bytes_per_line * lines, g->fb, block);
    }
  /* Scroll the refmatrix in lockstep with the pixels (physical
     cols stride; vcon rows are the scrolled region).  Only the
     vacated rows are zeroed: for delta>0 the bottom lines, for
     delta<0 the top lines.  (Zeroing both unconditionally would
     erase the record of valid content at the bottom after a
     down-scroll, blanking those cells on cursor restore.) */
  if (d->refmatrix)
    {
      size_t row_cells = (size_t) d->cols;
      size_t move_cells = row_cells * (d->vrows - (uint32_t) lines);

      if (delta > 0)
        {
          memmove (d->refmatrix,
                   d->refmatrix + row_cells * lines,
                   move_cells * sizeof (struct vgpu_refcell));
          memset (d->refmatrix + move_cells, 0,
                  row_cells * lines * sizeof (struct vgpu_refcell));
        }
      else
        {
          memmove (d->refmatrix + row_cells * lines,
                   d->refmatrix,
                   move_cells * sizeof (struct vgpu_refcell));
          memset (d->refmatrix, 0,
                  row_cells * lines * sizeof (struct vgpu_refcell));
        }
    }
  /* Freed lines are filled by the following write calls (display.h);
     present everything on update to cover the vacated rows. */
  d->dirty_full = 1;
  return 0;
}

static error_t
vgpu_disp_clear (void *handle, size_t length, uint32_t col, uint32_t row)
{
  struct vgpu_display *d = handle;
  size_t i;

  /* No scarce resources to free (glyphs are memory-resident); the
     cells are repainted by the following writes.  Mark the region
     dirty so a clear without a following write (should not happen
     per display.h) still presents.  Hide the cursor first for the
     same reason as write(): clearing under the inverted block would
     leave its pixels behind. */
  vgpu_hide_cursor (d);
  for (i = 0; i < length; i++)
    {
      uint32_t c = col + (uint32_t) i;
      uint32_t r = row + c / (d->vcols ? d->vcols : 1);
      c %= (d->vcols ? d->vcols : 1);
      if (r < d->vrows)
        {
          vgpu_mark_cell_dirty (d, c, r);
          if (d->refmatrix)
            memset (&d->refmatrix[r * d->cols + c], 0,
                    sizeof (struct vgpu_refcell));
        }
    }
  return 0;
}

static error_t
vgpu_disp_write (void *handle, conchar_t *str, size_t length,
                 uint32_t col, uint32_t row)
{
  struct vgpu_display *d = handle;
  size_t i;

  /* Writing under the cursor would leave the inverted block's pixels
     under the new glyph.  Hide first (restores the cell from the
     refmatrix); update() redraws it at the (possibly new) position. */
  vgpu_hide_cursor (d);
  for (i = 0; i < length; i++)
    {
      uint32_t fg, bg;
      wchar_t raw = str[i].chr;
      wchar_t ch;

      /* Continuation cells (second half of a double-width char) share
         the previous cell: the console matrix already advanced col
         for the char, and the continuation entry must not consume
         another column or blit a stray glyph.  Skip blitting but
         still advance i (loop) without moving col/row. */
      if (raw & CONS_WCHAR_CONTINUED)
        continue;
      ch = raw & CONS_WCHAR_MASK;

      if (col >= d->vcols)
        {
          col = 0;
          row++;
          if (row >= d->vrows)
            break;
        }
      if (row >= d->vrows)
        break;

      if (str[i].attr.reversed || str[i].attr.concealed)
        {
          fg = vgpu_ansi_colour[str[i].attr.bgcol];
          bg = vgpu_ansi_colour[str[i].attr.fgcol];
        }
      else
        {
          fg = (str[i].attr.intensity == CONS_ATTR_INTENSITY_BOLD)
                 ? vgpu_ansi_colour_bold[str[i].attr.fgcol]
                 : vgpu_ansi_colour[str[i].attr.fgcol];
          bg = vgpu_ansi_colour[str[i].attr.bgcol];
          if (str[i].attr.intensity == CONS_ATTR_INTENSITY_DIM)
            fg = vgpu_ansi_colour[CONS_COLOR_BLACK];
        }
      if (str[i].attr.underlined)
        {
          /* No underline rendering in the MVP font path; bold is the
             closest available emphasis. */
          fg = vgpu_ansi_colour_bold[str[i].attr.fgcol];
        }

      vgpu_blit_cell (d, col, row, (int) ch, VGPU_PX((fg >> 16) & 0xff,
                                                     (fg >> 8) & 0xff,
                                                     fg & 0xff),
                      VGPU_PX((bg >> 16) & 0xff, (bg >> 8) & 0xff,
                              bg & 0xff));
      if (d->refmatrix)
        {
          struct vgpu_refcell *rc =
            &d->refmatrix[row * d->cols + col];

          rc->chr = ch;
          rc->fg = fg;
          rc->bg = bg;
          rc->used = 1;
        }
      vgpu_mark_cell_dirty (d, col, row);
      col++;
    }
  return 0;
}

static error_t
vgpu_disp_update (void *handle)
{
  struct vgpu_display *d = handle;
  struct virtio_gpu_rect rect;
  error_t err;

  /* The client hides the cursor around writes (our write/scroll do
     the same); redraw it here so the presented frame is complete.
     draw marks its cell dirty, which the paths below then present. */
  vgpu_draw_cursor (d);

  if (d->dirty_full)
    {
      err = vgpu_dev_present (d->gpu);
      vgpu_clear_dirty (d);
      return err;
    }
  if (!d->dirty_valid)
    return 0;

  rect.x = d->dirty_x0;
  rect.y = d->dirty_y0;
  rect.width = d->dirty_x1 - d->dirty_x0;
  rect.height = d->dirty_y1 - d->dirty_y0;
  err = vgpu_dev_present_rect (d->gpu, &rect);
  vgpu_clear_dirty (d);
  return err;
}

static error_t
vgpu_disp_flash (void *handle)
{
  (void) handle;
  return 0;
}

static error_t
vgpu_disp_set_dimension (void *handle, unsigned int width,
                         unsigned int height)
{
  struct vgpu_display *d = handle;

  /* The console client picks a vcon size within the physical matrix;
     the backing mode is fixed at scanout setup.  Store the clamped
     size: writes/scrolls/clears bound against vcols/vrows so a vcon
     smaller than the physical matrix never renders outside its area,
     and a larger request clips to the matrix.  Full repaint follows
     (the client rewrites the whole new screen). */
  d->vcols = width > d->cols ? d->cols : width;
  d->vrows = height > d->rows ? d->rows : height;
  if (d->vcols == 0)
    d->vcols = d->cols;
  if (d->vrows == 0)
    d->vrows = d->rows;
  /* Clear the backing so a shrunken vcon leaves no ghost text in the
     clipped-away margin: the client rewrites only the new screen
     area, never the margin outside it.  The refmatrix goes with it. */
  memset (d->gpu->fb, 0, d->gpu->fb_bytes);
  if (d->refmatrix)
    memset (d->refmatrix, 0,
            (size_t) d->cols * d->rows * sizeof (struct vgpu_refcell));
  d->cursor_drawn = 0;
  d->dirty_full = 1;
  return 0;
}

static error_t
vgpu_disp_set_mousecursor_pos (void *handle, float x, float y)
{
  (void) handle; (void) x; (void) y;
  return 0; /* no mouse cursor in the MVP */
}

static error_t
vgpu_disp_set_mousecursor_status (void *handle, int status)
{
  (void) handle; (void) status;
  return 0;
}

static struct display_ops vgpu_display_ops = {
  .set_cursor_pos = vgpu_disp_set_cursor_pos,
  .set_cursor_status = vgpu_disp_set_cursor_status,
  .scroll = vgpu_disp_scroll,
  .clear = vgpu_disp_clear,
  .write = vgpu_disp_write,
  .update = vgpu_disp_update,
  .flash = vgpu_disp_flash,
  .deprecated = NULL,
  .set_dimension = vgpu_disp_set_dimension,
  .set_mousecursor_pos = vgpu_disp_set_mousecursor_pos,
  .set_mousecursor_status = vgpu_disp_set_mousecursor_status,
};

/* --- driver_ops (module entry points) --- */

/* Long-only options need their own keys (argp passes positionals with
   ARGP_KEY_ARG=0, so 0 cannot be an option key).  `--device` must NOT
   take the short `-d` key: the console framework's own command line
   uses `-d <next-driver>` after this module's name, and a short `-d`
   option here would swallow the next driver's name as the slot
   override (observed: override="pc_kbd" -> ENODEV).  Long-only keeps
   the framework's `-d` untouched; unknown short keys surface as
   EINVAL, which init tolerates per the vga precedent. */
#define OPT_DEVICE 1000
#define OPT_FONT   1001

static const struct argp_option vgpu_driver_options[] = {
  {"font", OPT_FONT, "FILE", 0, "BDF font file (default vga-system.bdf)"},
  {"device", OPT_DEVICE, "SLOT", 0,
   "virtio-gpu PCI slot (default first match)"},
  {0}
};

/* Parse context passed as argp's input: the per-instance handle plus
   the position out-param (vga.c passes only the latter; we need both
   so options land on the right instance when the framework inits
   several drivers before starting any). */
struct vgpu_parse_ctx {
  struct vgpu_display *d;
  int *pos;
};

static error_t
vgpu_driver_parse_opt (int key, char *arg, struct argp_state *state)
{
  struct vgpu_parse_ctx *ctx = (struct vgpu_parse_ctx *) state->input;

  switch (key)
    {
    case OPT_FONT: ctx->d->opt_font_file = arg; break;
    case OPT_DEVICE: ctx->d->opt_device_slot = arg; break;
    case ARGP_KEY_END:
      break;
    default:
      return ARGP_ERR_UNKNOWN;
    }

  *ctx->pos = state->next;
  return 0;
}

static struct argp vgpu_driver_argp = {
  vgpu_driver_options, vgpu_driver_parse_opt, 0,
  "virtio-gpu console display driver"
};

/* The driver framework dlsyms `driver_<name>_ops`; the module name is
   "virtio_gpu", so the symbol is driver_virtio_gpu_ops. */
struct driver_ops driver_virtio_gpu_ops;

static error_t
vgpu_driver_init (void **handle, int no_exit,
                  int argc, char *argv[], int *next)
{
  struct vgpu_display *d;
  struct vgpu_parse_ctx ctx;
  int pos = 1;
  error_t err;

  d = calloc (1, sizeof *d);
  if (!d)
    return ENOMEM;
  d->gpu = calloc (1, sizeof *d->gpu);
  if (!d->gpu)
    {
      free (d);
      return ENOMEM;
    }
  ctx.d = d;
  ctx.pos = &pos;
  err = argp_parse (&vgpu_driver_argp, argc, argv,
                    ARGP_IN_ORDER | ARGP_NO_EXIT | ARGP_SILENT, 0, &ctx);
  *next += pos - 1;
  /* Tolerate EINVAL exactly like vga.c: the framework passes the rest
     of the console command line (starting with the next driver's -d),
     which is not ours to parse.  Our own --font/--device options, when
     present before that point, have already been consumed. */
  if (err && err != EINVAL)
    {
      free (d->gpu);
      free (d);
      if (!no_exit)
        exit (1);
      return err;
    }

  *handle = d;
  return 0;
}

static error_t
vgpu_driver_start (void *handle)
{
  struct vgpu_display *d = handle;
  FILE *font_file;
  error_t err;

  /* Device bring-up is deferred to start() per the driver_ops
     contract (init must not allocate hardware resources).  Claim
     arbitration applies: EBUSY surfaces as a module load failure,
     leaving the incumbent driver untouched. */
  err = vgpu_dev_init (d->gpu, d->opt_device_slot);
  if (err)
    {
      fprintf (stderr, "virtio-gpu-console: device init failed: %s\n",
               strerror (err));
      /* Route through fail_device (not a bare return): it frees the
         handle, and its teardown/quiesce are no-ops on a device that
         never came up (flags clear, irq never installed). */
      goto fail_device;
    }
  err = vgpu_dev_get_display_info (d->gpu);
  if (err)
    {
      fprintf (stderr, "virtio-gpu-console: display info failed: %s\n",
               strerror (err));
      goto fail_device;
    }
  err = vgpu_dev_scanout_setup (d->gpu);
  if (err)
    {
      fprintf (stderr, "virtio-gpu-console: scanout setup failed: %s\n",
               strerror (err));
      goto fail_device;
    }

  font_file = fopen (d->opt_font_file ?: VGPU_FONT_FILE, "r");
  if (!font_file)
    {
      err = errno ?: ENOSYS;
      fprintf (stderr, "virtio-gpu-console: font open failed: %s\n",
               strerror (err));
      goto fail_device;
    }
  err = bdf_read (font_file, &d->font, NULL);
  fclose (font_file);
  if (err)
    {
      fprintf (stderr, "virtio-gpu-console: font read failed (%d)\n", err);
      err = ENOSYS;
      goto fail_device;
    }
  bdf_sort_glyphs (d->font);

  d->cols = d->gpu->width / VGPU_FONT_W;
  d->rows = d->gpu->height / VGPU_FONT_H;
  if (d->cols == 0 || d->rows == 0)
    {
      err = ENODEV;
      goto fail_font;
    }
  /* Until set_dimension reports otherwise the vcon fills the matrix. */
  d->vcols = d->cols;
  d->vrows = d->rows;
  d->refmatrix = calloc ((size_t) d->cols * d->rows,
                         sizeof (struct vgpu_refcell));
  if (!d->refmatrix)
    {
      err = ENOMEM;
      goto fail_font;
    }

  /* Clear the backing to black and present once so the console
     starts from a known blank screen. */
  memset (d->gpu->fb, 0, d->gpu->fb_bytes);
  d->dirty_full = 1;
  err = vgpu_disp_update (d);
  if (err)
    goto fail_font;

  err = driver_add_display (&vgpu_display_ops, d);
  if (err)
    goto fail_font;
  return 0;

fail_font:
  free (d->refmatrix);
  d->refmatrix = NULL;
  bdf_destroy (d->font);
  d->font = NULL;
fail_device:
  vgpu_dev_teardown_resource (d->gpu);
  vgpu_dev_quiesce (d->gpu);
  /* The framework does not call fini() after a failed start()
     (driver_add frees the driver record and dlcloses), so free the
     handle here rather than leaking it per failed load attempt.
     DMA allocations are not freed (see virtio-gpu.h lifetime note):
     the device is quiesced above, and the kernel reclaims them. */
  free (d->gpu);
  free (d);
  return err;
}

static error_t
vgpu_driver_fini (void *handle, int force)
{
  struct vgpu_display *d = handle;

  (void) force;
  driver_remove_display (&vgpu_display_ops, d);
  vgpu_dev_teardown_resource (d->gpu);
  vgpu_dev_quiesce (d->gpu);
  bdf_destroy (d->font);
  free (d->refmatrix);
  free (d->gpu);
  free (d);
  return 0;
}

/* The framework looks up driver_virtio_gpu_ops by module name. */
struct driver_ops driver_virtio_gpu_ops = {
  .init = vgpu_driver_init,
  .start = vgpu_driver_start,
  .fini = vgpu_driver_fini,
  .save_status = NULL,
  .restore_status = NULL,
};
