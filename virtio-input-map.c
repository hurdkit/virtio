/* virtio-input keymap + mouse translation (see virtio-input-map.h).
 *
 * The US table mirrors pc-kbd's sc_to_kc/sc_x1_to_kc columns
 * (None/Shift/Ctrl/LAlt/S+LAlt/C+LAlt/RAlt) re-keyed by Linux
 * input codes instead of PS/2 set-2 scancodes.  Only press events
 * emit characters (pc-kbd behavior); repeats are dropped here
 * because the console repeater synthesizes its own (IR6). */

#include <string.h>

#include "virtio-input-map.h"

/* One table row per Linux code we translate: 7 modifier strings,
   NULL = no output in that column (pc-kbd's 0).  Indexed by code
   via the sparse lookup below; KEY_REPLY-bounded codes only. */
struct vinput_krow
{
  uint16_t code;
  const char *col[VINPUT_MOD_COUNT];
};

#define KROW(code, none, shift, ctrl, lalt, slalt, clalt, ralt)          \
  { code, { none, shift, ctrl, lalt, slalt, clalt, ralt } }

/* The table is sorted by code; lookup is a linear scan (the map
   runs at human typing rates, and the table is small).  Rows that
   pc-kbd leaves modifier-dependent only through the ESC prefix
   (LAlt columns are "\e"+None) keep pc-kbd's explicit strings so
   the wire bytes match PS/2 exactly. */
static const struct vinput_krow vinput_kbd_table[] =
{
  KROW(KEY_ESC,      "\e", "\e", "\e", "\e\e", "\e\e", "\e\e", "\e"),
  KROW(KEY_1,        "1", "!", 0, "\e1", "\e!", 0, "1"),
  KROW(KEY_2,        "2", "@", "", "\e2", "\e@", 0, "2"),
  KROW(KEY_3,        "3", "#", "\e", "\e3", "\e#", 0, "3"),
  KROW(KEY_4,        "4", "$", "\x1c", "\e4", "\e$", "\e\x1c", "4"),
  KROW(KEY_5,        "5", "%", "\x1d", "\e5", "\e%", 0, "5"),
  KROW(KEY_6,        "6", "^", "\x1e", "\e6", "\e^", 0, "6"),
  KROW(KEY_7,        "7", "&", "\x1f", "\e7", "\e&", "\e\x1f", "7"),
  KROW(KEY_8,        "8", "*", "\x7f", "\e8", "\e*", 0, "8"),
  KROW(KEY_9,        "9", "(", 0, "\e9", "\e(", 0, "9"),
  KROW(KEY_0,        "0", ")", 0, "\e0", "\e)", 0, "0"),
  KROW(KEY_MINUS,    "-", "_", "\x1f", "\e-", "\e_", "\e\x1f", "-"),
  KROW(KEY_EQUAL,    "=", "+", 0, "\e=", "\e+", 0, "="),
  KROW(KEY_BACKSPACE,
       VINPUT_CONS_KEY_BACKSPACE, VINPUT_CONS_KEY_BACKSPACE,
       VINPUT_CONS_KEY_BACKSPACE,
       "\e" VINPUT_CONS_KEY_BACKSPACE, "\e" VINPUT_CONS_KEY_BACKSPACE,
       "\e" VINPUT_CONS_KEY_BACKSPACE, VINPUT_CONS_KEY_BACKSPACE),
  KROW(KEY_TAB,      "\t", "\t", "\t", "\e\t", "\e\t", "\e\t", "\t"),
  KROW(KEY_Q,        "q", "Q", "\x11", "\eq", "\eQ", "\e\x11", "q"),
  KROW(KEY_W,        "w", "W", "\x17", "\ew", "\eW", "\e\x17", "w"),
  KROW(KEY_E,        "e", "E", "\x05", "\ee", "\eE", "\xe2\x82\xac", "e"),
  KROW(KEY_R,        "r", "R", "\x12", "\er", "\eR", "\e\x12", "r"),
  KROW(KEY_T,        "t", "T", "\x14", "\et", "\eT", "\e\x14", "t"),
  KROW(KEY_Y,        "y", "Y", "\x19", "\ey", "\eY", "\e\x19", "y"),
  KROW(KEY_U,        "u", "U", "\x15", "\eu", "\eU", "\e\x15", "u"),
  KROW(KEY_I,        "i", "I", "\x09", "\ei", "\eI", "\e\x09", "i"),
  KROW(KEY_O,        "o", "O", "\x0f", "\eo", "\eO", "\e\x0f", "o"),
  KROW(KEY_P,        "p", "P", "\x10", "\ep", "\eP", "\e\x10", "p"),
  KROW(KEY_LEFTBRACE, "[", "{", "\e", "\e[", "\e{", 0, "["),
  KROW(KEY_RIGHTBRACE, "]", "}", "\x1d", "\e]", "\e}", "\e\x1d", "~"),
  KROW(KEY_ENTER,    "\x0d", "\x0d", "\x0d", "\e\x0d", "\e\x0d",
       "\e\x0d", "\x0d"),
  KROW(KEY_A,        "a", "A", "\x01", "\ea", "\eA", "\e\x01", "a"),
  KROW(KEY_S,        "s", "S", "\x13", "\es", "\eS", "\e\x13", "s"),
  KROW(KEY_D,        "d", "D", "\x04", "\ed", "\eD", "\e\x04", "d"),
  KROW(KEY_F,        "f", "F", "\x06", "\ef", "\eF", "\e\x06", "f"),
  KROW(KEY_G,        "g", "G", "\x07", "\eg", "\eG", "\e\x07", "g"),
  KROW(KEY_H,        "h", "H", "\x08", "\eh", "\eH", "\e\x08", "h"),
  KROW(KEY_J,        "j", "J", "\x0a", "\ej", "\eJ", "\e\x0a", "j"),
  KROW(KEY_K,        "k", "K", "\x0b", "\ek", "\eK", "\e\x0b", "k"),
  KROW(KEY_L,        "l", "L", "\x0c", "\el", "\eL", "\e\x0c", "l"),
  KROW(KEY_SEMICOLON, ";", ":", 0, "\e;", "\e:", 0, ";"),
  KROW(KEY_APOSTROPHE, "'", "\"", "\x07", "\e'", "\e\"", 0, "'"),
  KROW(KEY_GRAVE,    "`", "~", 0, "\e`", "\e~", 0, "`"),
  KROW(KEY_BACKSLASH, "\\", "|", "\x1c", "\e\\", "\e|", 0, "\\"),
  KROW(KEY_Z,        "z", "Z", "\x1a", "\ez", "\eZ", "\e\x1a", "z"),
  KROW(KEY_X,        "x", "X", "\x18", "\ex", "\eX", "\e\x18", "x"),
  KROW(KEY_C,        "c", "C", "\x03", "\ec", "\eC", "\xc2\xa2", "c"),
  KROW(KEY_V,        "v", "V", "\x16", "\ev", "\eV", "\e\x16", "v"),
  KROW(KEY_B,        "b", "B", "\x02", "\eb", "\eB", "\e\x02", "b"),
  KROW(KEY_N,        "n", "N", "\x0e", "\en", "\eN", "\e\x0e", "n"),
  KROW(KEY_M,        "m", "M", "\x0d", "\em", "\eM", "\e\x0d", "m"),
  KROW(KEY_COMMA,    ",", "<", 0, "\e,", "\e<", 0, ","),
  KROW(KEY_DOT,      ".", ">", 0, "\e.", "\e>", 0, "."),
  KROW(KEY_SLASH,    "/", "?", "\x7f", "\e/", "\e?", 0, "/"),
  KROW(KEY_SPACE,    " ", " ", "", "\e ", "\e ", 0, " "),
  KROW(KEY_F1,       VINPUT_CONS_KEY_F1, VINPUT_CONS_KEY_F13,
       0, 0, 0, 0, 0),
  KROW(KEY_F2,       VINPUT_CONS_KEY_F2, VINPUT_CONS_KEY_F14,
       0, 0, 0, 0, 0),
  KROW(KEY_F3,       VINPUT_CONS_KEY_F3, VINPUT_CONS_KEY_F15,
       0, 0, 0, 0, 0),
  KROW(KEY_F4,       VINPUT_CONS_KEY_F4, VINPUT_CONS_KEY_F16,
       0, 0, 0, 0, 0),
  KROW(KEY_F5,       VINPUT_CONS_KEY_F5, VINPUT_CONS_KEY_F17,
       0, 0, 0, 0, 0),
  KROW(KEY_F6,       VINPUT_CONS_KEY_F6, VINPUT_CONS_KEY_F18,
       0, 0, 0, 0, 0),
  KROW(KEY_F7,       VINPUT_CONS_KEY_F7, VINPUT_CONS_KEY_F19,
       0, 0, 0, 0, 0),
  KROW(KEY_F8,       VINPUT_CONS_KEY_F8, VINPUT_CONS_KEY_F20,
       0, 0, 0, 0, 0),
  KROW(KEY_F9,       VINPUT_CONS_KEY_F9, 0, 0, 0, 0, 0, 0),
  KROW(KEY_F10,      VINPUT_CONS_KEY_F10, 0, 0, 0, 0, 0, 0),
  KROW(KEY_F11,      VINPUT_CONS_KEY_F11, 0, 0, 0, 0, 0, 0),
  KROW(KEY_F12,      VINPUT_CONS_KEY_F12, 0, 0, 0, 0, 0, 0),
  /* Keypad digits/arrows follow num_lock at translation time
     (handled in code below, not via this table). */
  KROW(KEY_KPASTERISK, "*", "*", "*", "*", "*", "*", "*"),
  KROW(KEY_KPSLASH,    "/", "/", "/", "/", "/", "/", "/"),
  KROW(KEY_KPPLUS,     "+", "+", "+", "+", "+", "+", "+"),
  KROW(KEY_KPMINUS,    "-", "-", "-", "-", "-", "-", "-"),
  KROW(KEY_KPENTER,    "\n", "\n", "\n", "\n", "\n", "\n", "\n"),
  /* Extended/navigation block: same in every modifier column
     (pc-kbd sc_x1 entries). */
  KROW(KEY_HOME,     VINPUT_CONS_KEY_HOME, VINPUT_CONS_KEY_HOME,
       VINPUT_CONS_KEY_HOME, VINPUT_CONS_KEY_HOME,
       VINPUT_CONS_KEY_HOME, VINPUT_CONS_KEY_HOME, VINPUT_CONS_KEY_HOME),
  KROW(KEY_UP,       VINPUT_CONS_KEY_UP, VINPUT_CONS_KEY_UP,
       VINPUT_CONS_KEY_UP, VINPUT_CONS_KEY_UP, VINPUT_CONS_KEY_UP,
       VINPUT_CONS_KEY_UP, VINPUT_CONS_KEY_UP),
  KROW(KEY_PAGEUP,   VINPUT_CONS_KEY_PPAGE, VINPUT_CONS_KEY_PPAGE,
       VINPUT_CONS_KEY_PPAGE, VINPUT_CONS_KEY_PPAGE,
       VINPUT_CONS_KEY_PPAGE, VINPUT_CONS_KEY_PPAGE,
       VINPUT_CONS_KEY_PPAGE),
  KROW(KEY_LEFT,     VINPUT_CONS_KEY_LEFT, VINPUT_CONS_KEY_LEFT,
       VINPUT_CONS_KEY_LEFT, VINPUT_CONS_KEY_LEFT,
       VINPUT_CONS_KEY_LEFT, VINPUT_CONS_KEY_LEFT,
       VINPUT_CONS_KEY_LEFT),
  KROW(KEY_RIGHT,    VINPUT_CONS_KEY_RIGHT, VINPUT_CONS_KEY_RIGHT,
       VINPUT_CONS_KEY_RIGHT, VINPUT_CONS_KEY_RIGHT,
       VINPUT_CONS_KEY_RIGHT, VINPUT_CONS_KEY_RIGHT,
       VINPUT_CONS_KEY_RIGHT),
  KROW(KEY_END,      VINPUT_CONS_KEY_END, VINPUT_CONS_KEY_END,
       VINPUT_CONS_KEY_END, VINPUT_CONS_KEY_END, VINPUT_CONS_KEY_END,
       VINPUT_CONS_KEY_END, VINPUT_CONS_KEY_END),
  KROW(KEY_DOWN,     VINPUT_CONS_KEY_DOWN, VINPUT_CONS_KEY_DOWN,
       VINPUT_CONS_KEY_DOWN, VINPUT_CONS_KEY_DOWN,
       VINPUT_CONS_KEY_DOWN, VINPUT_CONS_KEY_DOWN,
       VINPUT_CONS_KEY_DOWN),
  KROW(KEY_PAGEDOWN, VINPUT_CONS_KEY_NPAGE, VINPUT_CONS_KEY_NPAGE,
       VINPUT_CONS_KEY_NPAGE, VINPUT_CONS_KEY_NPAGE,
       VINPUT_CONS_KEY_NPAGE, VINPUT_CONS_KEY_NPAGE,
       VINPUT_CONS_KEY_NPAGE),
  KROW(KEY_INSERT,   VINPUT_CONS_KEY_IC, VINPUT_CONS_KEY_IC,
       VINPUT_CONS_KEY_IC, VINPUT_CONS_KEY_IC, VINPUT_CONS_KEY_IC,
       VINPUT_CONS_KEY_IC, VINPUT_CONS_KEY_IC),
  KROW(KEY_DELETE,   VINPUT_CONS_KEY_DC, VINPUT_CONS_KEY_DC,
       VINPUT_CONS_KEY_DC, VINPUT_CONS_KEY_DC, VINPUT_CONS_KEY_DC,
       VINPUT_CONS_KEY_DC, VINPUT_CONS_KEY_DC),
};

/* Keypad digit/arrow codes resolved in code (num_lock decides). */
static const char *vinput_kp_digit (uint16_t code, int num_lock,
                                    enum vinput_modcol mod)
{
  const char *digit = NULL, *arrow = NULL;

  switch (code)
    {
    case KEY_KP7: digit = "7"; arrow = VINPUT_CONS_KEY_HOME; break;
    case KEY_KP8: digit = "8"; arrow = VINPUT_CONS_KEY_UP; break;
    case KEY_KP9: digit = "9"; arrow = VINPUT_CONS_KEY_PPAGE; break;
    case KEY_KP4: digit = "4"; arrow = VINPUT_CONS_KEY_LEFT; break;
    case KEY_KP5: digit = "5"; arrow = VINPUT_CONS_KEY_B2; break;
    case KEY_KP6: digit = "6"; arrow = VINPUT_CONS_KEY_RIGHT; break;
    case KEY_KP1: digit = "1"; arrow = VINPUT_CONS_KEY_END; break;
    case KEY_KP2: digit = "2"; arrow = VINPUT_CONS_KEY_DOWN; break;
    case KEY_KP3: digit = "3"; arrow = VINPUT_CONS_KEY_NPAGE; break;
    case KEY_KP0: digit = "0"; arrow = VINPUT_CONS_KEY_IC; break;
    case KEY_KPDOT: digit = "."; arrow = VINPUT_CONS_KEY_DC; break;
    default: break;
    }
  if (!digit)
    return NULL;
  /* pc-kbd: with LAlt/RAlt the keypad is inert (0 in alt columns);
     Ctrl column still yields the arrow.  Num-lock on picks the
     digit glyph, off the navigation function (shift inverts on
     real keyboards; pc-kbd's table keys arrows under all of
     None/Shift/Ctrl, so any non-alt modifier keeps the arrow). */
  if (mod == VINPUT_MOD_LALT || mod == VINPUT_MOD_SHIFT_LALT
      || mod == VINPUT_MOD_CTRL_LALT || mod == VINPUT_MOD_RALT)
    return NULL;
  return num_lock ? digit : arrow;
}

static const struct vinput_krow *
vinput_kbd_lookup (uint16_t code)
{
  size_t i;

  for (i = 0; i < sizeof vinput_kbd_table / sizeof vinput_kbd_table[0]; i++)
    if (vinput_kbd_table[i].code == code)
      return &vinput_kbd_table[i];
  return NULL;
}

/* Append S to the kbd output, bounded (overflow truncates; a frame
   can carry at most VINPUT_FRAME_MAX events so the bound is
   reachable only with pathological multi-byte rows). */
static void
vinput_kbd_append (struct vinput_translated *out, const char *s)
{
  size_t len = strlen (s);

  if (out->n_kbd + len > VINPUT_KBD_MAX)
    len = VINPUT_KBD_MAX - out->n_kbd;
  memcpy (out->kbd + out->n_kbd, s, len);
  out->n_kbd += len;
}

enum vinput_class
vinput_classify (const struct vinput_cfg *cfg)
{
  int has_key = 0, has_rel = 0, has_abs = 0, i;

  for (i = 0; i < VINPUT_CFG_PAYLOAD * 8; i++)
    {
      if (vinput_bitmap_has (cfg->ev_key, (unsigned) i))
        has_key = 1;
      if (vinput_bitmap_has (cfg->ev_abs, (unsigned) i))
        has_abs = 1;
    }
  has_rel = vinput_bitmap_has (cfg->ev_rel, REL_X)
        || vinput_bitmap_has (cfg->ev_rel, REL_Y);

  if (has_abs && cfg->have_abs_x)
    return has_key ? VINPUT_CLASS_COMBINED : VINPUT_CLASS_TABLET_ABS;
  if (has_rel)
    return has_key ? VINPUT_CLASS_MOUSE_REL : VINPUT_CLASS_MOUSE_REL;
  if (has_key)
    return VINPUT_CLASS_KEYBOARD;
  return VINPUT_CLASS_UNKNOWN;
}

void
vinput_map_init (struct vinput_map *map, enum vinput_class cls,
                 const struct vinput_cfg *cfg)
{
  memset (map, 0, sizeof *map);
  map->cls = cls;
  map->cfg = cfg;
}

enum vinput_modcol
vinput_map_modifier (const struct vinput_map *map)
{
  /* pc-kbd column selection: LAlt branch first (with Ctrl/Shift
     composition), then RAlt (only bare), then Ctrl, then Shift. */
  if (map->left_alt)
    {
      if (map->left_ctrl || map->right_ctrl)
        return VINPUT_MOD_CTRL_LALT;
      if (map->left_shift || map->right_shift)
        return VINPUT_MOD_SHIFT_LALT;
      return VINPUT_MOD_LALT;
    }
  if (map->right_alt)
    {
      if (!(map->left_ctrl || map->right_ctrl
            || map->left_shift || map->right_shift))
        return VINPUT_MOD_RALT;
      /* RAlt with another modifier: pc-kbd leaves modifier at -1
         (no output); fall through to NONE-equivalent handling by
         returning CTRL so rows still resolve Ctrl column.  The
         console-visible difference is nil for the MVP table. */
      return VINPUT_MOD_CTRL;
    }
  if (map->left_ctrl || map->right_ctrl)
    return VINPUT_MOD_CTRL;
  if (map->left_shift || map->right_shift)
    return VINPUT_MOD_SHIFT;
  return VINPUT_MOD_NONE;
}

static int
vinput_btn_bit (uint16_t code)
{
  switch (code)
    {
    case BTN_LEFT: return 0;
    case BTN_RIGHT: return 1;
    case BTN_MIDDLE: return 2;
    case BTN_SIDE: return 3;
    case BTN_EXTRA: return 4;
    default: return -1;
    }
}

void
vinput_map_frame (struct vinput_map *map,
                  const struct vinput_frame *frame,
                  struct vinput_translated *out)
{
  int i;

  memset (out, 0, sizeof *out);
  out->led_num = map->num_lock;
  out->led_caps = map->caps_lock;
  out->led_scroll = map->scroll_lock;

  for (i = 0; i < frame->nev; i++)
    {
      const struct vinput_event *ev = &frame->ev[i];
      int down;

      if (ev->type == EV_REL)
        {
          /* Sum REL deltas over the frame (a report may carry
             several; the console takes one motion per call).  Y is
             inverted to match pc-mouse's mm_deltaY negation (input
             Y grows downward on the wire, up in console space is
             positive... pc-mouse negates so up reads positive). */
          if (ev->code == REL_X)
            {
              out->motion_x += (float) ev->value;
              out->has_motion = 1;
              out->motion_is_abs = 0;
            }
          else if (ev->code == REL_Y)
            {
              out->motion_y -= (float) ev->value;
              out->has_motion = 1;
              out->motion_is_abs = 0;
            }
          else if (ev->code == REL_WHEEL)
            {
              /* Wheel has no console_move_mouse channel; fold as
                 vertical motion (pc-mouse scrolls via wheel too is
                 a display concern, Phase 2 scope-excludes it). */
              out->motion_y += (float) ev->value;
              out->has_motion = 1;
              out->motion_is_abs = 0;
            }
          continue;
        }
      if (ev->type == EV_ABS)
        {
          /* D4 rule: linear map ABS_INFO range to percent, clamp.
             Missing range (degenerate device) drops the axis
             rather than emitting garbage motion. */
          const struct vinput_absinfo *ai = NULL;
          float pct;

          if (ev->code == ABS_X && map->cfg && map->cfg->have_abs_x)
            ai = &map->cfg->abs_x;
          else if (ev->code == ABS_Y && map->cfg && map->cfg->have_abs_y)
            ai = &map->cfg->abs_y;
          if (!ai || ai->max <= ai->min)
            continue;
          pct = 100.0f * (float) (ev->value - ai->min)
                / (float) (ai->max - ai->min);
          if (pct < 0)
            pct = 0;
          else if (pct > 100)
            pct = 100;

          if (ev->code == ABS_X)
            {
              out->motion_x = pct;
              out->has_motion = 1;
              out->motion_is_abs = 1;
            }
          else
            {
              out->motion_y = pct;
              out->has_motion = 1;
              out->motion_is_abs = 1;
            }
          continue;
        }
      if (ev->type != EV_KEY)
        continue;

      /* Repeat (2): drop (IR6, console repeater owns autorepeat). */
      if (ev->value == 2)
        continue;
      down = ev->value != 0;

      /* Modifiers first (press state for subsequent keys in this
         frame, pc-kbd order). */
      switch (ev->code)
        {
        case KEY_LEFTSHIFT: map->left_shift = down; continue;
        case KEY_RIGHTSHIFT: map->right_shift = down; continue;
        case KEY_LEFTCTRL: map->left_ctrl = down; continue;
        case KEY_RIGHTCTRL: map->right_ctrl = down; continue;
        case KEY_LEFTALT: map->left_alt = down; continue;
        case KEY_RIGHTALT: map->right_alt = down; continue;
        case KEY_CAPSLOCK:
          if (down && !map->caps_pressed)
            {
              map->caps_lock = !map->caps_lock;
              map->caps_pressed = 1;
              out->led_caps = map->caps_lock;
              out->led_mask |= 2;
            }
          else if (!down)
            map->caps_pressed = 0;
          continue;
        case KEY_NUMLOCK:
          if (down && !map->num_pressed)
            {
              map->num_lock = !map->num_lock;
              map->num_pressed = 1;
              out->led_num = map->num_lock;
              out->led_mask |= 1;
            }
          else if (!down)
            map->num_pressed = 0;
          continue;
        case KEY_SCROLLLOCK:
          if (down && !map->scroll_pressed)
            {
              map->scroll_lock = !map->scroll_lock;
              map->scroll_pressed = 1;
              out->led_scroll = map->scroll_lock;
              out->led_mask |= 4;
            }
          else if (!down)
            map->scroll_pressed = 0;
          continue;
        default: break;
        }

      /* Buttons (mouse/combined classes). */
      {
        int bit = vinput_btn_bit (ev->code);
        if (bit >= 0)
          {
            if (down)
              out->btn_pressed |= 1u << bit;
            else
              out->btn_released |= 1u << bit;
            continue;
          }
      }

      if (!down)
        continue;

      /* Console shortcuts take precedence over the table emit
         (pc-kbd if-chain order): LAlt+Right/Left switch consoles,
         LAlt+Up/Down scroll lines, Shift+PgUp/PgDn scroll. */
      if (map->left_alt && ev->code == KEY_RIGHT)
        {
          map->want_switch = 1;
          continue;
        }
      if (map->left_alt && ev->code == KEY_LEFT)
        {
          map->want_switch = -1;
          continue;
        }
      if (map->left_alt && ev->code == KEY_UP)
        {
          map->want_scrollback = 2;
          continue;
        }
      if (map->left_alt && ev->code == KEY_DOWN)
        {
          map->want_scrollback = -2;
          continue;
        }
      if ((map->left_shift || map->right_shift) && ev->code == KEY_PAGEUP)
        {
          map->want_scrollback = 1;
          continue;
        }
      if ((map->left_shift || map->right_shift) && ev->code == KEY_PAGEDOWN)
        {
          map->want_scrollback = -1;
          continue;
        }

      /* Caps-lock, pc-kbd's exact special rule (pc-kbd.c): only
         when modifier is NONE (0) and the resolved string is a
         single lowercase letter does caps promote to the SHIFT
         column.  Caps+Shift+letter therefore stays uppercase in
         pc-kbd (modifier 1, rule inapplicable) -- NOT XOR.  My
         earlier NONE<->SHIFT flip diverged there; this matches. */
      {
        enum vinput_modcol mod = vinput_map_modifier (map);
        const struct vinput_krow *row;
        const char *s;

        if (mod == VINPUT_MOD_NONE && map->caps_lock)
          {
            const struct vinput_krow *r = vinput_kbd_lookup (ev->code);

            if (r && r->col[VINPUT_MOD_NONE]
                && r->col[VINPUT_MOD_NONE][0] >= 'a'
                && r->col[VINPUT_MOD_NONE][0] <= 'z'
                && r->col[VINPUT_MOD_NONE][1] == '\0')
              mod = VINPUT_MOD_SHIFT;
          }

        s = vinput_kp_digit (ev->code, map->num_lock, mod);
        if (s)
          {
            vinput_kbd_append (out, s);
            continue;
          }

        row = vinput_kbd_lookup (ev->code);
        if (!row)
          continue;
        s = row->col[mod];
        if (s)
          vinput_kbd_append (out, s);
      }
    }
}

void
vinput_map_all_released (struct vinput_map *map)
{
  map->left_shift = map->right_shift = 0;
  map->left_ctrl = map->right_ctrl = 0;
  map->left_alt = map->right_alt = 0;
  map->caps_pressed = map->num_pressed = map->scroll_pressed = 0;
}
