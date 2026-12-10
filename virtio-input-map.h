#ifndef VIRTIO_INPUT_MAP_H
#define VIRTIO_INPUT_MAP_H

/* virtio-input keymap + mouse translation layer (plan D3/D4, IR2/IR6).
 *
 * Translates decoded virtio-input report frames (struct
   vinput_frame from virtio-input-dev.c) into the two shapes the
   console client consumes:
     - keyboard: UTF-8-ish byte strings for console_input(), using
       the same modifier columns and CONS_KEY_* escapes pc-kbd
       emits (its sc_to_kc table, columns None/Shift/Ctrl/LAlt/
       S+LAlt/C+LAlt/RAlt), so behavior matches PS/2 modulo the
       missing XKB layer;
     - mouse: REL deltas + button masks for console_move_mouse().
 *
 * Modifier state lives here (shift/ctrl/alt from press/release
   tracking, caps/num/scroll lock toggling on press).  Repeat
   (value=2) events are dropped: the console repeater does its own
   autorepeat (IR6), and duplicating it would double characters.
 *
 * LED state is generated here (EV_LED posts for the sts queue):
   caps/num/scroll lock bits mirror the tracked lock state, posted
   through the engine's class-gated post.
 *
 * Absolute (tablet) axes are translated by the D4 rule: linear map
   from ABS_INFO min/max to the console's percent space, clamped,
   emitting ABS_PERCENT mouse events (no warp API needed).
   Relative mouse devices (the MVP target) use REL deltas with
   Y-inversion, mirroring pc-mouse's mm_deltaY negation. */

#include <stdint.h>
#include <stddef.h>

#include "virtio-input.h"

/* CONS_KEY_* encodings pc-kbd emits (libcons/cons.h; values copied
   so this layer does not pull the console headers into the harness
   build).  These are the escape sequences the console's input
   parser recognizes. */
#define VINPUT_CONS_KEY_F1        "\eOP"
#define VINPUT_CONS_KEY_F2        "\eOQ"
#define VINPUT_CONS_KEY_F3        "\eOR"
#define VINPUT_CONS_KEY_F4        "\eOS"
#define VINPUT_CONS_KEY_F5        "\e[15~"
#define VINPUT_CONS_KEY_F6        "\e[17~"
#define VINPUT_CONS_KEY_F7        "\e[18~"
#define VINPUT_CONS_KEY_F8        "\e[19~"
#define VINPUT_CONS_KEY_F9        "\e[20~"
#define VINPUT_CONS_KEY_F10       "\e[21~"
#define VINPUT_CONS_KEY_F11       "\e[23~"
#define VINPUT_CONS_KEY_F12       "\e[24~"
#define VINPUT_CONS_KEY_F13       "\e[25~"
#define VINPUT_CONS_KEY_F14       "\e[26~"
#define VINPUT_CONS_KEY_F15       "\e[28~"
#define VINPUT_CONS_KEY_F16       "\e[29~"
#define VINPUT_CONS_KEY_F17       "\e[31~"
#define VINPUT_CONS_KEY_F18       "\e[32~"
#define VINPUT_CONS_KEY_F19       "\e[33~"
#define VINPUT_CONS_KEY_F20       "\e[34~"
#define VINPUT_CONS_KEY_HOME      "\e[1~"
#define VINPUT_CONS_KEY_END       "\e[4~"
#define VINPUT_CONS_KEY_PPAGE     "\e[5~"
#define VINPUT_CONS_KEY_NPAGE     "\e[6~"
#define VINPUT_CONS_KEY_LEFT      "\eOD"
#define VINPUT_CONS_KEY_RIGHT     "\eOC"
#define VINPUT_CONS_KEY_UP        "\eOA"
#define VINPUT_CONS_KEY_DOWN      "\eOB"
#define VINPUT_CONS_KEY_B2        "\e[G"
#define VINPUT_CONS_KEY_IC        "\e[2~"
#define VINPUT_CONS_KEY_DC        "\e[3~"
#define VINPUT_CONS_KEY_BACKSPACE "\x7f"

/* Linux input codes (input-event-codes.h) the map layer names.
   Only the codes the map consumes are defined here; the harness
   logging names live in virtio-input.c. */
#define KEY_ESC          1
#define KEY_1            2
#define KEY_2            3
#define KEY_3            4
#define KEY_4            5
#define KEY_5            6
#define KEY_6            7
#define KEY_7            8
#define KEY_8            9
#define KEY_9            10
#define KEY_0            11
#define KEY_MINUS        12
#define KEY_EQUAL        13
#define KEY_BACKSPACE    14
#define KEY_TAB          15
#define KEY_Q            16
#define KEY_W            17
#define KEY_E            18
#define KEY_R            19
#define KEY_T            20
#define KEY_Y            21
#define KEY_U            22
#define KEY_I            23
#define KEY_O            24
#define KEY_P            25
#define KEY_LEFTBRACE    26
#define KEY_RIGHTBRACE   27
#define KEY_ENTER        28
#define KEY_LEFTCTRL     29
#define KEY_A            30
#define KEY_S            31
#define KEY_D            32
#define KEY_F            33
#define KEY_G            34
#define KEY_H            35
#define KEY_J            36
#define KEY_K            37
#define KEY_L            38
#define KEY_SEMICOLON    39
#define KEY_APOSTROPHE   40
#define KEY_GRAVE        41
#define KEY_LEFTSHIFT    42
#define KEY_BACKSLASH    43
#define KEY_Z            44
#define KEY_X            45
#define KEY_C            46
#define KEY_V            47
#define KEY_B            48
#define KEY_N            49
#define KEY_M            50
#define KEY_COMMA        51
#define KEY_DOT          52
#define KEY_SLASH        53
#define KEY_RIGHTSHIFT   54
#define KEY_KPASTERISK   55
#define KEY_LEFTALT      56
#define KEY_SPACE        57
#define KEY_CAPSLOCK     58
#define KEY_F1           59
#define KEY_F2           60
#define KEY_F3           61
#define KEY_F4           62
#define KEY_F5           63
#define KEY_F6           64
#define KEY_F7           65
#define KEY_F8           66
#define KEY_F9           67
#define KEY_F10          68
#define KEY_F11          87
#define KEY_F12          88
#define KEY_RIGHTCTRL    97
#define KEY_KPSLASH      98
#define KEY_RIGHTALT     100
#define KEY_HOME         102
#define KEY_UP           103
#define KEY_PAGEUP       104
#define KEY_LEFT         105
#define KEY_RIGHT        106
#define KEY_END          107
#define KEY_DOWN         108
#define KEY_PAGEDOWN     109
#define KEY_INSERT       110
#define KEY_DELETE       111
#define KEY_KPENTER      96
#define KEY_KPMINUS     74
#define KEY_KPPLUS      78
#define KEY_KPDOT       83
#define KEY_NUMLOCK     69
#define KEY_SCROLLLOCK  70
#define KEY_KP1         79
#define KEY_KP2         80
#define KEY_KP3         81
#define KEY_KP4         75
#define KEY_KP5         76
#define KEY_KP6         77
#define KEY_KP7         71
#define KEY_KP8         72
#define KEY_KP9         73
#define KEY_KP0         82

#define BTN_SIDE         0x113
#define BTN_EXTRA        0x114

/* Modifier columns (pc-kbd sc_to_kc order). */
enum vinput_modcol
{
  VINPUT_MOD_NONE = 0,
  VINPUT_MOD_SHIFT,
  VINPUT_MOD_CTRL,
  VINPUT_MOD_LALT,
  VINPUT_MOD_SHIFT_LALT,
  VINPUT_MOD_CTRL_LALT,
  VINPUT_MOD_RALT,
  VINPUT_MOD_COUNT
};

/* Device class from the discovery walk (mirrors the harness's
   display classification; shared so both agree). */
enum vinput_class
{
  VINPUT_CLASS_UNKNOWN = 0,
  VINPUT_CLASS_KEYBOARD,
  VINPUT_CLASS_MOUSE_REL,
  VINPUT_CLASS_TABLET_ABS,
  VINPUT_CLASS_COMBINED
};

enum vinput_class vinput_classify (const struct vinput_cfg *cfg);

/* Map-layer state.  All fields are touched only by the thread
   feeding frames (the consumer thread in the module, the caller
   in tests); no locking inside this layer. */
struct vinput_map
{
  enum vinput_class cls;
  const struct vinput_cfg *cfg; /* discovery (ABS ranges); borrowed */

  /* Console shortcuts fired this frame (pc-kbd LAlt/Shift bindings):
     handled by the hurd module after map_frame returns. */
  int want_switch;      /* +1 next console, -1 previous (LAlt+Right/Left) */
  int want_scrollback;  /* +2 lines up, -2 lines down, +1 screen, -1 screen */

  /* Modifier press state. */
  int left_shift, right_shift;
  int left_ctrl, right_ctrl;
  int left_alt, right_alt;

  /* Lock state (toggled on press, posted to sts on change). */
  int caps_lock, num_lock, scroll_lock;
  int caps_pressed, num_pressed, scroll_pressed;

  /* Absolute-axis previous position for D4 delta emission is not
     needed: ABS_PERCENT events carry the mapped position directly. */
};

/* Initialize MAP for class CLS (discovered state zeroed).  CFG is
   the discovery result (ABS ranges for the D4 percent mapping);
   kept by reference, caller owns lifetime. */
void vinput_map_init (struct vinput_map *map, enum vinput_class cls,
                      const struct vinput_cfg *cfg);

/* Current modifier column from tracked press state (pc-kbd logic):
   LAlt wins over RAlt; Ctrl+LAlt and Shift+LAlt compose; plain
   Ctrl/Shift otherwise. */
enum vinput_modcol vinput_map_modifier (const struct vinput_map *map);

/* Translate one frame.  Keyboard output bytes (may be empty) go to
   KBD_OUT (KBD_MAX bytes at most); N_KBD receives the count.
   Mouse motion (REL summed over the frame, ABS percent-mapped)
   goes to OUT_MOTION (valid when HAS_MOTION); button transitions
   to OUT_BUTTONS (bitmask: 1=L 2=R 4=M 8=side 16=extra, press and
   release separated into PRESSED/RELEASED masks).  LED changes
   generated this frame are reported as bits in LED_MASK (1=num
   2=caps 4=scroll, value = new state) so the caller posts them
   (single-thread discipline in the engine).  Returns 0. */
#define VINPUT_KBD_MAX 128

struct vinput_translated
{
  char kbd[VINPUT_KBD_MAX];
  size_t n_kbd;
  int has_motion;
  float motion_x, motion_y; /* REL deltas, or ABS percent 0..100 */
  int motion_is_abs;        /* 1: percent (tablet), 0: relative */
  uint32_t btn_pressed;     /* bit0 L bit1 R bit2 M bit3 side bit4 extra */
  uint32_t btn_released;
  uint32_t led_mask;        /* bit0 num bit1 caps bit2 scroll changed */
  int led_num, led_caps, led_scroll;
};

void vinput_map_frame (struct vinput_map *map,
                       const struct vinput_frame *frame,
                       struct vinput_translated *out);

/* All-released reset (IR8): clear every modifier/button/lock-press
   state so the next owner's frames start from a clean slate.
   Lock toggles themselves are kept (they are user state, not
   press state); the caller re-posts LED on the next frame. */
void vinput_map_all_released (struct vinput_map *map);

#endif /* VIRTIO_INPUT_MAP_H */
