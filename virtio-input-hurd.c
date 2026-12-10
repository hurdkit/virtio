/* virtio-input console-client input backend (Phase 2, plan M3).
 *
 * A loadable console-client module (driver name "virtio_input", file
 * virtio_input.so.<version> in the console module dir) implementing
 * input_ops against one virtio-input PCI function.  Mirrors
 * pc-kbd/pc-mouse registration (driver_add_input, scroll-lock LED
 * callback) with the evt consumer thread feeding translated frames
 * via console_input()/console_move_mouse() instead of kernel kd
 * device reads.
 *
 * Module mechanics follow the VM-proven gpu Stage B template
 * (virtio-gpu-console.c): own vinput_verbose/force globals (else
 * dlopen fails), long-only options, per-instance parse context,
 * ARGP_KEY_END + EINVAL tolerance, hurd-version soname, version
 * script hiding everything but driver_virtio_input_ops, failed
 * start frees the handle (framework never calls fini after it).
 * DMA allocations are kernel-reclaimed after quiesce by design
 * (see virtio-input.h lifetime note).
 *
 * Device-class dispatch at start(): keyboard registers a keyboard
 * source, relative mouse a mouse source, tablet/combined both
 * (plan D2/D4).  The frame callback translates through the map
 * layer and posts LED changes to the sts queue (engine-gated).
 *
 * Repeater consnodes: pc-kbd/pc-mouse expose /dev/kbd-style
 * repeater nodes for X11; the MVP registers only the input source
 * (typing and pointer reach the console).  X11 repeater nodes are
 * a follow-on (plan Phase 2 gate names login + graphical console
 * pointer, both served by the input source path). */

#include <argp.h>
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <hurd/cons.h>

#include "driver.h"
#include "input.h"

#include "virtio-input.h"
#include "virtio-input-map.h"

/* The device engine references these globals; the harness defines
   them, the module must define its own (gpu Stage B lesson). */
int vinput_verbose;
int vinput_force_takeover;

/* --repeat-node is accepted for pc-kbd command-line compatibility
   but unused in the MVP (no repeater node created). */
#define OPT_DEVICE 1000
#define OPT_REPEAT 1001

/* One console process loads this module once: the framework names
   instances by driver name (unique), so kbd+mouse cannot be two
   `-d virtio_input` lines.  A single instance therefore binds up
   to two devices at start(), each with its own consumer thread
   feeding the same input source. */
#define VINPUT_MAX_INSTANCES 2

struct vinput_display;

struct vinput_instance {
  struct vinput_display *disp; /* shared module state (opt slot) */
  struct vinput dev;
  struct vinput_map map;
  enum vinput_class cls;
};

struct vinput_display {
  struct vinput_instance inst[VINPUT_MAX_INSTANCES];
  int ninst;
  const char *opt_device_slot;
  /* Scroll-lock is the only input_ops callback the framework
     drives: it sets the scroll LED on the keyboard instance. */
  int scroll_lock;
  /* Deferred shortcut execution: the consumer callback only
     records requests here (framework-lock-free context rule);
     a dedicated dispatcher thread executes them.  Guarded by
     shortcut_lock; the dispatcher wakes on shortcut_cv. */
  pthread_mutex_t shortcut_lock;
  pthread_cond_t shortcut_cv;
  pthread_t shortcut_thread;
  int shortcut_started;
  volatile int shortcut_stop;
  int pending_switch;
  int pending_scrollback;
};

/* Shortcut dispatcher: executes console_switch/scrollback requests
   recorded by the consumer callback.  Runs on its own thread
   holding no framework lock except while copying the pending
   request out; console_switch itself takes driver_list_lock
   internally (driver_iterate), which is safe here precisely
   because no other module lock is held at that point. */
static void *
vinput_shortcut_main (void *arg)
{
  struct vinput_display *d = arg;

  for (;;)
    {
      int sw, sb;

      pthread_mutex_lock (&d->shortcut_lock);
      while (!d->shortcut_stop && !d->pending_switch
             && !d->pending_scrollback)
        pthread_cond_wait (&d->shortcut_cv, &d->shortcut_lock);
      if (d->shortcut_stop)
        {
          pthread_mutex_unlock (&d->shortcut_lock);
          break;
        }
      sw = d->pending_switch;
      sb = d->pending_scrollback;
      d->pending_switch = 0;
      d->pending_scrollback = 0;
      pthread_mutex_unlock (&d->shortcut_lock);

      if (sw)
        console_switch (0, sw);
      if (sb == 2)
        console_scrollback (CONS_SCROLL_DELTA_LINES, 1);
      else if (sb == -2)
        console_scrollback (CONS_SCROLL_DELTA_LINES, -1);
      else if (sb == 1)
        console_scrollback (CONS_SCROLL_DELTA_SCREENS, 0.5f);
      else if (sb == -1)
        console_scrollback (CONS_SCROLL_DELTA_SCREENS, -0.5f);
    }
  return NULL;
}

/* Frame callback (consumer thread): translate and deliver.
   Console calls are safe from any thread (console_input/
   move_mouse take global_lock internally). */
static void
vinput_hurd_on_frame (void *ctx, const struct vinput_frame *frame)
{
  struct vinput_instance *in = ctx;
  struct vinput_display *d = in->disp;
  struct vinput_translated tr;

  vinput_map_frame (&in->map, frame, &tr);

  if (tr.n_kbd)
    console_input (tr.kbd, tr.n_kbd);

  if (tr.has_motion)
    {
      struct mouse_event ev;

      memset (&ev, 0, sizeof ev);
      ev.mouse_movement = tr.motion_is_abs
        ? CONS_VCONS_MOUSE_MOVE_ABS_PERCENT
        : CONS_VCONS_MOUSE_MOVE_REL;
      ev.x = tr.motion_x;
      ev.y = tr.motion_y;
      ev.mouse_button = CONS_VCONS_MOUSE_BUTTON_NO_OP;
      ev.button = 0;
      console_move_mouse (&ev);
    }

  /* Buttons: one event per transition (console_move_mouse takes a
     single button per call).  Numbers are the console's 0-based
     CONS_MOUSE_BUTTONn values (hurd/console.h): L=0, M=1, R=2
     (pc-mouse order); side/extra continue 3/4. */
  {
    static const int btn_map[5] = { 0, 2, 1, 3, 4 };

    int i;
    for (i = 0; i < 5; i++)
      {
        struct mouse_event ev;

        if (!(tr.btn_pressed & (1u << i))
            && !(tr.btn_released & (1u << i)))
          continue;
        memset (&ev, 0, sizeof ev);
        ev.mouse_movement = CONS_VCONS_MOUSE_MOVE_REL;
        ev.x = 0;
        ev.y = 0;
        ev.button = btn_map[i];
        if (tr.btn_pressed & (1u << i))
          ev.mouse_button = CONS_VCONS_MOUSE_BUTTON_PRESSED;
        else
          ev.mouse_button = CONS_VCONS_MOUSE_BUTTON_RELEASED;
        console_move_mouse (&ev);
      }
  }

  /* LEDs: post each changed lock bit (engine refuses codes the
     device does not advertise; a refused post is not fatal). */
  if (tr.led_mask & 1)
    vinput_dev_post_led (&in->dev, LED_NUML, tr.led_num);
  if (tr.led_mask & 2)
    vinput_dev_post_led (&in->dev, LED_CAPSL, tr.led_caps);
  if (tr.led_mask & 4)
    vinput_dev_post_led (&in->dev, LED_SCROLLL, tr.led_scroll);

  /* Console shortcuts are NOT executed here: console_switch walks
     the driver list under driver_list_lock, and the framework
     holds that lock across init/start (driver.c).  A consumer
     callback firing during start's lock window would self-deadlock;
     even outside start it inverts lock order vs driver_remove.
     Record the request and wake the dispatcher thread (which holds
     no framework lock) to execute it. */
  if (in->map.want_switch || in->map.want_scrollback)
    {
      pthread_mutex_lock (&d->shortcut_lock);
      if (in->map.want_switch)
        {
          d->pending_switch = in->map.want_switch;
          in->map.want_switch = 0;
        }
      if (in->map.want_scrollback)
        {
          d->pending_scrollback = in->map.want_scrollback;
          in->map.want_scrollback = 0;
        }
      pthread_cond_signal (&d->shortcut_cv);
      pthread_mutex_unlock (&d->shortcut_lock);
    }
}

/* --- input_ops --- */

static error_t
vinput_input_set_scroll_lock (void *handle, int onoff)
{
  struct vinput_display *d = handle;
  int i;

  d->scroll_lock = onoff;
  /* Immediate LED reflect on every keyboard-class instance
     (pc-kbd update_leds on this callback). */
  for (i = 0; i < d->ninst; i++)
    {
      struct vinput_instance *in = &d->inst[i];

      if (in->cls == VINPUT_CLASS_KEYBOARD
          || in->cls == VINPUT_CLASS_COMBINED)
        {
          in->map.scroll_lock = onoff;
          vinput_dev_post_led (&in->dev, LED_SCROLLL, onoff);
        }
    }
  return 0;
}

static struct input_ops vinput_input_ops = {
  .set_scroll_lock_status = vinput_input_set_scroll_lock,
  .deprecated = NULL,
};

/* --- driver_ops (module entry points) --- */

static const struct argp_option vinput_driver_options[] = {
  {"device", OPT_DEVICE, "SLOT", 0,
   "virtio-input PCI slot (default first match)"},
  {"repeat", OPT_REPEAT, "NODE", 0,
   "Repeater node name (accepted for pc-kbd compatibility; unused)"},
  {0}
};

/* Parse context (gpu template): per-instance handle + position. */
struct vinput_parse_ctx {
  struct vinput_display *d;
  int *pos;
};

static error_t
vinput_driver_parse_opt (int key, char *arg, struct argp_state *state)
{
  struct vinput_parse_ctx *ctx = (struct vinput_parse_ctx *) state->input;

  switch (key)
    {
    case OPT_DEVICE: ctx->d->opt_device_slot = arg; break;
    case OPT_REPEAT: break; /* accepted, unused (MVP) */
    case ARGP_KEY_END:
      break;
    default:
      return ARGP_ERR_UNKNOWN;
    }

  *ctx->pos = state->next;
  return 0;
}

static struct argp vinput_driver_argp = {
  vinput_driver_options, vinput_driver_parse_opt, 0,
  "virtio-input console input driver"
};

/* The framework dlsyms `driver_<name>_ops`; the module name is
   "virtio_input", so the symbol is driver_virtio_input_ops. */
struct driver_ops driver_virtio_input_ops;

static error_t
vinput_driver_init (void **handle, int no_exit,
                    int argc, char *argv[], int *next)
{
  struct vinput_display *d;
  struct vinput_parse_ctx ctx;
  int pos = 1;
  error_t err;

  d = calloc (1, sizeof *d);
  if (!d)
    return ENOMEM;
  ctx.d = d;
  ctx.pos = &pos;
  err = argp_parse (&vinput_driver_argp, argc, argv,
                    ARGP_IN_ORDER | ARGP_NO_EXIT | ARGP_SILENT, 0, &ctx);
  *next += pos - 1;
  /* Tolerate EINVAL exactly like vga.c (gpu template): the rest of
     the console command line is not ours to parse. */
  if (err && err != EINVAL)
    {
      free (d);
      if (!no_exit)
        exit (1);
      return err;
    }

  *handle = d;
  return 0;
}

/* Bring up one instance on IN (device + config + class + map).
   The engine's exclude list passed by the caller keeps the second
   instance off the first's slot. */
static error_t
vinput_start_one (struct vinput_display *d, struct vinput_instance *in,
                  const char *const *exclude, int nexclude)
{
  error_t err;

  in->disp = d;
  err = vinput_dev_init_ex (&in->dev, d->opt_device_slot,
                            exclude, nexclude);
  if (err)
    {
      fprintf (stderr, "virtio-input-console: device init failed: %s\n",
               strerror (err));
      return err;
    }
  err = vinput_dev_read_config (&in->dev);
  if (err)
    {
      fprintf (stderr, "virtio-input-console: config read failed: %s\n",
               strerror (err));
      return err;
    }
  in->cls = vinput_classify (&in->dev.cfg);
  if (in->cls == VINPUT_CLASS_UNKNOWN)
    {
      fprintf (stderr, "virtio-input-console: unclassifiable device "
               "(name=\"%s\")\n", in->dev.cfg.name);
      return ENODEV;
    }
  vinput_map_init (&in->map, in->cls, &in->dev.cfg);
  in->map.scroll_lock = d->scroll_lock;
  return 0;
}

static error_t
vinput_driver_start (void *handle)
{
  struct vinput_display *d = handle;
  char bound_slots[VINPUT_MAX_INSTANCES][32];
  const char *exclude[VINPUT_MAX_INSTANCES];
  error_t err;
  int i;

  /* Device bring-up deferred to start() (driver_ops contract).
     Claim arbitration applies: EBUSY surfaces as a module load
     failure, leaving the incumbent input source untouched.
     Binds keyboard first, then mouse (the second instance's
     exclude list carries the first's slot so it lands on the
     next free function).
     Locking: the framework holds driver_list_lock across start
     (driver_add/driver_start).  Consumer callbacks therefore must
     not call console_switch (driver_iterate re-takes that lock);
     shortcuts are deferred to the dispatcher thread.  Synchronous
     LED posts during start are brief (device-local waits, input
     lock is taken by driver_add_input only after), and consumers
     post only on lock-key transitions (human rate, no storm). */
  pthread_mutex_init (&d->shortcut_lock, NULL);
  pthread_cond_init (&d->shortcut_cv, NULL);
  err = pthread_create (&d->shortcut_thread, NULL,
                        vinput_shortcut_main, d);
  if (err)
    goto fail_device;
  d->shortcut_started = 1;

  for (i = 0; i < VINPUT_MAX_INSTANCES; i++)
    {
      struct vinput_instance *in = &d->inst[i];

      err = vinput_start_one (d, in, exclude, i);
      if (err)
        {
          if (i == 0)
            goto fail_device;
          /* Second device absent/owned: one bound instance is a
             working console (kbd-only or mouse-only guest). */
          fprintf (stderr, "virtio-input-console: second device "
                   "unavailable (%s); continuing with one\n",
                   strerror (err));
          break;
        }
      d->ninst++;
      snprintf (bound_slots[i], sizeof bound_slots[i], "%04x:%02x:%02x.%x",
                in->dev.pci.dev->domain, in->dev.pci.dev->bus,
                in->dev.pci.dev->dev, in->dev.pci.dev->func);
      exclude[i] = bound_slots[i];

      err = vinput_dev_start_consumer (&in->dev, vinput_hurd_on_frame, in);
      if (err)
        {
          fprintf (stderr, "virtio-input-console: consumer start "
                   "failed: %s\n", strerror (err));
          goto fail_device;
        }
      /* Initial LED state (engine gates per-code). */
      vinput_dev_post_led (&in->dev, LED_NUML, 0);
      vinput_dev_post_led (&in->dev, LED_CAPSL, 0);
      vinput_dev_post_led (&in->dev, LED_SCROLLL, d->scroll_lock);
      fprintf (stderr, "virtio-input-console: \"%s\" class %d active\n",
               in->dev.cfg.name, (int) in->cls);
    }

  err = driver_add_input (&vinput_input_ops, d);
  if (err)
    goto fail_device;
  return 0;

fail_device:
  /* Frees the handle: the framework never calls fini after a
     failed start (gpu template).  Teardown/quiesce are no-ops on
     a device that never came up; DMA is kernel-reclaimed after
     quiesce (see virtio-input.h). */
  if (d->shortcut_started)
    {
      pthread_mutex_lock (&d->shortcut_lock);
      d->shortcut_stop = 1;
      pthread_cond_broadcast (&d->shortcut_cv);
      pthread_mutex_unlock (&d->shortcut_lock);
      pthread_join (d->shortcut_thread, NULL);
      d->shortcut_started = 0;
    }
  for (i = 0; i < VINPUT_MAX_INSTANCES; i++)
    {
      vinput_dev_stop_consumer (&d->inst[i].dev);
      vinput_dev_quiesce (&d->inst[i].dev);
    }
  free (d);
  return err;
}

static error_t
vinput_driver_fini (void *handle, int force)
{
  struct vinput_display *d = handle;
  int i;

  (void) force;
  /* Order: stop consumers FIRST (their callbacks touch console
     state), then remove the input source, then stop the shortcut
     dispatcher (its pending requests die with the module), then
     quiesce.  driver_remove_input blocks new framework callbacks;
     joining consumers before it would let a callback re-enter a
     half-removed source. */
  for (i = 0; i < VINPUT_MAX_INSTANCES; i++)
    {
      vinput_dev_stop_consumer (&d->inst[i].dev);
      vinput_map_all_released (&d->inst[i].map);
    }
  driver_remove_input (&vinput_input_ops, d);
  if (d->shortcut_started)
    {
      pthread_mutex_lock (&d->shortcut_lock);
      d->shortcut_stop = 1;
      pthread_cond_broadcast (&d->shortcut_cv);
      pthread_mutex_unlock (&d->shortcut_lock);
      pthread_join (d->shortcut_thread, NULL);
    }
  for (i = 0; i < VINPUT_MAX_INSTANCES; i++)
    vinput_dev_quiesce (&d->inst[i].dev);
  free (d);
  return 0;
}

/* The framework looks up driver_virtio_input_ops by module name. */
struct driver_ops driver_virtio_input_ops = {
  .init = vinput_driver_init,
  .start = vinput_driver_start,
  .fini = vinput_driver_fini,
  .save_status = NULL,
  .restore_status = NULL,
};
