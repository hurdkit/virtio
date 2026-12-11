/* Generic split virtqueue and IRQ core.

   The vring lives in one physically contiguous, page-granular region: the
   legacy QUEUE_PFN register addresses the whole vring by physical page
   number, so the allocation must be page aligned.  vm_allocate_contiguous
   returns both the virtual and the machine physical address (the DMA32 pool
   below 4 GiB when pmax is 4 GiB), so the physical address goes straight
   into the descriptors and into QUEUE_PFN.

   The ring mutex discipline lives here: it is held only while the
   descriptors, avail index and used ring are touched.  The submit-to-ack
   wait blocks on a condvar signalled by the irqhelp handler thread, so no
   lock is held across it.  */

#include <errno.h>
#include <hurd/irqhelp.h>
#include <mach.h>
#include <mach/gnumach.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "virtio-queue.h"
#include "virtio-pci-modern.h"

static inline void
virtio_wmb (void)
{
  __sync_synchronize ();
}

static inline uint16_t
virtio_idx_acquire (volatile uint16_t *p)
{
  uint16_t v = *p;
  virtio_wmb ();
  return v;
}

error_t
virtio_dma_alloc (struct virtio_pci_dev *v, size_t size, void **vaddr,
                  uint64_t *paddr)
{
  mach_port_t master_host, device_master;
  vm_address_t addr;
  rpc_phys_addr_t phys;
  kern_return_t kr;

  kr = get_privileged_ports (&master_host, &device_master);
  if (kr != KERN_SUCCESS)
    return EIO;
  mach_port_deallocate (mach_task_self (), device_master);

  /* pmin must be 0; palign 0 selects PAGE_SIZE; pmax 4 GiB selects the
     DMA32 pool, so the returned physical address is the machine address
     the device DMAes to.  Failure is fatal: a buffer the device cannot
     reach silently truncates whatever the driver posts.  */
  kr = vm_allocate_contiguous (master_host, mach_task_self (), &addr, &phys,
                               size, 0, 0x100000000ULL, 0);
  if (kr != KERN_SUCCESS)
    {
      fprintf (stderr, "%s: vm_allocate_contiguous (%zu) = %d\n",
               v->name, size, kr);
      return ENOMEM;
    }
  *vaddr = (void *) addr;
  *paddr = phys;
  return 0;
}

error_t
virtio_queue_setup (struct virtio_pci_dev *v, struct virtio_queue *q,
                    uint16_t index)
{
  uint16_t num;
  size_t desc_size, avail_off, used_off, region_size;
  void *region;
  uint64_t region_phys;
  error_t err;
  unsigned i;

  q->pci = v;
  q->index = index;
  if (v->transport == VIRTIO_TRANSPORT_KIND_MODERN)
    *(volatile uint16_t *) (v->modern_common + VIRTIO_PCIRC_QUEUE_SELECT) = index;
  else
    virtio_pci_outw (v, VIRTIO_PCI_QUEUE_SEL, index);
  num = virtio_pci_read_queue_num (v);
  if (num == 0 || num > VIRTIO_QUEUE_MAX || (num & (num - 1)) != 0)
    {
      fprintf (stderr, "%s: implausible queue size %u\n", v->name, num);
      return EIO;
    }

  desc_size = num * sizeof (struct virtio_desc);
  avail_off = desc_size;
  /* avail: flags, idx, ring[num], used_event; used ring is 4-byte aligned
     per the virtio ring layout (vring_init).  */
  used_off = (avail_off + 4 + 2 * num + 2 + VIRTIO_QUEUE_ALIGN - 1)
             & ~(VIRTIO_QUEUE_ALIGN - 1);
  region_size = used_off + 4 + 2 * num + (size_t) num * 8 + 2;

  err = virtio_dma_alloc (v, region_size, &region, &region_phys);
  if (err)
    return err;
  memset (region, 0, region_size);

  q->num = num;
  q->desc = region;
  q->avail_idx = (volatile uint16_t *) ((char *) region + avail_off + 2);
  q->avail_ring = (uint16_t *) ((char *) region + avail_off + 4);
  q->used_idx = (volatile uint16_t *) ((char *) region + used_off + 2);
  q->used_ring = (struct virtio_used_elem *) ((char *) region + used_off + 4);
  q->last_used = 0;
  q->region_phys = region_phys;

  /* The split event fields the layout already reserved: used_event
     follows the avail ring, avail_event follows the used ring (the
     vring_init layout the region size above accounts for).  They stay
     unused until a driver negotiates EVENT_IDX and enables the queue.  */
  q->avail_flags = (volatile uint16_t *) ((char *) region + avail_off);
  q->used_event = (volatile uint16_t *) ((char *) region + avail_off + 4
                                         + 2 * (size_t) num);
  q->avail_event = (volatile const uint16_t *) ((char *) region + used_off
                                                + 4
                                                + (size_t) num * 8);
  q->event_idx_enabled = 0;

  pthread_mutex_init (&q->lock, NULL);
  pthread_cond_init (&q->cv, NULL);

  /* All descriptors start on the free list, linked through the same next
     field the chains use once allocated.  */
  q->free_head = 0;
  for (i = 0; i + 1 < num; i++)
    q->desc[i].next = i + 1;
  q->desc[num - 1].next = VIRTIO_QUEUE_NO_DESC;

  if (v->transport == VIRTIO_TRANSPORT_KIND_MODERN)
    {
      /* Modern: explicit desc/avail/used phys addresses + enable.  The
         vring layout is identical; sub-region bases derive from the
         offsets computed above.  */
      uint64_t desc_p = region_phys;
      uint64_t avail_p = region_phys + avail_off;
      uint64_t used_p = region_phys + used_off;
      volatile uint8_t *cc = v->modern_common;

      *(volatile uint32_t *) (cc + VIRTIO_PCIRC_QUEUE_DESC_LO) = (uint32_t) desc_p;
      *(volatile uint32_t *) (cc + VIRTIO_PCIRC_QUEUE_DESC_HI) = (uint32_t) (desc_p >> 32);
      *(volatile uint32_t *) (cc + VIRTIO_PCIRC_QUEUE_AVAIL_LO) = (uint32_t) avail_p;
      *(volatile uint32_t *) (cc + VIRTIO_PCIRC_QUEUE_AVAIL_HI) = (uint32_t) (avail_p >> 32);
      *(volatile uint32_t *) (cc + VIRTIO_PCIRC_QUEUE_USED_LO) = (uint32_t) used_p;
      *(volatile uint32_t *) (cc + VIRTIO_PCIRC_QUEUE_USED_HI) = (uint32_t) (used_p >> 32);
      *(volatile uint16_t *) (cc + VIRTIO_PCIRC_QUEUE_ENABLE) = 1;
      __sync_synchronize ();
      if (*(volatile uint16_t *) (cc + VIRTIO_PCIRC_QUEUE_ENABLE) != 1)
        {
          fprintf (stderr, "%s: queue %u: modern queue_enable readback is 0\n",
                   v->name, index);
          return EIO;
        }
      /* Cache the notify offset while queue_select still names this queue:
         notify must not re-select (that would race other submitters).  */
      q->notify_off = *(volatile uint16_t *)
          (cc + VIRTIO_PCIRC_QUEUE_NOTIFY_OFF) * v->modern_notify_mult;
    }
  else
    {
      virtio_pci_outl (v, VIRTIO_PCI_QUEUE_PFN, region_phys >> 12);
      if (virtio_pci_inl (v, VIRTIO_PCI_QUEUE_PFN) != region_phys >> 12)
        {
          fprintf (stderr, "%s: queue %u: QUEUE_PFN readback mismatch "
                  "(wrote 0x%llx, read 0x%llx)\n",
                  v->name, index, (unsigned long long) (region_phys >> 12),
                  (unsigned long long) virtio_pci_read_queue_pfn (v));
          return EIO;
        }
    }
  fprintf (stderr, "%s: queue %u: %u entries, region 0x%llx+%zu "
           "(phys 0x%llx)\n", v->name, index, num,
           (unsigned long long) (uintptr_t) region, region_size,
           (unsigned long long) region_phys);
  return 0;
}

static uint16_t
virtio_queue_desc_alloc (struct virtio_queue *q)
{
  uint16_t idx = q->free_head;
  if (idx != VIRTIO_QUEUE_NO_DESC)
    q->free_head = q->desc[idx].next;
  return idx;
}

static void
virtio_queue_desc_free (struct virtio_queue *q, uint16_t idx)
{
  q->desc[idx].next = q->free_head;
  q->free_head = idx;
}

/* Return the descriptors of a completed chain to the free list.  */
static void
virtio_queue_free_chain (struct virtio_queue *q, uint16_t head)
{
  uint16_t idx = head;
  do
    {
      uint16_t next = (q->desc[idx].flags & VIRTQ_DESC_F_NEXT)
                      ? q->desc[idx].next : VIRTIO_QUEUE_NO_DESC;
      virtio_queue_desc_free (q, idx);
      idx = next;
    }
  while (idx != VIRTIO_QUEUE_NO_DESC);
}

static error_t
virtio_queue_post_head_n (struct virtio_queue *q, const struct virtio_buf *bufs,
                          uint16_t nbufs, uint16_t *head_out, int notify)
{
  uint16_t head, prev, i;

  if (nbufs == 0 || nbufs > q->num)
    return EMSGSIZE;

  pthread_mutex_lock (&q->lock);
  head = VIRTIO_QUEUE_NO_DESC;
  prev = VIRTIO_QUEUE_NO_DESC;
  for (i = 0; i < nbufs; i++)
    {
      uint16_t idx = virtio_queue_desc_alloc (q);

      if (idx == VIRTIO_QUEUE_NO_DESC)
        {
          if (head != VIRTIO_QUEUE_NO_DESC)
            virtio_queue_free_chain (q, head);
          pthread_mutex_unlock (&q->lock);
          return EAGAIN;
        }
      if (head == VIRTIO_QUEUE_NO_DESC)
        head = idx;
      else
        {
          q->desc[prev].flags |= VIRTQ_DESC_F_NEXT;
          q->desc[prev].next = idx;
        }
      /* The core owns F_NEXT: a caller-supplied NEXT on the last buffer
         would make the device chase descriptor 0.  */
      q->desc[idx].addr = bufs[i].addr;
      q->desc[idx].len = bufs[i].len;
      q->desc[idx].flags = bufs[i].flags & ~VIRTQ_DESC_F_NEXT;
      q->desc[idx].next = 0;
      prev = idx;
    }

  /* F_NEXT is what links the descriptors of a chain; the last one has it
     clear, and only device-writable buffers carry F_WRITE.  */
  virtio_wmb ();
  q->avail_ring[(*q->avail_idx) % q->num] = head;
  virtio_wmb ();
  (*q->avail_idx)++;
  virtio_wmb ();
  if (notify)
    virtio_queue_notify_dev (q);
  if (head_out)
    *head_out = head;
  pthread_mutex_unlock (&q->lock);
  return 0;
}

error_t
virtio_queue_post_head (struct virtio_queue *q, const struct virtio_buf *bufs,
                        uint16_t nbufs, uint16_t *head_out)
{
  return virtio_queue_post_head_n (q, bufs, nbufs, head_out, 1);
}

error_t
virtio_queue_post_head_deferred (struct virtio_queue *q,
                                 const struct virtio_buf *bufs,
                                 uint16_t nbufs, uint16_t *head_out)
{
  return virtio_queue_post_head_n (q, bufs, nbufs, head_out, 0);
}

void
virtio_queue_notify_dev (struct virtio_queue *q)
{
  if (q->pci->transport == VIRTIO_TRANSPORT_KIND_MODERN)
    *(volatile uint16_t *) (q->pci->modern_notify + q->notify_off) = q->index;
  else
    virtio_pci_outw (q->pci, VIRTIO_PCI_QUEUE_NOTIFY, q->index);
}

void
virtio_queue_notify (struct virtio_queue *q)
{
  /* The fence orders the avail publishes of any deferred posts before
     the kick, independent of the posting path that preceded it.  */
  virtio_wmb ();
  virtio_queue_notify_dev (q);
}

error_t
virtio_queue_post (struct virtio_queue *q, const struct virtio_buf *bufs,
                   uint16_t nbufs)
{
  return virtio_queue_post_head (q, bufs, nbufs, NULL);
}

/* Under q->lock: consume the next used entry if one is available.
   Returns 0 with *ELEM filled, EAGAIN when the ring is empty, and EIO
   for an out-of-range id (the entry is skipped by advancing last_used
   without recycling descriptors, the K1-safe response to a corrupt
   ring).  */
static error_t
virtio_queue_pop_used_locked (struct virtio_queue *q,
                              struct virtio_used_elem *elem)
{
  if (virtio_idx_acquire (q->used_idx) == q->last_used)
    return EAGAIN;

  *elem = q->used_ring[q->last_used % q->num];
  if (elem->id >= q->num)
    {
      fprintf (stderr, "%s: queue %u: used entry id %u out of range\n",
               q->pci->name, q->index, elem->id);
      q->last_used++;
      return EIO;
    }
  virtio_queue_free_chain (q, elem->id);
  q->last_used++;
  return 0;
}

error_t
virtio_queue_wait_used (struct virtio_queue *q, int timeout_sec,
                        struct virtio_used_elem *elem)
{
  struct timespec deadline;
  error_t err;

  clock_gettime (CLOCK_REALTIME, &deadline);
  deadline.tv_sec += timeout_sec;

  pthread_mutex_lock (&q->lock);
  /* The used index is the condition itself, not a flag: config-change
     interrupts and leftover signals produce wakeups with nothing new in
     the ring, which simply loop back to waiting.  */
  while ((err = virtio_queue_pop_used_locked (q, elem)) == EAGAIN)
    {
      int werr = pthread_cond_timedwait (&q->cv, &q->lock, &deadline);

      if (werr != 0)
        {
          pthread_mutex_unlock (&q->lock);
          /* No log here: a timeout is a normal poll outcome for some
             callers (the net RX loop wakes every second), and the
             waiters that treat it as an error log it themselves.  */
          return ETIMEDOUT;
        }
    }
  pthread_mutex_unlock (&q->lock);
  return err;
}

error_t
virtio_queue_try_pop_used (struct virtio_queue *q,
                           struct virtio_used_elem *out)
{
  error_t err;

  pthread_mutex_lock (&q->lock);
  err = virtio_queue_pop_used_locked (q, out);
  pthread_mutex_unlock (&q->lock);
  return err;
}

/* Split EVENT_IDX used-notification moderation.  The device-side rule
   is vring_need_event from the uapi header QEMU imports,
   standard-headers/linux/virtio_ring.h:

       return (uint16_t)(new_idx - event_idx - 1) < (uint16_t)(new_idx - old);

   old is the used index the device recorded at its previous
   completion, new_idx the used index now, and event_idx the threshold
   published here.  QEMU records the used index at every completion,
   whether or not it interrupts, so old never exceeds new_idx.  The
   test holds exactly when old is at or below event_idx and event_idx
   is below new_idx: the threshold has to lie between the two, so the
   used index has to move past it before anything interrupts.  Right
   after the device reset there is no recorded index, and that first
   completion interrupts whatever the threshold says.  QEMU also drops
   the recorded index once the used index runs 32768 or more past it,
   so a queue nobody arms takes one interrupt each 32768 completions.

   At a quiet queue the recorded index equals the used index, so a
   threshold at the consumed position (arm) interrupts for the next
   completion and then goes quiet, and a threshold one below the current
   used index (suppress) is already passed and stays quiet.  A threshold
   published ahead of the used index stays quiet until the used index
   passes it, so no one published value makes a queue interrupt on
   every completion: the threshold has to follow consumption.  The
   recorded index never exceeds the used index, which is what makes the
   arm-at-last_used value safe: at an idle, fully drained queue the
   next push always satisfies the test.

   Every publish is a full barrier (virtio_wmb), so the store is ordered
   before the caller's recheck load of used_idx: a completion that raced
   the publish was decided under the previous threshold and may or may
   not interrupt, but it is observed by the recheck, which is why
   sleeping without the recheck is forbidden.  */
static void
virtio_queue_publish_used_event (struct virtio_queue *q, uint16_t threshold)
{
  *q->used_event = threshold;
  virtio_wmb ();
}

void
virtio_queue_set_event_idx (struct virtio_queue *q, int enabled)
{
  q->event_idx_enabled = !!enabled;
  /* Start armed at the consumed position, so the next completion
     interrupts.  After it the queue is quiet until a thread arms it
     again, apart from the interrupt QEMU forces each 32768
     completions.  A sleeper arms before every wait, and a queue that
     is only polled inline never needs the interrupt.  */
  if (q->event_idx_enabled)
    virtio_queue_enable_used_cb_prepare (q);
}

void
virtio_queue_disable_used_cb (struct virtio_queue *q)
{
  uint16_t used;

  if (!q->event_idx_enabled)
    return;
  used = virtio_idx_acquire (q->used_idx);
  pthread_mutex_lock (&q->lock);
  /* One below the current used index: the device's recorded index (the
     used index at its last completion) already exceeds the threshold,
     so pushes after this publish stay quiet while the consumer polls.
     A push racing the publish was decided under the previous threshold
     and may still interrupt; extra interrupts are harmless because
     sleeps always rearm first.  */
  virtio_queue_publish_used_event (q, (uint16_t) (used - 1));
  pthread_mutex_unlock (&q->lock);
}

uint16_t
virtio_queue_enable_used_cb_prepare (struct virtio_queue *q)
{
  uint16_t token;

  pthread_mutex_lock (&q->lock);
  token = q->last_used;
  if (q->event_idx_enabled)
    virtio_queue_publish_used_event (q, token);
  pthread_mutex_unlock (&q->lock);
  return token;
}

int
virtio_queue_poll_used (const struct virtio_queue *q, uint16_t token)
{
  return virtio_idx_acquire (q->used_idx) != token;
}

error_t
virtio_queue_wait_progress (struct virtio_queue *q, uint16_t token,
                            int timeout_sec)
{
  struct timespec deadline;
  int werr;

  clock_gettime (CLOCK_REALTIME, &deadline);
  deadline.tv_sec += timeout_sec;

  pthread_mutex_lock (&q->lock);
  /* Same predicate discipline as virtio_queue_wait_used, minus the
     consume: config-change interrupts and leftover signals produce
     wakeups with no new completions, which simply loop back to
     waiting.  */
  while (virtio_idx_acquire (q->used_idx) == token)
    {
      werr = pthread_cond_timedwait (&q->cv, &q->lock, &deadline);
      if (werr != 0)
        {
          pthread_mutex_unlock (&q->lock);
          return ETIMEDOUT;
        }
    }
  pthread_mutex_unlock (&q->lock);
  return 0;
}

error_t
virtio_queue_wait_progress_ms (struct virtio_queue *q, uint16_t token,
                               int timeout_ms)
{
  struct timespec deadline;
  int werr;

  if (timeout_ms < 0)
    timeout_ms = 0;
  clock_gettime (CLOCK_REALTIME, &deadline);
  deadline.tv_sec += timeout_ms / 1000;
  deadline.tv_nsec += (timeout_ms % 1000) * 1000 * 1000;
  if (deadline.tv_nsec >= 1000000000L)
    {
      deadline.tv_sec += 1;
      deadline.tv_nsec -= 1000000000L;
    }

  pthread_mutex_lock (&q->lock);
  /* Same predicate discipline as virtio_queue_wait_progress: the
     used index is the condition, wakeups without progress loop. */
  while (virtio_idx_acquire (q->used_idx) == token)
    {
      werr = pthread_cond_timedwait (&q->cv, &q->lock, &deadline);
      if (werr != 0)
        {
          pthread_mutex_unlock (&q->lock);
          return ETIMEDOUT;
        }
    }
  pthread_mutex_unlock (&q->lock);
  return 0;
}

/* Runs on irqhelp's own thread.  In INTx mode the ISR read is the
   device-level ack and the ownership check in one: zero means another
   device on this shared line asserted it and nothing must be touched.
   In MSI-X mode the notification itself is proof this device raised it
   (there is no shared line), and QEMU can deliver one whose ISR reads
   zero, so a zero ISR must not drop the wakeup: broadcast every queue
   whose used index moved and bump the config sequence conservatively,
   since the ISR bits cannot tell a config change from a completion.
   The ISR is still read in both modes -- it is the read-to-clear ack
   that stops the device re-raising the same condition.  Queue
   completions set bit 0, config changes bit 1 (QEMU writes 0x3 for the
   latter), so the single read dispatches both causes before irqhelp
   performs the kernel-level ack/unmask.  */
static void
virtio_irq_handler (void *ctx)
{
  struct virtio_irq *irq = ctx;
  size_t k;
  uint8_t isr = virtio_pci_read_isr (irq->pci);

  if (!irq->msix && !(isr & (VIRTIO_PCI_ISR_USED | VIRTIO_PCI_ISR_CONFIG)))
    return;

  for (k = 0; k < irq->nqueues; k++)
    {
      struct virtio_queue *q = irq->queues[k];
      int signal = 0;

      pthread_mutex_lock (&q->lock);
      /* Narrow wakeups to queues that actually have a pending used
         completion; a spurious wakeup with nothing new just loops in the
         waiter.  Config-change interrupts do not complete queues, but
         broadcast anyway for safety/compatibility.  In MSI-X mode there
         is no ISR bit to narrow with, so the used-index check is the
         only gate, and a config change with no completion still wakes
         no queue here but bumps the config sequence below.  */
      if (isr & VIRTIO_PCI_ISR_CONFIG)
        signal = 1;
      else
        signal = virtio_idx_acquire (q->used_idx) != q->last_used;
      if (signal)
        pthread_cond_broadcast (&q->cv);
      pthread_mutex_unlock (&q->lock);
    }

  if ((isr & VIRTIO_PCI_ISR_CONFIG) || (irq->msix && !(isr & VIRTIO_PCI_ISR_USED)))
    {
      pthread_mutex_lock (&irq->lock);
      irq->config_seq++;
      pthread_cond_broadcast (&irq->cv);
      pthread_mutex_unlock (&irq->lock);
    }
}

/* The INTx install exactly as it was before MSI-X existed: gsi = -1
   makes irqhelp translate bus/dev/fun through ACPI.  Kept as its own
   step so the MSI-X path can fall back to it unchanged.  */
static error_t
virtio_irq_install_intx (struct virtio_irq *irq, struct virtio_pci_dev *v)
{
  pthread_t thread;
  error_t err;

  irq->msix = 0;
  irq->irq = irqhelp_install_interrupt_handler (-1, v->dev->bus, v->dev->dev,
                                                v->dev->func,
                                                virtio_irq_handler, irq);
  if (!irq->irq)
    {
      fprintf (stderr, "%s: irqhelp_install_interrupt_handler failed\n",
               v->name);
      return EIO;
    }

  err = pthread_create (&thread, NULL, irqhelp_server_loop, irq->irq);
  if (err)
    {
      virtio_irq_uninstall (irq);
      return err;
    }
  pthread_detach (thread);
  return 0;
}

#if VIRTIO_MSIX_ENABLED_BUILD
/* Try the single-vector MSI-X delivery path.  The kernel vector is
   allocated and registered first (that needs no device state), the
   transport then programs entry 0 / enables / assigns vectors, and the
   server loop starts last so no notification can arrive before the
   handler thread is pumping.  Any failure releases whatever was taken
   -- the transport rolls its own state back, the helper release drops
   the kernel vector -- and reports the error so the caller falls back
   to INTx with the device untouched.  QUEUE_INDEXES is the q->index of
   every installed queue for the vector registers.  */
static error_t
virtio_irq_install_msix (struct virtio_irq *irq, struct virtio_pci_dev *v,
                         const uint16_t *queue_indexes, size_t nqueues)
{
  pthread_t thread;
  struct irq *handler;
  uint32_t addr_lo = 0, addr_hi = 0, data = 0;
  error_t err;

  handler = irqhelp_install_msix_handler (v->dev->bus, v->dev->dev,
                                          v->dev->func,
                                          virtio_irq_handler, irq,
                                          &addr_lo, &addr_hi, &data);
  if (!handler)
    {
      fprintf (stderr, "%s: irqhelp_install_msix_handler failed; "
               "falling back to INTx\n", v->name);
      return EIO;
    }
  irq->irq = handler;

  err = virtio_pci_msix_enable (v, addr_lo, addr_hi, data,
                                queue_indexes, nqueues);
  if (err)
    {
      fprintf (stderr, "%s: MSI-X enable failed (%s); falling back to INTx\n",
               v->name, strerror (err));
      irqhelp_remove_interrupt_handler (handler);
      irq->irq = NULL;
      return err;
    }
  irq->msix = 1;

  err = pthread_create (&thread, NULL, irqhelp_server_loop, irq->irq);
  if (err)
    {
      virtio_pci_msix_disable (v);
      irq->msix = 0;
      virtio_irq_uninstall (irq);
      return err;
    }
  pthread_detach (thread);
  return 0;
}
#endif /* VIRTIO_MSIX_ENABLED_BUILD */

error_t
virtio_irq_install (struct virtio_irq *irq, struct virtio_pci_dev *v,
                    struct virtio_queue **queues, size_t nqueues)
{
  uint16_t queue_indexes[VIRTIO_IRQ_MAX_QUEUES];
  error_t err;
  size_t k;
  int usable;

  if (nqueues == 0 || nqueues > VIRTIO_IRQ_MAX_QUEUES)
    return EINVAL;

  /* Refuse a second install on the same state: re-initializing the
     mutex/condvar under a live server-loop thread (or leaking the
     first handler's kernel vector) would corrupt delivery silently.
     Callers must uninstall first.  */
  if (irq->irq)
    return EBUSY;

  irq->pci = v;
  irq->nqueues = nqueues;
  for (k = 0; k < nqueues; k++)
    {
      irq->queues[k] = queues[k];
      queue_indexes[k] = queues[k]->index;
    }
  pthread_mutex_init (&irq->lock, NULL);
  pthread_cond_init (&irq->cv, NULL);
  irq->config_seq = 0;
  irq->msix = 0;
  irq->irq = NULL;

  usable = virtio_pci_msix_usable (v);
  err = irqhelp_init ();
  if (err)
    return err;

  /* MSI-X first when the device offers it; INTx is the fallback and is
     only reached with the transport fully rolled back, so the config
     base and the INTx line are exactly as before the attempt.  A
     legacy-only build compiles this branch out entirely, including the
     reference to irqhelp_install_msix_handler.  */
#if VIRTIO_MSIX_ENABLED_BUILD
  if (usable)
    {
      err = virtio_irq_install_msix (irq, v, queue_indexes, nqueues);
      if (err == 0)
        return 0;
      fprintf (stderr, "%s: MSI-X unavailable (%s), using INTx\n",
               v->name, strerror (err));
    }
  else
    fprintf (stderr, "%s: no usable MSI-X capability, using INTx\n", v->name);
#else
  (void) usable;
  (void) queue_indexes;
  /* Takeover without a preceding reset: the probe-seeded mirror says a
     predecessor left MSI-X enabled, which would leave INTx dead.
     Disable it device-side (legacy disable needs no new symbols) so
     the INTx handler below can actually fire.  Normal bring-up resets
     first and never reaches this with the mirror set.  */
  if (v->msix_enabled)
    {
      fprintf (stderr, "%s: device left MSI-X-enabled by a previous "
               "driver; disabling before INTx install\n", v->name);
      virtio_pci_msix_disable (v);
    }
  fprintf (stderr, "%s: legacy-only build, using INTx\n", v->name);
#endif

  return virtio_irq_install_intx (irq, v);
}

/* Idempotent.  Order mirrors NetBSD's virtio_child_detach: quiesce the
   device first (stops new INTx asserts / MSI-X notifications and clears
   the ISR; quiesce also disables MSI-X), then drop the handler, which
   for an MSI-X install releases the kernel vector.  Dropping the
   receive right marks the kernel-side user_intr_t dead; gnumach has no
   device_intr_unregister RPC, so intr_thread reaps the entry (and
   unmasks the line) on its next sweep.  Doing this before exit means
   the entry never outlives the process with unacked irqs pending from
   our device.  */
void
virtio_irq_uninstall (struct virtio_irq *irq)
{
  struct irq *handler = irq->irq;
  if (!handler)
    return;
  irq->irq = NULL;
  irq->msix = 0;
  virtio_pci_quiesce (irq->pci);
  irqhelp_remove_interrupt_handler (handler);
}

error_t
virtio_irq_wait_config (struct virtio_irq *irq, int timeout_sec,
                        uint32_t *seq)
{
  struct timespec deadline;
  int werr;

  clock_gettime (CLOCK_REALTIME, &deadline);
  deadline.tv_sec += timeout_sec;

  pthread_mutex_lock (&irq->lock);
  while (irq->config_seq == *seq)
    {
      werr = pthread_cond_timedwait (&irq->cv, &irq->lock, &deadline);
      if (werr != 0)
        {
          pthread_mutex_unlock (&irq->lock);
          return ETIMEDOUT;
        }
    }
  *seq = irq->config_seq;
  pthread_mutex_unlock (&irq->lock);
  return 0;
}
