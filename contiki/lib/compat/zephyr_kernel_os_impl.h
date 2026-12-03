/* SPDX-License-Identifier: Apache-2.0 */
/* The Contiki-NG primitives of the generic kernel part of the Zephyr
 * compatibility layer (common/compat/port/zephyr_kernel_os.h, which states
 * what each must do; read only through it).
 *
 * Contiki-NG has no threads: its processes are protothreads that its main
 * loop (os/contiki-main.c) runs one after another on the one stack, and a
 * process that runs cannot be left for another until it returns.  To the
 * layer that main loop, with every process in it, is its one thread; the
 * interrupt handlers are its ISRs.  The state is zephyr_kernel_os.c's.
 *
 *   thread               the main loop: one handle (z_os_contiki_main),
 *                        priority 0
 *   z_os_thread_start()  -ENOSYS: there is no second thread.  The build
 *                        adds no source of the layer that starts one
 *                        (zephyr_init.c, zephyr_work.c, shell_serial.c,
 *                        ...: contiki/lib/compat/compat.cmake)
 *   z_os_task_lock()     PRIMASK, with a nesting count
 *   z_os_isr_lock()      PRIMASK (save_and_disable_interrupts())
 *   wake flag            one flag, set by z_os_wake() and
 *                        z_os_wake_from_isr()
 *   z_os_wait(),         WFI until the flag is set or the time has come
 *   z_os_sleep()         (the platform's idle_arch_wait(), idle time as
 *                        the main loop's idle wait): the calling process holds
 *                        the main loop, so no other process runs meanwhile;
 *                        the interrupt handlers do.  The shell's commands
 *                        that wait are protothreads instead
 *                        (contiki/lib/shell/shell_pt.h); only a command run
 *                        on no session waits here
 *   z_os_thread_local_*()  one pointer, which the shell's sessions set to
 *                        their console while they run a line or a
 *                        command's protothread (contiki/lib/shell)
 *   k_mutex              a nesting count: with one thread no other holder
 *                        can exist, so a lock never waits.  A protothread
 *                        does not hold one across a wait (design/contiki-port.md)
 *   Z_OS_ASSERT()        app_assert_failed() of the fatal error exit
 *                        (common/compat/port/pico_sdk/fault.c: records the
 *                        file and line, restarts the board), as the
 *                        FreeRTOS build's configASSERT()
 */

#ifndef CONTIKI_LIB_COMPAT_ZEPHYR_KERNEL_OS_IMPL_H
#define CONTIKI_LIB_COMPAT_ZEPHYR_KERNEL_OS_IMPL_H

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hardware/sync.h"
#include "hardware/timer.h"
#include "pico/platform.h"
#include "pico/time.h"

#include "idle-arch.h"
#include "rp2040_timer_us.h"

/* Types and constants ------------------------------------------------------*/

struct z_os_contiki_thread {
  char name[32];
};

typedef struct z_os_contiki_thread *z_os_thread_t;
typedef int z_os_prio_t;
typedef uint32_t z_os_ticks_t;
typedef int z_os_woken_t;

/* Contiki-NG's clock: 1 ms (CLOCK_SECOND 1000, contiki/platform). */
#define Z_OS_TICKS_FOREVER    UINT32_MAX
#define Z_OS_TICK_HZ          1000
#define Z_OS_THREAD_NAME_SIZE 32
#define Z_OS_THREAD_RESERVED  0

struct k_mutex {
  uint32_t count;
};

#define Z_MUTEX_INITIALIZER(obj) { .count = 0 }

/* common/compat/port/pico_sdk/fault.c */
void app_assert_failed(const char *file, int line);

#define Z_OS_ASSERT(test) \
        do { \
          if(!(test)) { \
            app_assert_failed(__FILE__, __LINE__); \
          } \
        } while(0)

/* zephyr_kernel_os.c */
extern struct z_os_contiki_thread z_os_contiki_main;
extern void *z_os_contiki_local;
extern volatile bool z_os_contiki_woken;
extern uint32_t z_os_contiki_lock_count;
extern uint32_t z_os_contiki_lock_state;

/* Context and lock ---------------------------------------------------------*/

static inline bool
z_os_in_isr(void)
{
  return __get_current_exception() != 0;
}
/*---------------------------------------------------------------------------*/
/* The main loop runs from main()'s first line: nothing comes before it. */
static inline bool
z_os_pre_kernel(void)
{
  return false;
}
/*---------------------------------------------------------------------------*/
static inline void
z_os_task_lock(void)
{
  uint32_t state = save_and_disable_interrupts();

  if(z_os_contiki_lock_count++ == 0) {
    z_os_contiki_lock_state = state;
  }
}
/*---------------------------------------------------------------------------*/
static inline void
z_os_task_unlock(void)
{
  if(--z_os_contiki_lock_count == 0) {
    restore_interrupts(z_os_contiki_lock_state);
  }
}
/*---------------------------------------------------------------------------*/
static inline uint32_t
z_os_isr_lock(void)
{
  return save_and_disable_interrupts();
}
/*---------------------------------------------------------------------------*/
static inline void
z_os_isr_unlock(uint32_t state)
{
  restore_interrupts(state);
}
/* Threads ------------------------------------------------------------------*/

static inline z_os_thread_t
z_os_thread_self(void)
{
  return &z_os_contiki_main;
}
/*---------------------------------------------------------------------------*/
static inline z_os_prio_t
z_os_thread_prio_self(void)
{
  return 0;
}
/*---------------------------------------------------------------------------*/
static inline int
z_os_thread_start(void (*fn)(void *arg), const char *name, void *stack,
                  size_t stack_size, int prio, void *arg, z_os_thread_t *tid)
{
  (void)fn;
  (void)name;
  (void)stack;
  (void)stack_size;
  (void)prio;
  (void)arg;
  (void)tid;
  return -ENOSYS;
}
/*---------------------------------------------------------------------------*/
/* Only a thread that z_os_thread_start() made ends. */
static inline void
z_os_thread_exit(void)
{
  panic("z_os_thread_exit");
}
/*---------------------------------------------------------------------------*/
static inline char *
z_os_thread_name(z_os_thread_t tid)
{
  return tid->name;
}
/*---------------------------------------------------------------------------*/
/* No other thread to give the turn to. */
static inline void
z_os_yield(void)
{
}
/*---------------------------------------------------------------------------*/
static inline void *
z_os_thread_local_get(void)
{
  return z_os_contiki_local;
}
/*---------------------------------------------------------------------------*/
static inline void
z_os_thread_local_set(void *value)
{
  z_os_contiki_local = value;
}
/* Waits and wakes ------------------------------------------------------------*/

/* Waits until the wake flag is set or the TIMER reaches END_US
 * (UINT64_MAX: no end), with the platform's wait (idle-arch.h: WFI with
 * the interrupts masked, its time idle).  A wake from an interrupt handler
 * ends the wait: the handler's interrupt is pending, also when it comes
 * between the check and the WFI.
 */
static inline void
z_os_contiki_wait_until(uint64_t end_us, bool for_wake)
{
  while(!(for_wake && z_os_contiki_woken)) {
    if(end_us != UINT64_MAX && rp2040_timer_us() >= end_us) {
      return;
    }
    idle_arch_wait(for_wake ? &z_os_contiki_woken : NULL, end_us);
  }
}
/*---------------------------------------------------------------------------*/
/* The tick + TICKS, the tick being Contiki-NG's clock_time(). */
static inline uint64_t
z_os_contiki_tick_end(z_os_ticks_t ticks)
{
  return (rp2040_timer_us() / 1000 + ticks) * 1000;
}
/*---------------------------------------------------------------------------*/
static inline void
z_os_wait_prepare(void)
{
  z_os_contiki_woken = false;
}
/*---------------------------------------------------------------------------*/
static inline void
z_os_wait(z_os_ticks_t ticks)
{
  z_os_contiki_wait_until(
    ticks == Z_OS_TICKS_FOREVER ? UINT64_MAX : z_os_contiki_tick_end(ticks), true);
  z_os_contiki_woken = false;
}
/*---------------------------------------------------------------------------*/
static inline void
z_os_wake(z_os_thread_t tid)
{
  (void)tid;
  z_os_contiki_woken = true;
}
/*---------------------------------------------------------------------------*/
/* The main loop is not "more urgent" than itself: no switch. */
static inline void
z_os_wake_from_isr(z_os_thread_t tid, z_os_woken_t *woken)
{
  (void)tid;
  (void)woken;
  z_os_contiki_woken = true;
}
/*---------------------------------------------------------------------------*/
static inline void
z_os_yield_from_isr(z_os_woken_t woken)
{
  (void)woken;
}
/* Time ---------------------------------------------------------------------*/

static inline void
z_os_sleep(z_os_ticks_t ticks)
{
  z_os_contiki_wait_until(z_os_contiki_tick_end(ticks), false);
}
/*---------------------------------------------------------------------------*/
static inline void
z_os_suspend(void)
{
  idle_arch_wait(NULL, UINT64_MAX);
}
/*---------------------------------------------------------------------------*/
static inline void
z_os_busy_wait_us(uint32_t us)
{
  busy_wait_us_32(us);
}
/*---------------------------------------------------------------------------*/
static inline uint64_t
z_os_clock_us(void)
{
  return rp2040_timer_us();
}
/* Mutexes --------------------------------------------------------------------*/

static inline int
z_os_mutex_init(struct k_mutex *mutex)
{
  mutex->count = 0;
  return 0;
}
/*---------------------------------------------------------------------------*/
static inline bool
z_os_mutex_lock(struct k_mutex *mutex, z_os_ticks_t ticks)
{
  (void)ticks;
  mutex->count++;
  return true;
}
/*---------------------------------------------------------------------------*/
static inline int
z_os_mutex_unlock(struct k_mutex *mutex)
{
  if(mutex->count == 0) {
    return -EINVAL;
  }
  mutex->count--;
  return 0;
}
/*---------------------------------------------------------------------------*/
#endif /* CONTIKI_LIB_COMPAT_ZEPHYR_KERNEL_OS_IMPL_H */
