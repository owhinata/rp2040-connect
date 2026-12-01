// SPDX-License-Identifier: MIT
//! An async mutex for values that tasks of several executors wait for
//! (the firmware's ordinary executor and its two interrupt executors), as
//! the RTOS builds' k_mutex is for their threads.
//!
//! embassy-sync's `Mutex` keeps one waker: a second waiter that registers
//! wakes the first one, which registers again and wakes the second, and
//! so on until the lock is released. Two waiters on two interrupt
//! executors then preempt each other in turn and the thread level, which
//! may hold the lock, does not run. [`FairMutex`] queues its waiters
//! (embassy-sync's `FairSemaphore` with one permit): each one is woken
//! once, when the lock is its turn, first come, first served.
//!
//! [`FAIR_MUTEX_WAITERS`] tasks may wait at the same time (one size for
//! all, so that the queue's code is there once). One more waits by
//! yielding until there is room in the queue (it is still served, later).

#![no_std]

use core::cell::UnsafeCell;
use core::ops::{Deref, DerefMut};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::semaphore::{FairSemaphore, Semaphore, SemaphoreReleaser};

/// The tasks that wait in the queue at the same time (the firmware's
/// locks have at most four users besides the holder). The size of the
/// firmware's other queued locks (crates/nina, crates/i2c-dw), whose
/// semaphore's code is then the same.
pub const FAIR_MUTEX_WAITERS: usize = 8;

type Sem = FairSemaphore<CriticalSectionRawMutex, FAIR_MUTEX_WAITERS>;

/// A value behind an async lock whose waiters queue in order.
pub struct FairMutex<T> {
    sem: Sem,
    value: UnsafeCell<T>,
}

// SAFETY: the value is reached only through a guard, and a guard exists
// only while the semaphore's one permit is held: one context at a time,
// whichever executor or core it runs on (the semaphore's state is behind
// a critical section).
unsafe impl<T: Send> Sync for FairMutex<T> {}

impl<T> FairMutex<T> {
    pub const fn new(value: T) -> Self {
        Self {
            sem: FairSemaphore::new(1),
            value: UnsafeCell::new(value),
        }
    }

    /// Waits for the lock, after the tasks that waited before.
    pub async fn lock(&self) -> FairMutexGuard<'_, T> {
        loop {
            match self.sem.acquire(1).await {
                Ok(permit) => return FairMutexGuard::new(self, permit),
                // The queue is full: try again after the others ran.
                Err(_) => embassy_futures::yield_now().await,
            }
        }
    }

    /// The lock if it is free and no task waits for it.
    pub fn try_lock(&self) -> Option<FairMutexGuard<'_, T>> {
        self.sem
            .try_acquire(1)
            .map(|permit| FairMutexGuard::new(self, permit))
    }
}

/// The lock held: the value, until the guard is dropped (which wakes the
/// next waiter).
pub struct FairMutexGuard<'a, T> {
    mutex: &'a FairMutex<T>,
    _permit: SemaphoreReleaser<'a, Sem>,
}

impl<'a, T> FairMutexGuard<'a, T> {
    fn new(mutex: &'a FairMutex<T>, permit: SemaphoreReleaser<'a, Sem>) -> Self {
        Self {
            mutex,
            _permit: permit,
        }
    }
}

impl<T> Deref for FairMutexGuard<'_, T> {
    type Target = T;

    fn deref(&self) -> &T {
        // SAFETY: this guard holds the permit: no other guard exists.
        unsafe { &*self.mutex.value.get() }
    }
}

impl<T> DerefMut for FairMutexGuard<'_, T> {
    fn deref_mut(&mut self) -> &mut T {
        // SAFETY: this guard holds the permit: no other guard exists, and
        // the guard is borrowed mutably.
        unsafe { &mut *self.mutex.value.get() }
    }
}
