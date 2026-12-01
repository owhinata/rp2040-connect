// SPDX-License-Identifier: MIT
//! FairMutex: two waiters do not wake each other (embassy-sync's Mutex
//! does), the waiters are served in order, try_lock() does not jump the
//! queue, a waiter beyond the queue's size is still served.

use std::future::Future;
use std::pin::pin;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::task::{Context, Poll, Wake, Waker};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use fair_mutex::{FAIR_MUTEX_WAITERS, FairMutex};

/// A waker that counts its wakes.
struct Count(AtomicUsize);

impl Wake for Count {
    fn wake(self: Arc<Self>) {
        self.0.fetch_add(1, Ordering::Relaxed);
    }
}

fn counter() -> (Arc<Count>, Waker) {
    let c = Arc::new(Count(AtomicUsize::new(0)));
    (c.clone(), Waker::from(c))
}

fn wakes(c: &Count) -> usize {
    c.0.load(Ordering::Relaxed)
}

fn poll<F: Future>(f: std::pin::Pin<&mut F>, w: &Waker) -> Poll<F::Output> {
    f.poll(&mut Context::from_waker(w))
}

/// What the firmware had: with the lock held, each poll of one waiter
/// wakes the other.
#[test]
fn embassy_mutex_waiters_wake_each_other() {
    let m: Mutex<CriticalSectionRawMutex, u32> = Mutex::new(0);
    let held = m.try_lock().unwrap();
    let (ca, wa) = counter();
    let (cb, wb) = counter();
    let mut a = pin!(m.lock());
    let mut b = pin!(m.lock());
    assert!(poll(a.as_mut(), &wa).is_pending());
    assert!(poll(b.as_mut(), &wb).is_pending());
    assert_eq!(wakes(&ca), 1);
    assert!(poll(a.as_mut(), &wa).is_pending());
    assert_eq!(wakes(&cb), 1);
    drop(held);
}

#[test]
fn waiters_do_not_wake_each_other_and_are_served_in_order() {
    let m: FairMutex<u32> = FairMutex::new(0);
    let held = m.try_lock().unwrap();
    let (ca, wa) = counter();
    let (cb, wb) = counter();
    let mut a = pin!(m.lock());
    let mut b = pin!(m.lock());
    for _ in 0..3 {
        assert!(poll(a.as_mut(), &wa).is_pending());
        assert!(poll(b.as_mut(), &wb).is_pending());
    }
    assert_eq!((wakes(&ca), wakes(&cb)), (0, 0));

    // The release wakes the first waiter only.
    drop(held);
    assert_eq!((wakes(&ca), wakes(&cb)), (1, 0));
    // The second one cannot take it before the first.
    assert!(poll(b.as_mut(), &wb).is_pending());
    let Poll::Ready(mut ga) = poll(a.as_mut(), &wa) else {
        panic!("the first waiter is not served");
    };
    *ga += 1;
    assert!(m.try_lock().is_none());
    drop(ga);
    assert_eq!(wakes(&cb), 1);
    let Poll::Ready(gb) = poll(b.as_mut(), &wb) else {
        panic!("the second waiter is not served");
    };
    assert_eq!(*gb, 1);
}

#[test]
fn try_lock_does_not_pass_a_waiter() {
    let m: FairMutex<()> = FairMutex::new(());
    let held = m.try_lock().unwrap();
    let (_ca, wa) = counter();
    let mut a = pin!(m.lock());
    assert!(poll(a.as_mut(), &wa).is_pending());
    drop(held);
    assert!(m.try_lock().is_none());
    assert!(poll(a.as_mut(), &wa).is_ready());
}

#[test]
fn a_waiter_beyond_the_queue_is_served() {
    let m: FairMutex<u32> = FairMutex::new(0);
    let held = m.try_lock().unwrap();
    let w: Vec<_> = (0..FAIR_MUTEX_WAITERS).map(|_| counter()).collect();
    let mut queued: Vec<_> = (0..FAIR_MUTEX_WAITERS)
        .map(|_| Box::pin(m.lock()))
        .collect();
    for (f, (_, waker)) in queued.iter_mut().zip(&w) {
        assert!(poll(f.as_mut(), waker).is_pending());
    }
    // The queue is full: the next one yields (wakes itself) and tries
    // again.
    let (cx, wx) = counter();
    let mut extra = pin!(m.lock());
    assert!(poll(extra.as_mut(), &wx).is_pending());
    assert_eq!(wakes(&cx), 1);
    drop(held);
    for (f, (_, waker)) in queued.iter_mut().zip(&w) {
        let Poll::Ready(g) = poll(f.as_mut(), waker) else {
            panic!("a queued waiter is not served");
        };
        assert!(poll(extra.as_mut(), &wx).is_pending());
        drop(g);
    }
    assert!(poll(extra.as_mut(), &wx).is_ready());
}
