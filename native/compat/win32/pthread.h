/*
 * pthread.h — minimal Win32 shim for csros2_rcl (csharp-ros2 addition, not from swift-ros2).
 *
 * The rcl bridge sources (bridges/rcl/*.c, copied unchanged from swift-ros2) use the small
 * pthread subset below for their per-entity wait threads and io mutexes. Windows has no
 * pthread.h, so CMake puts this directory on the include path for csros2_rcl on WIN32 only.
 * Semantics kept: pthread_join blocks until the thread exits; pthread_equal(pthread_self(), t)
 * detects a self-join (the bridge refuses destroy from its own callback thread).
 */
#ifndef CSROS2_WIN32_PTHREAD_H
#define CSROS2_WIN32_PTHREAD_H

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <process.h>
#include <stdlib.h>

typedef struct {
    HANDLE handle; /* NULL for a pthread_self() value */
    DWORD id;
} pthread_t;

typedef struct {
    SRWLOCK lock;
} pthread_mutex_t;

typedef void pthread_attr_t;
typedef void pthread_mutexattr_t;

typedef struct {
    void *(*start)(void *);
    void *arg;
} csros2_pthread_start_t;

static unsigned __stdcall csros2_pthread_trampoline(void *p) {
    csros2_pthread_start_t s = *(csros2_pthread_start_t *)p;
    free(p);
    (void)s.start(s.arg);
    return 0;
}

static __inline int pthread_create(pthread_t *t, const pthread_attr_t *attr, void *(*start)(void *), void *arg) {
    (void)attr;
    csros2_pthread_start_t *s = (csros2_pthread_start_t *)malloc(sizeof(*s));
    if (!s) return -1;
    s->start = start;
    s->arg = arg;
    unsigned id = 0;
    uintptr_t h = _beginthreadex(NULL, 0, csros2_pthread_trampoline, s, 0, &id);
    if (h == 0) {
        free(s);
        return -1;
    }
    t->handle = (HANDLE)h;
    t->id = (DWORD)id;
    return 0;
}

static __inline int pthread_join(pthread_t t, void **ret) {
    if (ret) *ret = NULL;
    if (!t.handle) return -1;
    if (t.id == GetCurrentThreadId()) return -1; /* EDEADLK */
    if (WaitForSingleObject(t.handle, INFINITE) != WAIT_OBJECT_0) return -1;
    CloseHandle(t.handle);
    return 0;
}

static __inline pthread_t pthread_self(void) {
    pthread_t t;
    t.handle = NULL;
    t.id = GetCurrentThreadId();
    return t;
}

static __inline int pthread_equal(pthread_t a, pthread_t b) { return a.id == b.id; }

static __inline int pthread_mutex_init(pthread_mutex_t *m, const pthread_mutexattr_t *attr) {
    (void)attr;
    InitializeSRWLock(&m->lock);
    return 0;
}

static __inline int pthread_mutex_destroy(pthread_mutex_t *m) {
    (void)m;
    return 0;
}

static __inline int pthread_mutex_lock(pthread_mutex_t *m) {
    AcquireSRWLockExclusive(&m->lock);
    return 0;
}

static __inline int pthread_mutex_unlock(pthread_mutex_t *m) {
    ReleaseSRWLockExclusive(&m->lock);
    return 0;
}

#endif /* CSROS2_WIN32_PTHREAD_H */
