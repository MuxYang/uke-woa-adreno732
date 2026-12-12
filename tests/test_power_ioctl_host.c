#include <assert.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>

#include "a740_power_ioctl.h"

typedef struct {
    atomic_uint owners;
    unsigned payload;
    unsigned *frees;
} TestRequest;

static TestRequest *new_request(unsigned *frees)
{
    TestRequest *request = malloc(sizeof(*request));
    assert(request != NULL);
    atomic_init(&request->owners, A740_IOCTL_OWNERS);
    request->payload = 42;
    request->frees = frees;
    return request;
}

static void release(TestRequest *request, unsigned owner)
{
    unsigned previous = atomic_fetch_and(&request->owners, ~owner);
    assert((previous & owner) != 0);
    if (A740IoctlLastOwner(previous, owner)) {
        ++*request->frees;
        free(request);
    }
}

static void *late_completion(void *context)
{
    TestRequest *request = context;
    assert(request->payload == 42);
    release(request, A740_IOCTL_WORKER);
    return NULL;
}

static void test_power_actions(void)
{
    assert(!A740PowerIsSystemDown(0)); /* PowerActionNone */
    assert(!A740PowerIsSystemDown(1)); /* PowerActionReserved */
    assert(!A740PowerIsSystemDown(2)); /* PowerActionSleep */
    assert(A740PowerIsSystemDown(A740_POWER_HIBERNATE));
    assert(A740PowerIsSystemDown(A740_POWER_SHUTDOWN));
    assert(A740PowerIsSystemDown(A740_POWER_SHUTDOWN_RESET));
    assert(A740PowerIsSystemDown(A740_POWER_SHUTDOWN_OFF));
    assert(!A740PowerIsSystemDown(7)); /* PowerActionWarmEject */
    assert(!A740PowerIsSystemDown(8)); /* PowerActionDisplayOff */
}

static void test_release_orders(void)
{
    unsigned frees = 0;
    TestRequest *request = new_request(&frees);
    release(request, A740_IOCTL_WORKER); /* normal completion */
    assert(frees == 0 && request->payload == 42);
    assert(atomic_load(&request->owners) == A740_IOCTL_CALLER);
    release(request, A740_IOCTL_CALLER);
    assert(frees == 1);

    request = new_request(&frees);
    release(request, A740_IOCTL_CALLER); /* timed out; cancel can be ignored */
    assert(frees == 1 && request->payload == 42);
    assert(atomic_load(&request->owners) == A740_IOCTL_WORKER);
    release(request, A740_IOCTL_WORKER); /* late lower completion */
    assert(frees == 2);

    request = new_request(&frees);
    release(request, A740_IOCTL_WORKER); /* failed to start: caller drops both */
    assert(frees == 2);
    release(request, A740_IOCTL_CALLER);
    assert(frees == 3);
}

static void test_timeout_completion_race(void)
{
    unsigned frees = 0;
    for (unsigned i = 0; i < 128; ++i) {
        pthread_t worker;
        TestRequest *request = new_request(&frees);
        assert(pthread_create(&worker, NULL, late_completion, request) == 0);
        release(request, A740_IOCTL_CALLER);
        assert(pthread_join(worker, NULL) == 0);
        assert(frees == i + 1);
    }
}

int main(void)
{
    test_power_actions();
    assert(A740IoctlCanQueue(5, 5, 0, 0, 0));  /* initial lazy start */
    assert(A740IoctlCanQueue(5, 5, 0, 1, 1));  /* reuse */
    assert(!A740IoctlCanQueue(5, 5, 1, 1, 1)); /* stop won the lock */
    assert(!A740IoctlCanQueue(5, 6, 0, 0, 0)); /* stale caller after restart */
    assert(!A740IoctlCanQueue(6, 6, 0, 0, 1)); /* old worker completing late */
    assert(A740IoctlCanQueue(6, 6, 0, 0, 0));  /* last access complete */
    test_release_orders();
    test_timeout_completion_race();
    puts("PASS: system power-action classification, ignored cancel, ownership and late completion race");
    return 0;
}
