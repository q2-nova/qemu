/* Linux socket ABI regression; no connection or external network is needed. */
#define _GNU_SOURCE
#include <errno.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <unistd.h>

static unsigned checks, failures;
static void check(int ok, unsigned id)
{
    checks++;
    if (!ok) { failures++; printf("TCP_CONGESTION_FAIL %u\n", id); }
}

int main(void)
{
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return 2;
    unsigned char full[16];
    memset(full, 0xa5, sizeof(full));
    socklen_t length = sizeof(full);
    int rc = getsockopt(fd, IPPROTO_TCP, TCP_CONGESTION, full, &length);
    check(rc == 0 && length == sizeof(full) && memchr(full, 0, sizeof(full)), 1);
    /* A bad baseline must not make later string operations unsafe. */
    if (failures) { close(fd); return 23; }
    size_t name_length = strnlen((char *)full, sizeof(full));
    check(name_length > 0 && name_length < sizeof(full), 2);
    if (failures) { close(fd); return 23; }

    const unsigned capacities[] = {0, 1, 2, 3, 4, 5, 8, 15, 16, 17, 64};
    for (unsigned n = 0; n < sizeof(capacities) / sizeof(capacities[0]); n++) {
        unsigned char data[80], expected[80];
        memset(data, 0xa5, sizeof(data));
        memset(expected, 0xa5, sizeof(expected));
        unsigned used = capacities[n] < 16 ? capacities[n] : 16;
        memcpy(expected + 8, full, used);
        length = capacities[n];
        rc = getsockopt(fd, IPPROTO_TCP, TCP_CONGESTION, data + 8, &length);
        check(rc == 0 && length == used && !memcmp(data, expected, sizeof(data)), 10 + n);
    }
    length = 0;
    check(getsockopt(fd, IPPROTO_TCP, TCP_CONGESTION, NULL, &length) == 0 && length == 0, 30);
    length = (socklen_t)-1;
    errno = 0;
    rc = getsockopt(fd, IPPROTO_TCP, TCP_CONGESTION, full, &length);
    check(rc == -1 && errno == EINVAL, 31);

    long page = sysconf(_SC_PAGESIZE);
    unsigned char *mapping = mmap(NULL, (size_t)page * 2, PROT_READ | PROT_WRITE,
                                  MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (mapping == MAP_FAILED || mprotect(mapping + page, page, PROT_NONE)) return 2;
    unsigned char *bad = mapping + page;
    length = 16;
    errno = 0;
    rc = getsockopt(fd, IPPROTO_TCP, TCP_CONGESTION, bad, &length);
    check(rc == -1 && errno == EFAULT, 32);
    errno = 0;
    rc = getsockopt(fd, IPPROTO_TCP, TCP_CONGESTION, full, (socklen_t *)bad);
    check(rc == -1 && errno == EFAULT, 33);
    length = 64;
    memset(bad - 16, 0xa5, 16);
    rc = getsockopt(fd, IPPROTO_TCP, TCP_CONGESTION, bad - 16, &length);
    check(rc == 0 && length == 16 && !memcmp(bad - 16, full, 16), 34);

    /* Setting the current algorithm requires no optional algorithm/module. */
    check(setsockopt(fd, IPPROTO_TCP, TCP_CONGESTION, full, name_length) == 0, 40);
    check(setsockopt(fd, IPPROTO_TCP, TCP_CONGESTION, full, name_length + 1) == 0, 41);
    memcpy(bad - name_length, full, name_length);
    check(setsockopt(fd, IPPROTO_TCP, TCP_CONGESTION, bad - name_length, name_length) == 0, 42);
    memcpy(bad - name_length - 1, full, name_length + 1);
    check(setsockopt(fd, IPPROTO_TCP, TCP_CONGESTION, bad - name_length - 1, 1024) == 0, 43);
    errno = 0;
    rc = setsockopt(fd, IPPROTO_TCP, TCP_CONGESTION, bad, 1);
    check(rc == -1 && errno == EFAULT, 44);
    errno = 0;
    rc = setsockopt(fd, IPPROTO_TCP, TCP_CONGESTION, bad, 0);
    check(rc == -1 && errno == EINVAL, 45);
    errno = 0;
    rc = setsockopt(fd, IPPROTO_TCP, TCP_CONGESTION, full, (socklen_t)-1);
    check(rc == -1 && errno == EINVAL, 46);
    length = 16;
    unsigned char after[16];
    rc = getsockopt(fd, IPPROTO_TCP, TCP_CONGESTION, after, &length);
    check(rc == 0 && length == 16 && !memcmp(after, full, 16), 47);

    int value = 1, readback = 0;
    length = sizeof(readback);
    check(setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &value, sizeof(value)) == 0, 50);
    rc = getsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &readback, &length);
    check(rc == 0 && length == sizeof(readback) && readback == 1, 51);
    munmap(mapping, (size_t)page * 2);
    close(fd);
    printf("TCP_CONGESTION_RESULT %u %u\n", checks, failures);
    return failures ? 23 : 0;
}
