// SPDX-License-Identifier: MIT
/*
 * fake_iqnet.so - LD_PRELOAD shim that gives iqnetd a board on a PC.
 *
 * Redirects the IIO sysfs tree, /dev/iio:deviceN and /dev/iqnet to files
 * under $FAKE_ROOT (created by the test), emulates the ioctls of the IIO
 * block API and of iqnet.ko, and checks the order in which the daemon may
 * use them. Every relevant call is written to $FAKE_ROOT/log; a broken rule
 * adds a line with VIOLATION.
 *
 * IQNET_IOC_PL_TX_START also starts a model of the PL transmitter on UDP
 * port IQNET_PL_TX_PORT: 256 KiB FIFO, playback at a constant rate, gaps,
 * late and dropped datagrams, underflows and the status datagrams. What the
 * DAC would play (gaps as zeros) goes to $FAKE_ROOT/dac.
 *
 * The test drives it through $FAKE_ROOT/ctl, lines of "key value":
 *   no_module 1      /dev/iqnet does not exist
 *   no_tx 1          bitstream without TX, decimation and the second channel
 *   no_caps 1        iqnet.ko without IQNET_IOC_PL_CAPS
 *   no_adlns 1       a bitstream without the codecs
 *   iio_busy 1       open of /dev/iio:deviceN fails with EBUSY
 *   eagain N         the next N PL START ioctls fail with EAGAIN
 *   start_errno E    PL START ioctls fail with E
 *   enable_errno E   writing buffer/enable=1 fails with E
 *   rate N           playback rate, bytes per second on the line
 *   data_loss P      percent of the TX datagrams lost on the way
 *   status_loss P    percent of the status datagrams lost on the way
 *   status_old 1     the previous status arrives again after every new one
 *   status_stale 1   TX START first sends status of an earlier, long stream
 */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <dirent.h>
#include <dlfcn.h>
#include <endian.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <poll.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include "iqnet_proto.h"
#include "iqnet_uapi.h"

#define IIO_BLOCK_ALLOC_NR 0xa0
#define IIO_BLOCK_FREE_NR 0xa1
#define IIO_BLOCK_ENQUEUE_NR 0xa3

#define FD_MAX 256
#define FIFO_BYTES 262144u
#define DESC_MAX 1024u
#define GAP_MAX (16u << 20)
#define IDLE_START_NS 8000000
/* the sender may exceed the window after 20 ms without progress; half for jitter */
#define STALL_NS 10000000

#define RX_DEV 0
#define TX_DEV 1

typedef enum
{
    KIND_NONE,
    KIND_IIO, /* dev = RX_DEV or TX_DEV */
    KIND_IQNET,
    KIND_ATTR, /* sysfs attribute of dev */
} kind_t;

typedef struct
{
    kind_t kind;
    int dev;
    char attr[64];
} fd_info_t;

typedef struct
{
    int open;
    unsigned int blocks_n;
    unsigned int enqueued_n;
    int claimed;
    int enabled;
} dev_state_t;

typedef struct
{
    uint64_t end; /* stream offset behind this datagram */
    uint32_t gap;
    uint32_t len;
    uint32_t pos; /* bytes of gap + len already played */
    int eob;
    uint8_t data[IQNET_MAX_PAYLOAD];
} desc_t;

typedef struct
{
    int sock;
    struct sockaddr_in host;
    uint32_t start_level;
    uint64_t status_ns;
    uint32_t sample_bytes;
    pthread_t thread;
    volatile int quit;
    FILE *dac;
    desc_t *desc;
    unsigned int head;
    unsigned int desc_n;
    int run;
    int after_underflow;
    int eob_seen;
    uint32_t status_seq;
    struct iqnet_tx_status last_status;
    int64_t last_move_ns; /* when consumed last moved */
    int window_seen;      /* one VIOLATION is enough */
    struct iqnet_pl_tx_stats st;
} tx_model_t;

static fd_info_t fds[FD_MAX];
static dev_state_t devs[2];
static int rx_owner = -1; /* iqnet fd that started the stream */
static int tx_owner = -1;
static unsigned int rx_path;
static tx_model_t tx;
static struct iqnet_pl_tx_stats tx_last;
static pthread_mutex_t tx_lock = PTHREAD_MUTEX_INITIALIZER;

static int (*real_open)(const char *, int, ...);
static DIR *(*real_opendir)(const char *);
static int (*real_access)(const char *, int);
static int (*real_ioctl)(int, unsigned long, ...);
static int (*real_close)(int);
static ssize_t (*real_write)(int, const void *, size_t);

static const char *root(void)
{
    const char *r = getenv("FAKE_ROOT");

    return r ? r : "/nonexistent";
}

__attribute__((constructor)) static void shim_init(void)
{
    *(void **)&real_open = dlsym(RTLD_NEXT, "open");
    *(void **)&real_opendir = dlsym(RTLD_NEXT, "opendir");
    *(void **)&real_access = dlsym(RTLD_NEXT, "access");
    *(void **)&real_ioctl = dlsym(RTLD_NEXT, "ioctl");
    *(void **)&real_close = dlsym(RTLD_NEXT, "close");
    *(void **)&real_write = dlsym(RTLD_NEXT, "write");
}

static void event(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

static void event(const char *fmt, ...)
{
    char path[PATH_MAX], line[256];
    va_list ap;
    int fd, n;

    va_start(ap, fmt);
    n = vsnprintf(line, sizeof(line) - 1, fmt, ap);
    va_end(ap);
    if (0 > n)
    {
        return;
    }
    n = n < (int)sizeof(line) - 2 ? n : (int)sizeof(line) - 2;
    line[n++] = '\n';
    snprintf(path, sizeof(path), "%s/log", root());
    fd = real_open(path, O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0644);
    if (0 <= fd)
    {
        if (n != real_write(fd, line, (size_t)n))
        {
            abort();
        }
        real_close(fd);
    }
}

static long ctl(const char *key, long def)
{
    char path[PATH_MAX], k[32];
    long v, ret = def;
    FILE *f;

    snprintf(path, sizeof(path), "%s/ctl", root());
    f = fopen(path, "re");
    if (NULL == f)
    {
        return def;
    }
    while (2 == fscanf(f, "%31s %ld", k, &v))
    {
        if (0 == strcmp(k, key))
        {
            ret = v;
        }
    }
    fclose(f);
    return ret;
}

static int64_t now_ns(void)
{
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000 + ts.tv_nsec;
}

/* ------------------------------------------------------------------ */
/* model of the PL transmitter                                         */

static int lost(long percent)
{
    return 0 < percent && rand() % 100 < percent;
}

static void tx_receive(const uint8_t *buf, size_t n)
{
    struct iqnet_tx_hdr h;
    uint64_t off, gap = 0;
    size_t len = n - IQNET_TX_HDR_LEN;
    desc_t *d;

    if (IQNET_TX_HDR_LEN >= n || IQNET_TX_HDR_LEN + IQNET_MAX_PAYLOAD < n || len % IQNET_BURST)
    {
        tx.st.bad++;
        return;
    }
    memcpy(&h, buf, sizeof(h));
    if (IQNET_TX_MAGIC != le32toh(h.magic))
    {
        tx.st.bad++;
        return;
    }
    off = le64toh(h.offset) & IQNET_TX_OFFSET_MASK;
    if (off < tx.st.received)
    {
        tx.st.late++;
        return;
    }
    if (off + len > tx.st.consumed + FIFO_BYTES - 2 * (len + 64) &&
        STALL_NS > now_ns() - tx.last_move_ns && !tx.window_seen)
    {
        event("VIOLATION datagram %llu..+%zu outside the window, consumed %llu",
              (unsigned long long)off, len, (unsigned long long)tx.st.consumed);
        tx.window_seen = 1;
    }
    if (DESC_MAX == tx.desc_n || FIFO_BYTES < tx.st.fill + len)
    {
        tx.st.drops++;
        return;
    }
    if (off > tx.st.received)
    {
        tx.st.gaps++;
        gap = off - tx.st.received;
        gap = GAP_MAX < gap ? 0 : gap;
    }
    d = &tx.desc[(tx.head + tx.desc_n) % DESC_MAX];
    tx.desc_n++;
    d->gap = (uint32_t)gap;
    d->len = (uint32_t)len;
    d->pos = 0;
    d->end = off + len;
    d->eob = 0 != (le64toh(h.offset) & IQNET_TX_F_EOB);
    memcpy(d->data, buf + IQNET_TX_HDR_LEN, len);
    tx.eob_seen |= d->eob;
    tx.st.received = d->end;
    tx.st.fill += (uint32_t)len;
    tx.st.datagrams++;
    tx.st.bytes += len;
}

static void tx_play(uint64_t budget)
{
    static const uint8_t zeros[4096];

    while (tx.run && 0 < budget)
    {
        desc_t *d = &tx.desc[tx.head];
        uint32_t n, total = d->gap + d->len;

        if (d->pos < d->gap)
        {
            n = d->gap - d->pos;
            n = sizeof(zeros) < n ? (uint32_t)sizeof(zeros) : n;
            n = budget < n ? (uint32_t)budget : n;
            fwrite(zeros, 1, n, tx.dac);
        }
        else
        {
            n = total - d->pos;
            n = budget < n ? (uint32_t)budget : n;
            fwrite(d->data + (d->pos - d->gap), 1, n, tx.dac);
            tx.st.fill -= n;
        }
        d->pos += n;
        budget -= n;
        tx.last_move_ns = now_ns();
        tx.st.consumed = d->end - (total - d->pos);
        if (d->pos == total)
        {
            int eob = d->eob;

            tx.head = (tx.head + 1) % DESC_MAX;
            tx.desc_n--;
            if (0 == tx.desc_n)
            {
                tx.run = 0;
                tx.eob_seen = 0;
                tx.after_underflow = !eob;
                tx.st.underflows += eob ? 0 : 1;
            }
        }
    }
    if (!tx.run && tx.after_underflow)
    {
        tx.st.underflow_samples += budget / tx.sample_bytes;
    }
}

static void tx_send_status(void)
{
    struct iqnet_tx_status s = {
        .magic = htole32(IQNET_STATUS_MAGIC),
        .seq = htole32(tx.status_seq++),
        .consumed = htole64(tx.st.consumed),
        .received = htole64(tx.st.received),
        .fill = htole32(tx.st.fill),
        .underflows = htole32(tx.st.underflows),
        .gaps = htole32(tx.st.gaps),
        .late = htole32(tx.st.late),
        .drops = htole32(tx.st.drops),
        .bad = htole32(tx.st.bad),
        .capacity = htole32(FIFO_BYTES),
        .state = htole32(tx.run ? IQNET_STATUS_S_RUN : 0),
        .underflow_samples = htole64(tx.st.underflow_samples),
    };

    _Static_assert(IQNET_STATUS_LEN == sizeof(s), "status size");
    if (!lost(ctl("status_loss", 0)))
    {
        sendto(tx.sock, &s, sizeof(s), 0, (struct sockaddr *)&tx.host, sizeof(tx.host));
    }
    if (ctl("status_old", 0))
    {
        sendto(tx.sock, &tx.last_status, sizeof(s), 0, (struct sockaddr *)&tx.host,
               sizeof(tx.host));
    }
    tx.last_status = s;
}

/* what a stream that has run for an hour left behind in the socket of the host */
static void tx_send_stale(void)
{
    const struct iqnet_tx_status s = {
        .magic = htole32(IQNET_STATUS_MAGIC),
        .seq = htole32(18000000),
        .consumed = htole64(1ull << 38),
        .received = htole64(1ull << 38),
        .capacity = htole32(FIFO_BYTES),
    };

    sendto(tx.sock, &s, sizeof(s), 0, (struct sockaddr *)&tx.host, sizeof(tx.host));
}

static void *tx_thread(void *arg)
{
    static uint8_t buf[65536];
    const uint64_t rate = (uint64_t)ctl("rate", 20000000);
    const long data_loss = ctl("data_loss", 0);
    int64_t last = now_ns(), next_status = last, last_rx = last, rem = 0;

    (void)arg;
    while (!tx.quit)
    {
        struct pollfd pfd = {.fd = tx.sock, .events = POLLIN};
        struct timespec ts = {.tv_nsec = 100000};
        int64_t now;
        ssize_t n;

        ppoll(&pfd, 1, &ts, NULL);
        pthread_mutex_lock(&tx_lock);
        while (0 <= (n = recv(tx.sock, buf, sizeof(buf), MSG_DONTWAIT)))
        {
            last_rx = now_ns();
            if (!lost(data_loss))
            {
                tx_receive(buf, (size_t)n);
            }
        }
        now = now_ns();
        if (!tx.run && 0 < tx.desc_n &&
            (tx.st.fill >= tx.start_level || tx.eob_seen || IDLE_START_NS < now - last_rx))
        {
            tx.run = 1;
            tx.after_underflow = 0;
        }
        rem += (now - last) * (int64_t)rate;
        tx_play((uint64_t)(rem / 1000000000));
        rem %= 1000000000;
        last = now;
        if (now >= next_status)
        {
            tx_send_status();
            next_status = now + (int64_t)tx.status_ns;
        }
        pthread_mutex_unlock(&tx_lock);
    }
    return NULL;
}

static int tx_model_start(const struct iqnet_pl_tx_start *rq)
{
    struct sockaddr_in la = {.sin_family = AF_INET, .sin_port = rq->local_port};
    unsigned int ch_n = 3 == rq->channels ? 2 : 1;
    int size = 4 << 20;
    char path[PATH_MAX];

    memset(&tx, 0, sizeof(tx));
    tx.sock = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    setsockopt(tx.sock, SOL_SOCKET, SO_RCVBUF, &size, sizeof(size));
    if (0 > bind(tx.sock, (struct sockaddr *)&la, sizeof(la)))
    {
        real_close(tx.sock);
        return EADDRINUSE;
    }
    tx.host.sin_family = AF_INET;
    tx.host.sin_addr.s_addr = rq->host_addr;
    tx.host.sin_port = rq->host_port;
    tx.start_level = rq->start_level ? rq->start_level : FIFO_BYTES / 2;
    tx.status_ns = 1000ull * (rq->status_period_us ? rq->status_period_us : 200);
    tx.sample_bytes = ch_n * (IQNET_FMT_CS16 == rq->format   ? 4
                              : IQNET_FMT_CS12 == rq->format ? 3
                                                             : 2);
    tx.st.fifo_bytes = FIFO_BYTES;
    tx.st.running = 1;
    tx.last_move_ns = now_ns();
    if (ctl("status_stale", 0))
    {
        tx_send_stale();
    }
    tx.desc = calloc(DESC_MAX, sizeof(desc_t));
    snprintf(path, sizeof(path), "%s/dac", root());
    tx.dac = fopen(path, "we");
    if (NULL == tx.desc || NULL == tx.dac || pthread_create(&tx.thread, NULL, tx_thread, NULL))
    {
        abort();
    }
    return 0;
}

static void tx_model_stop(void)
{
    tx.quit = 1;
    pthread_join(tx.thread, NULL);
    real_close(tx.sock);
    fclose(tx.dac);
    free(tx.desc);
    tx.st.running = 0;
    tx_last = tx.st;
}

/* ------------------------------------------------------------------ */
/* ioctls                                                              */

static int fail(int e)
{
    errno = e;
    return -1;
}

static int iio_ioctl(dev_state_t *d, int dev, unsigned int nr, void *arg)
{
    uint32_t *req = arg;

    if (d->claimed)
    {
        event("VIOLATION block ioctl 0x%x on dev%d while claimed", nr, dev);
        return fail(EBUSY);
    }
    switch (nr)
    {
        case IIO_BLOCK_FREE_NR:
            if (d->enabled)
            {
                event("VIOLATION dev%d FREE while enabled", dev);
            }
            event("dev%d FREE", dev);
            d->blocks_n = 0;
            d->enqueued_n = 0;
            return 0;
        case IIO_BLOCK_ALLOC_NR: /* type, size, count, id */
            event("dev%d ALLOC %ux%u", dev, req[2], req[1]);
            req[3] = 0;
            d->blocks_n = req[2];
            return 0;
        case IIO_BLOCK_ENQUEUE_NR: /* id, size, bytes_used, ... */
            if (req[0] >= d->blocks_n || 0 == req[2] || 0 != req[4])
            {
                event("VIOLATION dev%d bad ENQUEUE id %u", dev, req[0]);
            }
            d->enqueued_n++;
            return 0;
        default:
            return fail(ENOTTY);
    }
}

/* what every START ioctl expects of the buffer; 0 or errno */
static int claim(int fd, int dev, int enabled)
{
    dev_state_t *d = &devs[dev];

    if (0 > fd || FD_MAX <= fd || KIND_IIO != fds[fd].kind || dev != fds[fd].dev)
    {
        event("VIOLATION buffer_fd is not dev%d", dev);
        return EINVAL;
    }
    if (0 == d->blocks_n || d->blocks_n != d->enqueued_n || enabled != d->enabled)
    {
        event("VIOLATION dev%d START with %u/%u blocks enqueued, enabled %d", dev, d->enqueued_n,
              d->blocks_n, d->enabled);
        return EINVAL;
    }
    if (d->claimed)
    {
        return EBUSY;
    }
    d->claimed = 1;
    return 0;
}

static int injected_error(void)
{
    static long eagain_done;
    long e = ctl("start_errno", 0);

    if (e)
    {
        return (int)e;
    }
    if (eagain_done < ctl("eagain", 0))
    {
        eagain_done++;
        event("EAGAIN");
        return EAGAIN;
    }
    return 0;
}

static int valid_factor(uint32_t f)
{
    return 8 >= f && 0 == (f & (f - 1));
}

static int valid_codec(const struct iqnet_pl_start *s)
{
    const unsigned int unit = IQNET_FMT_AD8 == s->codec ? IQNET_AD8_GROUP : IQNET_AD6_GROUP;

    if (0 == s->codec)
    {
        return 0 == s->channels;
    }
    return (IQNET_FMT_AD8 == s->codec || IQNET_FMT_AD6 == s->codec) && 1 <= s->channels &&
           3 >= s->channels && 0 == s->payload_len % unit;
}

static void rx_stop(void)
{
    event("RX stopped");
    devs[RX_DEV].claimed = 0;
    rx_owner = -1;
    rx_path = IQNET_PATH_NONE;
}

static void tx_stop(void)
{
    event("TX stopped");
    tx_model_stop();
    devs[TX_DEV].claimed = 0;
    tx_owner = -1;
}

static void fill_stats(struct iqnet_stats *st)
{
    memset(st, 0, sizeof(*st));
    st->datagrams = 11;
    st->bytes = 22;
    st->blocks = 33;
    st->running = 0 <= rx_owner;
}

static int iqnet_ioctl(int fd, unsigned long req, void *arg)
{
    char ip[INET_ADDRSTRLEN];
    int e;

    switch (req)
    {
        case IQNET_IOC_START:
        {
            const struct iqnet_start *s = arg;

            if (0 <= rx_owner)
            {
                return fail(EBUSY);
            }
            e = claim(s->buffer_fd, RX_DEV, 0);
            if (e)
            {
                return fail(e);
            }
            inet_ntop(AF_INET, &s->dst_addr, ip, sizeof(ip));
            event("START %s:%u payload=%u gso=%u", ip, ntohs(s->dst_port), s->payload_len,
                  s->gso_segs);
            rx_owner = fd;
            rx_path = IQNET_PATH_KERNEL;
            return 0;
        }
        case IQNET_IOC_PL_START:
        {
            const struct iqnet_pl_start *s = arg;

            e = injected_error();
            e = e ? e : 0 <= rx_owner ? EBUSY : 0;
            e = e ? e : (s->flags || s->reserved[0] || !valid_factor(s->decim)) ? EINVAL : 0;
            e = e ? e : !valid_codec(s) ? EINVAL : 0;
            e = e ? e : s->codec && ctl("no_adlns", 0) ? EOPNOTSUPP : 0;
            /* armed first, the PL would send samples in the previous format */
            e = e ? e : claim(s->buffer_fd, RX_DEV, 1);
            if (e)
            {
                return fail(e);
            }
            inet_ntop(AF_INET, &s->dst_addr, ip, sizeof(ip));
            event("PL_START %s:%u payload=%u decim=%u codec=%u channels=%u", ip,
                  ntohs(s->dst_port), s->payload_len, s->decim, s->codec, s->channels);
            rx_owner = fd;
            rx_path = IQNET_PATH_PL;
            return 0;
        }
        case IQNET_IOC_STOP:
            if (fd == rx_owner)
            {
                rx_stop();
            }
            return 0;
        case IQNET_IOC_STATS:
            fill_stats(arg);
            return 0;
        case IQNET_IOC_STATS2:
        {
            struct iqnet_stats2 *s = arg;

            memset(s, 0, sizeof(*s));
            fill_stats(&s->base);
            s->path = rx_path;
            s->pl_present = 1;
            s->linux_frames = 44;
            return 0;
        }
        case IQNET_IOC_PL_TX_START:
        {
            const struct iqnet_pl_tx_start *s = arg;

            e = injected_error();
            e = e ? e : ctl("no_tx", 0) ? EOPNOTSUPP : 0 <= tx_owner ? EBUSY : 0;
            e = e ? e : (s->flags || s->reserved[0] || !valid_factor(s->interp)) ? EINVAL : 0;
            e = e ? e : claim(s->buffer_fd, TX_DEV, 0);
            e = e ? e : tx_model_start(s);
            if (e)
            {
                return fail(e);
            }
            inet_ntop(AF_INET, &s->host_addr, ip, sizeof(ip));
            event("PL_TX_START %s:%u local=%u format=%u channels=%u interp=%u start_level=%u "
                  "status=%u",
                  ip, ntohs(s->host_port), ntohs(s->local_port), s->format, s->channels, s->interp,
                  s->start_level, s->status_period_us);
            tx_owner = fd;
            return 0;
        }
        case IQNET_IOC_PL_TX_STOP:
            if (fd == tx_owner)
            {
                tx_stop();
            }
            return 0;
        case IQNET_IOC_PL_TX_STATS:
        {
            struct iqnet_pl_tx_stats *s = arg;

            if (ctl("no_tx", 0))
            {
                return fail(EOPNOTSUPP);
            }
            pthread_mutex_lock(&tx_lock);
            *s = 0 <= tx_owner ? tx.st : tx_last;
            pthread_mutex_unlock(&tx_lock);
            s->fifo_bytes = FIFO_BYTES;
            return 0;
        }
        case IQNET_IOC_PL_CAPS:
        {
            const int tx_ok = !ctl("no_tx", 0);

            if (ctl("no_caps", 0))
            {
                return fail(ENOTTY);
            }
            *(struct iqnet_pl_caps *)arg = (struct iqnet_pl_caps){
                .present = 1,
                .version = tx_ok ? 0x10002 : 0x10000,
                .tx = (unsigned int)tx_ok,
                .max_decim = tx_ok ? 8 : 1,
                .max_interp = tx_ok ? 8 : 1,
                .channels = tx_ok ? 2 : 1,
                .tx_fifo_bytes = tx_ok ? FIFO_BYTES : 0,
                .adlns = tx_ok && !ctl("no_adlns", 0),
            };
            return 0;
        }
        default:
            return fail(ENOTTY);
    }
}

/* ------------------------------------------------------------------ */
/* interposed libc calls                                               */

static int is_fake(const char *path)
{
    return 0 == strncmp(path, "/sys/bus/iio/", 13) || 0 == strncmp(path, "/dev/iio:device", 15) ||
           0 == strcmp(path, IQNET_DEV);
}

/* iio:device1 is the RX and iio:device2 the TX device of the test tree */
static int path_dev(const char *path)
{
    const char *p = strstr(path, "iio:device");

    return NULL != p && '2' == p[10] ? TX_DEV : RX_DEV;
}

int open(const char *path, int flags, ...)
{
    char mapped[PATH_MAX];
    fd_info_t info = {0};
    mode_t mode = 0;
    int fd;

    if (flags & O_CREAT)
    {
        va_list ap;

        va_start(ap, flags);
        mode = va_arg(ap, mode_t);
        va_end(ap);
    }
    if (!is_fake(path))
    {
        return real_open(path, flags, mode);
    }
    info.dev = path_dev(path);
    if (0 == strcmp(path, IQNET_DEV))
    {
        info.kind = KIND_IQNET;
        if (ctl("no_module", 0))
        {
            return fail(ENOENT);
        }
    }
    else if (0 == strncmp(path, "/dev/", 5))
    {
        info.kind = KIND_IIO;
        if (devs[info.dev].open || ctl("iio_busy", 0))
        {
            return fail(EBUSY);
        }
    }
    else
    {
        const char *attr = strstr(path, "iio:device");

        info.kind = KIND_ATTR;
        snprintf(info.attr, sizeof(info.attr), "%s", NULL != attr ? attr + 12 : "");
        if (O_WRONLY == (flags & O_ACCMODE))
        {
            flags |= O_TRUNC;
        }
    }
    snprintf(mapped, sizeof(mapped), "%s%s", root(), path);
    fd = real_open(mapped, flags, mode);
    if (0 > fd)
    {
        return fd;
    }
    if (FD_MAX <= fd)
    {
        abort();
    }
    fds[fd] = info;
    if (KIND_IIO == info.kind)
    {
        devs[info.dev].open = 1;
        event("dev%d open", info.dev);
    }
    return fd;
}

/* ad9361_available_scan_masks of the kernel, with patch 0013: no other set of channels starts */
static int rx_mask_allowed(void)
{
    static const unsigned int masks[] = {0x1, 0x2, 0x4, 0x8, 0x3, 0xc, 0x5, 0xa, 0xf};
    char path[PATH_MAX], v;
    unsigned int mask = 0, i;

    for (i = 0; i < 4; i++)
    {
        int fd;

        snprintf(path, sizeof(path),
                 "%s/sys/bus/iio/devices/iio:device1/scan_elements/in_voltage%u_en", root(), i);
        fd = real_open(path, O_RDONLY | O_CLOEXEC);
        if (0 <= fd)
        {
            if (1 == read(fd, &v, 1) && '1' == v)
            {
                mask |= 1u << i;
            }
            real_close(fd);
        }
    }
    for (i = 0; i < sizeof(masks) / sizeof(masks[0]); i++)
    {
        if (masks[i] == mask)
        {
            return 1;
        }
    }
    return 0;
}

DIR *opendir(const char *path)
{
    char mapped[PATH_MAX];

    if (!is_fake(path))
    {
        return real_opendir(path);
    }
    snprintf(mapped, sizeof(mapped), "%s%s", root(), path);
    return real_opendir(mapped);
}

int access(const char *path, int mode)
{
    char mapped[PATH_MAX];

    if (!is_fake(path))
    {
        return real_access(path, mode);
    }
    snprintf(mapped, sizeof(mapped), "%s%s", root(), path);
    return real_access(mapped, mode);
}

ssize_t write(int fd, const void *buf, size_t len)
{
    fd_info_t *info = 0 <= fd && FD_MAX > fd ? &fds[fd] : NULL;
    dev_state_t *d;
    int on;

    if (NULL == info || KIND_ATTR != info->kind)
    {
        return real_write(fd, buf, len);
    }
    d = &devs[info->dev];
    if (0 != strcmp(info->attr, "buffer/enable"))
    {
        /* clearing every scan element is only noise in the log */
        if ('0' != *(const char *)buf)
        {
            event("dev%d %s=%.*s", info->dev, info->attr, (int)len, (const char *)buf);
        }
        return real_write(fd, buf, len);
    }
    on = '0' != *(const char *)buf;
    if (on && ctl("enable_errno", 0))
    {
        return fail((int)ctl("enable_errno", 0));
    }
    /* START of the kernel path checks itself that the buffer was not enabled before it */
    if (on ? TX_DEV == info->dev && !d->claimed : d->claimed)
    {
        event("VIOLATION dev%d enable=%d, claimed=%d", info->dev, on, d->claimed);
    }
    if (on && RX_DEV == info->dev && !rx_mask_allowed())
    {
        return fail(EINVAL);
    }
    if (!on && d->claimed)
    {
        return fail(EBUSY);
    }
    event("dev%d enable=%d", info->dev, on);
    d->enabled = on;
    return real_write(fd, buf, len);
}

int ioctl(int fd, unsigned long req, ...)
{
    va_list ap;
    void *arg;

    va_start(ap, req);
    arg = va_arg(ap, void *);
    va_end(ap);
    if (0 <= fd && FD_MAX > fd)
    {
        if (KIND_IIO == fds[fd].kind)
        {
            return iio_ioctl(&devs[fds[fd].dev], fds[fd].dev, _IOC_NR(req), arg);
        }
        if (KIND_IQNET == fds[fd].kind)
        {
            return iqnet_ioctl(fd, req, arg);
        }
    }
    return real_ioctl(fd, req, arg);
}

int close(int fd)
{
    if (0 <= fd && FD_MAX > fd && KIND_NONE != fds[fd].kind)
    {
        dev_state_t *d = &devs[fds[fd].dev];

        if (KIND_IIO == fds[fd].kind)
        {
            if (d->claimed || d->enabled)
            {
                event("VIOLATION dev%d closed while claimed or enabled", fds[fd].dev);
            }
            event("dev%d close", fds[fd].dev);
            memset(d, 0, sizeof(*d));
        }
        if (KIND_IQNET == fds[fd].kind && fd == rx_owner)
        {
            rx_stop();
        }
        if (KIND_IQNET == fds[fd].kind && fd == tx_owner)
        {
            tx_stop();
        }
        memset(&fds[fd], 0, sizeof(fds[fd]));
    }
    return real_close(fd);
}
