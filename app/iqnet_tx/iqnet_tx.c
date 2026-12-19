// SPDX-License-Identifier: MIT
/*
 * iqnet_tx - host-side test transmitter for the iqnet UDP IQ stream.
 *
 * Asks the board (iqnetd, TCP control port 30433) to TXSTART, then sends a
 * tone, a counting pattern or a file as iqnet TX datagrams that the PL
 * plays through the DAC. The pace is set by the board: the status datagrams
 * tell how much the PL has consumed, and only a window that fits its FIFO
 * is kept in flight (iqnet_proto.h). The last datagram carries EOB. At the
 * end it waits for the tail to be played, prints TXSTATS and sends TXSTOP.
 *
 * Linux only, needs libm. See README.md.
 */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <endian.h>
#include <errno.h>
#include <getopt.h>
#include <inttypes.h>
#include <limits.h>
#include <math.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sched.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include "iqnet_proto.h"

_Static_assert(IQNET_TX_HDR_LEN == sizeof(struct iqnet_tx_hdr), "iqnet_tx_hdr size");
_Static_assert(IQNET_STATUS_LEN == sizeof(struct iqnet_tx_status), "iqnet_tx_status size");

#define BATCH 32
#define CHANNELS_MAX 2u
#define BURST_SAMPLES 8u /* samples in one CS12 burst */
/* what a datagram occupies besides its payload, as counted by the window */
#define WINDOW_OVERHEAD 64u
/* closed window and no progress for this long: send one datagram anyway */
#define STALL_S 0.020
/* the tail is given up when nothing has been played for this long */
#define TAIL_TIMEOUT_S 1.0
#define CTRL_TIMEOUT_S 15
#define TONE_BITS 16

#define EXIT_USAGE 2
#define EXIT_IMPAIRED 3

typedef struct
{
    const char *name;
    unsigned int sample_bytes; /* one IQ sample of one channel */
    int full_scale;
} iq_mode_t;

typedef enum
{
    WAVE_TONE,
    WAVE_PATTERN,
    WAVE_FILE,
} wave_t;

typedef struct
{
    const char *host;
    unsigned int udp_port;
    unsigned int ctrl_port;
    const char *mode;
    unsigned int channels; /* bit mask */
    unsigned int interp;
    unsigned int payload;
    double seconds; /* 0 = until Ctrl+C, or to the end of the file */
    wave_t wave;
    double freq[CHANNELS_MAX]; /* cycles per sample */
    double amplitude;
    const char *file;
    int loop;
    long start_level; /* -1 = not sent */
    long status_us;   /* -1 = not sent */
    double drop;      /* percent */
    uint64_t seed;
    int verbose;
} opts_t;

/* a datagram ready to be sent */
typedef struct
{
    struct iqnet_tx_hdr hdr;
    uint8_t iq[IQNET_MAX_PAYLOAD];
} dgram_t;

_Static_assert(IQNET_TX_HDR_LEN + IQNET_MAX_PAYLOAD == sizeof(dgram_t), "dgram_t layout");

typedef struct
{
    unsigned int channels_n;
    unsigned int sample_bytes; /* one sample of all channels */
    uint64_t n;                /* next sample */
    uint32_t phase[CHANNELS_MAX];
    uint32_t phase_inc[CHANNELS_MAX];
    FILE *file;
    int failed; /* the file could not be read */
} source_t;

typedef struct
{
    int udp;
    uint32_t seq;
    uint64_t sent;     /* stream offset of the next datagram */
    uint64_t capacity; /* FIFO of the board, bytes */
    double last_move;  /* when consumed moved, or a datagram was forced */
    uint64_t dgrams;
    uint64_t dropped; /* on purpose */
    uint64_t forced;  /* sent into a closed window */
    uint64_t tail_resent;
    uint64_t refused; /* ICMP port unreachable */
    /* board status */
    int have_status;
    struct iqnet_tx_status st; /* host byte order */
    uint64_t status_n;
    uint64_t status_lost;
    uint64_t status_old;
} link_t;

static opts_t o = {
    .host = "10.10.11.20",
    .udp_port = IQNET_PL_TX_PORT,
    .ctrl_port = IQNET_CTRL_PORT,
    .mode = "cs16",
    .channels = 1,
    .interp = 1,
    .payload = IQNET_DEFAULT_PAYLOAD,
    .seconds = 10,
    .wave = WAVE_TONE,
    .freq = {1.0 / 64, -1.0 / 64},
    .amplitude = 0.5,
    .start_level = -1,
    .status_us = -1,
    .seed = 1,
};

static const iq_mode_t modes[] = {
    {"cs16", 4, 32767},
    {"cs12", 3, 2047},
    {"cs8", 2, 127},
};

static const iq_mode_t *mode = &modes[0];

static int16_t tone[1u << TONE_BITS][2];

static volatile sig_atomic_t stop_req;

/* ------------------------------------------------------------------ */
/* helpers                                                             */

static double now_s(void)
{
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

static void on_signal(int sig)
{
    (void)sig;
    if (stop_req)
    {
        _exit(130); /* second Ctrl+C: closing TCP stops TX anyway */
    }
    stop_req = 1;
}

static void vlog(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

static void vlog(const char *fmt, ...)
{
    va_list ap;

    if (!o.verbose)
    {
        return;
    }
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
}

/* xorshift64*: reproducible --drop, whatever the libc */
static double random_unit(void)
{
    o.seed ^= o.seed >> 12;
    o.seed ^= o.seed << 25;
    o.seed ^= o.seed >> 27;
    return (double)((o.seed * 2685821657736338717ull) >> 11) * 0x1p-53;
}

/* ------------------------------------------------------------------ */
/* sample source                                                       */

static uint32_t phase_step(double freq)
{
    return (uint32_t)(int64_t)llround((freq - floor(freq)) * 4294967296.0);
}

static source_t source_open(void)
{
    const double scale = mode->full_scale * o.amplitude;
    source_t s = {
        .channels_n = 3 == o.channels ? 2 : 1,
        .phase_inc = {phase_step(o.freq[0]), phase_step(o.freq[1])},
    };

    s.sample_bytes = s.channels_n * mode->sample_bytes;
    if (WAVE_TONE == o.wave)
    {
        for (size_t i = 0; i < 1u << TONE_BITS; i++)
        {
            const double a = 2 * M_PI * (double)i / (1u << TONE_BITS);

            tone[i][0] = (int16_t)lrint(scale * cos(a));
            tone[i][1] = (int16_t)lrint(scale * sin(a));
        }
    }
    else if (WAVE_FILE == o.wave)
    {
        s.file = 0 == strcmp(o.file, "-") ? stdin : fopen(o.file, "rb");
        if (NULL == s.file)
        {
            fprintf(stderr, "cannot open '%s': %s\n", o.file, strerror(errno));
        }
    }
    return s;
}

/*
 * The pattern of iqcmp.py: every (I, Q) pair of one cycle (2^24 samples,
 * CS8 2^16) is unique, so a loopback capture can be aligned and compared
 * bit for bit. The second channel carries the complement of the first.
 */
static void pattern_sample(uint64_t n, unsigned int ch, int16_t iq[2])
{
    const uint32_t flip = ch ? 0xfff : 0;
    const uint32_t k = (uint32_t)n;
    uint32_t i, q;

    if (127 == mode->full_scale)
    {
        iq[0] = (int8_t)(uint8_t)(k ^ flip);
        iq[1] = (int8_t)(uint8_t)((171 * k + (k >> 8) + 0x5a) ^ flip);
        return;
    }
    i = (k ^ flip) & 0xfff;
    q = ((2731 * k + (k >> 12) + 0x5a5) ^ flip) & 0xfff;
    iq[0] = (int16_t)((int)(i ^ 0x800) - 0x800);
    iq[1] = (int16_t)((int)(q ^ 0x800) - 0x800);
    if (32767 == mode->full_scale)
    {
        /* the DAC takes the upper 12 bits */
        iq[0] = (int16_t)(iq[0] * 16);
        iq[1] = (int16_t)(iq[1] * 16);
    }
}

static void next_sample(source_t *s, int16_t iq[CHANNELS_MAX][2])
{
    for (unsigned int ch = 0; ch < s->channels_n; ch++)
    {
        if (WAVE_PATTERN == o.wave)
        {
            pattern_sample(s->n, ch, iq[ch]);
        }
        else
        {
            memcpy(iq[ch], tone[s->phase[ch] >> (32 - TONE_BITS)], sizeof(iq[ch]));
            s->phase[ch] += s->phase_inc[ch];
        }
    }
    s->n++;
}

/*
 * CS12: 8 samples of one channel as two 12-byte bit streams (I, Q), most
 * significant bit first, written as 6 times two bytes of I, two bytes of Q.
 * With two channels these 4-byte groups alternate, hence the stride.
 */
static void pack_cs12(const int16_t iq[BURST_SAMPLES][CHANNELS_MAX][2], unsigned int ch,
                      unsigned int stride, uint8_t *dst)
{
    uint8_t bits[2][12];

    for (unsigned int c = 0; c < 2; c++)
    {
        for (unsigned int i = 0; i < BURST_SAMPLES / 2; i++)
        {
            const unsigned int a = (uint16_t)iq[2 * i][ch][c] & 0xfffu;
            const unsigned int b = (uint16_t)iq[2 * i + 1][ch][c] & 0xfffu;

            bits[c][3 * i] = (uint8_t)(a >> 4);
            bits[c][3 * i + 1] = (uint8_t)(a << 4 | b >> 8);
            bits[c][3 * i + 2] = (uint8_t)b;
        }
    }
    for (unsigned int w = 0; w < 6; w++)
    {
        memcpy(dst + w * stride, &bits[0][2 * w], 2);
        memcpy(dst + w * stride + 2, &bits[1][2 * w], 2);
    }
}

static void fill_waveform(source_t *s, uint8_t *dst, size_t len)
{
    int16_t iq[BURST_SAMPLES][CHANNELS_MAX][2];
    const size_t block = BURST_SAMPLES * s->sample_bytes;

    for (size_t pos = 0; pos < len; pos += block)
    {
        uint8_t out[BURST_SAMPLES * CHANNELS_MAX * 4];
        uint8_t *p = out;

        for (unsigned int i = 0; i < BURST_SAMPLES; i++)
        {
            /* a CS16 datagram may end inside a block of 8 samples */
            if (pos + i * s->sample_bytes >= len)
            {
                break;
            }
            next_sample(s, iq[i]);
            for (unsigned int ch = 0; ch < s->channels_n && 3 != mode->sample_bytes; ch++)
            {
                for (unsigned int c = 0; c < 2; c++)
                {
                    const uint16_t v = (uint16_t)iq[i][ch][c];

                    *p++ = (uint8_t)v;
                    if (4 == mode->sample_bytes)
                    {
                        *p++ = (uint8_t)(v >> 8);
                    }
                }
            }
        }
        for (unsigned int ch = 0; ch < s->channels_n && 3 == mode->sample_bytes; ch++)
        {
            pack_cs12((const int16_t (*)[CHANNELS_MAX][2])iq, ch, 4 * s->channels_n, out + 4 * ch);
        }
        memcpy(dst + pos, out, len - pos < block ? len - pos : block);
    }
}

/* bytes of the wire format as they are; a short last datagram is padded with zeros */
static int fill_file(source_t *s, uint8_t *dst, size_t len)
{
    size_t got = 0;
    int c;

    while (got < len)
    {
        const size_t r = fread(dst + got, 1, len - got, s->file);

        got += r;
        if (0 == r)
        {
            if (!o.loop || ferror(s->file) || 0 != fseek(s->file, 0, SEEK_SET) || stop_req)
            {
                break;
            }
            c = getc(s->file);
            if (EOF == c)
            {
                break;
            }
            ungetc(c, s->file);
        }
    }
    /* Ctrl+C interrupts the read of a pipe, that is not an error */
    if (ferror(s->file) && !stop_req)
    {
        fprintf(stderr, "read '%s': %s\n", o.file, strerror(errno));
        s->failed = 1;
    }
    memset(dst + got, 0, len - got);
    if (got < len)
    {
        return 1;
    }
    if (o.loop)
    {
        return 0;
    }
    c = getc(s->file);
    if (EOF == c)
    {
        return 1;
    }
    ungetc(c, s->file);
    return 0;
}

/* returns 1 when this was the last datagram the source has */
static int source_fill(source_t *s, uint8_t *dst, size_t len)
{
    if (NULL != s->file)
    {
        return fill_file(s, dst, len);
    }
    fill_waveform(s, dst, len);
    return 0;
}

/* ------------------------------------------------------------------ */
/* control connection                                                  */

static FILE *ctrl_open(const struct sockaddr_in *board)
{
    const struct timeval tv = {.tv_sec = CTRL_TIMEOUT_S};
    const struct timeval tv_connect = {.tv_sec = 3};
    const int one = 1;
    int fd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    FILE *f;

    if (0 > fd)
    {
        perror("socket(tcp)");
        return NULL;
    }
    /* SO_SNDTIMEO also limits connect() */
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv_connect, sizeof(tv_connect));
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    if (0 > connect(fd, (const struct sockaddr *)board, sizeof(*board)))
    {
        fprintf(stderr, "control: connect to %s:%u: %s\n", o.host, o.ctrl_port,
                EINPROGRESS == errno ? "timed out" : strerror(errno));
        close(fd);
        return NULL;
    }
    f = fdopen(fd, "r");
    if (NULL == f)
    {
        perror("fdopen");
        close(fd);
    }
    return f;
}

/* send one command line, read one reply line (without its newline); 0 = ok */
static int ctrl_cmd(FILE *f, const char *cmd, char *line, size_t size)
{
    char buf[256];
    const int len = snprintf(buf, sizeof(buf), "%s\n", cmd);

    vlog("control > %s\n", cmd);
    if (len != send(fileno(f), buf, (size_t)len, MSG_NOSIGNAL))
    {
        perror("control: send");
        return -1;
    }
    for (;;)
    {
        errno = 0;
        if (NULL != fgets(line, (int)size, f))
        {
            break;
        }
        if (EINTR != errno)
        {
            fprintf(stderr, "control: no reply to %s: %s\n", cmd,
                    feof(f) ? "connection closed by board" : strerror(errno));
            return -1;
        }
        clearerr(f);
    }
    line[strcspn(line, "\r\n")] = '\0';
    vlog("control < %s\n", line);
    return 0;
}

/* value of " key=" in a key=value line, 0 if it is not there */
static uint64_t stats_get(const char *line, const char *key)
{
    char want[40];
    const char *p;

    snprintf(want, sizeof(want), " %s=", key);
    p = strstr(line, want);
    return NULL == p ? 0 : strtoull(p + strlen(want), NULL, 10);
}

/* ------------------------------------------------------------------ */
/* UDP                                                                 */

/*
 * Bound to the address the control connection uses: the PL only takes
 * datagrams that come from the TCP peer and the port of TXSTART.
 */
static int udp_open(int tcp)
{
    struct sockaddr_in la = {0};
    socklen_t len = sizeof(la);
    const int df = IP_PMTUDISC_DO, size = 4 << 20, on = 1;
    int fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);

    if (0 > fd)
    {
        perror("socket(udp)");
        return -1;
    }
    /* the PL does not reassemble: rather fail with EMSGSIZE than send fragments */
    setsockopt(fd, IPPROTO_IP, IP_MTU_DISCOVER, &df, sizeof(df));
    setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &size, sizeof(size));
    /*
     * The first window is more than the 100 packets the fq qdisc takes from
     * one socket. Without this the kernel drops the rest without an error;
     * with it send_all() gets ENOBUFS and tries again.
     */
    setsockopt(fd, IPPROTO_IP, IP_RECVERR, &on, sizeof(on));
    getsockname(tcp, (struct sockaddr *)&la, &len);
    la.sin_port = htons((uint16_t)o.udp_port);
    if (0 > bind(fd, (struct sockaddr *)&la, sizeof(la)))
    {
        fprintf(stderr, "udp: bind port %u: %s (-p 0 takes any free port)\n", o.udp_port,
                strerror(errno));
        close(fd);
        return -1;
    }
    len = sizeof(la);
    getsockname(fd, (struct sockaddr *)&la, &len);
    o.udp_port = ntohs(la.sin_port);
    return fd;
}

static struct iqnet_tx_status status_decode(const uint8_t *buf)
{
    struct iqnet_tx_status s;

    memcpy(&s, buf, sizeof(s));
    s.magic = le32toh(s.magic);
    s.seq = le32toh(s.seq);
    s.consumed = le64toh(s.consumed);
    s.received = le64toh(s.received);
    s.fill = le32toh(s.fill);
    s.underflows = le32toh(s.underflows);
    s.gaps = le32toh(s.gaps);
    s.late = le32toh(s.late);
    s.drops = le32toh(s.drops);
    s.bad = le32toh(s.bad);
    s.capacity = le32toh(s.capacity);
    s.state = le32toh(s.state);
    s.underflow_samples = le64toh(s.underflow_samples);
    return s;
}

/*
 * Forget what is waiting. TXSTART may have ended the stream of another
 * program on this port; a status of that stream has a seq and a consumed far
 * ahead of ours and would open the window for good.
 */
static void udp_drain(int fd)
{
    uint8_t buf[IQNET_STATUS_LEN];

    while (0 <= recv(fd, buf, sizeof(buf), MSG_DONTWAIT))
    {
    }
}

/* IP_RECVERR also queues ICMP errors, and poll() does not sleep while one is there */
static void errqueue_drain(int fd)
{
    uint8_t buf[1];
    struct iovec iov = {.iov_base = buf, .iov_len = sizeof(buf)};
    struct msghdr msg = {.msg_iov = &iov, .msg_iovlen = 1};

    while (0 <= recvmsg(fd, &msg, MSG_ERRQUEUE | MSG_DONTWAIT))
    {
    }
}

/* take every status datagram that has arrived */
static void status_poll(link_t *l)
{
    uint8_t buf[IQNET_STATUS_LEN + 1];
    ssize_t n;

    for (;;)
    {
        struct iqnet_tx_status s;

        n = recv(l->udp, buf, sizeof(buf), MSG_DONTWAIT);
        if (0 > n)
        {
            if (ECONNREFUSED == errno)
            {
                l->refused++;
                errqueue_drain(l->udp);
                continue;
            }
            return;
        }
        if (IQNET_STATUS_LEN != n)
        {
            continue;
        }
        s = status_decode(buf);
        if (IQNET_STATUS_MAGIC != s.magic)
        {
            continue;
        }
        if (l->have_status)
        {
            const int32_t d = (int32_t)(s.seq - l->st.seq);

            if (0 >= d)
            {
                l->status_old++;
                continue;
            }
            l->status_lost += (uint32_t)d - 1;
        }
        if (s.consumed > l->st.consumed)
        {
            l->last_move = now_s();
        }
        if (s.capacity)
        {
            l->capacity = s.capacity;
        }
        l->have_status = 1;
        l->st = s;
        l->status_n++;
    }
}

static void status_wait(const link_t *l)
{
    struct pollfd pfd = {.fd = l->udp, .events = POLLIN};

    poll(&pfd, 1, 1);
}

/* time without progress that means loss; a slow status period must not look like it */
static double stall_s(double base)
{
    return fmax(base, 3e-6 * (double)o.status_us);
}

/* datagrams the window lets out now, at most BATCH */
static unsigned int window_credit(const link_t *l)
{
    const uint64_t reserve = 2ull * (o.payload + WINDOW_OVERHEAD);
    const uint64_t window = l->capacity > reserve ? l->capacity - reserve : 0;
    const uint64_t ahead = l->sent > l->st.consumed ? l->sent - l->st.consumed : 0;
    const uint64_t n = window > ahead ? (window - ahead) / o.payload : 0;

    return BATCH < n ? BATCH : (unsigned int)n;
}

/* send every datagram of the list; 0 = ok */
static int send_all(link_t *l, dgram_t *const *list, unsigned int n)
{
    struct mmsghdr msgs[BATCH] = {0};
    struct iovec iov[BATCH];
    unsigned int done = 0;

    for (unsigned int i = 0; i < n; i++)
    {
        iov[i] = (struct iovec){.iov_base = list[i], .iov_len = IQNET_TX_HDR_LEN + o.payload};
        msgs[i].msg_hdr.msg_iov = &iov[i];
        msgs[i].msg_hdr.msg_iovlen = 1;
    }
    while (done < n)
    {
        const int r = sendmmsg(l->udp, msgs + done, n - done, 0);

        if (0 < r)
        {
            done += (unsigned int)r;
            continue;
        }
        if (ECONNREFUSED == errno)
        {
            /* the error of an earlier datagram; this one was not sent */
            l->refused++;
            errqueue_drain(l->udp);
        }
        else if (EMSGSIZE == errno)
        {
            fprintf(stderr,
                    "udp: a payload of %u bytes does not fit the MTU of the interface; use a "
                    "smaller -l or an MTU of %u\n",
                    o.payload, o.payload + IQNET_TX_HDR_LEN + 28);
            return -1;
        }
        else if (ENOBUFS == errno || EAGAIN == errno)
        {
            usleep(100);
        }
        else if (EINTR != errno)
        {
            perror("sendmmsg");
            return -1;
        }
    }
    return 0;
}

/* ------------------------------------------------------------------ */
/* reports                                                             */

typedef struct
{
    double t;
    uint64_t sent;
    uint64_t consumed;
} sample_point_t;

static void report(const link_t *l, const source_t *s, double t0, sample_point_t *prev)
{
    const double t = now_s(), dt = t - prev->t;

    printf("[%6.1fs] sent %7.2f MB/s  played %7.3f Msps  fill %6.1f KiB  unfl %" PRIu32
           " gaps %" PRIu32 " late %" PRIu32 " drops %" PRIu32 " bad %" PRIu32 "%s\n",
           t - t0, (double)(l->sent - prev->sent) / dt / 1e6,
           (double)(l->st.consumed - prev->consumed) / dt / s->sample_bytes / 1e6,
           l->st.fill / 1024.0, l->st.underflows, l->st.gaps, l->st.late, l->st.drops, l->st.bad,
           l->have_status ? "" : "  NO STATUS from the board");
    fflush(stdout);
    *prev = (sample_point_t){.t = t, .sent = l->sent, .consumed = l->st.consumed};
}

/* one "key value" line per counter; returns 1 if the transmission was impaired */
static int print_stats(const link_t *l, char *line)
{
    const uint64_t late = stats_get(line, "late"), taken = stats_get(line, "datagrams");
    int impaired = 0;

    if (0 != strncmp(line, "TXSTATS ", 8))
    {
        printf("board: unexpected TXSTATS reply: %s\n", line);
        return 1;
    }
    impaired |= 0 != stats_get(line, "underflows") || 0 != stats_get(line, "drops") ||
                0 != stats_get(line, "bad");
    impaired |= late > l->tail_resent;
    impaired |= 0 == l->dropped && 0 != stats_get(line, "gaps");
    /* with --drop the gaps do not tell whether the network lost some too */
    impaired |= taken < l->dgrams;
    printf("board TXSTATS:\n");
    for (char *save = NULL, *tok = strtok_r(line + 8, " ", &save); NULL != tok;
         tok = strtok_r(NULL, " ", &save))
    {
        const int key = (int)strcspn(tok, "=");

        printf("  %-18.*s %s\n", key, tok, '=' == tok[key] ? tok + key + 1 : "");
    }
    if (taken < l->dgrams)
    {
        printf("WARNING       the board took %" PRIu64 " of %" PRIu64 " datagrams sent\n", taken,
               l->dgrams);
    }
    return impaired;
}

static void print_summary(const link_t *l, const source_t *s, double dt)
{
    printf("\n==== summary (%.1f s) ====\n", dt);
    printf("sent          %" PRIu64 " datagrams, %" PRIu64 " B  (%.2f MB/s, %.3f Msps %s x %u)\n",
           l->dgrams, l->sent, (double)l->sent / dt / 1e6,
           (double)l->sent / dt / s->sample_bytes / 1e6, mode->name, s->channels_n);
    printf("dropped       %" PRIu64 " on purpose (--drop)\n", l->dropped);
    printf("window        %" PRIu64 " datagrams sent after a stall, tail resent %" PRIu64
           " times\n",
           l->forced, l->tail_resent);
    printf("status        %" PRIu64 " received, %" PRIu64 " lost, %" PRIu64 " out of order\n",
           l->status_n, l->status_lost, l->status_old);
    if (l->refused)
    {
        printf("WARNING       %" PRIu64 " times 'port unreachable': the PL did not take the "
               "datagrams, Linux of the board got them\n",
               l->refused);
    }
}

/* ------------------------------------------------------------------ */
/* transmission                                                        */

/* the board never speaks first, so readable means closed */
static int ctrl_closed(FILE *ctrl)
{
    struct pollfd pfd = {.fd = fileno(ctrl), .events = POLLIN};

    if (0 >= poll(&pfd, 1, 0))
    {
        return 0;
    }
    fprintf(stderr, "control: connection closed by board\n");
    return 1;
}

/* wait until the PL has played everything; 0 = confirmed, 1 = not, -1 = error */
static int tail_wait(link_t *l, dgram_t *last)
{
    double t_resend = now_s() + stall_s(STALL_S);

    l->last_move = now_s();
    while (l->st.consumed < l->sent)
    {
        double t;

        status_wait(l);
        status_poll(l);
        t = now_s();
        if (stall_s(TAIL_TIMEOUT_S) < t - l->last_move)
        {
            fprintf(stderr,
                    "the board did not confirm the end: played %" PRIu64 " of %" PRIu64 " B\n",
                    l->st.consumed, l->sent);
            return 1;
        }
        /* without its EOB datagram the PL would take the end for an underflow */
        if (l->have_status && l->st.received < l->sent && t >= t_resend)
        {
            if (send_all(l, &last, 1))
            {
                return -1;
            }
            l->tail_resent++;
            t_resend = t + stall_s(STALL_S);
        }
    }
    return 0;
}

/* 0 = everything sent and played, 1 = the end is unconfirmed, -1 = error */
static int transmit(link_t *l, source_t *s, FILE *ctrl)
{
    static dgram_t ring[BATCH];
    const double t0 = now_s();
    const double t_end = 0 < o.seconds ? t0 + o.seconds : INFINITY;
    sample_point_t prev = {.t = t0};
    int eob = 0;

    l->last_move = t0;
    while (!eob)
    {
        dgram_t *list[BATCH];
        unsigned int n, send_n = 0;
        const double t = now_s();

        status_poll(l);
        if (1.0 <= t - prev.t)
        {
            report(l, s, t0, &prev);
            if (ctrl_closed(ctrl))
            {
                return -1;
            }
        }
        n = window_credit(l);
        if (0 == n)
        {
            if (stall_s(STALL_S) > t - l->last_move)
            {
                status_wait(l);
                continue;
            }
            /* the tail of the window was lost: only more data makes the PL go on */
            n = 1;
            l->forced++;
            l->last_move = t;
        }
        for (unsigned int i = 0; i < n && !eob; i++)
        {
            dgram_t *d = &ring[i];

            eob = source_fill(s, d->iq, o.payload) || stop_req || t >= t_end;
            d->hdr.magic = htole32(IQNET_TX_MAGIC);
            d->hdr.seq = htole32(l->seq++);
            d->hdr.offset = htole64((l->sent & IQNET_TX_OFFSET_MASK) | (eob ? IQNET_TX_F_EOB : 0));
            l->sent += o.payload;
            /* the end is exempt from --drop, or it would be reported as an underflow */
            if (!eob && 0 < o.drop && random_unit() * 100 < o.drop)
            {
                l->dropped++;
                continue;
            }
            list[send_n++] = d;
        }
        if (send_all(l, list, send_n))
        {
            return -1;
        }
        l->dgrams += send_n;
        if (eob)
        {
            return tail_wait(l, list[send_n - 1]);
        }
    }
    return 0;
}

/* ------------------------------------------------------------------ */
/* command line                                                        */

static void usage(const char *argv0, FILE *f)
{
    fprintf(f,
            "Usage: %s [options]\n"
            "Transmit IQ samples over UDP through the PL of the board.\n\n"
            "  -H, --host ADDR        board address (default 10.10.11.20)\n"
            "  -p, --port PORT        local UDP port (default %u, 0 = any free port)\n"
            "  -P, --ctrl-port PORT   board TCP control port (default %u)\n"
            "  -m, --mode MODE        cs16 | cs12 | cs8 (default cs16)\n"
            "  -c, --channels MASK    1 | 2 | 3 = first, second, both (default 1)\n"
            "  -i, --interp N         interpolation in the PL: 1 | 2 | 4 | 8 (default 1)\n"
            "  -l, --payload BYTES    IQ bytes per datagram, multiple of %u (cs12 with two\n"
            "                         channels: %u), at most %u (default %u);\n"
            "                         > 1456 needs jumbo frames\n"
            "  -s, --seconds SEC      run time, 0 = until Ctrl+C (default 10; with -f the\n"
            "                         whole file)\n"
            "  -w, --wave WAVE        tone | pattern (default tone). pattern is the one of\n"
            "                         iqcmp.py, for bit-exact loopback checks\n"
            "  -F, --freq F[,F2]      tone, cycles per sample, -0.5..0.5 (default 1/64,\n"
            "                         second channel -1/64)\n"
            "  -a, --amplitude A      tone, 0..1 of the full scale (default 0.5)\n"
            "  -f, --file FILE        send a file ('-' = stdin) holding the bytes of the wire\n"
            "                         format; the end is padded to a whole datagram\n"
            "  -L, --loop             with -f: start over at the end of the file\n"
            "  -b, --start-level B    board: FIFO fill at which playback starts (default half)\n"
            "  -u, --status-us US     board: period of the status datagrams (default 200)\n"
            "      --drop PERCENT     do not send this part of the datagrams (loss test)\n"
            "      --seed N           seed of --drop (default 1)\n"
            "  -v, --verbose          log the control traffic\n"
            "  -h, --help             this help\n\n"
            "Ctrl+C ends the burst cleanly; a second Ctrl+C exits immediately.\n",
            argv0, IQNET_PL_TX_PORT, IQNET_CTRL_PORT, IQNET_BURST, 2 * IQNET_BURST,
            IQNET_MAX_PAYLOAD, IQNET_DEFAULT_PAYLOAD);
}

static long parse_num(const char *s, const char *what, long min, long max)
{
    char *e;
    long v;

    errno = 0;
    v = strtol(s, &e, 0);
    if (errno || e == s || *e || v < min || v > max)
    {
        fprintf(stderr, "invalid %s '%s' (allowed %ld..%ld)\n", what, s, min, max);
        exit(EXIT_USAGE);
    }
    return v;
}

static double parse_real(const char *s, const char *what, double min, double max, const char *end)
{
    char *e;
    const double v = strtod(s, &e);

    /* written so that NaN is refused too */
    if (e == s || NULL == strchr(end, *e) || !(v >= min && v <= max))
    {
        fprintf(stderr, "invalid %s '%s' (allowed %g..%g)\n", what, s, min, max);
        exit(EXIT_USAGE);
    }
    return v;
}

static void parse_options(int argc, char **argv)
{
    static const struct option lopts[] = {
        {"host", required_argument, 0, 'H'},
        {"port", required_argument, 0, 'p'},
        {"ctrl-port", required_argument, 0, 'P'},
        {"mode", required_argument, 0, 'm'},
        {"channels", required_argument, 0, 'c'},
        {"interp", required_argument, 0, 'i'},
        {"payload", required_argument, 0, 'l'},
        {"seconds", required_argument, 0, 's'},
        {"wave", required_argument, 0, 'w'},
        {"freq", required_argument, 0, 'F'},
        {"amplitude", required_argument, 0, 'a'},
        {"file", required_argument, 0, 'f'},
        {"loop", no_argument, 0, 'L'},
        {"start-level", required_argument, 0, 'b'},
        {"status-us", required_argument, 0, 'u'},
        {"drop", required_argument, 0, 'D'},
        {"seed", required_argument, 0, 'S'},
        {"verbose", no_argument, 0, 'v'},
        {"help", no_argument, 0, 'h'},
        {0, 0, 0, 0},
    };
    unsigned int multiple = IQNET_BURST;
    int ch, seconds_set = 0;

    while (-1 != (ch = getopt_long(argc, argv, "H:p:P:m:c:i:l:s:w:F:a:f:Lb:u:vh", lopts, NULL)))
    {
        switch (ch)
        {
            case 'H':
                o.host = optarg;
                break;
            case 'p':
                o.udp_port = (unsigned int)parse_num(optarg, "UDP port", 0, 65535);
                break;
            case 'P':
                o.ctrl_port = (unsigned int)parse_num(optarg, "control port", 1, 65535);
                break;
            case 'm':
                o.mode = optarg;
                break;
            case 'c':
                o.channels = (unsigned int)parse_num(optarg, "channels", 1, 3);
                break;
            case 'i':
                o.interp = (unsigned int)parse_num(optarg, "interpolation", 1, 8);
                break;
            case 'l':
                o.payload = (unsigned int)parse_num(optarg, "payload", 1, IQNET_MAX_PAYLOAD);
                break;
            case 's':
                o.seconds = parse_real(optarg, "seconds", 0, 1e9, "");
                seconds_set = 1;
                break;
            case 'w':
                if (0 == strcmp(optarg, "tone"))
                {
                    o.wave = WAVE_TONE;
                }
                else if (0 == strcmp(optarg, "pattern"))
                {
                    o.wave = WAVE_PATTERN;
                }
                else
                {
                    fprintf(stderr, "invalid wave '%s' (tone|pattern)\n", optarg);
                    exit(EXIT_USAGE);
                }
                break;
            case 'F': {
                const char *comma = strchr(optarg, ',');

                o.freq[0] = parse_real(optarg, "frequency", -0.5, 0.5, ",");
                o.freq[1] =
                    NULL == comma ? -o.freq[0] : parse_real(comma + 1, "frequency", -0.5, 0.5, "");
                break;
            }
            case 'a':
                o.amplitude = parse_real(optarg, "amplitude", 0, 1, "");
                break;
            case 'f':
                o.file = optarg;
                break;
            case 'L':
                o.loop = 1;
                break;
            case 'b':
                o.start_level = parse_num(optarg, "start level", 0, 0x7fffffffL);
                break;
            case 'u':
                o.status_us = parse_num(optarg, "status period", 10, 1000000);
                break;
            case 'D':
                o.drop = parse_real(optarg, "drop percentage", 0, 100, "");
                break;
            case 'S':
                /* zero is the fixed point of the generator */
                o.seed = (uint64_t)parse_num(optarg, "seed", 1, LONG_MAX);
                break;
            case 'v':
                o.verbose = 1;
                break;
            case 'h':
                usage(argv[0], stdout);
                exit(EXIT_SUCCESS);
            default:
                usage(argv[0], stderr);
                exit(EXIT_USAGE);
        }
    }
    if (optind != argc || (o.loop && NULL == o.file))
    {
        usage(argv[0], stderr);
        exit(EXIT_USAGE);
    }

    mode = NULL;
    for (size_t i = 0; i < sizeof(modes) / sizeof(modes[0]); i++)
    {
        if (0 == strcmp(o.mode, modes[i].name))
        {
            mode = &modes[i];
        }
    }
    if (NULL == mode)
    {
        fprintf(stderr, "invalid mode '%s' (cs16|cs12|cs8)\n", o.mode);
        exit(EXIT_USAGE);
    }
    if (o.interp & (o.interp - 1))
    {
        fprintf(stderr, "invalid interpolation %u (1|2|4|8)\n", o.interp);
        exit(EXIT_USAGE);
    }
    if (3 == o.channels && 3 == mode->sample_bytes)
    {
        multiple *= 2;
    }
    if (o.payload % multiple)
    {
        fprintf(stderr, "invalid payload %u (must be a multiple of %u)\n", o.payload, multiple);
        exit(EXIT_USAGE);
    }
    if (NULL != o.file)
    {
        o.wave = WAVE_FILE;
        o.seconds = seconds_set ? o.seconds : 0;
    }
}

/* the FIFO of the board lasts milliseconds, a desktop may hold us up for longer */
static void realtime_try(void)
{
    const struct sched_param sp = {.sched_priority = 10};

    if (0 > sched_setscheduler(0, SCHED_FIFO, &sp))
    {
        vlog("no real-time priority: %s (root or CAP_SYS_NICE gives it)\n", strerror(errno));
    }
}

static int resolve(struct sockaddr_in *board)
{
    const struct addrinfo hints = {.ai_family = AF_INET, .ai_socktype = SOCK_STREAM};
    struct addrinfo *ai = NULL;
    const int e = getaddrinfo(o.host, NULL, &hints, &ai);

    if (e || NULL == ai)
    {
        fprintf(stderr, "cannot resolve '%s': %s\n", o.host, gai_strerror(e));
        return -1;
    }
    memcpy(board, ai->ai_addr, sizeof(*board));
    board->sin_port = htons((uint16_t)o.ctrl_port);
    freeaddrinfo(ai);
    return 0;
}

/* TXSTART and connect the UDP socket to the port of the reply; 0 = ok */
static int tx_start(FILE *ctrl, link_t *l, struct sockaddr_in board)
{
    unsigned int port = 0, fifo = 0, max_payload = 0;
    char cmd[160], line[512];
    int n;

    n = snprintf(cmd, sizeof(cmd), "TXSTART %u %s channels=%u interp=%u", o.udp_port, mode->name,
                 o.channels, o.interp);
    if (0 <= o.start_level)
    {
        n += snprintf(cmd + n, sizeof(cmd) - (size_t)n, " start_level=%ld", o.start_level);
    }
    if (0 <= o.status_us)
    {
        snprintf(cmd + n, sizeof(cmd) - (size_t)n, " status_us=%ld", o.status_us);
    }
    printf("control: %s:%u > %s\n", o.host, o.ctrl_port, cmd);
    if (ctrl_cmd(ctrl, cmd, line, sizeof(line)))
    {
        return -1;
    }
    printf("control: < %s\n", line);
    if (3 != sscanf(line, "OK %u %u %u", &port, &fifo, &max_payload) || 65535 < port)
    {
        fprintf(stderr, "TXSTART failed: %s\n", line);
        return -1;
    }
    if (o.payload > max_payload || fifo < 4 * (o.payload + WINDOW_OVERHEAD))
    {
        fprintf(stderr, "payload %u does not suit the board (at most %u, FIFO %u B)\n", o.payload,
                max_payload, fifo);
        return -1;
    }
    l->capacity = fifo;
    udp_drain(l->udp);
    board.sin_port = htons((uint16_t)port);
    if (0 > connect(l->udp, (struct sockaddr *)&board, sizeof(board)))
    {
        perror("udp: connect");
        return -1;
    }
    return 0;
}

int main(int argc, char **argv)
{
    struct sockaddr_in board;
    struct sigaction sa = {.sa_handler = on_signal}; /* no SA_RESTART */
    link_t l = {.udp = -1};
    source_t src = {0};
    char line[512];
    FILE *ctrl = NULL;
    int rc = EXIT_FAILURE, tx_rc;
    double t0, dt;

    parse_options(argc, argv);
    if (resolve(&board))
    {
        return EXIT_FAILURE;
    }
    src = source_open();
    if (WAVE_FILE == o.wave && NULL == src.file)
    {
        return EXIT_FAILURE;
    }
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    ctrl = ctrl_open(&board);
    if (NULL == ctrl)
    {
        goto out;
    }
    l.udp = udp_open(fileno(ctrl));
    if (0 > l.udp || tx_start(ctrl, &l, board))
    {
        goto out;
    }

    realtime_try();
    t0 = now_s();
    tx_rc = transmit(&l, &src, ctrl);
    dt = now_s() - t0;
    if (stop_req)
    {
        printf("\ninterrupted, burst ended\n");
    }
    print_summary(&l, &src, 0 < dt ? dt : 1e-9);
    if (0 == ctrl_cmd(ctrl, "TXSTATS", line, sizeof(line)))
    {
        rc = print_stats(&l, line) || tx_rc ? EXIT_IMPAIRED : EXIT_SUCCESS;
        rc = 0 > tx_rc || src.failed ? EXIT_FAILURE : rc;
    }
    if (0 == ctrl_cmd(ctrl, "TXSTOP", line, sizeof(line)))
    {
        printf("control: TXSTOP -> %s\n", line);
    }

out:
    if (NULL != src.file && stdin != src.file)
    {
        fclose(src.file);
    }
    if (NULL != ctrl)
    {
        fclose(ctrl);
    }
    if (0 <= l.udp)
    {
        close(l.udp);
    }
    return rc;
}
