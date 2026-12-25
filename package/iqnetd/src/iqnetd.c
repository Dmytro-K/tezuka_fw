// SPDX-License-Identifier: MIT
/*
 * iqnetd - control daemon for UDP IQ streaming (iqnet).
 *
 * Listens on TCP port IQNET_CTRL_PORT and implements the control protocol
 * described in iqnet_proto.h for up to MAX_CLIENTS connections in one poll
 * loop. The board has one RX stream and one TX stream; they are independent
 * and each belongs to the connection that started it.
 *
 * START prepares the RX IIO buffer of "cf-ad9361-lpc" (scan elements,
 * legacy mmap block API: alloc + enqueue every block), hands it over to the
 * iqnet kernel module via IQNET_IOC_START (iqnet_uapi.h) and only then sets
 * buffer/enable=1, so the first DMA block already goes to the network. The
 * module streams the DMA blocks to <TCP peer>:<udp_port> without any CPU
 * copy, from the local address the control connection arrived on.
 *
 * START ... path=pl streams through the PL streamer instead: the buffer is
 * prepared the same way but with a single small block (the DMA never fills
 * it; enabling the buffer only makes the IIO driver enable the channels),
 * IQNET_IOC_PL_START arms the streamer, then buffer/enable=1 starts it.
 *
 * TXSTART does the same with the TX buffer of "cf-ad9361-dds-core-lpc" and
 * IQNET_IOC_PL_TX_START: the PL feeds the DAC from the datagrams of the
 * host, enabling the buffer only switches the DAC core from its DDS to the
 * DMA path.
 *
 * STOP / TXSTOP, closing the TCP connection or SIGTERM tear a stream down.
 *
 * Usage: iqnetd [-f] [-p ctrl_port] [-F iqnet_flags]
 *   -f  stay in foreground (also log to stderr)
 *   -p  TCP control port (default IQNET_CTRL_PORT)
 *   -F  debug: IQNET_F_* flags passed to IQNET_IOC_START
 *       (1 = IQNET_F_NO_ZEROCOPY, 2 = IQNET_F_SYNC_CACHE)
 */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <syslog.h>
#include <time.h>
#include <unistd.h>

#include "iqnet_proto.h"
#include "iqnet_uapi.h"

/*
 * Legacy IIO block API (CONFIG_IIO_DMA_BUF_MMAP_LEGACY). Not exported in
 * the kernel uapi headers, copied from include/linux/iio/buffer_impl.h.
 * Only the struct sizes enter the ioctl numbers, so the names are local.
 */
struct legacy_block_alloc_req
{
    uint32_t type;
    uint32_t size;
    uint32_t count;
    uint32_t id;
};

struct legacy_block
{
    uint32_t id;
    uint32_t size;
    uint32_t bytes_used;
    uint32_t type;
    uint32_t flags;
    union
    {
        uint32_t offset;
    } data;
    uint64_t timestamp;
};

_Static_assert(sizeof(struct legacy_block_alloc_req) == 16, "alloc_req ABI");
_Static_assert(sizeof(struct legacy_block) == 32, "iio_buffer_block ABI");

#define IIO_BLOCK_ALLOC_IOCTL _IOWR('i', 0xa0, struct legacy_block_alloc_req)
#define IIO_BLOCK_FREE_IOCTL _IO('i', 0xa1)
#define IIO_BLOCK_QUERY_IOCTL _IOWR('i', 0xa2, struct legacy_block)
#define IIO_BLOCK_ENQUEUE_IOCTL _IOWR('i', 0xa3, struct legacy_block)
#define IIO_BLOCK_DEQUEUE_IOCTL _IOWR('i', 0xa4, struct legacy_block)

#define IIO_SYSFS_DIR "/sys/bus/iio/devices"
#define IIO_RX_NAME "cf-ad9361-lpc"
#define IIO_TX_NAME "cf-ad9361-dds-core-lpc"
#define IIO_PHY_NAME "ad9361-phy"
#define RX_LO_POWERDOWN "out_altvoltage0_RX_LO_powerdown"
#define TX_LO_POWERDOWN "out_altvoltage1_TX_LO_powerdown"
#define IIO_MAX_ELEMENTS 4u /* I and Q of two channels */

#define MAX_CLIENTS 4

#define MAX_BLOCK_SIZE (16u << 20) /* iio_dma_buffer_max_block_size default */

/* PL paths: one block that only makes the IIO driver enable the channels */
#define PL_BLOCK_SIZE 4096u
/* IQNET_IOC_PL_(TX_)START -EAGAIN (next-hop MAC not resolved yet): retries */
#define PL_START_TRIES 10
#define PL_START_RETRY_MS 100
#define PL_MAX_FACTOR 8u /* decimation and interpolation */

/* one UDP_SEGMENT super-datagram must fit the IPv4 total length limit */
_Static_assert(IQNET_MAX_GSO *(IQNET_HDR_LEN + IQNET_STD_PAYLOAD) <= 65535 - 20 - 8,
               "IQNET_MAX_GSO too large for UDP GSO");

#define LINE_MAX_LEN 256
#define ERR_LEN 256

struct mode_desc
{
    const char *name;
    unsigned int rx_elements; /* scan elements of channel 1: bit 0 = I, bit 1 = Q */
    unsigned int format;      /* IQNET_FMT_* */
};

/* the RX packer in the PL takes its format from which elements are enabled */
static const struct mode_desc modes[] = {
    {"cs12", 0x2, IQNET_FMT_CS12},
    {"cs8", 0x1, IQNET_FMT_CS8},
    {"cs16", 0x3, IQNET_FMT_CS16},
    /* compressed in the PL, from the samples of CS16 */
    {"ad8-b32", 0x3, IQNET_FMT_AD8},
    {"ad6-b32", 0x3, IQNET_FMT_AD6},
};
#define MODE_NAMES "cs12|cs8|cs16|ad8-b32|ad6-b32"

static int mode_adlns(const struct mode_desc *mode)
{
    return mode->format == IQNET_FMT_AD8 || mode->format == IQNET_FMT_AD6;
}

/* a datagram holds whole CS12 bursts, those of two channels interleaved, or whole ADLNS groups */
static unsigned int payload_unit(const struct mode_desc *mode, unsigned int channels)
{
    switch (mode->format)
    {
        case IQNET_FMT_AD8:
            return IQNET_AD8_GROUP;
        case IQNET_FMT_AD6:
            return IQNET_AD6_GROUP;
        case IQNET_FMT_CS12:
            return channels == 3 ? 2 * IQNET_BURST : IQNET_BURST;
        default:
            return IQNET_BURST;
    }
}

struct start_req
{
    unsigned int udp_port;
    const struct mode_desc *mode;
    unsigned int path;     /* IQNET_PATH_KERNEL or IQNET_PATH_PL */
    unsigned int channels; /* bit mask */
    unsigned int decim;
    unsigned int payload; /* IQ bytes per datagram */
    unsigned int blocks;
    unsigned int block_size;
    unsigned int gso;
};

struct tx_start_req
{
    unsigned int udp_port;
    const struct mode_desc *mode;
    unsigned int channels; /* bit mask */
    unsigned int interp;
    unsigned int start_level; /* bytes, 0 = kernel default */
    unsigned int status_us;   /* 0 = kernel default */
};

struct client
{
    int fd; /* -1 = free slot */
    struct in_addr peer;
    char line[LINE_MAX_LEN];
    size_t line_len;
    int line_overflow;
    int broken; /* a reply could not be sent */
};

/* an IIO DMA buffer prepared for the iqnet module */
struct iio_buf
{
    int fd;
    int enabled;      /* we wrote buffer/enable=1 */
    int blocks_alloc; /* IIO_BLOCK_ALLOC_IOCTL succeeded */
    char devdir[128]; /* /sys/bus/iio/devices/iio:deviceN */
    char devnode[64]; /* /dev/iio:deviceN */
};

struct stream
{
    int active; /* IQNET_IOC_START or IQNET_IOC_PL_START succeeded */
    const struct client *owner;
    int iqnet_fd;
    struct iio_buf buf;
    struct start_req req;
    int lo_woken; /* the RX LO was powered down before START */
    struct in_addr dst;
    struct in_addr src;
};

struct tx_stream
{
    int active; /* IQNET_IOC_PL_TX_START succeeded */
    const struct client *owner;
    int iqnet_fd; /* not shared with RX: closing it stops what it started */
    struct iio_buf buf;
    struct tx_start_req req;
    int lo_woken; /* the TX LO was powered down before TXSTART */
    struct in_addr host;
    unsigned int fifo_bytes;
};

struct server
{
    struct client clients[MAX_CLIENTS];
    struct stream rx;
    struct tx_stream tx;
};

static volatile sig_atomic_t g_quit;
static int g_foreground;
static unsigned int g_iqnet_flags;

static void on_signal(int sig)
{
    (void)sig;
    g_quit = 1;
}

/* ---------------------------------------------------------------- sysfs */

static int sysfs_write(const char *path, const char *val)
{
    size_t len = strlen(val);
    ssize_t n;
    int fd, err = 0;

    fd = open(path, O_WRONLY | O_CLOEXEC);
    if (fd < 0)
        return -errno;
    do
    {
        n = write(fd, val, len);
    } while (n < 0 && errno == EINTR);
    if (n < 0)
        err = -errno;
    else if ((size_t)n != len)
        err = -EIO;
    close(fd);
    return err;
}

static int sysfs_read(const char *path, char *buf, size_t len)
{
    ssize_t n;
    int fd;

    fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0)
        return -errno;
    do
    {
        n = read(fd, buf, len - 1);
    } while (n < 0 && errno == EINTR);
    if (n < 0)
    {
        int err = -errno;

        close(fd);
        return err;
    }
    close(fd);
    buf[n] = '\0';
    while (n > 0 && isspace((unsigned char)buf[n - 1]))
        buf[--n] = '\0';
    return 0;
}

static int xioctl(int fd, unsigned long req, void *arg)
{
    int ret;

    do
    {
        ret = ioctl(fd, req, arg);
    } while (ret < 0 && errno == EINTR);
    return ret;
}

static void sleep_ms(unsigned int ms)
{
    struct timespec ts = {.tv_sec = (time_t)(ms / 1000u),
                          .tv_nsec = (long)(ms % 1000u) * 1000000L};

    while (nanosleep(&ts, &ts) < 0 && errno == EINTR)
        ;
}

/* ----------------------------------------------------------- IIO buffer */

static void iio_buf_init(struct iio_buf *b)
{
    memset(b, 0, sizeof(*b));
    b->fd = -1;
}

static int devattr_write(const struct iio_buf *b, const char *attr, const char *val)
{
    char path[256];

    snprintf(path, sizeof(path), "%s/%s", b->devdir, attr);
    return sysfs_write(path, val);
}

/* find iio:deviceN with this name; returns N or -errno */
static int find_iio_device(const char *want)
{
    struct dirent *de;
    DIR *d;
    int found = -ENODEV;

    d = opendir(IIO_SYSFS_DIR);
    if (!d)
        return -errno;
    while ((de = readdir(d)) != NULL)
    {
        char path[300], name[64];
        char *end;
        long n;

        if (strncmp(de->d_name, "iio:device", 10) != 0)
            continue;
        n = strtol(de->d_name + 10, &end, 10);
        if (*end != '\0' || end == de->d_name + 10 || n < 0 || n > INT_MAX)
            continue;
        snprintf(path, sizeof(path), IIO_SYSFS_DIR "/%s/name", de->d_name);
        if (sysfs_read(path, name, sizeof(name)) != 0)
            continue;
        if (strcmp(name, want) == 0)
        {
            found = (int)n;
            break;
        }
    }
    closedir(d);
    return found;
}

/* fill in the paths of the device with this name; 0 or -errno */
static int iio_buf_locate(struct iio_buf *b, const char *name)
{
    int dev = find_iio_device(name);

    if (dev < 0)
        return dev;
    snprintf(b->devdir, sizeof(b->devdir), IIO_SYSFS_DIR "/iio:device%d", dev);
    snprintf(b->devnode, sizeof(b->devnode), "/dev/iio:device%d", dev);
    return 0;
}

/*
 * SoapySDR powers the LO of a direction down when it closes the stream. A
 * client that only talks to this daemon would then stream without RF and see
 * no error. Returns 1 if the LO was down and is on now; lo_sleep() undoes it.
 * Streaming works without this, so problems are only logged.
 */
static int lo_wake(const char *attr)
{
    struct iio_buf phy;
    char path[256], val[16];
    int ret = iio_buf_locate(&phy, IIO_PHY_NAME);

    if (!ret)
    {
        snprintf(path, sizeof(path), "%s/%s", phy.devdir, attr);
        ret = sysfs_read(path, val, sizeof(val));
        if (!ret && strcmp(val, "0") == 0)
            return 0;
        if (!ret)
            ret = sysfs_write(path, "0");
    }
    if (ret)
    {
        syslog(LOG_WARNING, "%s: %s", attr, strerror(-ret));
        return 0;
    }
    syslog(LOG_INFO, "%s: LO was off, on for this stream", attr);
    return 1;
}

static void lo_sleep(const char *attr)
{
    struct iio_buf phy;
    int ret = iio_buf_locate(&phy, IIO_PHY_NAME);

    if (!ret)
        ret = devattr_write(&phy, attr, "1");
    if (ret)
        syslog(LOG_ERR, "%s=1: %s", attr, strerror(-ret));
}

/* number of <dir>_voltageN scan elements: 4, or 2 with the AD9361 in 1R1T */
static unsigned int scan_elements_n(const struct iio_buf *b, const char *dir)
{
    char path[256];
    unsigned int n;

    for (n = 0; n < IIO_MAX_ELEMENTS; n++)
    {
        snprintf(path, sizeof(path), "%s/scan_elements/%s_voltage%u_en", b->devdir, dir, n);
        if (access(path, F_OK) != 0)
            break;
    }
    return n;
}

/* disable every scan element, then enable <dir>_voltageN for the bits of mask */
static int set_scan_elements(const struct iio_buf *b, const char *dir, unsigned int mask,
                             char *err, size_t errlen)
{
    char scan[200];
    struct dirent *de;
    unsigned int i;
    DIR *d;
    int ret;

    snprintf(scan, sizeof(scan), "%s/scan_elements", b->devdir);
    d = opendir(scan);
    if (!d)
    {
        snprintf(err, errlen, "cannot open %s/scan_elements: %s", b->devnode, strerror(errno));
        return -1;
    }
    while ((de = readdir(d)) != NULL)
    {
        size_t len = strlen(de->d_name);
        char path[460];

        if (len < 4 || strcmp(de->d_name + len - 3, "_en") != 0)
            continue;
        snprintf(path, sizeof(path), "%s/%s", scan, de->d_name);
        ret = sysfs_write(path, "0");
        if (ret)
        {
            snprintf(err, errlen, "cannot clear %.64s: %s", de->d_name, strerror(-ret));
            closedir(d);
            return -1;
        }
    }
    closedir(d);

    for (i = 0; i < IIO_MAX_ELEMENTS; i++)
    {
        char name[32], path[460];

        if (!(mask & (1u << i)))
            continue;
        snprintf(name, sizeof(name), "%s_voltage%u_en", dir, i);
        snprintf(path, sizeof(path), "%s/%s", scan, name);
        ret = sysfs_write(path, "1");
        if (ret)
        {
            snprintf(err, errlen, "cannot set %s: %s", name, strerror(-ret));
            return -1;
        }
    }
    return 0;
}

/*
 * Error text for a failed IIO block ioctl. EBUSY means the blocks of the
 * buffer are claimed (iio_buffer_claim_blocks(): an iqnet stream owns
 * them) or the buffer is in use/enabled by someone else (iiod or another
 * libiio client), never a transient condition worth retrying blindly.
 */
static void block_ioctl_err(const struct iio_buf *b, const char *what, int e, char *err,
                            size_t errlen)
{
    if (e == EBUSY)
        snprintf(err, errlen,
                 "busy: %s on %s: IIO blocks in use (claimed by a running iqnet stream, or "
                 "iiod/libiio client holding the buffer)",
                 what, b->devnode);
    else
        snprintf(err, errlen, "%s on %s: %s", what, b->devnode, strerror(e));
}

/*
 * Open the char device before touching anything else: it is exclusive
 * (EBUSY while iiod or another libiio user streams), so we never disturb a
 * running stream of someone else through buffer/enable or the scan
 * elements. Returns 0 or -errno (err is set).
 */
static int iio_buf_open(struct iio_buf *b, char *err, size_t errlen)
{
    char path[200], val[64];
    int ret;

    b->fd = open(b->devnode, O_RDWR | O_CLOEXEC);
    if (b->fd < 0)
    {
        ret = -errno;
        if (ret == -EBUSY)
            snprintf(err, errlen,
                     "busy: %s is in use by another process (iiod/libiio client streaming?)",
                     b->devnode);
        else
            snprintf(err, errlen, "cannot open %s: %s", b->devnode, strerror(-ret));
        return ret;
    }

    snprintf(path, sizeof(path), "%s/buffer/enable", b->devdir);
    if (sysfs_read(path, val, sizeof(val)) == 0 && strcmp(val, "0") != 0)
    {
        syslog(LOG_WARNING, "%s: buffer was enabled, disabling", b->devdir);
        ret = devattr_write(b, "buffer/enable", "0");
        if (ret)
        {
            snprintf(err, errlen, "cannot disable buffer: %s", strerror(-ret));
            return ret;
        }
    }
    return 0;
}

/* select the scan elements, allocate the blocks and enqueue all of them */
static int iio_buf_prepare(struct iio_buf *b, const char *dir, unsigned int mask,
                           unsigned int blocks, unsigned int block_size, char *err, size_t errlen)
{
    struct legacy_block_alloc_req areq;
    unsigned int i, datum = 2u * (unsigned int)__builtin_popcount(mask);
    char val[64];
    int ret;

    if (set_scan_elements(b, dir, mask, err, errlen))
        return -1;

    /* not used by the block API, but keep it consistent like libiio */
    snprintf(val, sizeof(val), "%u", block_size / datum);
    ret = devattr_write(b, "buffer/length", val);
    if (ret)
        syslog(LOG_WARNING, "buffer/length=%s: %s", val, strerror(-ret));

    /* drop stale blocks (none expected: release frees them) */
    if (xioctl(b->fd, IIO_BLOCK_FREE_IOCTL, NULL) < 0)
    {
        block_ioctl_err(b, "IIO_BLOCK_FREE_IOCTL", errno, err, errlen);
        return -1;
    }

    memset(&areq, 0, sizeof(areq));
    areq.size = block_size;
    areq.count = blocks;
    if (xioctl(b->fd, IIO_BLOCK_ALLOC_IOCTL, &areq) < 0)
    {
        if (errno == ENOTTY || errno == ENOSYS || errno == ENODEV)
            snprintf(err, errlen,
                     "IIO_BLOCK_ALLOC_IOCTL unsupported (%s): kernel without "
                     "CONFIG_IIO_DMA_BUF_MMAP_LEGACY?",
                     strerror(errno));
        else
            block_ioctl_err(b, "IIO_BLOCK_ALLOC_IOCTL", errno, err, errlen);
        return -1;
    }
    b->blocks_alloc = 1;
    if (areq.count < blocks || areq.size != block_size)
    {
        snprintf(err, errlen,
                 "only %u of %u blocks of %u bytes allocated (got size %u; CMA exhausted?)",
                 areq.count, blocks, block_size, areq.size);
        return -1;
    }

    for (i = 0; i < areq.count; i++)
    {
        struct legacy_block blk;

        memset(&blk, 0, sizeof(blk));
        blk.id = areq.id + i;
        blk.size = block_size;
        blk.bytes_used = block_size;
        if (xioctl(b->fd, IIO_BLOCK_ENQUEUE_IOCTL, &blk) < 0)
        {
            char what[48];

            snprintf(what, sizeof(what), "IIO_BLOCK_ENQUEUE_IOCTL(%u)", blk.id);
            block_ioctl_err(b, what, errno, err, errlen);
            return -1;
        }
    }
    return 0;
}

static int iio_buf_enable(struct iio_buf *b, char *err, size_t errlen)
{
    int ret = devattr_write(b, "buffer/enable", "1");

    if (ret)
    {
        snprintf(err, errlen, "cannot enable buffer: %s", strerror(-ret));
        return -1;
    }
    b->enabled = 1;
    return 0;
}

/*
 * Disable, free and close, whatever of it was set up. The iqnet module must
 * have given the blocks back; with still_claimed (a detached stream keeps
 * them) FREE would only fail with EBUSY and is left to the final release.
 */
static void iio_buf_release(struct iio_buf *b, int still_claimed)
{
    int ret;

    if (b->enabled)
    {
        ret = devattr_write(b, "buffer/enable", "0");
        if (ret)
            syslog(LOG_ERR, "%s/buffer/enable=0: %s", b->devdir, strerror(-ret));
        b->enabled = 0;
    }
    if (b->blocks_alloc && !still_claimed)
    {
        if (xioctl(b->fd, IIO_BLOCK_FREE_IOCTL, NULL) < 0)
            syslog(LOG_ERR, "IIO_BLOCK_FREE_IOCTL: %s", strerror(errno));
    }
    b->blocks_alloc = 0;
    if (b->fd >= 0)
    {
        /* release also frees the blocks in the kernel */
        close(b->fd);
        b->fd = -1;
    }
}

/* -------------------------------------------------------- iqnet module */

static int iqnet_open(char *err, size_t errlen)
{
    int fd = open(IQNET_DEV, O_RDWR | O_CLOEXEC);

    if (fd < 0)
    {
        if (errno == ENOENT || errno == ENXIO || errno == ENODEV)
            snprintf(err, errlen, "cannot open %s: %s (iqnet module not loaded?)", IQNET_DEV,
                     strerror(errno));
        else
            snprintf(err, errlen, "cannot open %s: %s", IQNET_DEV, strerror(errno));
    }
    return fd;
}

/*
 * START ioctl of a PL path. While the next-hop MAC is unresolved the module
 * returns EAGAIN and has a neighbour probe running. Returns 0 or the errno.
 */
static int pl_start_ioctl(int fd, unsigned long req, void *arg)
{
    unsigned int tries;

    for (tries = 1;; tries++)
    {
        if (xioctl(fd, req, arg) == 0)
            return 0;
        if (errno != EAGAIN || tries >= PL_START_TRIES)
            return errno;
        sleep_ms(PL_START_RETRY_MS);
    }
}

/* error text for the errors both PL START ioctls share */
static void pl_start_err(const char *what, int e, struct in_addr host, char *err, size_t errlen)
{
    char ha[INET_ADDRSTRLEN];

    inet_ntop(AF_INET, &host, ha, sizeof(ha));
    switch (e)
    {
        case EAGAIN:
            snprintf(err, errlen, "cannot resolve MAC of %s", ha);
            break;
        case ENODEV:
            snprintf(err, errlen, "no PL streamer in the loaded bitstream");
            break;
        case ENETDOWN:
            snprintf(err, errlen, "link is not 1000/full");
            break;
        case ENETUNREACH:
            snprintf(err, errlen, "route to %s is not via the PL-attached interface", ha);
            break;
        case ENOTTY:
            snprintf(err, errlen, "iqnet module without %s (too old?)", what);
            break;
        case EIO:
            /* sample or GMII clock not running, see dmesg */
            snprintf(err, errlen, "PL streamer did not arm");
            break;
        default:
            snprintf(err, errlen, "%s: %s", what, strerror(e));
            break;
    }
}

/* ------------------------------------------------------------ RX stream */

static void stream_init(struct stream *s)
{
    memset(s, 0, sizeof(*s));
    s->iqnet_fd = -1;
    iio_buf_init(&s->buf);
}

static const char *path_name(unsigned int path)
{
    switch (path)
    {
        case IQNET_PATH_KERNEL:
            return "kernel";
        case IQNET_PATH_PL:
            return "pl";
        default:
            return "none";
    }
}

/*
 * Tear down whatever stream_start() set up. Safe on a partial setup.
 * IQNET_IOC_STOP comes first for both paths: until it returns the module
 * owns (claims) the blocks and buffer/enable must not be touched
 * (iqnet_uapi.h). For path=pl it returns once the streamer is disarmed;
 * buffer/enable=0 then stops the channels and the single block is freed.
 *
 * Returns 0, or -errno if IQNET_IOC_STOP failed. -ETIMEDOUT means the
 * in-flight skbs did not drain in time (IQNET_DRAIN_TIMEOUT): the module
 * detached the stream, which keeps the IIO blocks claimed and the IIO
 * chardev open until they drain. The rest of the teardown still runs
 * (buffer/enable=0 stops the DMA; closing our fds is harmless, the module
 * holds its own file reference).
 */
static int stream_stop(struct stream *s)
{
    int stop_err = 0;

    if (s->active)
    {
        syslog(LOG_INFO, "stopping %s stream to %s:%u", path_name(s->req.path), inet_ntoa(s->dst),
               s->req.udp_port);
        /* blocks until every in-flight block is back in IIO */
        if (xioctl(s->iqnet_fd, IQNET_IOC_STOP, NULL) < 0)
        {
            stop_err = -errno;
            if (errno == ETIMEDOUT)
                syslog(LOG_ERR, "IQNET_IOC_STOP timed out: stream detached, IIO blocks stay "
                                "claimed until in-flight skbs drain (see dmesg)");
            else
                syslog(LOG_ERR, "IQNET_IOC_STOP: %s", strerror(errno));
        }
        s->active = 0;
    }
    if (s->iqnet_fd >= 0)
    {
        close(s->iqnet_fd);
        s->iqnet_fd = -1;
    }
    iio_buf_release(&s->buf, stop_err != 0);
    if (s->lo_woken)
        lo_sleep(RX_LO_POWERDOWN);
    s->lo_woken = 0;
    s->owner = NULL;
    return stop_err;
}

/*
 * IQNET_IOC_STATS2, or IQNET_IOC_STATS on an older module that has no
 * STATS2 (ENOTTY/EINVAL): then path is IQNET_PATH_NONE and the PL fields
 * are zero.
 */
static int stream_stats(const struct stream *s, struct iqnet_stats2 *st, char *err, size_t errlen)
{
    int fd = s->iqnet_fd, ret = 0;

    if (fd < 0)
    {
        fd = iqnet_open(err, errlen);
        if (fd < 0)
            return -1;
    }
    memset(st, 0, sizeof(*st));
    if (xioctl(fd, IQNET_IOC_STATS2, st) < 0)
    {
        int e = errno;

        memset(st, 0, sizeof(*st));
        if (e != ENOTTY && e != EINVAL)
        {
            snprintf(err, errlen, "IQNET_IOC_STATS2: %s", strerror(e));
            ret = -1;
        }
        else if (xioctl(fd, IQNET_IOC_STATS, &st->base) < 0)
        {
            snprintf(err, errlen, "IQNET_IOC_STATS: %s", strerror(errno));
            ret = -1;
        }
        st->path = IQNET_PATH_NONE;
    }
    if (fd != s->iqnet_fd)
        close(fd);
    return ret;
}

/*
 * Is a detached (zombie) iqnet stream still draining? It keeps the IIO
 * chardev open, so open() of it fails with EBUSY until its in-flight skbs
 * are freed. Uses a temporary /dev/iqnet fd; false if that is not possible.
 */
static int iqnet_draining(void)
{
    struct stream tmp;
    struct iqnet_stats2 st;
    char err[ERR_LEN];

    stream_init(&tmp);
    if (stream_stats(&tmp, &st, err, sizeof(err)))
        return 0;
    return !st.base.running && st.base.blocks_inflight > 0;
}

/* error text for EBUSY from IQNET_IOC_START / IQNET_IOC_PL_START */
static void iqnet_busy_err(const struct stream *s, char *err, size_t errlen)
{
    struct iqnet_stats sst;

    memset(&sst, 0, sizeof(sst));
    if (xioctl(s->iqnet_fd, IQNET_IOC_STATS, &sst) == 0 && sst.running)
        snprintf(err, errlen, "busy: iqnet module already streaming (another iqnetd/client?)");
    else if (sst.blocks_inflight > 0)
        snprintf(err, errlen, "busy: previous iqnet stream still draining (see dmesg)");
    else
        snprintf(err, errlen,
                 "busy: IIO blocks of %s are already claimed (iiod/libiio client or stale "
                 "iqnet user?)",
                 s->buf.devnode);
}

static int stream_kernel_start(struct stream *s, char *err, size_t errlen)
{
    const struct start_req *rq = &s->req;
    struct iqnet_start st;

    memset(&st, 0, sizeof(st));
    st.buffer_fd = s->buf.fd;
    st.dst_addr = s->dst.s_addr;
    st.dst_port = htons((uint16_t)rq->udp_port);
    st.payload_len = (uint16_t)rq->payload;
    st.gso_segs = rq->gso;
    st.flags = g_iqnet_flags;
    st.src_addr = s->src.s_addr;
    /* st.reserved[] stays zero (memset) */
    if (xioctl(s->iqnet_fd, IQNET_IOC_START, &st) < 0)
    {
        int e = errno;

        if (e == EBUSY)
            iqnet_busy_err(s, err, errlen);
        else if (e == EADDRNOTAVAIL)
            snprintf(err, errlen, "IQNET_IOC_START: source address %s not usable: %s",
                     inet_ntoa(s->src), strerror(e));
        else
            snprintf(err, errlen, "IQNET_IOC_START: %s", strerror(e));
        return -1;
    }
    return 0;
}

static int stream_pl_start(struct stream *s, char *err, size_t errlen)
{
    const struct start_req *rq = &s->req;
    struct iqnet_pl_start st;
    int e;

    memset(&st, 0, sizeof(st));
    st.buffer_fd = s->buf.fd;
    st.dst_addr = s->dst.s_addr;
    st.dst_port = htons((uint16_t)rq->udp_port);
    st.payload_len = (uint16_t)rq->payload;
    /* 0 = none: a module without this field wants it to be zero */
    st.decim = rq->decim > 1 ? rq->decim : 0;
    if (mode_adlns(rq->mode))
    {
        st.codec = rq->mode->format;
        st.channels = rq->channels;
    }
    /* st.flags and st.reserved[] stay zero (memset) */
    e = pl_start_ioctl(s->iqnet_fd, IQNET_IOC_PL_START, &st);
    if (e == 0)
        return 0;
    if (e == EBUSY)
        iqnet_busy_err(s, err, errlen);
    else if (st.codec && (e == EOPNOTSUPP || e == EINVAL))
        snprintf(err, errlen, "no %s in the loaded bitstream or iqnet module", rq->mode->name);
    else if (e == EOPNOTSUPP || (e == EINVAL && st.decim))
        snprintf(err, errlen, "no decimation by %u in the loaded bitstream or iqnet module",
                 rq->decim);
    else
        pl_start_err("IQNET_IOC_PL_START", e, s->dst, err, errlen);
    return -1;
}

static int stream_start(struct stream *s, const struct start_req *rq, struct in_addr dst,
                        struct in_addr src, char *err, size_t errlen)
{
    unsigned int mask = 0;
    int ret;

    stream_init(s);
    s->req = *rq;
    s->dst = dst;
    s->src = src;

    ret = iio_buf_locate(&s->buf, IIO_RX_NAME);
    if (ret)
    {
        snprintf(err, errlen, "IIO device %s not found: %s", IIO_RX_NAME, strerror(-ret));
        goto fail;
    }
    if ((rq->channels & 2) && scan_elements_n(&s->buf, "in") < 4)
    {
        snprintf(err, errlen, "no second RX channel (AD9361 in 1R1T mode?)");
        goto fail;
    }

    ret = iio_buf_open(&s->buf, err, errlen);
    if (ret)
    {
        if (ret == -EBUSY && s->buf.fd < 0 && iqnet_draining())
            snprintf(err, errlen, "busy: previous iqnet stream still draining (see dmesg)");
        goto fail;
    }

    if (rq->channels & 1)
        mask |= rq->mode->rx_elements;
    if (rq->channels & 2)
        mask |= rq->mode->rx_elements << 2;
    if (iio_buf_prepare(&s->buf, "in", mask, rq->blocks, rq->block_size, err, errlen))
        goto fail;

    s->iqnet_fd = iqnet_open(err, errlen);
    if (s->iqnet_fd < 0)
        goto fail;

    s->lo_woken = lo_wake(RX_LO_POWERDOWN);

    /*
     * The order differs. The PL streamer sends from the moment it is armed,
     * and only buffer/enable=1 hands the scan elements, which select format
     * and channel, to the PL: armed first, it would send samples of the
     * previous stream's format. The module needs the opposite, so that no
     * DMA block completes before it owns them.
     */
    if (rq->path == IQNET_PATH_PL)
    {
        if (iio_buf_enable(&s->buf, err, errlen) || stream_pl_start(s, err, errlen))
            goto fail;
        s->active = 1;
    }
    else
    {
        if (stream_kernel_start(s, err, errlen))
            goto fail;
        s->active = 1;
        if (iio_buf_enable(&s->buf, err, errlen))
            goto fail;
    }

    {
        char sa[INET_ADDRSTRLEN], da[INET_ADDRSTRLEN];

        inet_ntop(AF_INET, &src, sa, sizeof(sa));
        inet_ntop(AF_INET, &dst, da, sizeof(da));
        if (rq->path == IQNET_PATH_PL)
            syslog(LOG_INFO,
                   "streaming %s from %s via the PL streamer -> %s:%u: channels 0x%x, "
                   "decimation %u, payload %u",
                   rq->mode->name, s->buf.devnode, da, rq->udp_port, rq->channels, rq->decim,
                   rq->payload);
        else
            syslog(LOG_INFO,
                   "streaming %s from %s, %s -> %s:%u: channels 0x%x, %u blocks x %u B, "
                   "payload %u, gso %u, flags 0x%x",
                   rq->mode->name, s->buf.devnode, sa, da, rq->udp_port, rq->channels, rq->blocks,
                   rq->block_size, rq->payload, rq->gso, g_iqnet_flags);
    }
    return 0;

fail:
    syslog(LOG_ERR, "START failed: %s", err);
    stream_stop(s);
    return -1;
}

/* ------------------------------------------------------------ TX stream */

static void tx_init(struct tx_stream *t)
{
    memset(t, 0, sizeof(*t));
    t->iqnet_fd = -1;
    iio_buf_init(&t->buf);
}

/*
 * Tear down whatever tx_start() set up. Safe on a partial setup. The order
 * is that of stream_stop(): the module refuses buffer/enable=0 while TX
 * owns the block. Between TX_STOP and buffer/enable=0 the DAC plays the
 * block, which the kernel allocated zeroed and nobody wrote to.
 * Returns 0 or the -errno of IQNET_IOC_PL_TX_STOP.
 */
static int tx_stop(struct tx_stream *t)
{
    int stop_err = 0;

    if (t->active)
    {
        syslog(LOG_INFO, "stopping TX stream from %s:%u", inet_ntoa(t->host), t->req.udp_port);
        if (xioctl(t->iqnet_fd, IQNET_IOC_PL_TX_STOP, NULL) < 0)
        {
            stop_err = -errno;
            syslog(LOG_ERR, "IQNET_IOC_PL_TX_STOP: %s", strerror(errno));
        }
        t->active = 0;
    }
    if (t->iqnet_fd >= 0)
    {
        close(t->iqnet_fd);
        t->iqnet_fd = -1;
    }
    iio_buf_release(&t->buf, 0);
    if (t->lo_woken)
        lo_sleep(TX_LO_POWERDOWN);
    t->lo_woken = 0;
    t->owner = NULL;
    return stop_err;
}

/* counters of the running TX stream, else of the last one */
static int tx_stats(const struct tx_stream *t, struct iqnet_pl_tx_stats *st, char *err,
                    size_t errlen)
{
    int fd = t->iqnet_fd, ret = 0;

    if (fd < 0)
    {
        fd = iqnet_open(err, errlen);
        if (fd < 0)
            return -1;
    }
    memset(st, 0, sizeof(*st));
    if (xioctl(fd, IQNET_IOC_PL_TX_STATS, st) < 0)
    {
        if (errno == EOPNOTSUPP || errno == ENODEV)
            snprintf(err, errlen, "the loaded bitstream has no TX from the network");
        else
            snprintf(err, errlen, "IQNET_IOC_PL_TX_STATS: %s%s", strerror(errno),
                     errno == ENOTTY ? " (iqnet module too old?)" : "");
        ret = -1;
    }
    if (fd != t->iqnet_fd)
        close(fd);
    return ret;
}

/* IQNET_IOC_PL_CAPS; fd < 0 opens the device for it. 0 = ok */
static int pl_caps(int fd, struct iqnet_pl_caps *caps, char *err, size_t errlen)
{
    int own_fd = -1, ret = 0;

    if (fd < 0)
    {
        own_fd = iqnet_open(err, errlen);
        if (own_fd < 0)
            return -1;
        fd = own_fd;
    }
    memset(caps, 0, sizeof(*caps));
    if (xioctl(fd, IQNET_IOC_PL_CAPS, caps) < 0)
    {
        snprintf(err, errlen, "IQNET_IOC_PL_CAPS: %s%s", strerror(errno),
                 errno == ENOTTY ? " (iqnet module too old?)" : "");
        ret = -1;
    }
    if (own_fd >= 0)
        close(own_fd);
    return ret;
}

static int tx_start(struct tx_stream *t, const struct tx_start_req *rq, struct in_addr host,
                    char *err, size_t errlen)
{
    struct iqnet_pl_tx_start st;
    struct iqnet_pl_caps caps;
    unsigned int elements;
    char ha[INET_ADDRSTRLEN];
    int ret;

    tx_init(t);
    t->req = *rq;
    t->host = host;

    t->iqnet_fd = iqnet_open(err, errlen);
    if (t->iqnet_fd < 0)
        goto fail;
    /* refuse what cannot work before the DAC is touched */
    if (pl_caps(t->iqnet_fd, &caps, err, errlen))
        goto fail;
    if (!caps.tx)
    {
        snprintf(err, errlen, "the loaded bitstream has no TX from the network");
        goto fail;
    }
    if (rq->interp > caps.max_interp || (rq->channels != 1 && caps.channels < 2))
    {
        snprintf(err, errlen, "the loaded bitstream has at most %u TX channels, interpolation %u",
                 caps.channels, caps.max_interp);
        goto fail;
    }
    if (mode_adlns(rq->mode) && !caps.adlns)
    {
        snprintf(err, errlen, "the loaded bitstream has no %s", rq->mode->name);
        goto fail;
    }
    if (rq->start_level > caps.tx_fifo_bytes)
    {
        snprintf(err, errlen, "bad start_level (0..%u)", caps.tx_fifo_bytes);
        goto fail;
    }
    t->fifo_bytes = caps.tx_fifo_bytes;

    ret = iio_buf_locate(&t->buf, IIO_TX_NAME);
    if (ret)
    {
        snprintf(err, errlen, "IIO device %s not found: %s", IIO_TX_NAME, strerror(-ret));
        goto fail;
    }
    elements = scan_elements_n(&t->buf, "out");
    if (elements < 2 || ((rq->channels & 2) && elements < 4))
    {
        snprintf(err, errlen, "no such TX channel (AD9361 in 1R1T mode?)");
        goto fail;
    }
    if (iio_buf_open(&t->buf, err, errlen))
        goto fail;
    /*
     * All elements, whatever channels= says: a channel that is not selected
     * here keeps playing the DDS of the DAC core, while the PL feeds zeros
     * to the ones it was not asked to transmit on.
     */
    if (iio_buf_prepare(&t->buf, "out", (1u << elements) - 1u, 1, PL_BLOCK_SIZE, err, errlen))
        goto fail;

    memset(&st, 0, sizeof(st));
    st.buffer_fd = t->buf.fd;
    st.host_addr = host.s_addr;
    st.host_port = htons((uint16_t)rq->udp_port);
    st.local_port = htons(IQNET_PL_TX_PORT);
    st.format = rq->mode->format;
    st.channels = rq->channels;
    st.interp = rq->interp;
    st.start_level = rq->start_level;
    st.status_period_us = rq->status_us;
    /* st.flags and st.reserved[] stay zero (memset) */
    ret = pl_start_ioctl(t->iqnet_fd, IQNET_IOC_PL_TX_START, &st);
    if (ret)
    {
        if (ret == EBUSY)
            snprintf(
                err, errlen,
                "busy: TX already running (another iqnetd?) or the IIO blocks of %s are claimed",
                t->buf.devnode);
        else if (ret == EOPNOTSUPP)
            snprintf(err, errlen, "channels or interpolation not supported by the bitstream");
        else
            pl_start_err("IQNET_IOC_PL_TX_START", ret, host, err, errlen);
        goto fail;
    }
    t->active = 1;
    t->lo_woken = lo_wake(TX_LO_POWERDOWN);

    /* only now: this connects the DAC to the PL path, which plays zeros so far */
    if (iio_buf_enable(&t->buf, err, errlen))
        goto fail;

    inet_ntop(AF_INET, &host, ha, sizeof(ha));
    syslog(LOG_INFO, "transmitting %s from %s:%u to %s: channels 0x%x, interpolation %u",
           rq->mode->name, ha, rq->udp_port, t->buf.devnode, rq->channels, rq->interp);
    return 0;

fail:
    syslog(LOG_ERR, "TXSTART failed: %s", err);
    tx_stop(t);
    return -1;
}

/* what the board can do, as the reply to CAPS */
static void caps_line(const struct server *srv, char *buf, size_t len)
{
    struct iqnet_pl_caps caps;
    struct iqnet_stats2 st2;
    struct iio_buf dev;
    char err[ERR_LEN];
    unsigned int channels;

    if (pl_caps(srv->rx.iqnet_fd, &caps, err, sizeof(err)))
    {
        /* an older module, or none: at most the plain RX streamer */
        memset(&caps, 0, sizeof(caps));
        caps.present = stream_stats(&srv->rx, &st2, err, sizeof(err)) == 0 ? st2.pl_present : 0;
        caps.max_decim = 1;
        caps.max_interp = 1;
        caps.channels = 2;
    }

    /* the AD9361 in 1R1T has one channel, whatever the bitstream can do */
    channels = caps.present ? caps.channels : 2;
    iio_buf_init(&dev);
    if (iio_buf_locate(&dev, IIO_RX_NAME) != 0 || scan_elements_n(&dev, "in") < 4)
        channels = 1;
    if (caps.tx && (iio_buf_locate(&dev, IIO_TX_NAME) != 0 || scan_elements_n(&dev, "out") < 4))
        channels = 1;
    snprintf(buf, len, "CAPS pl=%u tx=%u decim=%u interp=%u channels=%u adlns=%u",
             caps.present ? 1u : 0u, caps.tx ? 1u : 0u, caps.max_decim, caps.max_interp, channels,
             caps.adlns ? 1u : 0u);
}

/* ------------------------------------------------------------- protocol */

static void reply(struct client *c, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

/*
 * Never blocks: the other connections share this loop. A client that has
 * let a whole socket buffer of replies pile up is dropped, a missing or
 * half-sent line would only confuse it.
 */
static void reply(struct client *c, const char *fmt, ...)
{
    char buf[512];
    const char *p = buf;
    va_list ap;
    size_t len;
    int n;

    if (c->broken)
        return;
    va_start(ap, fmt);
    n = vsnprintf(buf, sizeof(buf) - 1, fmt, ap);
    va_end(ap);
    if (n < 0)
        return;
    len = (size_t)n < sizeof(buf) - 1 ? (size_t)n : sizeof(buf) - 2;
    buf[len++] = '\n';
    buf[len] = '\0';

    while (len > 0)
    {
        ssize_t w = send(c->fd, p, len, MSG_NOSIGNAL | MSG_DONTWAIT);

        if (w < 0)
        {
            if (errno == EINTR)
                continue;
            c->broken = 1;
            return;
        }
        p += w;
        len -= (size_t)w;
    }
}

static int parse_uint(const char *str, unsigned int min, unsigned int max, unsigned int *out)
{
    unsigned long v;
    char *end;

    if (!str || !*str || !isdigit((unsigned char)*str))
        return -1;
    errno = 0;
    v = strtoul(str, &end, 10);
    if (errno || *end != '\0' || v < min || v > max)
        return -1;
    *out = (unsigned int)v;
    return 0;
}

/* decimation or interpolation factor of the PL: 1, 2, 4 or 8 */
static int parse_factor(const char *str, unsigned int *out)
{
    unsigned int v;

    if (parse_uint(str, 1, PL_MAX_FACTOR, &v) || (v & (v - 1)))
        return -1;
    *out = v;
    return 0;
}

/* the "<udp_port> <mode>" both START commands begin with */
static int parse_port_mode(char *args, char **save, unsigned int *port,
                           const struct mode_desc **mode, char *err, size_t errlen)
{
    unsigned int i;
    char *tok;

    tok = strtok_r(args, " \t", save);
    if (parse_uint(tok, 1, 65535, port))
    {
        snprintf(err, errlen, "bad or missing udp_port");
        return -1;
    }
    tok = strtok_r(NULL, " \t", save);
    if (!tok)
    {
        snprintf(err, errlen, "missing mode (" MODE_NAMES ")");
        return -1;
    }
    *mode = NULL;
    for (i = 0; i < sizeof(modes) / sizeof(modes[0]); i++)
        if (strcasecmp(tok, modes[i].name) == 0)
            *mode = &modes[i];
    if (!*mode)
    {
        snprintf(err, errlen, "bad mode '%s' (" MODE_NAMES ")", tok);
        return -1;
    }
    return 0;
}

/* next "key=value": 1 = found, 0 = end of line, -1 = error */
static int next_option(char **save, const char **key, const char **val, char *err, size_t errlen)
{
    char *tok = strtok_r(NULL, " \t", save);
    char *eq;

    if (!tok)
        return 0;
    eq = strchr(tok, '=');
    if (!eq)
    {
        snprintf(err, errlen, "bad option '%s'", tok);
        return -1;
    }
    *eq = '\0';
    *key = tok;
    *val = eq + 1;
    return 1;
}

/*
 * START <udp_port> <mode> [path=kernel|pl] [payload=] [channels=] [decim=]
 *       [blocks=] [block_size=] [gso=]
 * blocks/block_size/gso are kernel-path options; path=pl uses one
 * PL_BLOCK_SIZE block that is never filled. decim needs path=pl.
 */
static int parse_start(char *args, struct start_req *rq, char *err, size_t errlen)
{
    const char *kernel_opt = NULL; /* first kernel-only option given */
    const char *key, *val;
    char *save = NULL;
    int block_size_set = 0, ret;
    unsigned int payload_max, multiple, datum;

    memset(rq, 0, sizeof(*rq));
    rq->path = IQNET_PATH_KERNEL;
    rq->channels = 1;
    rq->decim = 1;
    rq->payload = 0;
    rq->blocks = IQNET_DEFAULT_BLOCKS;
    rq->block_size = IQNET_DEFAULT_BLOCK_SIZE;
    rq->gso = 0;

    if (parse_port_mode(args, &save, &rq->udp_port, &rq->mode, err, errlen))
        return -1;

    while ((ret = next_option(&save, &key, &val, err, errlen)) > 0)
    {
        if (strcmp(key, "path") == 0)
        {
            if (strcasecmp(val, "kernel") == 0)
                rq->path = IQNET_PATH_KERNEL;
            else if (strcasecmp(val, "pl") == 0)
                rq->path = IQNET_PATH_PL;
            else
            {
                snprintf(err, errlen, "bad path '%.32s' (kernel|pl)", val);
                return -1;
            }
        }
        else if (strcmp(key, "payload") == 0)
        {
            /* range and multiple are checked once path and channels are known */
            if (parse_uint(val, 1, IQNET_MAX_PAYLOAD, &rq->payload))
            {
                snprintf(err, errlen, "bad payload");
                return -1;
            }
        }
        else if (strcmp(key, "channels") == 0)
        {
            if (parse_uint(val, 1, 3, &rq->channels))
            {
                snprintf(err, errlen, "bad channels (1|2|3)");
                return -1;
            }
        }
        else if (strcmp(key, "decim") == 0)
        {
            if (parse_factor(val, &rq->decim))
            {
                snprintf(err, errlen, "bad decim (1|2|4|8)");
                return -1;
            }
        }
        else if (strcmp(key, "blocks") == 0)
        {
            if (parse_uint(val, 1, IQNET_MAX_BLOCKS, &rq->blocks))
            {
                snprintf(err, errlen, "bad blocks (1..%u)", IQNET_MAX_BLOCKS);
                return -1;
            }
            if (!kernel_opt)
                kernel_opt = key;
        }
        else if (strcmp(key, "block_size") == 0)
        {
            if (parse_uint(val, 1, MAX_BLOCK_SIZE, &rq->block_size))
            {
                snprintf(err, errlen, "bad block_size (1..%u)", MAX_BLOCK_SIZE);
                return -1;
            }
            block_size_set = 1;
            if (!kernel_opt)
                kernel_opt = key;
        }
        else if (strcmp(key, "gso") == 0)
        {
            if (parse_uint(val, 0, IQNET_MAX_GSO, &rq->gso))
            {
                snprintf(err, errlen, "bad gso (0..%u)", IQNET_MAX_GSO);
                return -1;
            }
            if (!kernel_opt)
                kernel_opt = key;
        }
        else
        {
            snprintf(err, errlen, "unknown option '%s'", key);
            return -1;
        }
    }
    if (ret < 0)
        return -1;

    if (mode_adlns(rq->mode) && rq->path != IQNET_PATH_PL)
    {
        snprintf(err, errlen, "%s needs path=pl", rq->mode->name);
        return -1;
    }
    multiple = payload_unit(rq->mode, rq->channels);
    if (rq->payload == 0)
        rq->payload = IQNET_DEFAULT_PAYLOAD / multiple * multiple;
    payload_max = rq->path == IQNET_PATH_PL ? IQNET_MAX_PAYLOAD : IQNET_STD_PAYLOAD;
    if (rq->payload < multiple || rq->payload > payload_max || rq->payload % multiple)
    {
        if (multiple == IQNET_BURST)
            snprintf(err, errlen, "bad payload");
        else
            snprintf(err, errlen, "bad payload (a multiple of %u, at most %u)", multiple,
                     payload_max / multiple * multiple);
        return -1;
    }

    if (rq->path == IQNET_PATH_PL)
    {
        if (kernel_opt)
        {
            snprintf(err, errlen, "%s= is not allowed with path=pl", kernel_opt);
            return -1;
        }
        rq->blocks = 1;
        rq->block_size = PL_BLOCK_SIZE;
        rq->gso = 0;
        return 0;
    }

    if (rq->decim > 1)
    {
        snprintf(err, errlen, "decim= needs path=pl");
        return -1;
    }
    /* keep the default block size a whole number of datagrams */
    if (!block_size_set)
        rq->block_size = IQNET_DEFAULT_BLOCK_SIZE / rq->payload * rq->payload;
    if (rq->block_size % rq->payload)
    {
        snprintf(err, errlen, "block_size %u is not a multiple of payload_len %u", rq->block_size,
                 rq->payload);
        return -1;
    }
    datum = 2u * (unsigned int)__builtin_popcount(rq->mode->rx_elements) *
            (unsigned int)__builtin_popcount(rq->channels);
    if (rq->block_size % datum)
    {
        snprintf(err, errlen, "block_size %u is not a multiple of %u (sample size)",
                 rq->block_size, datum);
        return -1;
    }
    return 0;
}

/* TXSTART <host_udp_port> <mode> [channels=] [interp=] [start_level=] [status_us=] */
static int parse_tx_start(char *args, struct tx_start_req *rq, char *err, size_t errlen)
{
    const char *key, *val;
    char *save = NULL;
    int ret;

    memset(rq, 0, sizeof(*rq));
    rq->channels = 1;
    rq->interp = 1;

    if (parse_port_mode(args, &save, &rq->udp_port, &rq->mode, err, errlen))
        return -1;

    while ((ret = next_option(&save, &key, &val, err, errlen)) > 0)
    {
        if (strcmp(key, "channels") == 0)
        {
            if (parse_uint(val, 1, 3, &rq->channels))
            {
                snprintf(err, errlen, "bad channels (1|2|3)");
                return -1;
            }
        }
        else if (strcmp(key, "interp") == 0)
        {
            if (parse_factor(val, &rq->interp))
            {
                snprintf(err, errlen, "bad interp (1|2|4|8)");
                return -1;
            }
        }
        else if (strcmp(key, "start_level") == 0)
        {
            /* the upper limit, the FIFO size, is known only to the bitstream */
            if (parse_uint(val, 0, INT_MAX, &rq->start_level))
            {
                snprintf(err, errlen, "bad start_level");
                return -1;
            }
        }
        else if (strcmp(key, "status_us") == 0)
        {
            if (parse_uint(val, IQNET_PL_TX_STATUS_US_MIN, IQNET_PL_TX_STATUS_US_MAX,
                           &rq->status_us))
            {
                snprintf(err, errlen, "bad status_us (%d..%d)", IQNET_PL_TX_STATUS_US_MIN,
                         IQNET_PL_TX_STATUS_US_MAX);
                return -1;
            }
        }
        else
        {
            snprintf(err, errlen, "unknown option '%s'", key);
            return -1;
        }
    }
    return ret;
}

/*
 * Is the client gone? Non-destructive probe: 0 = orderly EOF, hard
 * error = reset/unreachable. Pending data or EAGAIN = still alive.
 * Returns a static description of why it is dead, or NULL if alive.
 */
static const char *client_dead(int fd)
{
    char ch;
    ssize_t n;

    do
    {
        n = recv(fd, &ch, 1, MSG_PEEK | MSG_DONTWAIT);
    } while (n < 0 && errno == EINTR);
    if (n == 0)
        return "EOF";
    if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)
        return strerror(errno);
    return NULL;
}

/* stop what this client started and drop the connection */
static void client_close(struct server *srv, struct client *c, const char *why)
{
    syslog(LOG_INFO, "client %s disconnected%s%s", inet_ntoa(c->peer), why ? ": " : "",
           why ? why : "");
    if (srv->tx.owner == c)
        tx_stop(&srv->tx);
    if (srv->rx.owner == c)
        stream_stop(&srv->rx);
    close(c->fd);
    c->fd = -1;
}

/*
 * May c start a stream that *owner has now? Yes if there is no owner, or if
 * it is a connection that died without us having seen its EOF yet (a host
 * that reconnects right after closing). Otherwise replies ERR busy.
 */
static int stream_free(struct server *srv, struct client *c, const struct client *owner,
                       const char *stop_cmd)
{
    struct client *o;
    const char *why;

    if (!owner)
        return 1;
    if (owner == c)
    {
        reply(c, "ERR busy: already running (send %s first)", stop_cmd);
        return 0;
    }
    o = &srv->clients[owner - srv->clients];
    why = client_dead(o->fd);
    if (why)
    {
        client_close(srv, o, why);
        return 1;
    }
    reply(c, "ERR busy: in use by the connection from %s", inet_ntoa(o->peer));
    return 0;
}

/* STOP / TXSTOP of a stream that another connection started is refused */
static int stop_allowed(struct client *c, const struct client *owner)
{
    if (!owner || owner == c)
        return 1;
    reply(c, "ERR busy: started by the connection from %s", inet_ntoa(owner->peer));
    return 0;
}

static void cmd_start(struct server *srv, struct client *c, char *args)
{
    struct sockaddr_in la;
    socklen_t lalen = sizeof(la);
    struct in_addr src = {0};
    struct start_req rq;
    char err[ERR_LEN];

    if (!stream_free(srv, c, srv->rx.owner, "STOP"))
        return;
    if (parse_start(args, &rq, err, sizeof(err)))
    {
        reply(c, "ERR %s", err);
        return;
    }
    /*
     * Send from the address the host reached us on, so the UDP
     * stream leaves the same interface as the control link.
     */
    memset(&la, 0, sizeof(la));
    if (getsockname(c->fd, (struct sockaddr *)&la, &lalen) == 0 && la.sin_family == AF_INET)
        src = la.sin_addr;
    if (stream_start(&srv->rx, &rq, c->peer, src, err, sizeof(err)))
    {
        reply(c, "ERR %s", err);
        return;
    }
    srv->rx.owner = c;
    /* path=pl has no DMA blocks the host could size its buffers by */
    reply(c, "OK %u %u", rq.payload, rq.path == IQNET_PATH_PL ? 0u : rq.block_size);
}

static void cmd_stop(struct server *srv, struct client *c)
{
    int ret;

    if (!stop_allowed(c, srv->rx.owner))
        return;
    ret = stream_stop(&srv->rx);
    if (ret == -ETIMEDOUT)
        reply(c, "ERR stop timed out: stream detached, blocks stay claimed until in-flight "
                 "skbs drain");
    else if (ret)
        reply(c, "ERR stop failed: %s", strerror(-ret));
    else
        reply(c, "OK");
}

static void cmd_stats(struct server *srv, struct client *c)
{
    struct iqnet_stats2 st2;
    struct iqnet_stats *st = &st2.base;
    char err[ERR_LEN];

    if (stream_stats(&srv->rx, &st2, err, sizeof(err)))
    {
        reply(c, "ERR %s", err);
        return;
    }
    if (st2.path == IQNET_PATH_PL)
    {
        /* kernel-path counters do not apply to the PL streamer */
        st->blocks = 0;
        st->send_errors = 0;
        st->zc_copied = 0;
        st->short_blocks = 0;
        st->copy_batches = 0;
        st->blocks_inflight = 0;
    }
    reply(c,
          "STATS datagrams=%llu bytes=%llu blocks=%llu send_errors=%llu zc_copied=%llu "
          "overflows=%llu short_blocks=%llu copy_batches=%llu inflight=%u running=%u "
          "path=%s linux_frames=%llu linux_drops=%llu fifo_hwm=%llu",
          (unsigned long long)st->datagrams, (unsigned long long)st->bytes,
          (unsigned long long)st->blocks, (unsigned long long)st->send_errors,
          (unsigned long long)st->zc_copied, (unsigned long long)st->overflows,
          (unsigned long long)st->short_blocks, (unsigned long long)st->copy_batches,
          (unsigned int)st->blocks_inflight, st->running ? 1u : 0u, path_name(st2.path),
          (unsigned long long)st2.linux_frames, (unsigned long long)st2.linux_drops,
          (unsigned long long)st2.fifo_hwm_bytes);
}

static void cmd_tx_start(struct server *srv, struct client *c, char *args)
{
    struct tx_start_req rq;
    char err[ERR_LEN];
    unsigned int unit;

    if (!stream_free(srv, c, srv->tx.owner, "TXSTOP"))
        return;
    if (parse_tx_start(args, &rq, err, sizeof(err)) ||
        tx_start(&srv->tx, &rq, c->peer, err, sizeof(err)))
    {
        reply(c, "ERR %s", err);
        return;
    }
    srv->tx.owner = c;
    unit = payload_unit(rq.mode, rq.channels);
    reply(c, "OK %u %u %u", IQNET_PL_TX_PORT, srv->tx.fifo_bytes, IQNET_MAX_PAYLOAD / unit * unit);
}

static void cmd_tx_stop(struct server *srv, struct client *c)
{
    int ret;

    if (!stop_allowed(c, srv->tx.owner))
        return;
    ret = tx_stop(&srv->tx);
    if (ret)
        reply(c, "ERR stop failed: %s", strerror(-ret));
    else
        reply(c, "OK");
}

static void cmd_tx_stats(struct server *srv, struct client *c)
{
    struct iqnet_pl_tx_stats st;
    char err[ERR_LEN];

    if (tx_stats(&srv->tx, &st, err, sizeof(err)))
    {
        reply(c, "ERR %s", err);
        return;
    }
    reply(c,
          "TXSTATS datagrams=%llu bytes=%llu consumed=%llu received=%llu underflows=%u "
          "underflow_samples=%llu gaps=%u late=%u drops=%u bad=%u fill=%u fifo_bytes=%u "
          "running=%u",
          (unsigned long long)st.datagrams, (unsigned long long)st.bytes,
          (unsigned long long)st.consumed, (unsigned long long)st.received, st.underflows,
          (unsigned long long)st.underflow_samples, st.gaps, st.late, st.drops, st.bad, st.fill,
          st.fifo_bytes, st.running ? 1u : 0u);
}

static void handle_line(struct server *srv, struct client *c, char *line)
{
    char caps[96];
    char *cmd, *args;

    while (*line == ' ' || *line == '\t')
        line++;
    if (*line == '\0')
        return;
    cmd = line;
    args = cmd + strcspn(cmd, " \t");
    if (*args)
        *args++ = '\0';

    if (strcasecmp(cmd, "START") == 0)
        cmd_start(srv, c, args);
    else if (strcasecmp(cmd, "STOP") == 0)
        cmd_stop(srv, c);
    else if (strcasecmp(cmd, "STATS") == 0)
        cmd_stats(srv, c);
    else if (strcasecmp(cmd, "TXSTART") == 0)
        cmd_tx_start(srv, c, args);
    else if (strcasecmp(cmd, "TXSTOP") == 0)
        cmd_tx_stop(srv, c);
    else if (strcasecmp(cmd, "TXSTATS") == 0)
        cmd_tx_stats(srv, c);
    else if (strcasecmp(cmd, "CAPS") == 0)
    {
        caps_line(srv, caps, sizeof(caps));
        reply(c, "%s", caps);
    }
    else
        reply(c, "ERR unknown command '%.32s'", cmd);
}

/* ---------------------------------------------------------------- main */

static int listen_socket(unsigned int port)
{
    struct sockaddr_in sa;
    int fd, one = 1;

    fd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (fd < 0)
    {
        syslog(LOG_ERR, "socket: %s", strerror(errno));
        return -1;
    }
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_addr.s_addr = htonl(INADDR_ANY);
    sa.sin_port = htons((uint16_t)port);
    if (bind(fd, (struct sockaddr *)&sa, sizeof(sa)) < 0)
    {
        syslog(LOG_ERR, "bind port %u: %s", port, strerror(errno));
        close(fd);
        return -1;
    }
    if (listen(fd, 4) < 0)
    {
        syslog(LOG_ERR, "listen: %s", strerror(errno));
        close(fd);
        return -1;
    }
    return fd;
}

static void tune_client(int fd)
{
    int one = 1, idle = 5, intvl = 1, cnt = 6;
    unsigned int user_timeout = 11000; /* ms */

    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    /*
     * A crashed/unplugged host must stop the stream within ~11 s:
     * keepalive covers an idle connection, TCP_USER_TIMEOUT covers one
     * with unacknowledged data (keepalive is suspended then).
     * Many probes, because a TX client is silent on this connection for the
     * whole stream, and the network may be losing a fifth of the frames.
     */
    setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &intvl, sizeof(intvl));
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &cnt, sizeof(cnt));
    setsockopt(fd, IPPROTO_TCP, TCP_USER_TIMEOUT, &user_timeout, sizeof(user_timeout));
}

/* read and process whatever the client sent; closes it on EOF/error */
static void client_read(struct server *srv, struct client *c)
{
    char buf[512];
    ssize_t n;

    n = recv(c->fd, buf, sizeof(buf), MSG_DONTWAIT);
    if (n < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK))
        return;
    if (n <= 0)
    {
        client_close(srv, c, n < 0 ? strerror(errno) : NULL);
        return;
    }
    for (ssize_t i = 0; i < n && !c->broken; i++)
    {
        char ch = buf[i];

        if (ch == '\n')
        {
            if (c->line_overflow)
            {
                reply(c, "ERR line too long");
            }
            else
            {
                if (c->line_len && c->line[c->line_len - 1] == '\r')
                    c->line_len--;
                c->line[c->line_len] = '\0';
                handle_line(srv, c, c->line);
            }
            c->line_len = 0;
            c->line_overflow = 0;
        }
        else if (c->line_len < sizeof(c->line) - 1)
        {
            c->line[c->line_len++] = ch;
        }
        else
        {
            c->line_overflow = 1;
        }
    }
    if (c->broken)
        client_close(srv, c, "cannot send replies");
}

/* a free slot, if need be that of a connection that has died; NULL = none */
static struct client *client_slot(struct server *srv)
{
    unsigned int i;

    for (i = 0; i < MAX_CLIENTS; i++)
        if (srv->clients[i].fd < 0)
            return &srv->clients[i];
    for (i = 0; i < MAX_CLIENTS; i++)
    {
        const char *why = client_dead(srv->clients[i].fd);

        if (why)
        {
            client_close(srv, &srv->clients[i], why);
            return &srv->clients[i];
        }
    }
    return NULL;
}

static void client_accept(struct server *srv, int lfd)
{
    struct sockaddr_in ca;
    socklen_t calen = sizeof(ca);
    struct client tmp, *c;
    int nfd;

    nfd = accept4(lfd, (struct sockaddr *)&ca, &calen, SOCK_CLOEXEC);
    if (nfd < 0)
    {
        if (errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK && errno != ECONNABORTED)
            syslog(LOG_ERR, "accept: %s", strerror(errno));
        return;
    }
    memset(&tmp, 0, sizeof(tmp));
    tmp.fd = nfd;
    if (calen < sizeof(ca) || ca.sin_family != AF_INET)
    {
        reply(&tmp, "ERR IPv4 peer required");
        close(nfd);
        return;
    }
    tmp.peer = ca.sin_addr;
    c = client_slot(srv);
    if (!c)
    {
        syslog(LOG_NOTICE, "rejecting %s: %d clients already connected", inet_ntoa(tmp.peer),
               MAX_CLIENTS);
        reply(&tmp, "ERR busy");
        close(nfd);
        return;
    }
    *c = tmp;
    tune_client(c->fd);
    syslog(LOG_INFO, "client %s connected", inet_ntoa(c->peer));
}

/*
 * Wait for and process one round of events. Clients that own a stream come
 * first: their STOP or EOF must be seen before the START of a host that
 * reconnects right after closing, or that would get "ERR busy". New
 * connections come last for the same reason.
 */
static int serve(struct server *srv, int lfd, const sigset_t *waitmask)
{
    struct pollfd pfd[1 + MAX_CLIENTS];
    unsigned int i, round, done = 0;

    /* a negative fd (free slot) is ignored by poll */
    pfd[0] = (struct pollfd){.fd = lfd, .events = POLLIN};
    for (i = 0; i < MAX_CLIENTS; i++)
        pfd[1 + i] = (struct pollfd){.fd = srv->clients[i].fd, .events = POLLIN};
    if (ppoll(pfd, 1 + MAX_CLIENTS, NULL, waitmask) < 0)
    {
        if (errno == EINTR)
            return 0;
        syslog(LOG_ERR, "poll: %s", strerror(errno));
        return -1;
    }

    for (round = 0; round < 2; round++)
    {
        for (i = 0; i < MAX_CLIENTS; i++)
        {
            struct client *c = &srv->clients[i];

            if (done & (1u << i))
                continue;
            if (round == 0 && srv->rx.owner != c && srv->tx.owner != c)
                continue;
            done |= 1u << i;
            /* fd < 0: closed by the START of another client in this round */
            if (c->fd >= 0 && (pfd[1 + i].revents & (POLLIN | POLLHUP | POLLERR)))
                client_read(srv, c);
        }
    }

    if (pfd[0].revents & POLLIN)
        client_accept(srv, lfd);
    return 0;
}

static void usage(const char *prog)
{
    fprintf(stderr,
            "usage: %s [-f] [-p ctrl_port] [-F iqnet_flags]\n"
            "  -f  run in foreground, log to stderr too\n"
            "  -p  TCP control port (default %u)\n"
            "  -F  debug IQNET_F_* flags (1=no zerocopy, 2=sync cache)\n",
            prog, IQNET_CTRL_PORT);
}

int main(int argc, char **argv)
{
    unsigned int port = IQNET_CTRL_PORT;
    struct sigaction sa;
    sigset_t quitmask, waitmask;
    struct server srv;
    unsigned int i;
    int lfd, opt;

    while ((opt = getopt(argc, argv, "fp:F:h")) != -1)
    {
        switch (opt)
        {
            case 'f':
                g_foreground = 1;
                break;
            case 'p':
                if (parse_uint(optarg, 1, 65535, &port))
                {
                    usage(argv[0]);
                    return 1;
                }
                break;
            case 'F':
            {
                char *end;
                unsigned long v;

                errno = 0;
                v = strtoul(optarg, &end, 0);
                if (errno || *end || v > UINT32_MAX)
                {
                    usage(argv[0]);
                    return 1;
                }
                g_iqnet_flags = (unsigned int)v;
                break;
            }
            default:
                usage(argv[0]);
                return opt == 'h' ? 0 : 1;
        }
    }

    openlog("iqnetd", LOG_PID | (g_foreground ? LOG_PERROR : 0), LOG_DAEMON);

    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_signal; /* no SA_RESTART: interrupt ppoll() */
    sigemptyset(&sa.sa_mask);
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGINT, &sa, NULL);
    signal(SIGPIPE, SIG_IGN);
    signal(SIGHUP, SIG_IGN);

    lfd = listen_socket(port);
    if (lfd < 0)
        return 1;

    if (!g_foreground && daemon(0, 0) < 0)
    {
        syslog(LOG_ERR, "daemon: %s", strerror(errno));
        return 1;
    }

    memset(&srv, 0, sizeof(srv));
    for (i = 0; i < MAX_CLIENTS; i++)
        srv.clients[i].fd = -1;
    stream_init(&srv.rx);
    tx_init(&srv.tx);
    syslog(LOG_INFO, "listening on TCP port %u", port);

    /*
     * SIGTERM/SIGINT stay blocked except inside ppoll(), so a signal can
     * not slip in between the g_quit check and the wait.
     */
    sigemptyset(&quitmask);
    sigaddset(&quitmask, SIGTERM);
    sigaddset(&quitmask, SIGINT);
    sigprocmask(SIG_BLOCK, &quitmask, &waitmask);
    sigdelset(&waitmask, SIGTERM);
    sigdelset(&waitmask, SIGINT);

    while (!g_quit)
        if (serve(&srv, lfd, &waitmask))
            break;

    syslog(LOG_INFO, "exiting");
    tx_stop(&srv.tx);
    stream_stop(&srv.rx);
    for (i = 0; i < MAX_CLIENTS; i++)
        if (srv.clients[i].fd >= 0)
            close(srv.clients[i].fd);
    close(lfd);
    closelog();
    return 0;
}
