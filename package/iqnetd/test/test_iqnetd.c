// SPDX-License-Identifier: MIT
/*
 * test_iqnetd - protocol tests of iqnetd and end-to-end tests of iqnet_tx.
 *
 * Usage: test_iqnetd <build dir>
 * Starts iqnetd with fake_iqnet.so preloaded (see there) on a free TCP port
 * of 127.0.0.1 and talks to it like the host programs do. The log of the
 * shim shows what the daemon did to the board.
 */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <limits.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "iqnet_proto.h"

#define REPLY_MS 5000
#define IIO "sys/bus/iio/devices"

#define CHECK(cond, ...) check_(!!(cond), __LINE__, #cond, __VA_ARGS__)

static char build[PATH_MAX - 64];
static char root[PATH_MAX - 32];
static unsigned int port;
static pid_t daemon_pid = -1;
static unsigned int checks_n;
static unsigned int failures_n;

static void check_(int ok, int line, const char *cond, const char *fmt, ...)
    __attribute__((format(printf, 4, 5)));

static void check_(int ok, int line, const char *cond, const char *fmt, ...)
{
    va_list ap;

    checks_n++;
    if (ok)
    {
        return;
    }
    failures_n++;
    printf("  FAIL line %d: %s: ", line, cond);
    va_start(ap, fmt);
    vprintf(fmt, ap);
    va_end(ap);
    printf("\n");
}

static void die(const char *what)
{
    perror(what);
    if (0 < daemon_pid)
    {
        kill(daemon_pid, SIGKILL);
    }
    exit(EXIT_FAILURE);
}

static void sleep_ms(long ms)
{
    struct timespec ts = {.tv_sec = ms / 1000, .tv_nsec = ms % 1000 * 1000000};

    nanosleep(&ts, NULL);
}

/* ------------------------------------------------------------------ */
/* the simulated board                                                 */

static void put_file(const char *rel, const char *text)
{
    char path[PATH_MAX];
    FILE *f;

    snprintf(path, sizeof(path), "%s/%s", root, rel);
    for (char *p = path + strlen(root) + 1; NULL != (p = strchr(p, '/')); p++)
    {
        *p = '\0';
        mkdir(path, 0755);
        *p = '/';
    }
    f = fopen(path, "w");
    if (NULL == f || EOF == fputs(text, f) || EOF == fclose(f))
    {
        die(path);
    }
}

/* contents of a file of the board; the buffer is reused by the next call */
static const char *get_file(const char *rel)
{
    static char buf[1 << 18];
    char path[PATH_MAX];
    FILE *f;
    size_t n = 0;

    snprintf(path, sizeof(path), "%s/%s", root, rel);
    f = fopen(path, "r");
    if (NULL != f)
    {
        n = fread(buf, 1, sizeof(buf) - 1, f);
        fclose(f);
    }
    buf[n] = '\0';
    return buf;
}

#define RX_LO IIO "/iio:device0/out_altvoltage0_RX_LO_powerdown"
#define TX_LO IIO "/iio:device0/out_altvoltage1_TX_LO_powerdown"

static void board_create(unsigned int elements_n)
{
    static const char *const names[] = {"ad9361-phy", "cf-ad9361-lpc", "cf-ad9361-dds-core-lpc"};
    char rel[160];

    if (NULL == mkdtemp(strcpy(root, "/tmp/iqnetd-test-XXXXXX")))
    {
        die("mkdtemp");
    }
    for (unsigned int d = 0; d < 3; d++)
    {
        snprintf(rel, sizeof(rel), IIO "/iio:device%u/name", d);
        put_file(rel, names[d]);
        if (0 == d)
        {
            put_file(RX_LO, "0\n");
            put_file(TX_LO, "0\n");
            continue;
        }
        snprintf(rel, sizeof(rel), IIO "/iio:device%u/buffer/enable", d);
        put_file(rel, "0\n");
        snprintf(rel, sizeof(rel), IIO "/iio:device%u/buffer/length", d);
        put_file(rel, "0\n");
        for (unsigned int i = 0; i < elements_n; i++)
        {
            snprintf(rel, sizeof(rel), IIO "/iio:device%u/scan_elements/%s_voltage%u_en", d,
                     1 == d ? "in" : "out", i);
            put_file(rel, "1\n");
        }
        snprintf(rel, sizeof(rel), "dev/iio:device%u", d);
        put_file(rel, "");
    }
    put_file("dev/iqnet", "");
    put_file("ctl", "");
    put_file("log", "");
}

static void board_delete(void)
{
    char cmd[PATH_MAX];

    snprintf(cmd, sizeof(cmd), "rm -rf '%s'", root);
    if (0 != system(cmd))
    {
        die(cmd);
    }
}

static const char *board_log(void)
{
    return get_file("log");
}

static int log_has(const char *text)
{
    return NULL != strstr(board_log(), text);
}

/* are the texts in the log, in this order? (NULL ends the list) */
static int log_order(const char *first, ...)
{
    const char *p = board_log();
    va_list ap;
    int ok = 1;

    va_start(ap, first);
    for (const char *want = first; NULL != want; want = va_arg(ap, const char *))
    {
        p = strstr(p, want);
        if (NULL == p)
        {
            printf("  log lacks '%s' (in this order)\n", want);
            ok = 0;
            break;
        }
        p += strlen(want);
    }
    va_end(ap);
    return ok;
}

static void daemon_start(void)
{
    struct sockaddr_in sa = {.sin_family = AF_INET, .sin_addr.s_addr = htonl(INADDR_LOOPBACK)};
    socklen_t len = sizeof(sa);
    char bin[PATH_MAX], lib[PATH_MAX], num[16], errlog[PATH_MAX];
    int fd = socket(AF_INET, SOCK_STREAM, 0);

    if (0 > bind(fd, (struct sockaddr *)&sa, sizeof(sa)) ||
        0 > getsockname(fd, (struct sockaddr *)&sa, &len))
    {
        die("bind");
    }
    port = ntohs(sa.sin_port);
    close(fd);
    snprintf(bin, sizeof(bin), "%s/iqnetd", build);
    snprintf(lib, sizeof(lib), "%s/fake_iqnet.so", build);
    snprintf(num, sizeof(num), "%u", port);
    snprintf(errlog, sizeof(errlog), "%s/stderr", root);
    daemon_pid = fork();
    if (0 == daemon_pid)
    {
        setenv("FAKE_ROOT", root, 1);
        setenv("LD_PRELOAD", lib, 1);
        setenv("ASAN_OPTIONS", "verify_asan_link_order=0", 1);
        if (NULL == freopen(errlog, "w", stderr))
        {
            _exit(126);
        }
        execl(bin, bin, "-f", "-p", num, (char *)NULL);
        _exit(127);
    }
    for (int i = 0; i < 100; i++)
    {
        sa.sin_port = htons((uint16_t)port);
        fd = socket(AF_INET, SOCK_STREAM, 0);
        if (0 == connect(fd, (struct sockaddr *)&sa, sizeof(sa)))
        {
            close(fd);
            return;
        }
        close(fd);
        sleep_ms(50);
    }
    die("iqnetd does not listen");
}

/* SIGTERM, then everything must have been released in the allowed order */
static void daemon_stop(void)
{
    int status = -1;

    kill(daemon_pid, SIGTERM);
    for (int i = 0; i < 100 && daemon_pid != waitpid(daemon_pid, &status, WNOHANG); i++)
    {
        sleep_ms(50);
    }
    if (!WIFEXITED(status))
    {
        kill(daemon_pid, SIGKILL);
    }
    CHECK(WIFEXITED(status) && 0 == WEXITSTATUS(status), "iqnetd status 0x%x\n%s", status,
          get_file("stderr"));
    CHECK(!log_has("VIOLATION"), "log:\n%s", board_log());
    daemon_pid = -1;
}

/* open files of the daemon, to find leaks */
static unsigned int daemon_fds_n(void)
{
    char path[64];
    unsigned int n = 0;
    DIR *d;

    snprintf(path, sizeof(path), "/proc/%d/fd", (int)daemon_pid);
    d = opendir(path);
    if (NULL == d)
    {
        die(path);
    }
    while (NULL != readdir(d))
    {
        n++;
    }
    closedir(d);
    return n;
}

static void setup(const char *name, unsigned int elements_n, const char *ctl)
{
    printf("%s\n", name);
    fflush(stdout);
    board_create(elements_n);
    put_file("ctl", ctl);
    daemon_start();
}

static void teardown(void)
{
    daemon_stop();
    board_delete();
}

/* ------------------------------------------------------------------ */
/* control connections                                                 */

static int conn(void)
{
    struct sockaddr_in sa = {.sin_family = AF_INET,
                             .sin_port = htons((uint16_t)port),
                             .sin_addr.s_addr = htonl(INADDR_LOOPBACK)};
    int fd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);

    if (0 > fd || 0 > connect(fd, (struct sockaddr *)&sa, sizeof(sa)))
    {
        die("connect");
    }
    return fd;
}

static void send_raw(int fd, const void *buf, size_t len)
{
    if ((ssize_t)len != send(fd, buf, len, MSG_NOSIGNAL))
    {
        die("send");
    }
}

/* next reply line without '\n'; "<closed>" or "<timeout>" otherwise */
static const char *read_line(int fd)
{
    static char line[1024];
    size_t n = 0;

    while (n < sizeof(line) - 1)
    {
        struct pollfd pfd = {.fd = fd, .events = POLLIN};

        if (0 >= poll(&pfd, 1, REPLY_MS))
        {
            return "<timeout>";
        }
        if (1 != recv(fd, line + n, 1, 0))
        {
            return "<closed>";
        }
        if ('\n' == line[n])
        {
            break;
        }
        n++;
    }
    line[n] = '\0';
    return line;
}

static const char *cmd(int fd, const char *text)
{
    char buf[1024];
    const int n = snprintf(buf, sizeof(buf), "%s\n", text);

    send_raw(fd, buf, (size_t)n);
    return read_line(fd);
}

static void expect(int line, int fd, const char *text, const char *want)
{
    const char *got = cmd(fd, text);

    check_(0 == strcmp(got, want), line, text, "got '%s', want '%s'", got, want);
}

/* the reply starts with this */
static void expect_prefix(int line, int fd, const char *text, const char *want)
{
    const char *got = cmd(fd, text);

    check_(0 == strncmp(got, want, strlen(want)), line, text, "got '%s', want '%s...'", got, want);
}

#define EXPECT(fd, text, want) expect(__LINE__, fd, text, want)
#define EXPECT_PREFIX(fd, text, want) expect_prefix(__LINE__, fd, text, want)

/* close with RST, as a crashed host does */
static void conn_abort(int fd)
{
    const struct linger lg = {.l_onoff = 1};

    setsockopt(fd, SOL_SOCKET, SO_LINGER, &lg, sizeof(lg));
    close(fd);
}

static int log_wait(const char *text)
{
    for (int i = 0; i < 40; i++)
    {
        if (log_has(text))
        {
            return 1;
        }
        sleep_ms(50);
    }
    return 0;
}

/* ------------------------------------------------------------------ */
/* protocol tests                                                      */

static void test_legacy_client(void)
{
    int a;

    setup("legacy client", 4, "");
    a = conn();
    EXPECT(a, "STOP", "OK");
    EXPECT(a, "START 5000 cs12", "OK 1440 1048320");
    CHECK(log_order("dev0 open", "in_voltage1_en=1", "buffer/length=524160", "dev0 FREE",
                    "dev0 ALLOC 16x1048320", "START 127.0.0.1:5000 payload=1440 gso=0",
                    "dev0 enable=1", NULL),
          "log:\n%s", board_log());
    CHECK(!log_has("in_voltage0_en=1") && !log_has("in_voltage3_en=1"), "log:\n%s", board_log());
    EXPECT(a, "STATS",
           "STATS datagrams=11 bytes=22 blocks=33 send_errors=0 zc_copied=0 overflows=0 "
           "short_blocks=0 copy_batches=0 inflight=0 running=1 path=kernel linux_frames=44 "
           "linux_drops=0 fifo_hwm=0");
    EXPECT(a, "START 5000 cs12", "ERR busy: already running (send STOP first)");
    EXPECT(a, "STOP", "OK");
    CHECK(log_order("RX stopped", "dev0 enable=0", "dev0 FREE", "dev0 close", NULL), "log:\n%s",
          board_log());
    EXPECT(a, "start 5001 CS16 payload=240 blocks=4 block_size=48000 gso=8\r", "OK 240 48000");
    CHECK(log_order("in_voltage0_en=1", "in_voltage1_en=1", "buffer/length=12000",
                    "START 127.0.0.1:5001 payload=240 gso=8", NULL),
          "log:\n%s", board_log());
    close(a);
    CHECK(log_wait("RX stopped\ndev0 enable=0\ndev0 FREE\ndev0 close\n"), "log:\n%s", board_log());
    teardown();
}

static void test_rx_channels_decim(void)
{
    static const struct
    {
        const char *cmd;
        const char *reply;
        const char *elements; /* those that must be on, e.g. "13" */
        const char *start;
    } cases[] = {
        {"START 5 cs12 path=pl channels=3 payload=8928 decim=8", "OK 8928 0", "13",
         "PL_START 127.0.0.1:5 payload=8928 decim=8 codec=0 channels=0\n"},
        {"START 5 cs8 path=pl channels=3 decim=2", "OK 1440 0", "02",
         "decim=2 codec=0 channels=0\n"},
        {"START 5 cs16 path=pl channels=3 payload=8952", "OK 8952 0", "0123",
         "decim=0 codec=0 channels=0\n"},
        {"START 5 cs12 path=pl channels=2 decim=1 payload=24", "OK 24 0", "3",
         "decim=0 codec=0 channels=0\n"},
        {"START 5 cs8 path=pl channels=2 decim=4", "OK 1440 0", "2",
         "decim=4 codec=0 channels=0\n"},
        {"START 5 cs16 path=pl channels=2", "OK 1440 0", "23", "decim=0 codec=0 channels=0\n"},
        {"START 5 cs16 path=pl channels=1", "OK 1440 0", "01", "decim=0 codec=0 channels=0\n"},
        {"START 5 ad8-b32 path=pl", "OK 1320 0", "01",
         "payload=1320 decim=0 codec=3 channels=1\n"},
        {"START 5 ad6-b32 path=pl channels=2 decim=2", "OK 1200 0", "23",
         "payload=1200 decim=2 codec=4 channels=2\n"},
        {"START 5 AD6-B32 path=pl channels=3 payload=8400", "OK 8400 0", "0123",
         "payload=8400 decim=0 codec=4 channels=3\n"},
        {"START 5 cs12 channels=3 decim=1", "OK 1440 1048320", "13", "START 127.0.0.1:5 "},
    };
    int a;

    setup("RX channels and decimation", 4, "");
    a = conn();
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
    {
        char name[40];

        put_file("log", "");
        EXPECT(a, cases[i].cmd, cases[i].reply);
        for (char e = '0'; e < '4'; e++)
        {
            snprintf(name, sizeof(name), "in_voltage%c_en=1", e);
            CHECK(log_has(name) == (NULL != strchr(cases[i].elements, e)), "%s: %s", cases[i].cmd,
                  name);
        }
        CHECK(log_has(cases[i].start), "log:\n%s", board_log());
        EXPECT(a, "STOP", "OK");
    }
    close(a);
    teardown();
}

static void test_bad_lines(void)
{
    static const struct
    {
        const char *cmd;
        const char *reply;
    } cases[] = {
        {"START", "ERR bad or missing udp_port"},
        {"START 0 cs8", "ERR bad or missing udp_port"},
        {"START 65536 cs8", "ERR bad or missing udp_port"},
        {"START -1 cs8", "ERR bad or missing udp_port"},
        {"START 5", "ERR missing mode (cs12|cs8|cs16|ad8-b32|ad6-b32)"},
        {"START 5 cs14", "ERR bad mode 'cs14' (cs12|cs8|cs16|ad8-b32|ad6-b32)"},
        {"START 5 cs8 payload", "ERR bad option 'payload'"},
        {"START 5 cs8 =", "ERR unknown option ''"},
        {"START 5 cs8 foo=1", "ERR unknown option 'foo'"},
        {"START 5 cs8 path=dma", "ERR bad path 'dma' (kernel|pl)"},
        {"START 5 cs8 payload=25", "ERR bad payload"},
        {"START 5 cs8 payload=1464", "ERR bad payload"},
        {"START 5 cs8 path=pl payload=8976", "ERR bad payload"},
        {"START 5 cs12 channels=3 payload=24", "ERR bad payload (a multiple of 48, at most 1440)"},
        {"START 5 cs12 channels=3 path=pl payload=8952",
         "ERR bad payload (a multiple of 48, at most 8928)"},
        {"START 5 ad8-b32", "ERR ad8-b32 needs path=pl"},
        {"START 5 ad8-b32 path=pl payload=1440",
         "ERR bad payload (a multiple of 264, at most 8712)"},
        {"START 5 ad6-b32 path=pl payload=300",
         "ERR bad payload (a multiple of 600, at most 8400)"},
        {"START 5 cs8 channels=0", "ERR bad channels (1|2|3)"},
        {"START 5 cs8 channels=4", "ERR bad channels (1|2|3)"},
        {"START 5 cs8 path=pl decim=3", "ERR bad decim (1|2|4|8)"},
        {"START 5 cs8 path=pl decim=16", "ERR bad decim (1|2|4|8)"},
        {"START 5 cs8 path=pl decim=", "ERR bad decim (1|2|4|8)"},
        {"START 5 cs8 decim=2", "ERR decim= needs path=pl"},
        {"START 5 cs8 path=pl gso=2", "ERR gso= is not allowed with path=pl"},
        {"START 5 cs8 payload=1440 block_size=1441",
         "ERR block_size 1441 is not a multiple of payload_len 1440"},
        {"START 5 cs16 channels=3 payload=24 block_size=36",
         "ERR block_size 36 is not a multiple of payload_len 24"},
        {"START 5 cs16 channels=3 payload=24 block_size=2424 blocks=65", "ERR bad blocks (1..64)"},
        {"TXSTART", "ERR bad or missing udp_port"},
        {"TXSTART 5", "ERR missing mode (cs12|cs8|cs16|ad8-b32|ad6-b32)"},
        {"TXSTART 5 cs8 path=pl", "ERR unknown option 'path'"},
        {"TXSTART 5 cs8 interp=6", "ERR bad interp (1|2|4|8)"},
        {"TXSTART 5 cs8 interp=0", "ERR bad interp (1|2|4|8)"},
        {"TXSTART 5 cs8 channels=9", "ERR bad channels (1|2|3)"},
        {"TXSTART 5 cs8 start_level=x", "ERR bad start_level"},
        {"TXSTART 5 cs8 start_level=262145", "ERR bad start_level (0..262144)"},
        {"TXSTART 5 cs8 status_us=1000001", "ERR bad status_us (10..1000000)"},
        {"TXSTART 5 cs8 status_us=9", "ERR bad status_us (10..1000000)"},
        {"HELLO there", "ERR unknown command 'HELLO'"},
        {"\x01\xff\x80", "ERR unknown command '\x01\xff\x80'"},
    };
    char longline[700];
    int a;

    setup("malformed lines", 4, "");
    a = conn();
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
    {
        EXPECT(a, cases[i].cmd, cases[i].reply);
    }
    memset(longline, 'A', sizeof(longline) - 1);
    longline[sizeof(longline) - 1] = '\0';
    EXPECT(a, longline, "ERR line too long");
    /* empty lines get no reply, a NUL ends the command, a line may come in pieces */
    send_raw(a, "\n \t\r\nSTOP\0junk\nSTO", 18);
    CHECK(0 == strcmp(read_line(a), "OK"), "STOP with a NUL");
    sleep_ms(50);
    send_raw(a, "P\nSTOP\nBAD\n", 11);
    CHECK(0 == strcmp(read_line(a), "OK"), "line in two pieces");
    CHECK(0 == strcmp(read_line(a), "OK"), "pipelined 1");
    CHECK(0 == strcmp(read_line(a), "ERR unknown command 'BAD'"), "pipelined 2");
    CHECK('\0' == *board_log(), "refused commands touched the board:\n%s", board_log());
    close(a);
    teardown();
}

static void test_tx_session(void)
{
    int a;

    setup("TX session", 4, "");
    a = conn();
    EXPECT(a, "CAPS", "CAPS pl=1 tx=1 decim=8 interp=8 channels=2 adlns=1");
    EXPECT(a, "TXSTOP", "OK");
    EXPECT(a, "TXSTART 5002 cs12 channels=3 interp=4 start_level=4800 status_us=500",
           "OK 30434 262144 8928");
    CHECK(log_order("dev1 open", "out_voltage0_en=1", "out_voltage1_en=1", "out_voltage2_en=1",
                    "out_voltage3_en=1", "buffer/length=512", "dev1 FREE", "dev1 ALLOC 1x4096",
                    "PL_TX_START 127.0.0.1:5002 local=30434 format=1 channels=3 interp=4 "
                    "start_level=4800 status=500",
                    "dev1 enable=1", NULL),
          "log:\n%s", board_log());
    EXPECT(a, "TXSTART 5002 cs12", "ERR busy: already running (send TXSTOP first)");
    EXPECT(a, "TXSTATS",
           "TXSTATS datagrams=0 bytes=0 consumed=0 received=0 underflows=0 underflow_samples=0 "
           "gaps=0 late=0 drops=0 bad=0 fill=0 fifo_bytes=262144 running=1");
    EXPECT(a, "TXSTOP", "OK");
    CHECK(log_order("TX stopped", "dev1 enable=0", "dev1 FREE", "dev1 close", NULL), "log:\n%s",
          board_log());
    EXPECT_PREFIX(a, "TXSTATS", "TXSTATS datagrams=0 ");
    put_file("log", "");
    EXPECT(a, "TXSTART 5002 cs16 channels=2", "OK 30434 262144 8952");
    EXPECT(a, "TXSTOP", "OK");
    EXPECT(a, "TXSTART 5002 ad8-b32 channels=3", "OK 30434 262144 8712");
    CHECK(log_has("format=3 channels=3"), "log:\n%s", board_log());
    EXPECT(a, "TXSTOP", "OK");
    EXPECT(a, "TXSTART 5002 ad6-b32 channels=2", "OK 30434 262144 8400");
    CHECK(log_has("format=4 channels=2"), "log:\n%s", board_log());
    EXPECT(a, "TXSTOP", "OK");
    put_file("log", "");
    EXPECT(a, "TXSTART 5002 cs16 channels=2", "OK 30434 262144 8952");
    /* all elements also for one channel: the others would play the DDS */
    CHECK(log_order("out_voltage0_en=1", "out_voltage1_en=1", "out_voltage2_en=1",
                    "out_voltage3_en=1", NULL),
          "log:\n%s", board_log());
    CHECK(log_has("format=0 channels=2 interp=1 start_level=0 status=0"), "log:\n%s", board_log());
    close(a);
    CHECK(log_wait("TX stopped\ndev1 enable=0\ndev1 FREE\ndev1 close\n"), "log:\n%s", board_log());
    teardown();
}

/* SoapySDR leaves the LO of a closed stream off; a stream needs it, and only for its time */
static void test_lo_powerdown(void)
{
    int a;

    setup("LO powerdown", 4, "");
    a = conn();
    put_file(RX_LO, "1\n");
    put_file(TX_LO, "1\n");
    EXPECT(a, "START 5 cs16 path=pl", "OK 1440 0");
    CHECK('0' == *get_file(RX_LO) && '1' == *get_file(TX_LO), "RX start");
    EXPECT(a, "TXSTART 6 cs16", "OK 30434 262144 8952");
    CHECK('0' == *get_file(TX_LO), "TX start");
    EXPECT(a, "STOP", "OK");
    CHECK('1' == *get_file(RX_LO) && '0' == *get_file(TX_LO), "RX stop");
    close(a);
    CHECK(log_wait("dev1 close\n") && log_wait("TX_LO_powerdown=1"), "log:\n%s", board_log());
    CHECK('1' == *get_file(TX_LO), "TX stop");

    /* an LO that was on stays on */
    put_file(RX_LO, "0\n");
    put_file(TX_LO, "0\n");
    a = conn();
    EXPECT(a, "START 5 cs16", "OK 1440 1048320");
    EXPECT(a, "STOP", "OK");
    EXPECT(a, "TXSTART 6 cs16", "OK 30434 262144 8952");
    EXPECT(a, "TXSTOP", "OK");
    CHECK('0' == *get_file(RX_LO) && '0' == *get_file(TX_LO), "LO turned off");
    close(a);
    teardown();
}

static void test_concurrent(void)
{
    int a, b, c, d, e;

    setup("concurrent clients", 4, "");
    a = conn();
    b = conn();
    c = conn();
    EXPECT(a, "START 6000 cs16 path=pl", "OK 1440 0");
    EXPECT(b, "TXSTART 6001 cs8", "OK 30434 262144 8952");
    EXPECT(c, "START 6002 cs16", "ERR busy: in use by the connection from 127.0.0.1");
    EXPECT(c, "TXSTART 6002 cs16", "ERR busy: in use by the connection from 127.0.0.1");
    EXPECT(c, "STOP", "ERR busy: started by the connection from 127.0.0.1");
    EXPECT(a, "TXSTOP", "ERR busy: started by the connection from 127.0.0.1");
    EXPECT_PREFIX(c, "STATS", "STATS datagrams=11 ");
    CHECK(!log_has("stopped"), "a foreign command stopped a stream:\n%s", board_log());

    d = conn();
    EXPECT(d, "CAPS", "CAPS pl=1 tx=1 decim=8 interp=8 channels=2 adlns=1");
    e = conn();
    CHECK(0 == strcmp(read_line(e), "ERR busy"), "fifth client");
    CHECK(0 == strcmp(read_line(e), "<closed>"), "fifth client stays");
    close(e);

    /* a bystander leaves: both streams go on */
    conn_abort(d);
    sleep_ms(100);
    CHECK(!log_has("stopped"), "log:\n%s", board_log());
    /* the owner of TX crashes: RX goes on */
    conn_abort(b);
    CHECK(log_wait("TX stopped\ndev1 enable=0\n") && !log_has("RX stopped"), "log:\n%s",
          board_log());
    EXPECT(c, "TXSTART 6002 cs16", "OK 30434 262144 8952");
    /* the owner of RX closes and somebody else starts at once */
    close(a);
    EXPECT(c, "START 6002 cs12 path=pl", "OK 1440 0");
    CHECK(log_order("PL_START 127.0.0.1:6000", "RX stopped", "dev0 enable=0", "dev0 close",
                    "dev0 enable=1", "PL_START 127.0.0.1:6002", NULL),
          "log:\n%s", board_log());
    /* both streams belong to c now; SIGTERM has to release them */
    teardown();
    close(c);
}

/* kill() returns before the daemon stands still, and what is sent next could still be served */
static void daemon_pause(void)
{
    int status;

    kill(daemon_pid, SIGSTOP);
    if (daemon_pid != waitpid(daemon_pid, &status, WUNTRACED) || !WIFSTOPPED(status))
    {
        die("daemon_pause");
    }
}

/*
 * Events that reach the daemon in one round of its poll loop. It is stopped
 * while they are made, so the outcome does not depend on timing.
 */
static void test_same_round(void)
{
    int a, b, c, d, e;

    setup("events in one round", 4, "");
    a = conn();
    b = conn();
    /* the stream is released and taken by a client that is polled earlier */
    EXPECT(b, "TXSTART 6001 cs8", "OK 30434 262144 8952");
    daemon_pause();
    send_raw(a, "TXSTART 6002 cs8\n", 17);
    send_raw(b, "TXSTOP\n", 7);
    kill(daemon_pid, SIGCONT);
    CHECK(0 == strcmp(read_line(b), "OK"), "TXSTOP");
    CHECK(0 == strcmp(read_line(a), "OK 30434 262144 8952"), "TXSTART after TXSTOP");
    EXPECT(a, "TXSTOP", "OK");

    /* the owner says something and is gone: its EOF is behind the data */
    EXPECT(a, "START 6001 cs8 path=pl", "OK 1440 0");
    daemon_pause();
    send_raw(a, "STATS\n", 6);
    close(a);
    send_raw(b, "START 6002 cs8 path=pl\n", 23);
    kill(daemon_pid, SIGCONT);
    CHECK(0 == strcmp(read_line(b), "OK 1440 0"), "START after the owner has gone");

    /* the same with the last free slot */
    a = conn();
    c = conn();
    d = conn();
    EXPECT_PREFIX(d, "CAPS", "CAPS ");
    daemon_pause();
    send_raw(d, "STATS\n", 6);
    close(d);
    e = conn();
    send_raw(e, "STOP\nCAPS\n", 10);
    kill(daemon_pid, SIGCONT);
    CHECK(0 == strcmp(read_line(e), "ERR busy: started by the connection from 127.0.0.1"),
          "the slot of a dead client is not reused");
    CHECK(0 == strncmp(read_line(e), "CAPS ", 5), "CAPS in the reused slot");
    close(a);
    close(b);
    close(c);
    close(e);
    teardown();
}

static void test_reconnect_storm(void)
{
    unsigned int fds_n;
    int a;

    setup("reconnects", 4, "");
    a = conn();
    EXPECT(a, "TXSTOP", "OK");
    fds_n = daemon_fds_n();
    close(a);
    for (int i = 0; i < 60; i++)
    {
        a = conn();
        EXPECT(a, "START 6000 cs16 path=pl", "OK 1440 0");
        EXPECT(a, "TXSTART 6001 cs8", "OK 30434 262144 8952");
        if (i % 3 == 0)
        {
            conn_abort(a);
        }
        else if (i % 3 == 1)
        {
            close(a);
        }
        else
        {
            /* close without waiting for the replies */
            send_raw(a, "STOP\nTXSTOP\nSTATS\n", 18);
            close(a);
        }
    }
    a = conn();
    EXPECT(a, "TXSTART 6001 cs8", "OK 30434 262144 8952");
    EXPECT(a, "TXSTOP", "OK");
    CHECK(fds_n == daemon_fds_n(), "%u files open, %u at the start", daemon_fds_n(), fds_n);
    close(a);
    teardown();
}

/* a client that never reads must neither block the others nor grow anything */
static void test_deaf_client(void)
{
    static char flood[4096];
    const int size = 2048;
    int a, b, dead = 0;

    setup("client that does not read", 4, "");
    a = conn();
    b = conn();
    setsockopt(a, SOL_SOCKET, SO_RCVBUF, &size, sizeof(size));
    EXPECT(a, "TXSTART 6001 cs8", "OK 30434 262144 8952");
    for (size_t i = 0; i + 8 <= sizeof(flood); i += 8)
    {
        memcpy(flood + i, "TXSTATS\n", 8);
    }
    for (int i = 0; i < 20000 && !dead; i++)
    {
        struct pollfd pfd = {.fd = a, .events = POLLOUT};

        if (0 < poll(&pfd, 1, 20))
        {
            dead =
                0 > send(a, flood, sizeof(flood), MSG_NOSIGNAL | MSG_DONTWAIT) && EAGAIN != errno;
        }
        else
        {
            /* its replies have piled up: the others must still be served */
            EXPECT_PREFIX(b, "CAPS", "CAPS ");
        }
    }
    CHECK(dead, "the deaf client is still connected");
    EXPECT(b, "TXSTART 6001 cs8", "OK 30434 262144 8952");
    close(a);
    close(b);
    teardown();
}

static void test_errors(void)
{
    unsigned int fds_n;
    int a;

    setup("board errors", 4, "eagain 3\n");
    a = conn();
    EXPECT(a, "TXSTOP", "OK");
    fds_n = daemon_fds_n();
    EXPECT(a, "TXSTART 7000 cs16", "OK 30434 262144 8952");
    CHECK(log_order("EAGAIN", "EAGAIN", "EAGAIN", "PL_TX_START", NULL), "log:\n%s", board_log());
    EXPECT(a, "TXSTOP", "OK");
    put_file("ctl", "start_errno 11\n"); /* EAGAIN for good */
    EXPECT(a, "TXSTART 7000 cs16", "ERR cannot resolve MAC of 127.0.0.1");
    put_file("ctl", "start_errno 100\n"); /* ENETDOWN */
    EXPECT(a, "TXSTART 7000 cs16", "ERR link is not 1000/full");
    EXPECT(a, "START 7000 cs16 path=pl", "ERR link is not 1000/full");
    put_file("ctl", "start_errno 95\n"); /* EOPNOTSUPP */
    EXPECT(a, "TXSTART 7000 cs16 interp=8",
           "ERR channels or interpolation not supported by the bitstream");
    EXPECT(a, "START 7000 cs16 path=pl decim=8",
           "ERR no decimation by 8 in the loaded bitstream or iqnet module");
    put_file("ctl", "no_adlns 1\n");
    EXPECT(a, "START 7000 ad6-b32 path=pl",
           "ERR no ad6-b32 in the loaded bitstream or iqnet module");
    EXPECT(a, "TXSTART 7000 ad8-b32", "ERR the loaded bitstream has no ad8-b32");
    EXPECT(a, "CAPS", "CAPS pl=1 tx=1 decim=8 interp=8 channels=2 adlns=0");
    put_file("ctl", "start_errno 5\n"); /* EIO */
    EXPECT(a, "TXSTART 7000 cs16", "ERR PL streamer did not arm");
    put_file("ctl", "enable_errno 16\n"); /* EBUSY */
    EXPECT(a, "TXSTART 7000 cs16", "ERR cannot enable buffer: Device or resource busy");
    EXPECT(a, "START 7000 cs16 path=pl", "ERR cannot enable buffer: Device or resource busy");
    put_file("ctl", "iio_busy 1\n");
    EXPECT(a, "TXSTART 7000 cs16",
           "ERR busy: /dev/iio:device2 is in use by another process (iiod/libiio client "
           "streaming?)");
    put_file("ctl", "no_tx 1\n");
    EXPECT(a, "TXSTART 7000 cs16", "ERR the loaded bitstream has no TX from the network");
    EXPECT(a, "TXSTATS", "ERR the loaded bitstream has no TX from the network");
    EXPECT(a, "CAPS", "CAPS pl=1 tx=0 decim=1 interp=1 channels=1 adlns=0");
    put_file("ctl", "no_caps 1\n");
    EXPECT(a, "TXSTART 7000 cs16",
           "ERR IQNET_IOC_PL_CAPS: Inappropriate ioctl for device (iqnet module too old?)");
    EXPECT(a, "CAPS", "CAPS pl=1 tx=0 decim=1 interp=1 channels=2 adlns=0");
    put_file("ctl", "no_module 1\n");
    EXPECT(a, "TXSTART 7000 cs16",
           "ERR cannot open /dev/iqnet: No such file or directory (iqnet module not loaded?)");
    EXPECT(a, "CAPS", "CAPS pl=0 tx=0 decim=1 interp=1 channels=2 adlns=0");
    put_file("ctl", "");
    CHECK(fds_n == daemon_fds_n(), "%u files open, %u at the start", daemon_fds_n(), fds_n);
    EXPECT(a, "TXSTART 7000 cs16", "OK 30434 262144 8952");
    EXPECT(a, "START 7000 cs16 path=pl", "OK 1440 0");
    close(a);
    teardown();
}

static void test_1r1t(void)
{
    int a;

    setup("AD9361 in 1R1T", 2, "");
    a = conn();
    EXPECT(a, "CAPS", "CAPS pl=1 tx=1 decim=8 interp=8 channels=1 adlns=1");
    EXPECT(a, "START 5 cs8 channels=2", "ERR no second RX channel (AD9361 in 1R1T mode?)");
    EXPECT(a, "TXSTART 5 cs8 channels=3", "ERR no such TX channel (AD9361 in 1R1T mode?)");
    EXPECT(a, "TXSTART 5 cs8", "OK 30434 262144 8952");
    CHECK(log_has("buffer/length=1024"), "log:\n%s", board_log());
    close(a);
    teardown();
}

/* ------------------------------------------------------------------ */
/* iqnet_tx against the model of the PL transmitter                    */

static char tx_out[1 << 16];

/* run iqnet_tx with these options; returns its exit status, output in tx_out */
static int run_tx(const char *opts)
{
    char cmdline[2 * PATH_MAX];
    FILE *p;
    size_t n;
    int status;

    snprintf(cmdline, sizeof(cmdline), "timeout 30 %s/iqnet_tx -H 127.0.0.1 -p 0 -P %u %s 2>&1",
             build, port, opts);
    p = popen(cmdline, "r");
    if (NULL == p)
    {
        die("popen");
    }
    n = fread(tx_out, 1, sizeof(tx_out) - 1, p);
    tx_out[n] = '\0';
    status = pclose(p);
    return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
}

/* counter of the TXSTATS block iqnet_tx printed */
static uint64_t tx_counter(const char *key)
{
    char want[40];
    const char *p = strstr(tx_out, "board TXSTATS:");

    snprintf(want, sizeof(want), "\n  %s ", key);
    p = NULL != p ? strstr(p, want) : NULL;
    return NULL == p ? UINT64_MAX : strtoull(p + strlen(want), NULL, 10);
}

/* a file of random non-zero bytes, so that zeros in the output are gaps */
static uint8_t *make_input(size_t size)
{
    char path[PATH_MAX];
    uint8_t *data = malloc(size);
    FILE *f;

    if (NULL == data)
    {
        die("malloc");
    }
    for (size_t i = 0; i < size; i++)
    {
        data[i] = (uint8_t)(1 + rand() % 255);
    }
    snprintf(path, sizeof(path), "%s/input", root);
    f = fopen(path, "wb");
    if (NULL == f || size != fwrite(data, 1, size, f) || EOF == fclose(f))
    {
        die(path);
    }
    return data;
}

/*
 * Compare what the DAC played with the file: every datagram must be there
 * at its place, or be all zeros. Returns the number of zeroed datagrams, or
 * -1 on any other difference; padding behind the file must be zero.
 */
static long compare_dac(const uint8_t *data, size_t size, size_t payload)
{
    static const uint8_t zeros[IQNET_MAX_PAYLOAD];
    const size_t total = (size + payload - 1) / payload * payload;
    char path[PATH_MAX];
    uint8_t *got = malloc(total + 1), *want = calloc(1, total);
    long gaps = 0;
    FILE *f;

    snprintf(path, sizeof(path), "%s/dac", root);
    f = fopen(path, "rb");
    if (NULL == f || NULL == got || NULL == want)
    {
        die(path);
    }
    memcpy(want, data, size);
    if (total != fread(got, 1, total + 1, f))
    {
        gaps = -1;
    }
    fclose(f);
    for (size_t pos = 0; pos < total && 0 <= gaps; pos += payload)
    {
        if (0 == memcmp(got + pos, want + pos, payload))
        {
            continue;
        }
        gaps = 0 == memcmp(got + pos, zeros, payload) ? gaps + 1 : -1;
    }
    free(got);
    free(want);
    return gaps;
}

#define ANY_RC (-1) /* clean or impaired, but finished */

static void tx_file_case(const char *ctl, const char *opts, size_t size, size_t payload,
                         int want_rc, int lossy)
{
    char cmdline[PATH_MAX];
    uint8_t *data;
    long gaps;
    int rc;

    put_file("ctl", ctl);
    data = make_input(size);
    snprintf(cmdline, sizeof(cmdline), "-f %s/input -l %zu %s", root, payload, opts);
    rc = run_tx(cmdline);
    gaps = compare_dac(data, size, payload);
    printf("  %-44s rc %d, %ld gap datagrams, %" PRIu64 " gaps, %" PRIu64 " underflows\n",
           cmdline + strlen(root) + 10, rc, gaps, tx_counter("gaps"), tx_counter("underflows"));
    CHECK(want_rc == rc || (ANY_RC == want_rc && (0 == rc || 3 == rc)), "rc %d, output:\n%s", rc,
          tx_out);
    CHECK(lossy ? 0 < gaps : 0 == gaps, "%ld gaps, output:\n%s", gaps, tx_out);
    CHECK(tx_counter("consumed") == tx_counter("received"), "output:\n%s", tx_out);
    CHECK(0 == tx_counter("drops") && 0 == tx_counter("bad") && 0 == tx_counter("fill"),
          "output:\n%s", tx_out);
    free(data);
}

/* 12 bits of a bit stream, most significant bit first, sign-extended */
static int bits12(const uint8_t *bytes, size_t sample)
{
    int v = 0;

    for (size_t b = 12 * sample; b < 12 * sample + 12; b++)
    {
        v = 2 * v + (bytes[b / 8] >> (7 - b % 8) & 1);
    }
    return 2048 <= v ? v - 4096 : v;
}

/*
 * Sample n of channel ch in the bytes of the wire; c = 0 is I, 1 is Q. This
 * follows the table of number formats in design.md, not the code of iqnet_tx.
 */
static int wire_sample(const uint8_t *p, const char *mode, unsigned int ch_n, uint64_t n,
                       unsigned int ch, unsigned int c)
{
    uint8_t bytes[12];

    if (0 == strcmp(mode, "cs16"))
    {
        p += 4 * ch_n * n + 4 * ch + 2 * c;
        return (int16_t)(p[0] | p[1] << 8);
    }
    if (0 == strcmp(mode, "cs8"))
    {
        return (int8_t)p[2 * ch_n * n + 2 * ch + c];
    }
    p += 24 * ch_n * (n / 8) + 4 * ch + 2 * c;
    for (unsigned int i = 0; i < sizeof(bytes); i++)
    {
        bytes[i] = p[i / 2 * 4 * ch_n + i % 2];
    }
    return bits12(bytes, n % 8);
}

/* the pattern of iqcmp.py gen; the second channel has all 12 (CS8: 8) bits inverted */
static int pattern_value(const char *mode, uint64_t n, unsigned int ch, unsigned int c)
{
    const int cs8 = 0 == strcmp(mode, "cs8");
    const int range = cs8 ? 256 : 4096;
    uint64_t u = n;
    int v;

    if (c)
    {
        u = cs8 ? 171 * n + (n >> 8) + 0x5a : 2731 * n + (n >> 12) + 0x5a5;
    }
    v = (int)(u % (uint64_t)range);
    v = ch ? range - 1 - v : v;
    v = range / 2 <= v ? v - range : v;
    return 0 == strcmp(mode, "cs16") ? 16 * v : v;
}

static void test_tx_formats(void)
{
    static const char *const modes[] = {"cs16", "cs12", "cs8"};
    static const unsigned int bytes[] = {4, 3, 2};
    static uint8_t dac[1920000]; /* whole datagrams */
    char name[PATH_MAX], opts[80];

    setup("number formats of iqnet_tx", 4, "rate 4000000\nstatus_old 1\n");
    for (unsigned int m = 0; m < 3; m++)
    {
        for (unsigned int ch_n = 1; ch_n <= 2; ch_n++)
        {
            uint64_t samples, wrong = 0;
            FILE *f;
            int rc;

            /* 1200 bytes are no whole number of 8-sample blocks in CS16 */
            snprintf(opts, sizeof(opts), "-w pattern -s 0.2 -m %s -c %u -l 1200", modes[m],
                     2 == ch_n ? 3 : 2);
            rc = run_tx(opts);
            CHECK(0 == rc, "rc %d:\n%s", rc, tx_out);
            CHECK(NULL == strstr(tx_out, ", 0 out of order"), "old status taken:\n%s", tx_out);
            snprintf(name, sizeof(name), "%s/dac", root);
            f = fopen(name, "rb");
            if (NULL == f)
            {
                die(name);
            }
            samples = fread(dac, 1, sizeof(dac), f) / (bytes[m] * ch_n);
            fclose(f);
            for (uint64_t i = 0; i < samples * ch_n * 2; i++)
            {
                const uint64_t n = i / 2 / ch_n;
                const unsigned int ch = (unsigned int)(i / 2 % ch_n), c = (unsigned int)(i % 2);

                wrong += wire_sample(dac, modes[m], ch_n, n, ch, c) !=
                         pattern_value(modes[m], n, ch, c);
            }
            CHECK(50000 < samples && 0 == wrong, "%s x %u: %" PRIu64 " of %" PRIu64 " wrong",
                  modes[m], ch_n, wrong, samples);
        }
    }
    teardown();
}

static void test_tx_tool(void)
{
    char name[PATH_MAX];
    struct stat sb;
    int rc;

    setup("iqnet_tx end to end", 4, "");
    /*
     * Slow rates: the FIFO then lasts 30 ms, so a loaded PC does not cause
     * underflows. The fast case checks the data only, for the same reason.
     */
    tx_file_case("rate 8000000\n", "-m cs16", 2000001, 1440, 0, 0);
    tx_file_case("rate 60000000\n", "-m cs12 -c 3", 12000000, 8928, ANY_RC, 0);
    tx_file_case("rate 4000000\n", "-m cs8 -c 2 -i 8", 1000000, 600, 0, 0);
    /* shorter than start_level, and exactly one datagram */
    tx_file_case("", "-m cs16", 5000, 1440, 0, 0);
    tx_file_case("", "-m cs16", 1440, 1440, 0, 0);
    /* dropped on purpose: no error, zeros in their place */
    tx_file_case("rate 8000000\n", "-m cs16 --drop 5", 2000000, 1440, 0, 1);
    CHECK(0 < tx_counter("gaps"), "output:\n%s", tx_out);
    /* nearly everything lost: the window closes, only the stall rule goes on */
    tx_file_case("rate 20000000\n", "-m cs16 --drop 99", 1000000, 1440, ANY_RC, 1);
    /* half of the status datagrams lost */
    tx_file_case("rate 8000000\nstatus_loss 50\n", "-m cs16", 2000000, 1440, 0, 0);
    CHECK(NULL == strstr(tx_out, " 0 lost, "), "no status loss seen:\n%s", tx_out);
    /* loss on the network, possibly of the EOB datagram: must be reported */
    tx_file_case("rate 20000000\ndata_loss 10\n", "-m cs16", 3000000, 1440, 3, 1);

    /* ... and so it must when --drop makes gaps anyway */
    tx_file_case("rate 8000000\ndata_loss 5\n", "-m cs16 --drop 5", 2000000, 1440, 3, 1);
    /* status of an earlier stream in the socket must not open the window */
    tx_file_case("rate 8000000\nstatus_stale 1\n", "-m cs16", 2000000, 1440, 0, 0);
    /* a file that opens but cannot be read */
    rc = run_tx("-f /");
    CHECK(1 == rc && NULL != strstr(tx_out, "read '/'"), "rc %d:\n%s", rc, tx_out);

    /* 1 s of a tone at 2 Msps */
    put_file("ctl", "rate 8000000\n");
    rc = run_tx("-m cs16 -s 1 -w tone -l 8952");
    snprintf(name, sizeof(name), "%s/dac", root);
    if (stat(name, &sb))
    {
        die(name);
    }
    CHECK(0 == rc, "rc %d:\n%s", rc, tx_out);
    CHECK(7000000 < sb.st_size && 10000000 > sb.st_size, "%lld bytes played",
          (long long)sb.st_size);
    /* refused by the board */
    put_file("ctl", "no_tx 1\n");
    rc = run_tx("-s 1");
    CHECK(1 == rc && NULL != strstr(tx_out, "TXSTART failed: ERR the loaded bitstream has no TX"),
          "rc %d:\n%s", rc, tx_out);
    teardown();
}

int main(int argc, char **argv)
{
    if (2 != argc || NULL == realpath(argv[1], build))
    {
        fprintf(stderr, "usage: %s <build dir>\n", argv[0]);
        return EXIT_FAILURE;
    }
    test_legacy_client();
    test_rx_channels_decim();
    test_bad_lines();
    test_tx_session();
    test_lo_powerdown();
    test_concurrent();
    test_same_round();
    test_reconnect_storm();
    test_deaf_client();
    test_errors();
    test_1r1t();
    test_tx_formats();
    test_tx_tool();
    printf("%s: %u checks, %u failed\n", failures_n ? "FAIL" : "PASS", checks_n, failures_n);
    return failures_n ? EXIT_FAILURE : EXIT_SUCCESS;
}
