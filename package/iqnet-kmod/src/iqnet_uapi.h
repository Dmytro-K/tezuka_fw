/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * iqnet: UDP streaming of IQ samples (ioctl interface).
 *
 * Shared by the kernel module (package/iqnet-kmod/src/iqnet_main.c, iqnet_pl.c) and the
 * control daemon (package/iqnetd/src/iqnetd.c). Keep both in sync.
 */
#ifndef _UAPI_IQNET_H
#define _UAPI_IQNET_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define IQNET_DEV "/dev/iqnet"

/*
 * IQNET_IOC_START: hand an IIO buffer over to the module.
 *
 * Before calling, userspace must have: selected the scan elements,
 * allocated blocks with IIO_BLOCK_ALLOC_IOCTL and enqueued all of them with
 * IIO_BLOCK_ENQUEUE_IOCTL (bytes_used = block size). The buffer may be
 * enabled before or after START (enabling after START is preferred, so no
 * samples are lost before the first datagram). buffer_fd must be the
 * /dev/iio:deviceN chardev itself (anonymous buffer fds are rejected).
 * From START until IQNET_IOC_STOP returns the module owns the blocks: the
 * block ioctls on that buffer return -EBUSY, and userspace must not free
 * the blocks, close the fd or toggle buffer/enable.
 */
struct iqnet_start {
	__s32 buffer_fd;   /* fd of the opened /dev/iio:deviceN */
	__u32 dst_addr;    /* IPv4 destination, network byte order */
	__u16 dst_port;    /* UDP destination port, network byte order */
	__u16 payload_len; /* IQ bytes per datagram, multiple of 24, <= IQNET_MAX_PAYLOAD */
	/* datagrams per sendmsg via UDP_SEGMENT; 0 or 1 = no GSO, <= IQNET_MAX_GSO */
	__u32 gso_segs;
	__u32 flags;       /* IQNET_F_* */
	__u32 src_addr;    /* IPv4 source to bind, network byte order; 0 = chosen by routing */
	__u32 reserved[2]; /* must be zero */
};

/* debug: let the stack copy the payload instead of zero-copy */
#define IQNET_F_NO_ZEROCOPY (1u << 0)
/* debug: zero-copy, but do not set SKBFL_COHERENT_FRAGS (keep cache maintenance) */
#define IQNET_F_SYNC_CACHE  (1u << 1)

/* Counters of the RX stream. */
struct iqnet_stats {
	__u64 datagrams;       /* datagrams handed to the UDP stack */
	__u64 bytes;           /* IQ payload bytes handed to the UDP stack */
	__u64 blocks;          /* IIO blocks fully sent and returned to DMA */
	__u64 send_errors;     /* sock_sendmsg() failures (datagram dropped) */
	/*
	 * completions with zerocopy_success == false (does NOT prove
	 * zero-copy: linearize/segment copies report success)
	 */
	__u64 zc_copied;
	/*
	 * times no block was left queued to the DMA (PL dropped samples);
	 * each one advances the stream offset by one payload
	 */
	__u64 overflows;
	__u64 short_blocks;    /* short or aborted blocks dropped (offset advanced by block size) */
	__u64 copy_batches;    /* batches sent in copy mode because zero-copy was not possible */
	__u32 blocks_inflight; /* blocks dequeued from IIO, not yet returned */
	__u32 running;         /* 1 while a stream is active */
};

/*
 * IQNET_IOC_PL_START: stream the IIO buffer through the PL streamer.
 *
 * Scan elements selected, blocks allocated and enqueued as for
 * IQNET_IOC_START, but with buffer/enable=1 already written: that is what
 * hands the scan elements, hence format and channel, to the PL, and the
 * streamer sends from the moment it is armed. Until then the DMA fills the
 * blocks with data nobody reads. The module claims the buffer, resolves the
 * next-hop MAC, programs the streamer and arms it, which keeps the DMA
 * input idle. The decimation applies until the stream stops; it then
 * returns to 1 for the IIO path.
 *
 * With @codec the streamer compresses the samples itself. The scan elements
 * then have to be those of CS16 and @channels names the channels.
 *
 * Errors: ENODEV no streamer in the bitstream, EOPNOTSUPP the streamer has
 * no decimation (or not this much) or no codec, EAGAIN next-hop MAC not
 * resolved yet (neighbour probe started, retry), ENETUNREACH no route or
 * route not via the PL-attached netdev, ENETDOWN link down or not
 * 1000/full, EINVAL bad payload_len/codec/channels/reserved, EBUSY a stream is active,
 * EIO the streamer did not arm within 10 ms (ADC or GMII clock not
 * running).
 */
struct iqnet_pl_start {
	__s32 buffer_fd;   /* fd of the opened /dev/iio:deviceN */
	__u32 dst_addr;    /* IPv4 destination, network byte order */
	__u16 dst_port;    /* UDP destination port, network byte order */
	/* multiple of 24, 24..IQNET_MAX_PAYLOAD; with codec of IQNET_AD8_GROUP / _AD6_GROUP */
	__u16 payload_len;
	__u32 flags;       /* must be zero */
	__u32 decim;       /* decimation in the PL: 0 or 1 = none, 2, 4, 8 */
	__u32 codec;       /* 0 = none, IQNET_FMT_AD8 or IQNET_FMT_AD6 */
	__u32 channels;    /* with codec: bit mask 1, 2 or 3; else zero */
	__u32 reserved[1]; /* must be zero */
};

/* Sample formats of the TX direction, the last two also codecs of RX. */
#define IQNET_FMT_CS16 0
#define IQNET_FMT_CS12 1
#define IQNET_FMT_CS8  2
#define IQNET_FMT_AD8  3   /* ADLNS8-B32 */
#define IQNET_FMT_AD6  4   /* ADLNS6-B32 */

/*
 * IQNET_IOC_PL_TX_START: feed the DAC from UDP datagrams received by the PL.
 *
 * Independent of the RX stream (either path). buffer_fd is the chardev of
 * the TX DMA device (cf-ad9361-dds-core-lpc) with the scan elements
 * selected and one small zero-filled block allocated and enqueued
 * (bytes_used = block size, not cyclic), buffer not yet enabled. The module
 * claims the buffer, resolves the MAC of the host (or of the gateway),
 * programs and arms the streamer; userspace then writes buffer/enable=1,
 * which is what switches the DAC core from its DDS to the DMA path that the
 * PL feeds. The block never completes while TX runs.
 *
 * To stop: IQNET_IOC_PL_TX_STOP first (while claimed, buffer/enable=0 is
 * refused with -EBUSY), then buffer/enable=0, then free the block. Between
 * the two steps the DMA plays the block, hence the zeros.
 *
 * Select the scan elements of all channels whatever @channels is: the DAC
 * core plays its DDS on a channel without one, and the PL feeds zeros to
 * the channels it has no data for.
 *
 * Errors: as for IQNET_IOC_PL_START; EOPNOTSUPP the streamer has no TX, no
 * second channel, no codec or not this much interpolation, EBUSY a TX stream is
 * active, EINVAL bad format/channels/interp, start_level above the FIFO
 * size or a status period outside IQNET_PL_TX_STATUS_US_MIN..MAX.
 */
#define IQNET_PL_TX_STATUS_US_MIN 10
#define IQNET_PL_TX_STATUS_US_MAX 1000000

struct iqnet_pl_tx_start {
	__s32 buffer_fd;        /* fd of the opened /dev/iio:deviceN of the TX DMA */
	__u32 host_addr;        /* IPv4 of the host, network byte order */
	__u16 host_port;        /* UDP port of the TX socket of the host, network byte order */
	__u16 local_port;       /* UDP port of the board, network byte order */
	__u32 format;           /* IQNET_FMT_* */
	__u32 channels;         /* bit mask: 1, 2 or 3 */
	__u32 interp;           /* interpolation in the PL: 0 or 1 = none, 2, 4, 8 */
	__u32 start_level;      /* FIFO bytes at which playback starts; 0 = half of the FIFO */
	__u32 status_period_us; /* 0 = 200 */
	__u32 flags;            /* must be zero */
	__u32 reserved[6];      /* must be zero */
};

/* Counters of the active TX stream, else those of the last one. */
struct iqnet_pl_tx_stats {
	__u64 datagrams;
	__u64 bytes;
	__u64 consumed;          /* offset of the next byte the PL will play */
	__u64 received;          /* end of the last accepted datagram */
	__u64 underflow_samples;
	__u32 underflows;
	__u32 gaps;
	__u32 late;
	__u32 drops;
	__u32 bad;
	__u32 fill;              /* bytes in the FIFO */
	__u32 fifo_bytes;        /* FIFO size */
	__u32 running;           /* 1 while a TX stream is active */
};

/*
 * IQNET_IOC_PL_CAPS: what the streamer in the loaded bitstream can do.
 * Without a streamer the call succeeds with present = 0, the maxima and
 * channels 1.
 */
struct iqnet_pl_caps {
	__u32 present;       /* 1 if the bitstream has the streamer (RX path=pl) */
	__u32 version;       /* VERSION register: major << 16 | minor; 0 if absent */
	__u32 tx;            /* 1 if it has the TX direction */
	__u32 max_decim;     /* largest RX decimation, 1 = none */
	__u32 max_interp;    /* largest TX interpolation, 1 = none */
	__u32 channels;      /* 2 if it handles two channels, else 1 */
	__u32 tx_fifo_bytes; /* 0 without TX */
	__u32 adlns;         /* 1 if it has IQNET_FMT_AD8 and IQNET_FMT_AD6, both directions */
};

#define IQNET_PATH_NONE   0
#define IQNET_PATH_KERNEL 1
#define IQNET_PATH_PL     2

/* IQNET_IOC_STATS plus the fields of the PL streamer path. */
struct iqnet_stats2 {
	struct iqnet_stats base;
	__u32 path;            /* IQNET_PATH_NONE / _KERNEL / _PL */
	__u32 pl_present;      /* 1 if the loaded bitstream has the streamer */
	__u64 linux_frames;    /* GEM frames passed through the streamer */
	__u64 linux_drops;     /* GEM frames dropped by the streamer; nonzero is a defect */
	__u64 fifo_hwm_bytes;  /* peak fill of the streamer data FIFO since START */
};

#define IQNET_IOC_MAGIC 'q'
#define IQNET_IOC_START _IOW(IQNET_IOC_MAGIC, 1, struct iqnet_start)
/* stop streaming; returns only after every in-flight block is back in IIO */
#define IQNET_IOC_STOP  _IO(IQNET_IOC_MAGIC, 2)
#define IQNET_IOC_STATS _IOR(IQNET_IOC_MAGIC, 3, struct iqnet_stats)
#define IQNET_IOC_PL_START _IOW(IQNET_IOC_MAGIC, 4, struct iqnet_pl_start)
#define IQNET_IOC_STATS2 _IOR(IQNET_IOC_MAGIC, 5, struct iqnet_stats2)
#define IQNET_IOC_PL_TX_START _IOW(IQNET_IOC_MAGIC, 6, struct iqnet_pl_tx_start)
/* stop feeding the DAC; the TX IIO buffer belongs to userspace again */
#define IQNET_IOC_PL_TX_STOP  _IO(IQNET_IOC_MAGIC, 7)
/* ENODEV without a streamer, EOPNOTSUPP if it has no TX */
#define IQNET_IOC_PL_TX_STATS _IOR(IQNET_IOC_MAGIC, 8, struct iqnet_pl_tx_stats)
#define IQNET_IOC_PL_CAPS _IOR(IQNET_IOC_MAGIC, 9, struct iqnet_pl_caps)

#endif /* _UAPI_IQNET_H */
