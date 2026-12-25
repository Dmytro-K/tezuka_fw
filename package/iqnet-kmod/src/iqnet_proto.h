/* SPDX-License-Identifier: MIT */
/*
 * iqnet wire format and control protocol.
 *
 * Shared by the kernel module, iqnetd, the host test tool
 * (app/iqnet_rx) and SoapyPlutoPAPR (a verbatim copy lives there as
 * iqnet_proto.h). Keep all copies identical.
 *
 * RX DATA (UDP, board -> host): every datagram is
 *     struct iqnet_hdr (16 bytes, little-endian) + payload_len IQ bytes
 * The IQ bytes are the raw packed stream (CS12/CS8/CS16 exactly as the PL
 * wrote it for the IIO DMA). payload_len is a multiple of 24 (one CS12
 * burst), with two channels in CS12 a multiple of 48, so the CS12 burst
 * phase is the same in every datagram and survives packet loss. Two
 * channels are interleaved (A, B) as util_cpack2 packs them.
 * With path=pl the samples can also be compressed (ADLNS8-B32, ADLNS6-B32).
 * The payload is then a whole number of groups of IQNET_AD8_GROUP or
 * IQNET_AD6_GROUP bytes, and every datagram can be decoded on its own.
 * docs/design.md of pluto-direct describes the blocks. Two senders produce
 * this format:
 *   path=kernel  iqnet.ko sends IIO DMA blocks; datagrams never span two
 *                blocks, block size is a multiple of payload_len,
 *                payload_len <= IQNET_STD_PAYLOAD.
 *   path=pl      the PL streamer (iqnet_pl) sends straight from the packer,
 *                payload_len <= IQNET_MAX_PAYLOAD (jumbo frames need MTU
 *                9000 on the host), UDP source port IQNET_PL_SRC_PORT.
 * Loss on the board (DMA overflow, short/aborted blocks, PL streamer
 * dropping whole payloads) is signalled by a jump in offset (always a
 * multiple of 24), exactly like network loss is signalled by a jump in
 * seq/offset: receivers must treat any offset gap as an overflow.
 * seq == 0 && offset == 0 marks the first datagram of a new stream (START).
 * Receive buffers must hold IQNET_HDR_LEN + IQNET_MAX_PAYLOAD bytes.
 *
 * TX DATA (UDP, host -> board port IQNET_PL_TX_PORT, path=pl only): every
 * datagram is
 *     struct iqnet_tx_hdr (16 bytes, little-endian) + payload_len IQ bytes
 * The byte order is that of RX, but the full scale of CS16 is +-32767
 * (CS12 +-2047, CS8 +-127) and CS12 has no sync bursts: the alignment comes
 * from offset. payload_len is a multiple of 24 (two-channel CS12: 48), at
 * most IQNET_MAX_PAYLOAD. In ADLNS the full scale is that of CS16 and all
 * datagrams of a stream have the same payload_len, whole groups. The zeros
 * of a gap are then decoded like data, and stay close to the last sample
 * at first. seq and offset start at 0 after TXSTART. The PL
 * plays a forward jump in offset as zeros, so the time scale survives loss;
 * a datagram with an offset already passed is dropped. IQNET_TX_F_EOB marks
 * the last datagram of a burst: running dry after it is not an underflow.
 * The datagrams must come from the UDP port given in TXSTART and must not
 * be fragmented; the PL checks the Ethernet FCS, not the UDP checksum.
 *
 * TX STATUS (UDP, board port IQNET_PL_TX_PORT -> host TX port): struct
 * iqnet_tx_status (64 bytes, little-endian) every status period while TX is
 * on. The host keeps
 *     sent - consumed <= capacity - 2 * (payload_len + 64)
 * The fields come from different clock domains, so consumed may briefly be
 * ahead of received. Status datagrams may be lost or reordered: ignore one
 * whose seq is older than the last seen. If the window is closed and the
 * status has not moved for 20 ms (the tail was lost), the host sends one
 * more datagram regardless of the window.
 *
 * CONTROL (TCP, host -> board, port IQNET_CTRL_PORT), ASCII lines ending
 * in '\n':
 *   START <udp_port> <mode> [path=kernel|pl] [payload=<bytes>]
 *         [channels=1|2|3] [decim=1|2|4|8]
 *         [blocks=<n>] [block_size=<bytes>] [gso=<segs>]
 *       mode: cs12 | cs8 | cs16, with path=pl also ad8-b32 | ad6-b32. The
 *       UDP destination IP is the TCP peer.
 *       path: kernel (default, iqnet.ko) or pl (PL streamer; ERR if the
 *       loaded bitstream has none). payload: multiple of 24, default
 *       IQNET_DEFAULT_PAYLOAD; for ad8-b32 and ad6-b32 whole groups, default
 *       the most that IQNET_STD_PAYLOAD holds. blocks/block_size/gso apply to path=kernel
 *       only and are an ERR with path=pl. channels: bit mask of the RX
 *       channels, default 1. decim: decimation in the PL, path=pl only,
 *       default 1.
 *       reply: "OK <payload_len> <block_size>\n" (block_size is 0 for
 *       path=pl) or "ERR <message>\n"
 *   STOP   -> "OK\n"
 *   STATS  -> "STATS datagrams=<n> bytes=<n> blocks=<n> send_errors=<n>
 *              zc_copied=<n> overflows=<n> short_blocks=<n> copy_batches=<n>
 *              inflight=<n> running=<0|1> path=<none|kernel|pl>
 *              linux_frames=<n> linux_drops=<n> fifo_hwm=<bytes>\n"
 *              (one line, key=value, parse tolerantly: unknown keys may be
 *              added later; keys that do not apply to the path are 0)
 *   TXSTART <host_udp_port> <mode> [channels=1|2|3] [interp=1|2|4|8]
 *           [start_level=<bytes>] [status_us=<n>]
 *       host_udp_port: source port of the TX data and destination of the
 *       TX status. channels: bit mask of the TX channels, default 1.
 *       interp: interpolation in the PL, default 1. start_level: FIFO fill
 *       at which playback starts, default half of the FIFO. status_us:
 *       status period, default 200.
 *       reply: "OK <board_udp_port> <fifo_bytes> <max_payload>\n" or
 *       "ERR <message>\n"
 *   TXSTOP  -> "OK\n"
 *   TXSTATS -> "TXSTATS datagrams=<n> bytes=<n> consumed=<n> received=<n>
 *              underflows=<n> underflow_samples=<n> gaps=<n> late=<n>
 *              drops=<n> bad=<n> fill=<n> fifo_bytes=<n>
 *              running=<0|1>\n" (one line, parse tolerantly like STATS)
 *   CAPS    -> "CAPS pl=<0|1> tx=<0|1> decim=<max> interp=<max>
 *              channels=<1|2> adlns=<0|1>\n" (one line; 1 = no decimation
 *              or interpolation in the PL; adlns: the modes ad8-b32 and
 *              ad6-b32, 0 if the key is missing)
 *   The board serves several connections, with one RX and one TX stream in
 *   total ("ERR busy..." otherwise). Closing a TCP connection stops only
 *   what was started from it.
 */
#ifndef IQNET_PROTO_H
#define IQNET_PROTO_H

#ifdef __KERNEL__
#include <linux/types.h>
typedef __u32 iqnet_u32;
typedef __u64 iqnet_u64;
#else
#include <stdint.h>
typedef uint32_t iqnet_u32;
typedef uint64_t iqnet_u64;
#endif

#define IQNET_MAGIC 0x31514e49u /* bytes 'I' 'N' 'Q' '1' on the wire */
#define IQNET_HDR_LEN 16
#define IQNET_BURST 24              /* one CS12 burst = 8 IQ samples */
#define IQNET_STD_PAYLOAD 1440      /* 60 bursts; 16 + 1440 + 8 + 20 <= 1500 */
#define IQNET_MAX_PAYLOAD 8952      /* 373 bursts; 16 + 8952 + 8 + 20 <= 9000 */
#define IQNET_DEFAULT_PAYLOAD 1440
/* whole blocks of all channels: 128 (AD8) or 384 (AD6) samples, half as many with two channels */
#define IQNET_AD8_GROUP 264
#define IQNET_AD6_GROUP 600
#define IQNET_DEFAULT_BLOCK_SIZE (728u * IQNET_DEFAULT_PAYLOAD) /* 1048320 */
#define IQNET_DEFAULT_BLOCKS 16
#define IQNET_MAX_BLOCKS 64         /* kernel limit in iio_dma_buffer_alloc_blocks */
#define IQNET_MAX_GSO 44            /* datagrams per GSO send: 44 * (16 + 1440) = 64064 B */
#define IQNET_CTRL_PORT 30433         /* not 30431: that is iiod (IIOD_PORT) */
#define IQNET_PL_SRC_PORT 30432       /* UDP source port of PL streamer datagrams */
#define IQNET_PL_TX_PORT 30434        /* UDP port of the board for TX data and status */

#define IQNET_TX_MAGIC 0x31544e49u     /* bytes 'I' 'N' 'T' '1' on the wire */
#define IQNET_STATUS_MAGIC 0x31534e49u /* bytes 'I' 'N' 'S' '1' on the wire */
#define IQNET_TX_HDR_LEN 16
#define IQNET_STATUS_LEN 64
/* largest multiple of 48 that fits: payload limit of two-channel CS12 */
#define IQNET_MAX_PAYLOAD_CS12_2CH 8928

#define IQNET_TX_OFFSET_MASK ((1ull << 48) - 1)
#define IQNET_TX_F_EOB (1ull << 48) /* last datagram of a transmission burst */

struct iqnet_hdr {
	iqnet_u32 magic;  /* IQNET_MAGIC */
	iqnet_u32 seq;    /* datagram counter since START, starts at 0 */
	iqnet_u64 offset; /* stream byte offset of the first payload byte since START */
};

struct iqnet_tx_hdr {
	iqnet_u32 magic;  /* IQNET_TX_MAGIC */
	iqnet_u32 seq;    /* datagram counter since TXSTART, starts at 0; diagnostics only */
	iqnet_u64 offset; /* [47:0] byte offset of the first IQ byte, [63:48] IQNET_TX_F_* */
};

struct iqnet_tx_status {
	iqnet_u32 magic;             /* IQNET_STATUS_MAGIC */
	iqnet_u32 seq;
	iqnet_u64 consumed;          /* offset of the next byte the PL will play */
	iqnet_u64 received;          /* end of the last accepted datagram */
	iqnet_u32 fill;              /* bytes in the FIFO */
	iqnet_u32 underflows;
	iqnet_u32 gaps;
	iqnet_u32 late;
	iqnet_u32 drops;
	iqnet_u32 bad;
	iqnet_u32 capacity;          /* FIFO size in bytes (262144) */
	iqnet_u32 state;             /* IQNET_STATUS_S_* */
	iqnet_u64 underflow_samples; /* zero samples played because of underflows */
};

#define IQNET_STATUS_S_RUN (1u << 0) /* the player is running */

#endif /* IQNET_PROTO_H */
