# iqnet_tx

Host-side test transmitter for the iqnet UDP IQ stream: sends a tone, a counting
pattern or a file to the board, where the PL plays the datagrams through the DAC
(no CPU of the board touches the samples). It needs a bitstream with the TX
direction (`CAPS` of `iqnetd` says `tx=1`) and a 1000/full link.

The wire format, the flow control and the control protocol are defined in
`package/iqnet-kmod/src/iqnet_proto.h`. The Makefile adds that directory with
`-I`.

**This transmits.** Set the LO, the gain and the sample rate first (SoapySDR or
libiio), and connect a load, an attenuator or an antenna you may use.

## Build

    make            # cc -O2 -std=gnu11 -Wall -Wextra ... -lm
    ./iqnet_tx --help

## Usage

    ./iqnet_tx -m cs16 -s 10                       # tone at rate/64, half scale
    ./iqnet_tx -m cs12 -c 3 -l 8928 -F 0.1,-0.05   # both channels, jumbo frames
    ./iqnet_tx -m cs8 -i 8 -f capture.cs8 -L -s 0  # file in a loop, x8 in the PL
    ./iqnet_tx -w pattern -m cs16                  # pattern of iqcmp.py gen

| option | default | meaning |
|--------|---------|---------|
| `-H`, `--host` | 10.10.11.20 | board address |
| `-p`, `--port` | 30434 | local UDP port, source of the data and destination of the status; 0 = any free port |
| `-P`, `--ctrl-port` | 30433 | board TCP control port |
| `-m`, `--mode` | cs16 | `cs16` (4 B/IQ, full scale 32767), `cs12` (3 B/IQ, 2047) or `cs8` (2 B/IQ, 127) |
| `-c`, `--channels` | 1 | 1 = first, 2 = second, 3 = both, interleaved |
| `-i`, `--interp` | 1 | interpolation in the PL: 1, 2, 4, 8. The DAC runs at this multiple of the rate sent. |
| `-l`, `--payload` | 1440 | IQ bytes per datagram, a multiple of 24 (48 for `cs12` with both channels), at most 8952. Above 1456 the host needs jumbo frames; the tool never sends fragments, the PL would not take them. |
| `-s`, `--seconds` | 10 | run time; 0 = until Ctrl+C. With `-f` the default is the whole file. |
| `-w`, `--wave` | tone | `tone`, or `pattern`: the unique (I, Q) pairs of `iqcmp.py gen` for bit-exact loopback checks, the second channel carries the complement |
| `-F`, `--freq` | 1/64 | tone frequency in cycles per sample, -0.5..0.5; `F,F2` sets the second channel, which otherwise gets `-F` |
| `-a`, `--amplitude` | 0.5 | tone amplitude, part of the full scale |
| `-f`, `--file` | | bytes of the wire format, sent as they are (`-` = stdin). The last datagram is padded with zeros. |
| `-L`, `--loop` | | start the file over at its end |
| `-b`, `--start-level` | half the FIFO | `start_level=` in TXSTART, bytes |
| `-u`, `--status-us` | 200 | `status_us=` in TXSTART |
| `--drop` | 0 | percent of the datagrams that are not sent, to test the handling of loss. The last one is always sent. |
| `--seed` | 1 | seed of `--drop` |
| `-v`, `--verbose` | | log the control traffic |

CS12 files captured with `iqnet_rx` contain sync bursts; the PL would play them as
samples.

## What it does

1. Connects to TCP `board:30433`, binds the UDP socket to the address of that
   connection and sends `TXSTART <port> <mode> channels= interp= ...`.
2. Sends datagrams as long as `sent - consumed <= capacity - 2 * (payload + 64)`.
   `consumed` comes from the status datagrams of the board, so the sample clock of
   the DAC sets the pace. When the window is closed and nothing has moved for
   20 ms (the end of the window was lost), it sends one more datagram.
3. Marks the last datagram with EOB, waits until the board has played everything
   (and sends that datagram again if it was lost), prints `TXSTATS`, sends
   `TXSTOP`.

Once per second it prints the rate sent, the rate played (samples per channel
before interpolation) and the counters of the board.

The FIFO of the board holds 256 KiB, which is 2.2 ms at 118 MB/s. A host that does
not run the tool for that long causes an underflow. The tool asks for real-time
priority, which needs root or `CAP_SYS_NICE` (`-v` says if it was refused).

## Bit-exact check without RF

In the digital loopback of the AD9361 (`loopback = 1`) the samples come back
through the receiver. Every sample of `-w pattern` tells its own number, so one
capture is enough to find lost or altered ones:

    iio_attr -u ip:10.10.11.20 -D ad9361-phy loopback 1
    ./iqnet_tx -m cs16 -w pattern -s 20 &
    ../iqnet_rx/iqnet_rx -T pl -m cs16 -s 1 -o loop.bin
    ../iqnet_rx/iqcmp.py check loop.bin --mode cs16
    iio_attr -u ip:10.10.11.20 -D ad9361-phy loopback 0

The transmitter still radiates meanwhile; turn `hardwaregain` of the outputs down.

## Exit status

| status | meaning |
|--------|---------|
| 0 | everything was sent and played without loss (with `--drop`: without any other loss) |
| 1 | setup or control error, or the file could not be read |
| 2 | bad arguments |
| 3 | transmission completed with underflows, gaps, late, dropped, bad or lost datagrams, or its end was not confirmed |
| 130 | second Ctrl+C |

## Test without a board

`make -C ../../package/iqnetd/test check` runs the real `iqnetd` on a simulated
board with a model of the PL transmitter, and `iqnet_tx` against it.
