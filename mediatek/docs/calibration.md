# The card's own values

The A-die values that the vendor firmware sets on each channel differ from card to card. With those of another card the
frequency can be wrong, without a message. So the driver has none compiled in: it loads them from a file that was made on
the card itself, and without a right one SDR mode doesn't start. `driver/sdr_tables.h` and `sdr_tables_mt7961.h` are not
built in any more; they stay as the source of the register lists in `driver/sdr_cal.c`, and for the scripts in `evidence/`.

## Making the file

1. Read every channel with the vendor firmware: `tools/adie_scan.sh`, with the readback build. It only receives.
2. Write a file in the format below, by the rules of `tools/gen_tables.py`: a register belongs to the file if it is in the
   list of `sdr_cal.c`, differs between channels, and doesn't move between the two readings of a channel. Two rules more:
   - The ten registers of words 10 to 19 below have to be the same in all readings. If not, make no file: scan again.
   - If channels are missing, take every register of the list that didn't move. Whether it differs on the missing ones isn't
     known, and `gen_tables.py` would leave it out: on one MT7922, 24 of 325 registers were left with 2.4 GHz alone.

There is no tool for step 2 in this repository yet. A card needs this once, not at each start.

The file holds the card's MAC address: don't publish it.

## Name and format

`/lib/firmware/mt7921_sdr/<PCI address>.bin`, for example `mt7921_sdr/0000:02:00.0.bin`. Little-endian words of 32 bits:

| Words | Content |
|:--|:--|
| 0, 1 | `WSDR`, `CARD` |
| 2 | Version, 2 |
| 3 | Size of the file in bytes |
| 4 | CRC-32 (as in Ethernet) of everything after this word |
| 5 | Chip as the driver reads it: `0x7922` or `0x7961` |
| 6, 7 | PCI device and vendor, subsystem device and vendor: `device << 16 \| vendor` |
| 8, 9 | MAC address: first two bytes, last four |
| 10 to 19 | Values of `0/fc8`, `1/fc8`, `0/fc0`, `1/fc0`, `0/e00`, `1/e00`, `0/e20`, `1/e20`, `0/e40`, `1/e40` (port/address) |
| 20 | Number of bands |

Then for each band, in the order 2.4, 5, 6 GHz:

| Words | Content |
|:--|:--|
| 4 | Band (0, 1, 2), channels C, registers with one value for the band N, registers with a value for each channel M |
| C | Channels in MHz |
| 2 N | Register and value |
| M | Registers |
| M x C | Values: all channels of the first register, then of the next |

A register is `port << 12 | address`.

## What the driver checks

Before it loads its program: size (at most 256 KiB), version, checksum, chip, PCI IDs, the MAC address against the parameter
`sdr_cards` (`PCI=MAC[,PCI=MAC...]`, which `tools/sdr-up.sh` takes from the vendor firmware just before), the bands and
their channels, and that only registers of its lists are there, the same ones in each band. 2.4 GHz has to be there. A 5 or
6 GHz band can be missing or have fewer channels: the driver then doesn't offer what is more than 120 MHz from a channel.

When the program runs, before the first write to the A-die: the ten registers of words 10 to 19. They are the same on every
channel, and in SDR mode as with the vendor firmware (one MT7922, after a change from it, and after another start from SDR mode).
All ten differ between the two MT7922 that are known, six of them between this repository's MT7922 and MT7921. Two cards of one
batch were never compared, nor was a cold start in SDR mode tried.

If something is wrong, the kernel log has `sdr: SDR mode not started:` and the reason. That is before `/dev/mt7921_sdr` and
the timer for the samples are there, so nothing has to be taken back.

**"the card differs from its calibration file"** means one of the ten registers reads differently: it is another card, or the
card is in a state that the scan didn't see, for example after a cold start or at another temperature. Load the vendor firmware
and scan again. If the new file is taken, all is well. If it is refused as well, it isn't another card: the registers read
differently in SDR mode than with the vendor firmware, and more scans won't help.

## What changes against the compiled tables

With the same readings the driver writes the same, with one exception: between 5815 and 5925 MHz the MT7922's VCO band code
went towards 1686 at 5955 MHz, a fixed number of this repository's card. Now it goes towards the card's own.

The transmitter's values (`sdr_tx_cal` in `sdr_stream.c`) are still those of one card. If the file has fewer channels, those
in `sdr_tx_mhz` can get the values of a neighbour: don't transmit with such a file.
