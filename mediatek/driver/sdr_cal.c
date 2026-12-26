// SPDX-License-Identifier: BSD-3-Clause-Clear
/* The lists of registers and the limits of the bands come from sdr_tables.h, sdr_tables_mt7961.h and sdr_rf.c,
 * Copyright (c) 2026 unstablerobotgf */
/* MT7922 / MT7921 SDR mode: this card's A-die values, from a file that was made on it (docs/calibration.md). There are none in the
 * driver, so without a right file SDR mode does not start.
 *
 * The file is a row of little-endian 32-bit words:
 *   "WSDR", "CARD", version, size in bytes, CRC-32 of everything after this word,
 *   chip (mt76_chip()), PCI device << 16 | vendor, subsystem device << 16 | vendor, MAC address (first two bytes, last four),
 *   the values of sdr_cal_card_regs[], number of bands, and for each band, in the order 2.4, 5 and 6 GHz:
 *     band (0, 1, 2), channels, registers with one value for the band, registers with one value for each channel,
 *     MHz of each channel, { register, value } of the first kind, register of the second kind, and their values, all channels
 *     of the first register first.
 * A register is port << 12 | address, as in the command of the A-die bridge. */

#include <linux/crc32.h>
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/hex.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include "sdr_internal.h"

#define SDR_CAL_MAGIC0		0x52445357	/* "WSDR" */
#define SDR_CAL_MAGIC1		0x44524143	/* "CARD" */
#define SDR_CAL_VERSION		2
#define SDR_CAL_HEAD		21		/* words before the first band */
#define SDR_CAL_BAND_HEAD	4
#define SDR_CAL_MAX_SIZE	SZ_256K		/* 62 channels with every register for each of them are 88 KiB */
#define SDR_CAL_MAX_CHANNELS	25		/* 5 GHz */

enum { SDR_H_MAGIC0, SDR_H_MAGIC1, SDR_H_VERSION, SDR_H_SIZE, SDR_H_CRC, SDR_H_CHIP, SDR_H_PCI, SDR_H_SUBSYSTEM, SDR_H_MAC_HI,
       SDR_H_MAC_LO, SDR_H_CARD, SDR_H_BANDS = SDR_H_CARD + SDR_CAL_CARD_REGS };

/* What tells cards apart, port << 12 | address: the same on every channel and in SDR mode. All ten differ between the two MT7922
 * that are known, six of them between this repository's MT7922 and MT7921. Nothing in the driver writes them. */
static const u16 sdr_cal_card_regs[SDR_CAL_CARD_REGS] = {
	0x0fc8, 0x1fc8, 0x0fc0, 0x1fc0, 0x0e00, 0x1e00, 0x0e20, 0x1e20, 0x0e40, 0x1e40,
};

/* The only registers a file may write: port << 12 | address, ascending. Those that differed between channels on this repository's
 * MT7922 or on a second one. */
static const u16 sdr_cal_regs_mt7922[] = {
	0x0100, 0x0160, 0x0360, 0x0414, 0x0418, 0x041c, 0x0420, 0x0424, 0x0428, 0x042c, 0x0430, 0x0434, 0x0438,
	0x043c, 0x0440, 0x0444, 0x0448, 0x044c, 0x0450, 0x049c, 0x04a0, 0x04a4, 0x04a8, 0x04ac, 0x04b0, 0x04b4,
	0x04b8, 0x04bc, 0x04c0, 0x04c4, 0x04c8, 0x04cc, 0x04d0, 0x04d4, 0x04d8, 0x04f8, 0x05ec, 0x05fc, 0x0610,
	0x0614, 0x0618, 0x061c, 0x0620, 0x0728, 0x072c, 0x0730, 0x0734, 0x07d0, 0x07d4, 0x0800, 0x0804, 0x0808,
	0x080c, 0x0810, 0x0814, 0x0818, 0x081c, 0x0820, 0x0824, 0x0828, 0x082c, 0x0888, 0x088c, 0x0890, 0x0894,
	0x0898, 0x089c, 0x08a0, 0x08a4, 0x08a8, 0x08ac, 0x08b0, 0x08b4, 0x08b8, 0x08bc, 0x08c0, 0x08c4, 0x08c8,
	0x08cc, 0x08d0, 0x08d4, 0x08d8, 0x08dc, 0x08e0, 0x08e4, 0x09a0, 0x09a4, 0x09a8, 0x09b8, 0x09bc, 0x09e0,
	0x09e4, 0x09e8, 0x09ec, 0x0bb0, 0x0bb4, 0x0bbc, 0x0bc0, 0x0bc4, 0x0bc8, 0x0bd8, 0x0bf0, 0x0bf8, 0x0c18,
	0x0c20, 0x0c3c, 0x0d60, 0x0da0, 0x0dd0, 0x0dd8, 0x0ddc, 0x0e50, 0x0e54, 0x0e58, 0x0e5c, 0x0e60, 0x0e64,
	0x0e68, 0x0e6c, 0x0e70, 0x0e74, 0x0e78, 0x0e7c, 0x0e80, 0x0e84, 0x0e88, 0x0e8c, 0x0f60, 0x0f64, 0x0f68,
	0x0f6c, 0x0f70, 0x0f74, 0x0f78, 0x0f7c, 0x0f80, 0x0f84, 0x0f88, 0x0f8c, 0x0f90, 0x0f94, 0x0f98, 0x0f9c,
	0x0fa8, 0x0fc4, 0x10bc, 0x10e4, 0x10f0, 0x1100, 0x1160, 0x1190, 0x1360, 0x1414, 0x1418, 0x141c, 0x1420,
	0x1424, 0x1428, 0x142c, 0x1430, 0x1434, 0x1438, 0x143c, 0x1440, 0x1444, 0x1448, 0x144c, 0x1450, 0x149c,
	0x14a0, 0x14a4, 0x14a8, 0x14ac, 0x14b0, 0x14b4, 0x14b8, 0x14bc, 0x14c0, 0x14c4, 0x14c8, 0x14cc, 0x14d0,
	0x14d4, 0x14d8, 0x14f8, 0x15ec, 0x15fc, 0x1610, 0x1614, 0x1618, 0x161c, 0x1620, 0x1728, 0x172c, 0x1730,
	0x1734, 0x17d0, 0x17d4, 0x1800, 0x1804, 0x1808, 0x180c, 0x1810, 0x1814, 0x1818, 0x181c, 0x1820, 0x1824,
	0x1828, 0x182c, 0x1830, 0x1834, 0x1838, 0x1888, 0x188c, 0x1890, 0x1894, 0x1898, 0x189c, 0x18a0, 0x18a4,
	0x18a8, 0x18ac, 0x18b0, 0x18b4, 0x18b8, 0x18bc, 0x18c0, 0x18c4, 0x18c8, 0x18cc, 0x18d0, 0x18d4, 0x18d8,
	0x18dc, 0x18e0, 0x18e4, 0x19a0, 0x19a4, 0x19a8, 0x19b8, 0x19bc, 0x19c0, 0x19e0, 0x19e4, 0x19e8, 0x19ec,
	0x1a1c, 0x1bb4, 0x1bbc, 0x1bc0, 0x1bc4, 0x1bd4, 0x1bd8, 0x1c00, 0x1c04, 0x1c08, 0x1c0c, 0x1c10, 0x1c18,
	0x1c20, 0x1c38, 0x1c3c, 0x1c54, 0x1c64, 0x1c70, 0x1c78, 0x1cc8, 0x1d04, 0x1d08, 0x1d0c, 0x1d10, 0x1d48,
	0x1d60, 0x1d64, 0x1d6c, 0x1d70, 0x1d74, 0x1d78, 0x1d90, 0x1d94, 0x1d98, 0x1d9c, 0x1da0, 0x1da8, 0x1db0,
	0x1db4, 0x1db8, 0x1dbc, 0x1dd0, 0x1dd4, 0x1dd8, 0x1ddc, 0x1e50, 0x1e54, 0x1e58, 0x1e5c, 0x1e60, 0x1e64,
	0x1e68, 0x1e6c, 0x1e70, 0x1e74, 0x1e78, 0x1e7c, 0x1e80, 0x1e84, 0x1e88, 0x1e8c, 0x1f60, 0x1f64, 0x1f68,
	0x1f6c, 0x1f70, 0x1f74, 0x1f78, 0x1f7c, 0x1f80, 0x1f84, 0x1f88, 0x1f8c, 0x1f90, 0x1f94, 0x1f98, 0x1f9c,
	0x1fa8, 0x1fc4,
};

/* The same for the ones that only 6 GHz changes. On 2.4 and 5 GHz they would override chain 1's forced gain (FINDINGS "6 GHz"). */
static const u16 sdr_cal_regs_mt7922_6g[] = {
	0x00ec, 0x056c, 0x0570, 0x0574, 0x0578, 0x057c, 0x0580, 0x0588, 0x058c, 0x0600, 0x0bf4, 0x0fcc, 0x0fd4,
	0x10ec, 0x156c, 0x1570, 0x1574, 0x1578, 0x157c, 0x1588, 0x158c, 0x1bec, 0x1bf4, 0x1c1c, 0x1d7c, 0x1fcc,
	0x1fd4,
};

/* On this repository's MT7921 */
static const u16 sdr_cal_regs_mt7961[] = {
	0x00bc, 0x0160, 0x0190, 0x027c, 0x0360, 0x0384, 0x0388, 0x038c, 0x0390, 0x0394, 0x0398, 0x039c, 0x03d4,
	0x03d8, 0x03dc, 0x03e0, 0x03e4, 0x03e8, 0x03ec, 0x03f0, 0x03f4, 0x03f8, 0x03fc, 0x0400, 0x0404, 0x0408,
	0x040c, 0x0410, 0x045c, 0x0460, 0x0464, 0x0468, 0x046c, 0x0470, 0x0474, 0x0478, 0x047c, 0x0480, 0x0484,
	0x0488, 0x048c, 0x0490, 0x0494, 0x0498, 0x04f8, 0x05ec, 0x05f0, 0x05f4, 0x05fc, 0x0610, 0x0614, 0x0618,
	0x061c, 0x0620, 0x0784, 0x0788, 0x078c, 0x0790, 0x07dc, 0x07e0, 0x08e8, 0x08ec, 0x08f0, 0x08f4, 0x08f8,
	0x08fc, 0x0900, 0x0904, 0x0908, 0x090c, 0x0910, 0x0914, 0x0940, 0x0a30, 0x0a34, 0x0a38, 0x0a40, 0x0a44,
	0x0a48, 0x0a58, 0x0a5c, 0x0a60, 0x0a80, 0x0a84, 0x0a88, 0x0a8c, 0x0b40, 0x0b44, 0x0b48, 0x0b4c, 0x0b50,
	0x0b54, 0x0b58, 0x0b5c, 0x0b60, 0x0b64, 0x0b68, 0x0b6c, 0x0b70, 0x0b74, 0x0b78, 0x0b7c, 0x0b80, 0x0b84,
	0x0b88, 0x0b8c, 0x0b90, 0x0b94, 0x0b98, 0x0b9c, 0x0bc0, 0x0bc4, 0x0bf8, 0x0c00, 0x0c0c, 0x0c94, 0x0ca4,
	0x0cb0, 0x0cb8, 0x0cc8, 0x0d04, 0x0d08, 0x0d0c, 0x0d10, 0x0d60, 0x0d64, 0x0d6c, 0x0e90, 0x0e94, 0x0e98,
	0x0e9c, 0x0ea0, 0x0ea4, 0x0ea8, 0x0eac, 0x0eb0, 0x0eb4, 0x0eb8, 0x0ebc, 0x0ec0, 0x0ec4, 0x0ec8, 0x0ecc,
	0x0f20, 0x0f24, 0x0f28, 0x0f2c, 0x0f30, 0x0f34, 0x0f38, 0x0f3c, 0x0f40, 0x0f44, 0x0f48, 0x0f4c, 0x0f50,
	0x0f54, 0x0f58, 0x0f5c, 0x0fa8, 0x0fc4, 0x1160, 0x127c, 0x1360, 0x1384, 0x1388, 0x138c, 0x1390, 0x1394,
	0x1398, 0x139c, 0x13d4, 0x13d8, 0x13dc, 0x13e0, 0x13e4, 0x13e8, 0x13ec, 0x13f0, 0x13f4, 0x13f8, 0x13fc,
	0x1400, 0x1404, 0x1408, 0x140c, 0x1410, 0x145c, 0x1460, 0x1464, 0x1468, 0x146c, 0x1470, 0x1474, 0x1478,
	0x147c, 0x1480, 0x1484, 0x1488, 0x148c, 0x1490, 0x1494, 0x1498, 0x14f8, 0x15ec, 0x15f0, 0x15f4, 0x15fc,
	0x1610, 0x1614, 0x1618, 0x161c, 0x1620, 0x1784, 0x1788, 0x178c, 0x1790, 0x17dc, 0x17e0, 0x18e8, 0x18ec,
	0x18f0, 0x18f4, 0x18f8, 0x18fc, 0x1900, 0x1904, 0x1908, 0x190c, 0x1910, 0x1914, 0x1940, 0x1a30, 0x1a34,
	0x1a38, 0x1a40, 0x1a44, 0x1a48, 0x1a58, 0x1a5c, 0x1a60, 0x1a80, 0x1a84, 0x1a88, 0x1a8c, 0x1aa0, 0x1aa4,
	0x1ab8, 0x1abc, 0x1ac0, 0x1b40, 0x1b44, 0x1b48, 0x1b4c, 0x1b50, 0x1b54, 0x1b58, 0x1b5c, 0x1b60, 0x1b64,
	0x1b68, 0x1b6c, 0x1b70, 0x1b74, 0x1b78, 0x1b7c, 0x1b80, 0x1b84, 0x1b88, 0x1b8c, 0x1b90, 0x1b94, 0x1b98,
	0x1b9c, 0x1bb0, 0x1bb4, 0x1bbc, 0x1bc0, 0x1bc4, 0x1bf8, 0x1d60, 0x1e90, 0x1e94, 0x1e98, 0x1e9c, 0x1ea0,
	0x1ea4, 0x1ea8, 0x1eac, 0x1eb0, 0x1eb4, 0x1eb8, 0x1ebc, 0x1ec0, 0x1ec4, 0x1ec8, 0x1ecc, 0x1f20, 0x1f24,
	0x1f28, 0x1f2c, 0x1f30, 0x1f34, 0x1f38, 0x1f3c, 0x1f40, 0x1f44, 0x1f48, 0x1f4c, 0x1f50, 0x1f54, 0x1f58,
	0x1f5c, 0x1fa8, 0x1fc4,
};

#define SDR_CAL_MAX_REGS	(ARRAY_SIZE(sdr_cal_regs_mt7922) + ARRAY_SIZE(sdr_cal_regs_mt7922_6g))

/* What is the same for every card. The channels are those that the vendor firmware sets up. */
static const struct sdr_cal_plan {
	const char *name;
	u64 lo, hi;
	u32 word_den, cal_num, cal_den;
	u16 first_mhz, last_mhz;
} sdr_cal_plans[] = {
	{ "2g", 2390000000ULL, 2500000000ULL, 60000000, 1, 125000, 2412, 2472 },
	{ "5g", 5150000000ULL, 5924999999ULL, 100000000, 3, 625000, 5180, SDR_5G_UPPER_MHZ },
	{ "6g", 5925000000ULL, 6440000000ULL, 100000000, 3, 625000, SDR_6G_FIRST_MHZ, 6415 },
};
#define SDR_CAL_MT7961_BANDS	2		/* no 6 GHz */
#define SDR_CAL_MT7961_5G_HI	5945000000ULL

static char *sdr_cards = "";
module_param(sdr_cards, charp, 0400);
MODULE_PARM_DESC(sdr_cards, "SDR mode: which card is where, as read with the vendor firmware just before: PCI=MAC[,PCI=MAC...]");

/* Which registers a band of the file has, by port << 12 | address */
#define SDR_CAL_REG_BITS	0x2000
struct sdr_cal_seen {
	DECLARE_BITMAP(regs, SDR_CAL_REG_BITS);
};

struct sdr_cal_file {
	const u8 *data;
	u32 words, pos;
};

static u32 sdr_cal_word(const struct sdr_cal_file *f, u32 i)
{
	return get_unaligned_le32(f->data + 4 * i);
}

/* The caller has made sure that there is one more. */
static u32 sdr_cal_next(struct sdr_cal_file *f)
{
	return sdr_cal_word(f, f->pos++);
}

static bool sdr_cal_listed(const u16 *list, int n, u32 reg)
{
	int i;

	for (i = 0; i < n; i++)
		if (list[i] == reg)
			return true;
	return false;
}

/* The next register of the file, if it may be written in this band and wasn't there before. */
static bool sdr_cal_reg(struct mt7921_sdr *s, struct sdr_cal_file *f, int band, struct sdr_cal_seen *seen, u8 *port, u16 *addr)
{
	u32 reg = sdr_cal_next(f);
	bool ok;

	if (s->chip->mt7961)
		ok = sdr_cal_listed(sdr_cal_regs_mt7961, ARRAY_SIZE(sdr_cal_regs_mt7961), reg);
	else
		ok = sdr_cal_listed(sdr_cal_regs_mt7922, ARRAY_SIZE(sdr_cal_regs_mt7922), reg) ||
		     (band == SDR_BAND_6G &&
		      sdr_cal_listed(sdr_cal_regs_mt7922_6g, ARRAY_SIZE(sdr_cal_regs_mt7922_6g), reg));
	if (!ok || __test_and_set_bit(reg, seen->regs))		/* a listed one is below SDR_CAL_REG_BITS */
		return false;
	*port = reg >> 12;
	*addr = reg & 0xfff;
	return true;
}

/* Is there a value for each channel? */
static bool sdr_cal_has(const struct sdr_band *bd, u8 port, u16 addr)
{
	int i;

	for (i = 0; i < bd->nreg; i++)
		if (bd->reg[i].port == port && bd->reg[i].addr == addr)
			return true;
	return false;
}

/* One band of the file, behind band LAST. Returns 0, -ENOMEM, or -EINVAL with the reason in WHY. */
static int sdr_cal_band(struct mt7921_sdr *s, struct sdr_cal_file *f, struct sdr_band *bands, int *last, struct sdr_cal_seen *seen,
			const char **why)
{
	struct device *d = s->dev->mt76.dev;
	u32 b, nch, nband, nreg, i;
	const struct sdr_cal_plan *plan;
	struct sdr_band *bd;
	struct sdr_rfv *band;
	struct sdr_rfr *reg;
	u16 *mhz;
	u32 *val;

	*why = "it ends too early";
	if (f->words - f->pos < SDR_CAL_BAND_HEAD)
		return -EINVAL;
	b = sdr_cal_next(f);
	nch = sdr_cal_next(f);
	nband = sdr_cal_next(f);
	nreg = sdr_cal_next(f);
	*why = "a band is unknown, twice there or in the wrong place";
	if (b >= s->nbands || (int)b <= *last)
		return -EINVAL;
	*last = b;
	/* at least two channels: the driver interpolates between them */
	*why = "wrong number of channels or registers";
	if (nch < 2 || nch > SDR_CAL_MAX_CHANNELS || nband > SDR_CAL_MAX_REGS || nreg > SDR_CAL_MAX_REGS)
		return -EINVAL;
	*why = "it ends too early";
	if (f->words - f->pos < nch + 2 * nband + nreg + nreg * nch)	/* no overflow: all three are small */
		return -EINVAL;

	mhz = devm_kcalloc(d, nch, sizeof(*mhz), GFP_KERNEL);
	band = devm_kcalloc(d, nband, sizeof(*band), GFP_KERNEL);
	reg = devm_kcalloc(d, nreg, sizeof(*reg), GFP_KERNEL);
	val = devm_kcalloc(d, nreg * nch, sizeof(*val), GFP_KERNEL);
	if (!mhz || !band || !reg || !val)
		return -ENOMEM;

	plan = &sdr_cal_plans[b];
	seen = &seen[b];
	*why = "a channel is outside its band or not in order";
	for (i = 0; i < nch; i++) {
		u32 v = sdr_cal_next(f);

		if (v < plan->first_mhz || v > plan->last_mhz || (i && v <= mhz[i - 1]))
			return -EINVAL;
		mhz[i] = v;
	}
	*why = "a register is not one that this band may write, or twice there";
	for (i = 0; i < nband; i++) {
		if (!sdr_cal_reg(s, f, b, seen, &band[i].port, &band[i].addr))
			return -EINVAL;
		band[i].val = sdr_cal_next(f);
	}
	for (i = 0; i < nreg; i++)
		if (!sdr_cal_reg(s, f, b, seen, &reg[i].port, &reg[i].addr))
			return -EINVAL;
	for (i = 0; i < nreg * nch; i++)
		val[i] = sdr_cal_next(f);

	bd = &bands[b];
	bd->mhz = mhz;
	bd->nch = nch;
	bd->band = band;
	bd->nband = nband;
	bd->reg = reg;
	bd->nreg = nreg;
	bd->val = val;
	if (s->chip->mt7961)		/* calibrates its VCO at every tune */
		return 0;
	*why = "a band has no VCO codes for its channels";
	if (!sdr_cal_has(bd, 1, 0xc04) || !sdr_cal_has(bd, 1, 0xc08))
		return -EINVAL;
	*why = "5 GHz has fewer than two channels on its lower VCO";
	if (b == SDR_BAND_5G && mhz[1] >= SDR_5G_UPPER_MHZ)
		return -EINVAL;
	return 0;
}

/* The MAC address that the caller of insmod has read from the card in this slot */
static bool sdr_cal_card(const char *slot, u8 *mac)
{
	const char *p = sdr_cards;
	size_t n = strlen(slot);

	while (p && *p) {
		if (!strncmp(p, slot, n) && p[n] == '=' && mac_pton(p + n + 1, mac)) {
			char end = p[n + 1 + 17];	/* mac_pton() has seen 17 characters */

			return !end || end == ',' || end == '\n';
		}
		p = strchr(p, ',');
		if (p)
			p++;
	}
	return false;
}

/* SEEN: one for each band, empty. Returns as sdr_cal_band(). */
static int sdr_cal_parse(struct mt7921_sdr *s, struct sdr_cal_file *f, size_t size, const u8 *mac, struct sdr_band *bands,
			 struct sdr_cal_seen *seen, const char **why)
{
	struct pci_dev *pdev = to_pci_dev(s->dev->mt76.dev);
	int i, n, ret, last = -1;

	*why = "it is too big";
	if (size > SDR_CAL_MAX_SIZE)
		return -EINVAL;
	*why = "it is cut off or no calibration file";
	if (size < 4 * SDR_CAL_HEAD || size % 4 || sdr_cal_word(f, SDR_H_MAGIC0) != SDR_CAL_MAGIC0 ||
	    sdr_cal_word(f, SDR_H_MAGIC1) != SDR_CAL_MAGIC1)
		return -EINVAL;
	*why = "it has another version, scan the card again";
	if (sdr_cal_word(f, SDR_H_VERSION) != SDR_CAL_VERSION)
		return -EINVAL;
	*why = "it is cut off or damaged";
	if (sdr_cal_word(f, SDR_H_SIZE) != size ||
	    sdr_cal_word(f, SDR_H_CRC) != ~crc32_le(~0u, f->data + 4 * (SDR_H_CRC + 1), size - 4 * (SDR_H_CRC + 1)))
		return -EINVAL;
	*why = "it is for another chip";
	if (sdr_cal_word(f, SDR_H_CHIP) != s->chip->id)
		return -EINVAL;
	*why = "it is for another model of card";
	if (sdr_cal_word(f, SDR_H_PCI) != ((u32)pdev->device << 16 | pdev->vendor) ||
	    sdr_cal_word(f, SDR_H_SUBSYSTEM) != ((u32)pdev->subsystem_device << 16 | pdev->subsystem_vendor))
		return -EINVAL;
	*why = "it is for another card";
	if (sdr_cal_word(f, SDR_H_MAC_HI) != get_unaligned_be16(mac) || sdr_cal_word(f, SDR_H_MAC_LO) != get_unaligned_be32(mac + 2))
		return -EINVAL;

	*why = "wrong number of bands";
	n = sdr_cal_word(f, SDR_H_BANDS);
	if (n < 1 || n > s->nbands)
		return -EINVAL;
	f->pos = SDR_CAL_HEAD;
	for (i = 0; i < n; i++) {
		ret = sdr_cal_band(s, f, bands, &last, seen, why);
		if (ret)
			return ret;
	}
	*why = "there is more behind its end";
	if (f->pos != f->words)
		return -EINVAL;
	*why = "it has no 2.4 GHz, where SDR mode starts";
	if (!bands[SDR_BAND_2G].nch)
		return -EINVAL;
	/* a band writes every register that another one has set; the ones that only 6 GHz has are put back when it is left */
	*why = "a register is missing in one of the bands";
	if (bands[SDR_BAND_5G].nch && !bitmap_equal(seen[SDR_BAND_2G].regs, seen[SDR_BAND_5G].regs, SDR_CAL_REG_BITS))
		return -EINVAL;
	if (s->nbands > SDR_BAND_6G && bands[SDR_BAND_6G].nch &&
	    !bitmap_subset(seen[SDR_BAND_2G].regs, seen[SDR_BAND_6G].regs, SDR_CAL_REG_BITS))
		return -EINVAL;
	return 0;
}

/* Read the file of this card and set s->bands. Before anything is written to the card. The tables of a file that is refused here are
 * freed at once. All others belong to the device and stay until the driver is unbound, also if the start fails later, for example in
 * sdr_cal_check_card(): it runs after the probe, once. There is no MODULE_FIRMWARE(): the name has the place of the card, and the
 * file is made on the target and never part of a package. */
int sdr_cal_load(struct mt7921_sdr *s)
{
	struct device *d = s->dev->mt76.dev;
	const char *slot = pci_name(to_pci_dev(d)), *why = NULL;
	const struct firmware *fw;
	struct sdr_cal_file f = {};
	struct sdr_cal_seen *seen;
	struct sdr_band *bands;
	void *group;
	char name[64];
	u8 mac[6];
	int i, ret;

	s->nbands = s->chip->mt7961 ? SDR_CAL_MT7961_BANDS : ARRAY_SIZE(sdr_cal_plans);
	if (!sdr_cal_card(slot, mac)) {
		dev_err(d, "sdr: SDR mode not started: the parameter sdr_cards has no MAC address for %s\n", slot);
		return -EINVAL;
	}
	snprintf(name, sizeof(name), "mt7921_sdr/%s.bin", slot);
	/* direct: a missing file is not asked for in user space, which could take a minute */
	ret = request_firmware_direct(&fw, name, d);
	if (ret) {
		dev_err(d, "sdr: SDR mode not started: no calibration file %s of this card (%d)\n", name, ret);
		return ret;
	}
	seen = kcalloc(s->nbands, sizeof(*seen), GFP_KERNEL);
	group = devres_open_group(d, NULL, GFP_KERNEL);
	bands = group ? devm_kcalloc(d, s->nbands, sizeof(*bands), GFP_KERNEL) : NULL;
	if (!bands || !seen) {
		ret = -ENOMEM;
		goto out;
	}
	/* A band that the file doesn't have stays without channels: sdr_rf_band_of() doesn't offer it. */
	for (i = 0; i < s->nbands; i++) {
		const struct sdr_cal_plan *plan = &sdr_cal_plans[i];

		bands[i].name = plan->name;
		bands[i].lo = plan->lo;
		bands[i].hi = s->chip->mt7961 && i == SDR_BAND_5G ? SDR_CAL_MT7961_5G_HI : plan->hi;
		bands[i].word_den = plan->word_den;
		bands[i].cal_num = plan->cal_num;
		bands[i].cal_den = plan->cal_den;
		bands[i].phy = i;
	}
	f.data = fw->data;
	f.words = fw->size / 4;
	ret = sdr_cal_parse(s, &f, fw->size, mac, bands, seen, &why);
	if (ret == -EINVAL)
		dev_err(d, "sdr: SDR mode not started: calibration file %s refused: %s\n", name, why);
	if (!ret) {
		s->bands = bands;
		for (i = 0; i < SDR_CAL_CARD_REGS; i++)
			s->card[i] = sdr_cal_word(&f, SDR_H_CARD + i);
		dev_info(d, "sdr: calibration file %s: %d, %d and %d channels at 2.4, 5 and 6 GHz\n", name, bands[SDR_BAND_2G].nch,
			 bands[SDR_BAND_5G].nch, s->nbands > SDR_BAND_6G ? bands[SDR_BAND_6G].nch : 0);
	}
out:
	if (group && ret)
		devres_release_group(d, group);
	else if (group)
		devres_remove_group(d, group);	/* only the group, not what is in it */
	kfree(seen);
	release_firmware(fw);
	return ret;
}

/* Is this the card that the file was made on? Only reads, and before the first write to the A-die: with the values of another card
 * the frequency would be wrong without a message. A difference can also come from a state of the card that no scan has seen. */
int sdr_cal_check_card(struct mt7921_sdr *s)
{
	struct device *d = s->dev->mt76.dev;
	int i, first = 0, different = 0;

	for (i = 0; i < SDR_CAL_CARD_REGS; i++) {
		u16 reg = sdr_cal_card_regs[i];
		u32 v = sdr_rf_rd(s, reg >> 12, reg & 0xfff);

		if (s->err) {
			dev_err(d, "sdr: SDR mode not started: the registers that tell cards apart can't be read (%d)\n", s->err);
			return s->err;
		}
		if (v != s->card[i] && !different++)
			first = reg;
	}
	if (!different)
		return 0;
	dev_err(d, "sdr: SDR mode not started: the card differs from its calibration file (%d of %d registers, first %d/%03x): another card, or a state that the scan did not see. Scan it again\n",
		different, SDR_CAL_CARD_REGS, first >> 12, first & 0xfff);
	return -ENODEV;
}
