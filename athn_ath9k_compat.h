/*
 * athn_ath9k_compat.h - just enough of ath9k's environment (struct ath_hw,
 * register macros, helpers) for the functions copied verbatim from Linux
 * ath9k into athn_ath9k.c.  No illumos or Linux
 * headers: the file is compiled freestanding, and talks to the driver
 * only through athn_ath9k.h.
 */
#ifndef _ATHN_ATH9K_COMPAT_H
#define	_ATHN_ATH9K_COMPAT_H

/*
 * ath9k's reg.h hard-wires AR_SREV_9462() (and 9485, 9565) to 0 unless
 * this is defined, so the AR9462 branches of the copied code need it.
 */
#define	CONFIG_ATH9K_PCOEM	1

#include <linux/types.h>
#include "athn_ath9k.h"

#define	BIT(n)			(1U << (n))
#define	__aligned(x)		__attribute__((__aligned__(x)))
#define	fallthrough		__attribute__((__fallthrough__))
#define	struct_group(NAME, ...)	\
	union { struct { __VA_ARGS__ }; struct { __VA_ARGS__ } NAME; }
#define	WRITE_ONCE(x, v)	(*(volatile __typeof__(x) *)&(x) = (v))
#define	READ_ONCE(x)		(*(volatile __typeof__(x) *)&(x))
#define	EIO			5	/* illumos errno values */
#define	EINPROGRESS		150
#define	EINVAL			22	/* 6b-17: __ath_regd_init() */
enum nl80211_iftype { NL80211_IFTYPE_UNSPECIFIED, NL80211_IFTYPE_ADHOC,
	NL80211_IFTYPE_STATION, NL80211_IFTYPE_AP };
#define	ARRAY_SIZE(a)		(sizeof (a) / sizeof ((a)[0]))
#define	min(a, b)		((a) < (b) ? (a) : (b))
#define	max(a, b)		((a) > (b) ? (a) : (b))
#define	min_t(t, a, b)		((t)(a) < (t)(b) ? (t)(a) : (t)(b))
#define	max_t(t, a, b)		((t)(a) > (t)(b) ? (t)(a) : (t)(b))
#define	abs(x)			((x) < 0 ? -(x) : (x))
#define	le16_to_cpu(x)		(x)
#define	le32_to_cpu(x)		(x)
#define	DIV_ROUND_UP(n, d)	(((n) + (d) - 1) / (d))
#define	ath_dbg(...)		do { } while (0)
enum { NL80211_DFS_UNSET, NL80211_DFS_FCC, NL80211_DFS_ETSI, NL80211_DFS_JP };
enum nl80211_band { NL80211_BAND_2GHZ, NL80211_BAND_5GHZ };
#define	NULL			((void *)0)
typedef unsigned short		u_int16_t;
typedef unsigned int		u_int32_t;
#define	swap(a, b)	\
	do { __typeof__(a) __t = (a); (a) = (b); (b) = __t; } while (0)
#define	CTRY_DEFAULT		0
#define	COUNTRY_ERD_FLAG	0x8000
#define	WORLD_SKU_MASK		0x00F0
#define	WORLD_SKU_PREFIX	0x0060
/* 6b-17: WORLD (0x0199) now comes with regd_common.h's enum EnumRd */

extern void *memset(void *, int, unsigned long);
extern void *memcpy(void *, const void *, unsigned long);
/* 6b-17: ath_regd_find_country_by_name() compares two letters */
static inline int
athn_memcmp(const void *a, const void *b, unsigned long n)
{
	const unsigned char *p = a, *q = b;

	for (; n > 0; n--, p++, q++)
		if (*p != *q)
			return (*p < *q ? -1 : 1);
	return (0);
}
#define	memcmp(a, b, n)		athn_memcmp((a), (b), (n))
/* 6b-17: regd.c's debug messages (athn logs the result itself) */
#define	printk(...)		do { } while (0)
#define	pr_err(...)		do { } while (0)

/* ath9k hw.h channel description (2.4 GHz HT20 only, for athn) */
struct ieee80211_channel { int band; int max_power; };
struct ath9k_channel {
	struct ieee80211_channel *chan;
	u16 channel;
	u16 channelFlags;
	s16 noisefloor;
};

/*
 * ath/ath.h struct ath_regulatory, the fields the copied code uses;
 * 6b-17: struct reg_dmn_pair_mapping as ath.h has it (regd_common.h's
 * regDomainPairs table initialises it in this order), alpha2
 */
struct reg_dmn_pair_mapping { u16 reg_domain, reg_5ghz_ctl, reg_2ghz_ctl; };
struct ath_regulatory {
	char alpha2[2];
	u16 country_code;
	u16 current_rd;
	int region;
	u16 max_power_level;
	u16 power_limit;
	struct reg_dmn_pair_mapping *regpair;
};

struct ath_hw;
struct ath9k_channel;
enum ath9k_rx_qtype { ATH9K_RX_QUEUE_HP, ATH9K_RX_QUEUE_LP, ATH9K_RX_QUEUE_MAX };
#include "ath9k/ar9003_eeprom.h"
#include "ath9k/reg.h"
#include "ath9k/ar9003_phy.h"
#include "ath9k/mac.h"
#include "ath9k/ar9003_mac.h"

struct eeprom_ops {
	u32 (*get_eeprom)(struct ath_hw *, int);
	void (*set_txpower)(struct ath_hw *, struct ath9k_channel *, u16, u8,
	    u8, bool);
};
enum eeprom_param { EEP_ANTENNA_GAIN_2G = 1, EEP_ANTENNA_GAIN_5G };
struct ath_nf_limits { s16 max, min, nominal, cal[AR5416_MAX_CHAINS], pwr[AR5416_MAX_CHAINS]; };

/*
 * ath9k hw.h calibration record, only the fields the TX IQ
 * post-processing (ar9003_calib.c) uses; athn reads them back to log
 * what was applied.  cal_flags is a plain word, bit TXIQCAL_DONE.
 */
enum { TXIQCAL_DONE = 3 };
struct ath9k_hw_cal_data {
	unsigned long cal_flags;
	int tx_corr_coeff[MAX_IQCAL_MEASUREMENT][AR9300_MAX_CHAINS];
	int num_measures[AR9300_MAX_CHAINS];
};
#define	assign_bit(nr, addr, v)	\
	((v) ? (*(addr) |= (1UL << (nr))) : (*(addr) &= ~(1UL << (nr))))

struct ath_hw {
	struct { u32 macVersion; u16 macRev; } hw_version;
	union { struct ar9300_eeprom ar9300_eep; } eeprom;
	struct { u8 tx_chainmask; u8 rx_chainmask; u32 hw_caps; } caps;
	u8 txchainmask;
	struct ath9k_channel *curchan;
	const struct eeprom_ops *eep_ops;
	struct ath_regulatory regulatory;
	struct ath_regulatory athn_reg_world;	/* 6b-17: common->reg_world_copy */
	struct ath_nf_limits nf_2g, nf_5g;
	u32 paprd_ratemask, paprd_ratemask_ht40;
	bool paprd_table_write_done;
	u8 paprd_target_power;
	bool tpc_enabled;
	struct { bool enable_paprd; u32 sw_beacon_response_time,
	    dma_beacon_response_time, max_txtrig_level; } config;
	u32 tx_trig_level;
	/* TX IQ calibration (ar9003_calib.c) */
	struct ath9k_hw_cal_data *caldata;
	struct ath9k_hw_cal_data athn_caldata;
	/* transmit (mac.c, ar9003_mac.c) */
	struct ath9k_tx_queue_info txq[ATH9K_NUM_TX_QUEUES];
	u32 txok_interrupt_mask, txerr_interrupt_mask, txdesc_interrupt_mask,
	    txeol_interrupt_mask, txurn_interrupt_mask;
	u32 imrs2_reg;
	enum nl80211_iftype opmode;
	struct ar9003_txs *ts_ring;
	u32 ts_paddr_start, ts_paddr_end;
	u16 ts_tail, ts_size;
	/* athn: register access */
	const athn_ath9k_io_t *io;
	unsigned int nwrites, nerrors;
};
#define	ath9k_hw_common(ah)	((void *)(ah))
#define	ath9k_hw_regulatory(ah)	(&(ah)->regulatory)
#define	ath9k_hw_mci_is_enabled(ah)	0	/* MCI (BT coex) is off */
#define	ar9003_mci_get_max_txpower(ah, ctlmode)	MAX_RATE_POWER	/* unused */
/*
 * ath9k_hw_updatetxtriglevel() brackets its AR_TXCFG update with these;
 * athn calls it with the interrupt lock held, so they're not needed.
 */
#define	ath9k_hw_disable_interrupts(ah)	do { } while (0)
#define	ath9k_hw_enable_interrupts(ah)	do { } while (0)
/* per-rate TPC is off in Linux too (ah->tpc_enabled = false): never called */
#define	ar9003_hw_init_rate_txpower(ah, arr, chan)	do { } while (0)

/* register access (ath9k hw.h macros, through the driver) */
#define	REG_READ(ah, reg)	((ah)->io->rd((ah)->io->arg, (reg)))
#define	REG_WRITE(ah, reg, val)	\
	((ah)->nwrites++, (ah)->io->wr((ah)->io->arg, (reg), (val)))
#define	REG_RMW(ah, reg, set, clr)	\
	REG_WRITE(ah, reg, (REG_READ(ah, reg) & ~(clr)) | (set))
#define	REG_RMW_FIELD(_a, _r, _f, _v) \
	REG_RMW(_a, _r, (((u32) _v << _f##_S) & _f), (_f))
#define	REG_READ_FIELD(_a, _r, _f) \
	(((REG_READ(_a, _r) & _f) >> _f##_S))
#define	REG_SET_BIT(_a, _r, _f)		REG_RMW(_a, _r, (_f), 0)
#define	REG_CLR_BIT(_a, _r, _f)		REG_RMW(_a, _r, 0, (_f))
#define	SM(_v, _f)		(((_v) << _f##_S) & _f)
#define	MS(_v, _f)		(((_v) & _f) >> _f##_S)
#define	ENABLE_REG_RMW_BUFFER(ah)	do { } while (0)
#define	ENABLE_REGWRITE_BUFFER(ah)	do { } while (0)
#define	REGWRITE_BUFFER_FLUSH(ah)	do { } while (0)
#define	udelay(us)			((ah)->io->delay_us((ah)->io->arg, (us)))
#define	ath_err(common, ...)		((ah)->nerrors++)
#define	REG_RMW_BUFFER_FLUSH(ah)	do { } while (0)

#endif
