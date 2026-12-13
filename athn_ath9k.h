/*
 * athn_ath9k.h - interface between athn.c and athn_ath9k.c, the Linux
 * ath9k code (transmit power, TX queues, TX descriptors, TX status ring)
 * that athn runs unchanged.  Plain C types only, so both sides can
 * include it.  The caller allocates athn_ath9k_size() bytes of context
 * per device and serialises all calls for one device.
 */
#ifndef _ATHN_ATH9K_H
#define	_ATHN_ATH9K_H

typedef struct athn_ath9k_io {
	void		*arg;
	unsigned int	(*rd)(void *, unsigned int);
	void		(*wr)(void *, unsigned int, unsigned int);
	void		(*delay_us)(void *, unsigned int);
} athn_ath9k_io_t;

#define	ATHN_TXPWR_MAXRATES	64

typedef struct athn_txpwr_result {
	unsigned char	target[ATHN_TXPWR_MAXRATES];	/* EEPROM, 0.5 dB */
	unsigned char	limited[ATHN_TXPWR_MAXRATES];	/* after limits */
	unsigned int	nrates;
	unsigned int	ctl;		/* ath9k cfgCtl */
	int		antenna_gain;	/* EEPROM, 0.5 dB */
	unsigned int	power_limit;	/* 0.5 dB */
	unsigned int	max_power_level;	/* ath9k regulatory, 0.5 dB */
	unsigned int	nwrites;	/* register writes made */
} athn_txpwr_result_t;

/*
 * One frame in one buffer, up to four rate series tried in turn (as
 * ath_buf_set_rate() fills them); a series with tries 0 is unused.
 */
#define	ATHN_TX_SERIES	4

typedef struct athn_txdesc {
	unsigned int	link;		/* next descriptor or 0 */
	unsigned int	buf_paddr;
	unsigned int	buf_len;	/* frame without FCS */
	unsigned int	qcu;
	unsigned int	rate[ATHN_TX_SERIES];	/* ath9k hw rate code */
	unsigned int	tries[ATHN_TX_SERIES];
	unsigned int	cck[ATHN_TX_SERIES];	/* rate is CCK */
	unsigned int	kbps[ATHN_TX_SERIES];	/* for the duration */
	unsigned int	ht[ATHN_TX_SERIES];	/* 6b-3: rate is HT MCS (0x80|mcs) */
	unsigned int	code[ATHN_TX_SERIES];	/* 6b-3: athn rate code */
	unsigned int	noack;		/* group-addressed frame */
	unsigned int	pad;		/* 6b-3: header pad bytes in buf_len */
	unsigned int	sgi[ATHN_TX_SERIES];	/* 6b-4: MCS with short GI */
	unsigned int	aggr;		/* 6b-7b: ATHN_AGGR_* (ath9k aggr_type) */
	unsigned int	ndelim;		/* 6b-7b: pad delimiters after it */
	unsigned int	aggr_len;	/* 6b-7b: whole A-MPDU (first, all) */
	unsigned int	keyix;		/* 6b-10: key cache entry + 1 (CCMP), 0 none */
	unsigned int	icv;		/* 6b-10: bytes the chip appends (MIC) */
	unsigned int	w40[ATHN_TX_SERIES];	/* 6b-14: MCS on 40 MHz */
} athn_txdesc_t;

#define	ATHN_AGGR_NONE		0	/* ath9k AGGR_BUF_NONE */
#define	ATHN_AGGR_FIRST		1
#define	ATHN_AGGR_MIDDLE	2
#define	ATHN_AGGR_LAST		3

typedef struct athn_txstatus {
	unsigned int	qid;
	unsigned int	status;		/* ATH9K_TXERR_* */
	unsigned int	flags;		/* ATH9K_TX_* */
	unsigned int	shortretry, longretry, rateindex, seqnum;
	int		rssi;		/* ACK RSSI (combined) */
	unsigned int	ba_low, ba_high;	/* 6b-7b: block ack bitmap */
} athn_txstatus_t;

#define	ATHN_TXERR_XRETRY	0x01	/* ath9k ATH9K_TXERR_* (mac.h) */
#define	ATHN_TXERR_FILT		0x02
#define	ATHN_TXERR_FIFO		0x04
#define	ATHN_TXERR_XTXOP	0x08
#define	ATHN_TXERR_TIMER	0x10
#define	ATHN_TX_ACKED		0x20
#define	ATHN_TX_BA		0x01	/* 6b-7b: ATH9K_TX_BA: bitmap valid */
#define	ATHN_TX_DESC_CFG_ERR	0x04
#define	ATHN_TX_DATA_UNDERRUN	0x08
#define	ATHN_TX_DELIM_UNDERRUN	0x10

/*
 * TX IQ calibration post-processing (stage 6b-1): what
 * ar9003_hw_tx_iq_cal_post_proc() computed and wrote.  done is 0 when it
 * gave up (a chain's cal FAILED or the maths rejected a measurement);
 * the correction registers are then left as the initvals set them.
 */
#define	ATHN_TXIQ_MAXMEAS	8
#define	ATHN_TXIQ_CHAINS	3

typedef struct athn_txiq_result {
	unsigned int	done;
	unsigned int	nmeas[ATHN_TXIQ_CHAINS];
	unsigned int	coeff[ATHN_TXIQ_MAXMEAS][ATHN_TXIQ_CHAINS]; /* 14 bit */
	unsigned int	nwrites;
} athn_txiq_result_t;

/*
 * Stage 6b-17: regulatory state after athn_ath9k_set_country() (ath's
 * struct ath_regulatory): the ISO code ath settled on ("00" none), the
 * regdomain (EEPROM value, or COUNTRY_ERD_FLAG 0x8000 | ath country
 * code), the regdomain pair, and the CTL group per band that the TX
 * power uses (ath_regd_get_band_ctl(): 0x10 FCC, 0x30 ETSI, 0x40 MKK,
 * 0xe0 SD_NO_CTL = lowest of all, the world setting; 0xff none).
 */
typedef struct athn_regd_info {
	char		alpha2[3];
	unsigned int	current_rd;
	unsigned int	country_code;
	unsigned int	regpair;
	unsigned int	ctl_2g, ctl_5g;
	int		world;		/* ath_is_world_regd() */
} athn_regd_info_t;

extern unsigned int athn_ath9k_size(void);
extern int athn_ath9k_init(void *ah, const athn_ath9k_io_t *io,
    const unsigned char *eep, unsigned int eeplen, unsigned int txchainmask,
    unsigned int regdmn);
extern int athn_ath9k_set_country(void *ah, const char *alpha2,
    athn_regd_info_t *ri);	/* 6b-17 */
extern int athn_ath9k_txpower(void *ah, unsigned int freq, int ext,
    unsigned int max_dbm, athn_txpwr_result_t *res);	/* 6b-14: ext */
extern int athn_ath9k_txq_setup(void *ah);
extern void athn_ath9k_txq_reset_all(void *ah);
extern void athn_ath9k_txsts_setup(void *ah, void *ring, unsigned int paddr,
    unsigned int nentries);
extern void athn_ath9k_txsts_reset(void *ah);
extern unsigned int athn_ath9k_txdesc_size(void);
extern void athn_ath9k_txdesc(void *ah, void *desc, const athn_txdesc_t *d);
extern void athn_ath9k_set_link(void *ah, void *desc, unsigned int link);
extern void athn_ath9k_txstart(void *ah, unsigned int q,
    unsigned int desc_paddr, int txe);	/* 6b-11: txe 0 = QTXDP only */
extern int athn_ath9k_txstatus(void *ah, athn_txstatus_t *ts);	/* 0, 1 none, -1 bad */
extern unsigned int athn_ath9k_numtxpending(void *ah, unsigned int q);
extern int athn_ath9k_stop_txq(void *ah, unsigned int q);
extern void athn_ath9k_txiq_post_proc(void *ah, unsigned int txchainmask,
    athn_txiq_result_t *res);

#endif
