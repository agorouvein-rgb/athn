/*
 * athn entry points (not from ath9k).  They set up the parts of struct
 * ath_hw the ath9k code above uses, for an AR9462 v2.0 with Linux's
 * defaults (station mode, PAPRD off, per-rate TPC off, MCI off), and call
 * the ath9k functions the way ath9k's own reset and xmit paths do.
 */
static u32
athn_ath9k_get_eeprom(struct ath_hw *ah, int param)
{
	struct ar9300_eeprom *eep = &ah->eeprom.ar9300_eep;

	switch (param) {		/* ath9k_hw_ar9300_get_eeprom() */
	case EEP_ANTENNA_GAIN_2G:
		return eep->modalHeader2G.antennaGain;
	case EEP_ANTENNA_GAIN_5G:
		return eep->modalHeader5G.antennaGain;
	default:
		return 0;
	}
}

static const struct eeprom_ops athn_ath9k_eep_ops = {
	.get_eeprom = athn_ath9k_get_eeprom,
	.set_txpower = ath9k_hw_ar9300_set_txpower
};

unsigned int
athn_ath9k_size(void)
{
	return (sizeof (struct ath_hw));
}

int
athn_ath9k_init(void *ahp, const athn_ath9k_io_t *io, const unsigned char *eep,
    unsigned int eeplen, unsigned int txchainmask, unsigned int regdmn)
{
	struct ath_hw *ah = ahp;

	if (eeplen != sizeof (struct ar9300_eeprom) ||
	    ar9300RateSize > ATHN_TXPWR_MAXRATES)
		return (-1);
	memset(ah, 0, sizeof (*ah));
	ah->hw_version.macVersion = 0x280;	/* AR_SREV_VERSION_9462 */
	ah->hw_version.macRev = 2;		/* v2.0 */
	memcpy(&ah->eeprom.ar9300_eep, eep, eeplen);
	ah->caps.tx_chainmask = txchainmask;
	ah->caps.rx_chainmask = txchainmask;
	ah->txchainmask = txchainmask;
	ah->eep_ops = &athn_ath9k_eep_ops;
	ah->io = io;
	ah->opmode = NL80211_IFTYPE_STATION;
	/* ath9k_hw_init_defaults(), ath9k_hw_init_config() */
	ah->regulatory.country_code = CTRY_DEFAULT;
	ah->regulatory.power_limit = MAX_COMBINED_POWER;
	ah->tpc_enabled = false;
	ah->tx_trig_level = (AR_FTRIG_512B >> AR_FTRIG_S);
	ah->config.max_txtrig_level = MAX_TX_FIFO_THRESHOLD;
	/*
	 * ath_regd_init(): the EEPROM regdomain (6b-16 stopped here, with no
	 * regpair; a world SKU gets SD_NO_CTL either way), then
	 * __ath_regd_init() as Linux does (6b-17), and the copy that
	 * ath_reg_notifier_apply() restores (common->reg_world_copy).
	 */
	ah->regulatory.current_rd = regdmn;
	ah->regulatory.regpair = NULL;
	if (__ath_regd_init(&ah->regulatory) != 0) {
		ah->regulatory.current_rd = regdmn;
		ah->regulatory.country_code = CTRY_DEFAULT;
		ah->regulatory.regpair = NULL;
	}
	ah->athn_reg_world = ah->regulatory;
	return (0);
}

/* 6b-17: what the regulatory state now gives (for athn's log) */
static void
athn_ath9k_regd_info(struct ath_hw *ah, athn_regd_info_t *ri)
{
	struct ath_regulatory *reg = &ah->regulatory;

	ri->alpha2[0] = reg->alpha2[0];
	ri->alpha2[1] = reg->alpha2[1];
	ri->alpha2[2] = '\0';
	ri->current_rd = reg->current_rd;
	ri->country_code = reg->country_code;
	ri->regpair = reg->regpair != NULL ? reg->regpair->reg_domain : 0;
	ri->world = ath_is_world_regd(reg);
	ri->ctl_2g = ath_regd_get_band_ctl(reg, NL80211_BAND_2GHZ);
	ri->ctl_5g = ath_regd_get_band_ctl(reg, NL80211_BAND_5GHZ);
}

/*
 * 6b-17: a country from the AP's country element, as ath9k's
 * regulatory notifier handles a NL80211_REGDOM_SET_BY_COUNTRY_IE hint
 * (__ath_reg_dyn_country(): only with a world-SKU EEPROM, the ISO code
 * looked up in allCountries, current_rd = COUNTRY_ERD_FLAG | code, then
 * __ath_regd_init() picks the regdomain pair and so the CTL groups),
 * starting from the world copy, as cfg80211 resets to the core
 * settings between associations (NL80211_REGDOM_SET_BY_CORE restores
 * reg_world_copy).  alpha2 NULL: back to the world settings.  Returns 0
 * (applied, or world asked for), -1 country not in ath's table, -2
 * EEPROM not a world SKU (Linux ignores the element then), -3
 * __ath_regd_init() failed (no regdomain pair); for -1 to -3 the world
 * settings stay.  The next TX power calculation uses the result.
 */
int
athn_ath9k_set_country(void *ahp, const char *alpha2, athn_regd_info_t *ri)
{
	struct ath_hw *ah = ahp;
	struct ath_regulatory *reg = &ah->regulatory;
	char a2[2];
	u16 country_code;
	int rv = 0;

	*reg = ah->athn_reg_world;
	if (alpha2 != NULL) {
		a2[0] = alpha2[0];
		a2[1] = alpha2[1];
		if (!ath_is_world_regd(reg)) {
			rv = -2;
		} else {
			country_code = ath_regd_find_country_by_name(a2);
			if (country_code == (u16) -1) {
				rv = -1;
			} else {
				reg->current_rd = COUNTRY_ERD_FLAG;
				reg->current_rd |= country_code;
				if (__ath_regd_init(reg) != 0) {
					*reg = ah->athn_reg_world;
					rv = -3;
				}
			}
		}
	}
	athn_ath9k_regd_info(ah, ri);
	return (rv);
}

/*
 * ath9k_hw_apply_txpower() for an HT20 channel (6b-13: 2.4 or 5 GHz), as at the end of
 * ar9003_hw_process_ini().  max_dbm is the regulatory channel limit.
 * 6b-14: ext +1 / -1 = HT40 with the extension channel above / below
 * (ath9k CHANNEL_HT40PLUS / MINUS; freq stays the control channel).
 */
int
athn_ath9k_txpower(void *ahp, unsigned int freq, int ext,
    unsigned int max_dbm, athn_txpwr_result_t *res)
{
	struct ath_hw *ah = ahp;
	struct ieee80211_channel ch;
	struct ath9k_channel c;
	u8 t2[ar9300RateSize];
	unsigned int i, w0 = ah->nwrites;

	memset(&ch, 0, sizeof (ch));
	/* 6b-13: 5 GHz above 4900 MHz (ath9k IS_CHAN_5GHZ) */
	ch.band = freq > 4900 ? NL80211_BAND_5GHZ : NL80211_BAND_2GHZ;
	ch.max_power = max_dbm;
	memset(&c, 0, sizeof (c));
	c.chan = &ch;
	c.channel = freq;
	c.channelFlags = CHANNEL_HT;		/* HT20, as the initvals */
	if (freq > 4900)
		c.channelFlags |= CHANNEL_5GHZ;
	if (ext > 0)				/* 6b-14 */
		c.channelFlags |= CHANNEL_HT40PLUS;
	else if (ext < 0)
		c.channelFlags |= CHANNEL_HT40MINUS;
	ah->curchan = &c;

	ath9k_hw_apply_txpower(ah, &c, false);

	/* the same calculation again, without register writes, to report */
	memset(res, 0, sizeof (*res));
	res->nwrites = ah->nwrites - w0;
	memset(t2, 0, sizeof (t2));
	ar9003_hw_get_target_power_eeprom(ah, &c, t2);
	for (i = 0; i < ar9300RateSize; i++)
		res->target[i] = t2[i];
	res->ctl = ath9k_regd_get_ctl(&ah->regulatory, &c);
	res->antenna_gain = get_antenna_gain(ah, &c);
	res->power_limit = min_t(int, ch.max_power * 2, MAX_COMBINED_POWER);
	ar9003_hw_set_power_per_rate_table(ah, &c, t2, res->ctl,
	    res->antenna_gain, res->power_limit);
	for (i = 0; i < ar9300RateSize; i++)
		res->limited[i] = t2[i];
	res->nrates = ar9300RateSize;
	res->max_power_level = ah->regulatory.max_power_level;
	ah->curchan = NULL;
	return (0);
}

/* ath_txq_setup(sc, ATH9K_TX_QUEUE_DATA, IEEE80211_AC_VO) for EDMA */
int
athn_ath9k_txq_setup(void *ahp)
{
	struct ath_hw *ah = ahp;
	struct ath9k_tx_queue_info qi;

	memset(&qi, 0, sizeof (qi));
	qi.tqi_subtype = ATH_TXQ_AC_VO;
	qi.tqi_aifs = ATH9K_TXQ_USEDEFAULT;
	qi.tqi_cwmin = ATH9K_TXQ_USEDEFAULT;
	qi.tqi_cwmax = ATH9K_TXQ_USEDEFAULT;
	qi.tqi_physCompBuf = 0;
	qi.tqi_qflags = TXQ_FLAG_TXINT_ENABLE;
	return (ath9k_hw_setuptxqueue(ah, ATH9K_TX_QUEUE_DATA, &qi));
}

/* the loop in ath9k_hw_init_queues() */
void
athn_ath9k_txq_reset_all(void *ahp)
{
	struct ath_hw *ah = ahp;
	int i;

	for (i = 0; i < ATH9K_NUM_TX_QUEUES; i++)
		ath9k_hw_resettxqueue(ah, i);
}

/*
 * ath9k_hw_setup_statusring() without its register writes: the chip may
 * be asleep at attach; every reset programs the ring (set_dma).
 */
void
athn_ath9k_txsts_setup(void *ahp, void *ring, unsigned int paddr,
    unsigned int nentries)
{
	struct ath_hw *ah = ahp;

	ah->ts_paddr_start = paddr;
	ah->ts_paddr_end = paddr + (nentries * sizeof (struct ar9003_txs));
	ah->ts_size = nentries;
	ah->ts_ring = ring;
	ah->ts_tail = 0;
}

/* the end of ath9k_hw_set_dma() */
void
athn_ath9k_txsts_reset(void *ahp)
{
	struct ath_hw *ah = ahp;

	if (ah->ts_ring != NULL)
		ath9k_hw_reset_txstatus_ring(ah);
}

unsigned int
athn_ath9k_txdesc_size(void)
{
	return (sizeof (struct ar9003_txc));
}

/*
 * Stage 6b-3: ath_pkt_duration() of xmit.c for HT20 with the long guard
 * interval (xmit.c's constants and bits_per_symbol[][0]); 6b-14: and
 * [][1] for 40 MHz.
 */
static unsigned int
athn_ht_duration(unsigned int mcs, unsigned int pktlen, unsigned int sgi,
    unsigned int w40)
{
	static const unsigned short bps[2][8] = {
		{ 26, 52, 78, 104, 156, 208, 234, 260 },
		{ 54, 108, 162, 216, 324, 432, 486, 540 }
	};
	unsigned int streams = ((mcs & 0x78) >> 3) + 1;
	unsigned int nbits = (pktlen << 3) + 22;	/* OFDM_PLCP_BITS */
	unsigned int nsymbits = bps[w40 ? 1 : 0][mcs % 8] * streams;
	unsigned int nsymbols = (nbits + nsymbits - 1) / nsymbits;

	/*
	 * SYMBOL_TIME (6b-4: SYMBOL_TIME_HALFGI with the short GI) + L_STF +
	 * L_LTF + L_SIG + HT_SIG + HT_STF + HT_LTF
	 */
	return ((sgi ? (nsymbols * 18 + 4) / 5 : (nsymbols << 2)) +
	    8 + 8 + 4 + 8 + 4 + 4 * streams);
}

/*
 * One single-buffer frame, as ath_tx_fill_desc() + ath_buf_set_rate()
 * build it for legacy and (6b-3) HT20 MCS rates with per-rate TPC off:
 * power field MAX_RATE_POWER (the per-rate registers limit it), all TX
 * chains, long preamble / long GI, no RTS/CTS, duration update on;
 * 6b-10: with d->keyix the chip encrypts (CCMP, ATH9K_KEY_TYPE_AES).
 * d->pad header pad bytes are in buf_len but not the frame length (6b-3).
 */
void
athn_ath9k_txdesc(void *ahp, void *desc, const athn_txdesc_t *d)
{
	struct ath_hw *ah = ahp;
	struct ath_tx_info info;
	unsigned int dlen;
	int i;

	memset(&info, 0, sizeof (info));
	info.is_first = true;
	info.is_last = true;
	info.qcu = d->qcu;
	info.link = d->link;
	info.buf_addr[0] = d->buf_paddr;
	info.buf_len[0] = d->buf_len;
	/*
	 * + FCS, as fi->framelen; the header pad isn't counted (6b-3);
	 * 6b-10: + the MIC the chip appends when it encrypts (icv_len)
	 */
	info.pkt_len = d->buf_len - d->pad + 4 + d->icv;
	info.type = ATH9K_PKT_TYPE_NORMAL;
	info.keyix = ATH9K_TXKEYIX_INVALID;
	info.keytype = ATH9K_KEY_TYPE_CLEAR;
	if (d->keyix != 0) {	/* 6b-10: CCMP by the chip */
		info.keyix = d->keyix - 1;
		info.keytype = ATH9K_KEY_TYPE_AES;
	}
	info.flags = ATH9K_TXDESC_INTREQ | ATH9K_TXDESC_CLRDMASK |
	    (d->noack ? ATH9K_TXDESC_NOACK : 0);
	info.dur_update = true;
	info.aggr = AGGR_BUF_NONE;
	/*
	 * 6b-7b: a subframe of an A-MPDU, as ath_tx_fill_desc(): every
	 * subframe gets the same rate series, the durations are those of
	 * the whole aggregate, AggrLen goes on the first, PadDelim on the
	 * first and middle ones.
	 */
	dlen = info.pkt_len;
	if (d->aggr != 0) {
		info.aggr = (enum aggr_type)d->aggr;
		info.ndelim = d->ndelim;
		info.aggr_len = d->aggr_len;
		dlen = d->aggr_len;
	}
	for (i = 0; i < ATHN_TX_SERIES; i++) {
		if (d->tries[i] == 0)
			continue;
		info.rates[i].Tries = d->tries[i];
		info.rates[i].Rate = d->rate[i];
		info.rates[i].ChSel = ah->txchainmask;
		if (d->ht[i]) {		/* 6b-3: HT20; 6b-4: short GI */
			info.rates[i].PktDuration = athn_ht_duration(
			    d->rate[i] & 0x7f, dlen, d->sgi[i], d->w40[i]);
			if (d->sgi[i])
				info.rates[i].RateFlags |=
				    ATH9K_RATESERIES_HALFGI;
			if (d->w40[i])		/* 6b-14: ath_buf_set_rate() */
				info.rates[i].RateFlags |=
				    ATH9K_RATESERIES_2040;
		}
		else
			info.rates[i].PktDuration = ath9k_hw_computetxtime(ah,
			    d->cck[i] ? WLAN_RC_PHY_CCK : WLAN_RC_PHY_OFDM,
			    d->kbps[i], dlen, 0, false);
	}
	info.txpower[0] = info.txpower[1] = info.txpower[2] =
	    info.txpower[3] = MAX_RATE_POWER;
	ar9003_set_txdesc(ah, desc, &info);
}

/* ath_tx_txqaddbuf() for EDMA, then (6b-11: if txe) ath9k_hw_txstart() */
void
athn_ath9k_txstart(void *ahp, unsigned int q, unsigned int desc_paddr,
    int txe)
{
	ath9k_hw_puttxbuf(ahp, q, desc_paddr);
	/*
	 * 6b-11: ath_tx_txqaddbuf() calls ath9k_hw_txstart() only for chips
	 * without EDMA (or tx99); athn did it always up to 6b-10d.
	 */
	if (txe)
		ath9k_hw_txstart(ahp, q);
}

/*
 * Stage 6b-5: ar9003_hw_set_desc_link() with ar9003_calc_ptr_chksum()
 * (ar9003_mac.c): chain a descriptor to the next one.
 */
void
athn_ath9k_set_link(void *ahp, void *ds, unsigned int ds_link)
{
	struct ar9003_txc *ads = ds;
	int checksum;

	ads->link = ds_link;
	checksum = ads->info + ads->link
		+ ads->data0 + ads->ctl3
		+ ads->data1 + ads->ctl5
		+ ads->data2 + ads->ctl7
		+ ads->data3 + ads->ctl9;
	ads->ctl10 &= ~AR_TxPtrChkSum;
	ads->ctl10 |= ((checksum & 0xffff) + (checksum >> 16)) &
	    AR_TxPtrChkSum;
}

/* ath_tx_edma_tasklet(): next completed status: 0, 1 none yet, -1 bad */
int
athn_ath9k_txstatus(void *ahp, athn_txstatus_t *ts)
{
	struct ath_tx_status s;
	int r;

	memset(&s, 0, sizeof (s));
	r = ar9003_hw_proc_txdesc(ahp, NULL, &s);
	memset(ts, 0, sizeof (*ts));
	if (r == -EINPROGRESS)
		return (1);		/* nothing new */
	if (r != 0)
		return (-1);		/* bad entry (skipped) */
	ts->qid = s.qid;
	ts->status = s.ts_status;
	ts->flags = s.ts_flags;
	ts->shortretry = s.ts_shortretry;
	ts->longretry = s.ts_longretry;
	ts->rateindex = s.ts_rateindex;
	ts->seqnum = s.ts_seqnum;
	ts->rssi = s.ts_rssi;
	ts->ba_low = s.ba_low;		/* 6b-7b: valid with ATH9K_TX_BA */
	ts->ba_high = s.ba_high;
	return (0);
}

unsigned int
athn_ath9k_numtxpending(void *ahp, unsigned int q)
{
	return (ath9k_hw_numtxpending(ahp, q));
}

int
athn_ath9k_stop_txq(void *ahp, unsigned int q)
{
	return (ath9k_hw_stop_dma_queue(ahp, q) ? 0 : -1);
}

/*
 * ar9003_hw_init_cal_pcoem() after the AGC calibration, when TX IQ cal
 * ran with it (TX_IQ_ON_AGC_CAL): ar9003_hw_tx_iq_cal_post_proc(ah, 0,
 * is_reusable).  A fresh calibration record each time, so TXIQCAL_DONE
 * says whether this run got as far as writing the coefficients.
 */
void
athn_ath9k_txiq_post_proc(void *ahp, unsigned int txchainmask,
    athn_txiq_result_t *res)
{
	struct ath_hw *ah = ahp;
	struct ath9k_hw_cal_data *cd = &ah->athn_caldata;
	unsigned int i, im, w0 = ah->nwrites;

	memset(cd, 0, sizeof (*cd));
	ah->caldata = cd;
	ah->txchainmask = txchainmask;
	ar9003_hw_tx_iq_cal_post_proc(ah, 0, true);
	ah->caldata = NULL;

	memset(res, 0, sizeof (*res));
	res->done = (cd->cal_flags >> TXIQCAL_DONE) & 1;
	for (i = 0; i < AR9300_MAX_CHAINS && i < ATHN_TXIQ_CHAINS; i++) {
		res->nmeas[i] = cd->num_measures[i];
		for (im = 0; im < MAX_IQCAL_MEASUREMENT &&
		    im < ATHN_TXIQ_MAXMEAS; im++)
			res->coeff[im][i] = cd->tx_corr_coeff[im][i];
	}
	res->nwrites = ah->nwrites - w0;
}
