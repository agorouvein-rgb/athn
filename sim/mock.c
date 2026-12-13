/*
 * Host simulation of athn 6b-7c A-MPDU transmit with software retry.
 * Mock chip (EDMA queue of 8 entries, chained descriptors, one status per
 * unit), mock AP (block-ack scoreboard per TID), and the checks.
 * 6b-8: built with --rc (SIM_RC), the real rate choice runs too, the chip
 * sends each unit at the rates of its series with a rate-dependent loss
 * and keeps an airtime clock (ddi_get_lbolt()); "./simrc rc ..." runs.
 */
#include <sys/varargs.h>

extern void *malloc(size_t);
extern void *calloc(size_t, size_t);
extern void free(void *);
extern long random(void);
extern void srandom(unsigned int);
extern void _exit(int) __attribute__((noreturn));
extern int fflush(void *);
#define	exit(x)	(fflush(0), _exit(x))
extern void abort(void) __attribute__((noreturn));
extern int atoi(const char *);
extern char *getenv(const char *);
#define	P	printf

static int sim_fail;
static int abort_on_fail;
#define	FAIL(...) do { P("FAIL: " __VA_ARGS__); P("\n"); sim_fail++; \
	if (abort_on_fail) abort(); \
	if (sim_fail > 5) exit(1); } while (0)

static athn_softc_t *gsc;
static hrtime_t simtime;
static uint64_t air_us;		/* 6b-8: airtime clock of the rate runs */
static int rc_mode;
static int settle_tmax = 8;
static int verbose_dev;
static uint_t devlines;
static int simkey;	/* 6b-10: SIMKEY=1: 2 of 3 frames encrypted by the chip */
static int simdsep;	/* 6b-11: SIMDSEP=1 descriptors in sc_txd, 2 = random */
static int simw40;	/* 6b-14: SIMW40=1: every MCS on 40 MHz (ATHN_RC_W40) */
static uint_t w40_checked, delim_checked;

/* 6b-14: kb/s of an MCS code, long GI (the mock's own table) */
static uint32_t
mk_kbps_ht(uint8_t c)
{
	static const uint32_t k20[8] = { 6500, 13000, 19500, 26000, 39000,
	    52000, 58500, 65000 };
	static const uint32_t k40[8] = { 13500, 27000, 40500, 54000, 81000,
	    108000, 121500, 135000 };

	return (((c & 0x20) ? k40 : k20)[c & 7] * (((c & 0x18) >> 3) + 1));
}
static uint_t dsep_written;
#define	DSEP_BASE	0x40000000U	/* mock paddr of sc_txd */

/* 6b-11: as athn_send(): sample athn_tx_dsep under sc_mtx */
static void
sim_dsep(void)
{
	if (simdsep == 1)
		athn_tx_dsep = 1;
	else if (simdsep == 2)
		athn_tx_dsep = (random() & 1);
	gsc->sc_dsep_now = athn_tx_dsep != 0;
}
static uint_t keyed, aggr_checked;

/* ---------------------------------------------------- kernel mocks */
hrtime_t
gethrtime(void)
{
	return (simtime += 1000);
}

void
dev_err(dev_info_t *dip, int lvl, char *fmt, ...)
{
	va_list ap;

	devlines++;
	if (!verbose_dev)
		return;
	va_start(ap, fmt);
	P("  dev_err: ");
	vprintf(fmt, ap);
	P("\n");
	va_end(ap);
}

static int softint_pending;

clock_t
ddi_get_lbolt(void)
{
	return ((clock_t)(air_us / 10000));	/* hz 100 */
}

clock_t
drv_usectohz(clock_t us)
{
	return (us / 10000 > 0 ? us / 10000 : 1);
}

int
ddi_intr_trigger_softint(ddi_softint_handle_t h, void *a)
{
	softint_pending = 1;
	return (0);
}

mblk_t *
allocb(size_t n, uint_t pri)
{
	mblk_t *m = calloc(1, sizeof (mblk_t));
	unsigned char *b = calloc(1, n + 16);

	m->b_rptr = m->b_wptr = b;
	m->b_datap = (dblk_t *)(void *)b;	/* kept for freemsg */
	return (m);
}

void
freemsg(mblk_t *m)
{
	free(m->b_rptr);
	free(m);
}

void
mutex_enter(kmutex_t *m)
{
}

void
mutex_exit(kmutex_t *m)
{
}

/* ---------------------------------------------------- chip model */
#define	NSLOT	ATHN_TXBUF_N
typedef struct mdesc {
	uint_t link, aggr, ndelim, aggr_len, buf_len, ok;
	uint_t keyix, icv, pad;		/* 6b-10 */
} mdesc_t;
static mdesc_t md[NSLOT];
static int hwent[64];		/* queue entries: first slot */
static int nhwent;
static int cur_unit = -1;	/* slot of the next unit in entry 0 */
static int linkpend = -1;	/* last slot of the unit before, link unread */
static int chip_stopped;
typedef struct mstat {
	athn_txstatus_t ts;
} mstat_t;
static athn_txstatus_t sring[4096];
static uint_t s_head, s_n;

static int
slot_of_paddr(uint_t pa)
{
	uint_t s = pa / 0x10000;

	if (pa >= DSEP_BASE) {		/* 6b-11: in the descriptor block */
		s = (pa - DSEP_BASE) / ATHN_TXDESC_LEN;
		if ((pa - DSEP_BASE) % ATHN_TXDESC_LEN != 0 || s >= NSLOT ||
		    !gsc->sc_txdsep[s]) {
			FAIL("bad descriptor block address 0x%x", pa);
			return (-1);
		}
		return ((int)s);
	}
	if (pa == 0 || pa % 0x10000 != 0 || s < 1 || s > NSLOT ||
	    gsc->sc_txdsep[s - 1]) {
		FAIL("bad descriptor address 0x%x", pa);
		return (-1);
	}
	return ((int)s - 1);
}

static int
slot_of_kaddr(void *p)
{
	int s;

	for (s = 0; s < NSLOT; s++) {
		if ((caddr_t)p == gsc->sc_txbuf[s].db_kaddr + ATHN_TXDESC_OFF &&
		    !gsc->sc_txdsep[s])
			return (s);
		if ((caddr_t)p == gsc->sc_txd.db_kaddr + s * ATHN_TXDESC_LEN &&
		    gsc->sc_txdsep[s]) {
			dsep_written++;
			return (s);
		}
	}
	FAIL("descriptor pointer not a TX buffer");
	return (0);
}

/* slots the chip may still read: queued units and an unread link */
static uint8_t owned[NSLOT];

static void
calc_owned(void)
{
	int e, s, guard;

	bzero(owned, sizeof (owned));
	if (linkpend >= 0)
		owned[linkpend] = 1;
	for (e = 0; e < nhwent; e++) {
		s = (e == 0 && cur_unit >= 0) ? cur_unit : hwent[e];
		if (e == 0 && cur_unit < 0 && linkpend >= 0)
			continue;
		for (guard = 0; s >= 0 && guard < NSLOT + 2; guard++) {
			owned[s] = 1;
			s = md[s].link ? slot_of_paddr(md[s].link) : -1;
		}
	}
}

static void
chip_write_check(int s, const char *what)
{
	calc_owned();
	if (owned[s])
		FAIL("driver wrote %s of slot %d while the chip may read it",
		    what, s);
}

int
ddi_dma_sync(ddi_dma_handle_t h, off_t off, size_t len, uint_t flags)
{
	uintptr_t s = (uintptr_t)h;

	if (s >= 1 && s <= NSLOT && flags == DDI_DMA_SYNC_FORDEV)
		chip_write_check((int)s - 1, "buffer");
	return (0);
}

void
athn_ath9k_txdesc(void *ah, void *desc, const athn_txdesc_t *d)
{
	int s = slot_of_kaddr(desc);

	chip_write_check(s, "descriptor");
	/* 6b-14: 40 MHz exactly on the MCS series of a SIMW40 run */
	{
		int i;
		uint_t fl;

		for (i = 0; i < ATHN_TX_SERIES; i++) {
			if (d->tries[i] == 0)
				continue;
			if (d->w40[i] != ((simw40 && d->ht[i]) ? 1U : 0U))
				FAIL("series %d (code 0x%02x) w40 %u", i,
				    d->code[i], d->w40[i]);
			if (d->ht[i] && (d->rate[i] & 0x60) != 0)
				FAIL("series %d hw rate 0x%02x keeps flag bits",
				    i, d->rate[i]);
			w40_checked++;
		}
		/* minimum start spacing (4 us) and 256 bytes per subframe */
		if ((d->aggr == ATHN_AGGR_FIRST || d->aggr == ATHN_AGGR_MIDDLE)
		    && d->ht[0]) {
			uint32_t min = mk_kbps_ht(d->code[0]) * 4 / 8000;

			fl = d->buf_len - d->pad + 4 + d->icv + 4 * d->ndelim;
			if (fl < 256 || (gsc->sc_aggr_dens == 4 && fl < min))
				FAIL("subframe %u bytes with %u delimiters, "
				    "needs %u (code 0x%02x)", fl, d->ndelim,
				    min, d->code[0]);
			delim_checked++;
		}
	}
	md[s].link = d->link;
	md[s].aggr = d->aggr;
	md[s].ndelim = d->ndelim;
	md[s].aggr_len = d->aggr_len;
	md[s].buf_len = d->buf_len;
	md[s].keyix = d->keyix;
	md[s].icv = d->icv;
	md[s].pad = d->pad;
	md[s].ok = 1;
}

void
athn_ath9k_set_link(void *ah, void *desc, unsigned int link)
{
	int s = slot_of_kaddr(desc);

	chip_write_check(s, "link");
	md[s].link = link;
}

void
athn_ath9k_txstart(void *ah, unsigned int q, unsigned int pa, int txe)
{
	int sl = slot_of_paddr(pa);

	if (chip_stopped)		/* TXD set: ignored until the reset */
		return;
	if (nhwent >= ATHN_TXFIFO_DEPTH)
		FAIL("9th queue entry");
	calc_owned();
	if (owned[sl])
		FAIL("slot %d handed to the chip twice", sl);
	hwent[nhwent++] = sl;
}

int
athn_ath9k_txstatus(void *ah, athn_txstatus_t *ts)
{
	if (s_n == 0)
		return (1);
	*ts = sring[s_head];
	s_head = (s_head + 1) % 4096;
	s_n--;
	return (0);
}

unsigned int
athn_ath9k_numtxpending(void *ah, unsigned int q)
{
	return (nhwent);
}

int
athn_ath9k_stop_txq(void *ah, unsigned int q)
{
	nhwent = 0;
	cur_unit = -1;
	linkpend = -1;
	chip_stopped = 1;
	return (0);
}

/* ---------------------------------------------------- AP model */
static double p_loss = 0.2, p_baloss = 0.02;
static int ap_w = 64;		/* AP's real window */
typedef struct apt {
	uint16_t ws;
	uint8_t rx[4096];	/* received (by seq) */
	uint8_t released[4096];	/* window moved past it, never received */
} apt_t;
static apt_t ap[8];

/* per frame bookkeeping (harness), by tid and seq */
typedef struct fr {
	uint8_t live;		/* handed to the driver, not finished */
	uint8_t done;		/* finished */
	uint8_t sent;		/* transmissions seen by the chip */
	uint8_t lastok;		/* the last status says acked */
	uint8_t gaveup, acked, plain;
	uint8_t swtry;		/* last seen */
	uint8_t atreset;	/* in flight at a reset */
	uint32_t magic;
	uint8_t key;		/* 6b-10: key entry + 1 it was built with */
} fr_t;
static fr_t frs[8][4096];

static int
rnd(double p)
{
	return ((double)(random() % 1000000) / 1e6 < p);
}

static void
ap_recv(int tid, uint16_t seq)
{
	apt_t *a = &ap[tid];
	uint_t off = (seq - a->ws) & 0xfff;

	if (off < (uint_t)ap_w) {
		a->rx[seq] = 1;
	} else if (off < 2048) {
		uint16_t nws = (seq - ap_w + 1) & 0xfff, x;

		for (x = a->ws; x != nws; x = (x + 1) & 0xfff)
			if (!a->rx[x])
				a->released[x] = 1;
		a->ws = nws;
		a->rx[seq] = 1;
	}
	/* else old: discarded */
}

static void
ap_bar(int tid, uint16_t ssn)
{
	apt_t *a = &ap[tid];
	uint16_t x;

	if (((ssn - a->ws) & 0xfff) >= 2048)
		return;
	for (x = a->ws; x != ssn; x = (x + 1) & 0xfff)
		if (!a->rx[x])
			a->released[x] = 1;
	a->ws = ssn;
}

/* ---------------------------------------------------- frames */
static uint16_t
frame_seq(int s)
{
	uint8_t *f = (uint8_t *)gsc->sc_txbuf[s].db_kaddr + ATHN_TXFRAME_OFF;

	return ((uint16_t)((f[22] | (f[23] << 8)) >> 4));
}

static int
frame_tid(int s)
{
	uint8_t *f = (uint8_t *)gsc->sc_txbuf[s].db_kaddr + ATHN_TXFRAME_OFF;

	return (f[0] == 0x88 ? f[24] & 0xf : -1);
}

static void
check_frame(int s)
{
	uint8_t *f = (uint8_t *)gsc->sc_txbuf[s].db_kaddr + ATHN_TXFRAME_OFF;
	int tid = frame_tid(s);
	uint16_t seq = frame_seq(s);
	uint32_t m;

	if (!md[s].ok)
		FAIL("slot %d sent with no descriptor", s);
	if (md[s].buf_len != gsc->sc_txlen[s] + gsc->sc_txpad[s])
		FAIL("slot %d descriptor length %u, frame %u", s,
		    md[s].buf_len, gsc->sc_txlen[s] + gsc->sc_txpad[s]);
	/* 6b-10: the key entry and the MIC follow the frame everywhere */
	if (md[s].keyix != gsc->sc_txkey[s] ||
	    md[s].icv != (gsc->sc_txkey[s] ? 8u : 0u))
		FAIL("slot %d descriptor key %u icv %u, frame key %u", s,
		    md[s].keyix, md[s].icv, gsc->sc_txkey[s]);
	if (tid >= 0 && frs[tid][seq].key != gsc->sc_txkey[s])
		FAIL("tid %d seq %u sent with key %u, built with %u", tid, seq,
		    gsc->sc_txkey[s], frs[tid][seq].key);
	if (tid < 0)
		return;
	bcopy(f + 28, &m, 4);
	if (m != frs[tid][seq].magic)
		FAIL("slot %d tid %d seq %u: payload %08x, want %08x", s, tid,
		    seq, m, frs[tid][seq].magic);
	if (frs[tid][seq].sent > 0 && !(f[1] & 0x08))
		FAIL("tid %d seq %u sent again without the Retry bit", tid,
		    seq);
	if (frs[tid][seq].sent == 0 && (f[1] & 0x08) &&
	    !frs[tid][seq].atreset)
		FAIL("tid %d seq %u first send has the Retry bit", tid, seq);
	frs[tid][seq].sent++;
}

#ifdef SIM_RC
/*
 * 6b-8 rate runs: loss per subframe and try by rate (piecewise linear in
 * Mb/s through MCS7, MCS13 and MCS15; lower rates scale down from MCS7),
 * times a per-try fade (0.5-1.5) when rc_fade; rc_fade 2 also makes
 * later subframes of an A-MPDU fare worse (0.4-1.6 x, by position) and a
 * single frame better (0.4 x), as with an ageing channel estimate.
 */
static double l7 = 0.05, l13 = 0.20, l15 = 0.35;
static int rc_fade = 1;
static uint64_t rc_acked_bytes, rc_sub_tx, rc_sub_ok;

static uint32_t
mk_kbps(uint8_t c)
{
	static const uint32_t ht20[8] = { 6500, 13000, 19500, 26000, 39000,
	    52000, 58500, 65000 };

	static const uint32_t ht40[8] = { 13500, 27000, 40500, 54000, 81000,
	    108000, 121500, 135000 };

	if (c & 0x80)		/* 6b-14: 0x20 = 40 MHz, streams in 0x18 */
		return (((c & 0x20) ? ht40 : ht20)[c & 7] *
		    (((c & 0x18) >> 3) + 1));
	return ((uint32_t)c * 500);
}

static double
mk_loss(uint8_t c)
{
	double k = mk_kbps(c & ~0x20) / 1000.0;	/* 6b-14: by MCS */

	if (!(c & 0x80))
		return (0.0);
	if (k <= 65)
		return (l7 * k / 65);
	if (k <= 104)
		return (l7 + (l13 - l7) * (k - 65) / 39);
	return (l13 + (l15 - l13) * (k - 104) / 26);
}

/* airtime of one try (independent of the driver's formula) */
static uint32_t
mk_air(uint8_t c, uint_t bytes, int aggr)
{
	uint32_t k = mk_kbps(c);

	if (!(c & 0x80))
		return (192 + bytes * 8 * 1000 / k + 10 + 304 + 50 + 67);
	return (40 + (bytes * 8 + 22) * 1000 / k + 16 + (aggr ? 32 : 28) +
	    28 + 67);
}

static void
rc_unit(int first, int *units, int n, int tid, athn_txstatus_t *ts)
{
	uint_t bytes = 0, i, t, k;
	int got;

	for (k = 0; k < (uint_t)n; k++)
		bytes += gsc->sc_txlen[units[k]] + 4 + (n > 1 ? 4 : 0);
	ts->status = ATHN_TXERR_XRETRY;
	ts->flags = 0;
	ts->seqnum = tid >= 0 ? frame_seq(first) : 0;
	for (i = 0; i < 4; i++) {
		uint8_t c = gsc->sc_txser[first][i];
		uint_t tries = gsc->sc_txtries[first][i];
		double loss;

		if (tries == 0)
			break;
		ts->rateindex = i;
		ts->longretry = tries;
		for (t = 0; t < tries; t++) {
			air_us += mk_air(c, bytes, n > 1);
			loss = mk_loss(c);
			if (rc_fade)
				loss *= 0.5 + (random() % 1000) / 1000.0;
			if (rc_fade == 2 && n == 1)	/* short frames fare */
				loss *= 0.4;		/* better (mode 2) */
			rc_sub_tx += n;
			if (n > 1) {
				uint32_t bm[2] = { 0, 0 };
				uint16_t ws;
				uint_t b;

				for (got = 0, k = 0; k < (uint_t)n; k++)
					if (!rnd(rc_fade != 2 ? loss : loss *
					    (0.4 + 1.2 * k / (n - 1)))) {
						ap_recv(tid, frame_seq(units[k]));
						got++;
					}
				rc_sub_ok += got;
				if (got == 0 || rnd(p_baloss))
					continue;
				ws = ap[tid].ws;
				for (b = 0; b < 64; b++)
					if (ap[tid].rx[(ws + b) & 0xfff] &&
					    !ap[tid].released[(ws + b) & 0xfff])
						bm[b >> 5] |= 1U << (b & 31);
				ts->status = 0;
				ts->flags = ATHN_TX_BA;
				ts->seqnum = ws;
				ts->ba_low = bm[0];
				ts->ba_high = bm[1];
				ts->longretry = t;
				for (k = 0; k < (uint_t)n; k++) {
					uint16_t q = frame_seq(units[k]);
					uint_t idx = (q - ws) & 0xfff;

					frs[tid][q].lastok = idx < 64 &&
					    (bm[idx >> 5] & (1U << (idx & 31)));
					if (frs[tid][q].lastok)
						rc_acked_bytes +=
						    gsc->sc_txlen[units[k]];
				}
				return;
			}
			if (rnd(loss))
				continue;
			rc_sub_ok++;
			if (tid >= 0 && gsc->sc_txtid[first] >= 0)
				ap_recv(tid, frame_seq(first));
			ts->status = 0;
			ts->flags = ATHN_TX_ACKED;
			ts->longretry = t;
			if (tid >= 0)
				frs[tid][frame_seq(first)].lastok = 1;
			rc_acked_bytes += gsc->sc_txlen[first];
			return;
		}
	}
	for (k = 0; tid >= 0 && k < (uint_t)n; k++)
		frs[tid][frame_seq(units[k])].lastok = 0;
}
#endif

static uint_t st_ampdu, st_single, st_sub, st_maxn, st_maxoff;

/* the chip sends one unit and queues its status */
static int
chip_step(void)
{
	int s, first, units[64], n = 0, tid, k, guard;
	athn_txstatus_t ts;
	uint16_t low;
	uint_t lr;

	if (nhwent == 0)
		return (0);
	if (cur_unit < 0) {
		if (linkpend >= 0) {	/* read the link now */
			uint_t l = md[linkpend].link;

			linkpend = -1;
			if (l == 0) {	/* entry over */
				for (k = 1; k < nhwent; k++)
					hwent[k - 1] = hwent[k];
				nhwent--;
				return (1);
			}
			cur_unit = slot_of_paddr(l);
		} else {
			cur_unit = hwent[0];
		}
	}
	first = cur_unit;
	s = first;
	if (md[s].aggr == ATHN_AGGR_NONE) {
		units[n++] = s;
	} else {
		if (md[s].aggr != ATHN_AGGR_FIRST)
			FAIL("unit starts with aggr %u", md[s].aggr);
		for (guard = 0; guard < 70; guard++) {
			units[n++] = s;
			if (md[s].aggr == ATHN_AGGR_LAST)
				break;
			if (n > 1 && md[s].aggr != ATHN_AGGR_MIDDLE)
				FAIL("subframe aggr %u", md[s].aggr);
			if (md[s].aggr_len != md[first].aggr_len)
				FAIL("aggr_len differs");
			if (md[s].link == 0) {
				FAIL("A-MPDU chain ends early");
				break;
			}
			s = slot_of_paddr(md[s].link);
		}
		if (n < 2 || n > 64)
			FAIL("A-MPDU of %d", n);
		/* 6b-10: aggr_len from the subframes (FCS and MIC in) */
		{
			uint_t al = 0, bpad = 0, j;

			for (j = 0; j < (uint_t)n; j++) {
				uint_t fl = md[units[j]].buf_len -
				    md[units[j]].pad + 4 + md[units[j]].icv;
				uint_t delta = 4 + fl;

				al += bpad + delta;
				bpad = ((4 - (delta % 4)) % 4) +
				    4 * md[units[j]].ndelim;
			}
			if (al != md[first].aggr_len)
				FAIL("aggr_len %u, subframes add up to %u",
				    md[first].aggr_len, al);
			aggr_checked++;
		}
	}
	if (s_n >= gsc->sc_txf_n || gsc->sc_txfifo[(gsc->sc_txf_head + s_n) %
	    ATHN_TXBUF_N] != (uint_t)first)
		FAIL("chip sends unit %d, driver expects %d (s_n %u, txf_n %u)",
		    first, s_n < gsc->sc_txf_n ? (int)gsc->sc_txfifo[
		    (gsc->sc_txf_head + s_n) % ATHN_TXBUF_N] : -1, s_n,
		    gsc->sc_txf_n);
	if (n > 1 && gsc->sc_txpr8[first] != 0)		/* 6b-8 */
		for (k = 0; k < n; k++) {
			int tt = frame_tid(units[k]);

			if (tt >= 0 && frs[tt][frame_seq(units[k])].sent > 0)
				FAIL("probe A-MPDU carries seq %u sent again",
				    frame_seq(units[k]));
		}
	for (k = 0; k < n; k++)
		check_frame(units[k]);
	tid = frame_tid(first);
	bzero(&ts, sizeof (ts));
	ts.qid = gsc->sc_txq;
#ifdef SIM_RC
	if (rc_mode) {
		rc_unit(first, units, n, tid, &ts);
		goto queued;
	}
#endif
	if (n > 1) {
		uint_t wnd = gsc->sc_batx_wnd[tid];
		uint32_t bm[2] = { 0, 0 };
		int got = 0;

		st_ampdu++;
		st_sub += n;
		if ((uint_t)n > st_maxn)
			st_maxn = n;
		if (athn_aq_low(gsc, tid, &low))
			for (k = 0; k < n; k++) {
				uint_t o = (frame_seq(units[k]) - low) & 0xfff;

				if (o >= wnd)
					FAIL("subframe seq %u is %u from the "
					    "lowest unfinished %u", frame_seq(
					    units[k]), o, low);
				if (o > st_maxoff)
					st_maxoff = o;
			}
		for (k = 0; k < n; k++)
			if (!rnd(p_loss)) {
				ap_recv(tid, frame_seq(units[k]));
				got++;
			}
		if (got == 0 || rnd(p_baloss)) {	/* no block ack seen */
			ts.status = ATHN_TXERR_XRETRY;
			ts.longretry = 10;
		} else {
			uint16_t ws = ap[tid].ws;
			uint_t i;

			for (i = 0; i < 64; i++)
				if (ap[tid].rx[(ws + i) & 0xfff] &&
				    !ap[tid].released[(ws + i) & 0xfff])
					bm[i >> 5] |= 1U << (i & 31);
			ts.flags = ATHN_TX_BA;
			ts.seqnum = ws;
			ts.ba_low = bm[0];
			ts.ba_high = bm[1];
			ts.longretry = random() % 3;
		}
		for (k = 0; k < n; k++) {
			uint16_t q = frame_seq(units[k]);
			uint_t idx = (q - ts.seqnum) & 0xfff;

			frs[tid][q].lastok = (ts.flags & ATHN_TX_BA) &&
			    (idx >= 2048 || (idx < 64 &&
			    (((idx < 32) ? bm[0] : bm[1]) &
			    (1U << (idx & 31)))));
		}
	} else {
		int ok = 0, t;

		st_single++;
		for (t = 0; t < 7 && !ok; t++)
			ok = !rnd(p_loss + 0.3);
		if (ok && tid >= 0 && gsc->sc_txtid[first] >= 0)
			ap_recv(tid, frame_seq(first));
		ts.status = ok ? 0 : ATHN_TXERR_XRETRY;
		ts.flags = ok ? ATHN_TX_ACKED : 0;
		ts.seqnum = tid >= 0 ? frame_seq(first) : 0;
		ts.longretry = ok ? t - 1 : 7;
		if (tid >= 0)
			frs[tid][frame_seq(first)].lastok = ok;
	}
#ifdef SIM_RC
queued:
#endif
	lr = units[n - 1];
	sring[(s_head + s_n) % 4096] = ts;
	s_n++;
	/* next unit: the link of this one's last descriptor, read later */
	cur_unit = -1;
	if (md[lr].link != 0) {
		linkpend = lr;
	} else {		/* the end of the entry */
		for (k = 1; k < nhwent; k++)
			hwent[k - 1] = hwent[k];
		nhwent--;
	}
	return (1);
}

/* ---------------------------------------------------- driver glue */
static int pick_calls;
#ifndef SIM_RC

static int
athn_pick_rates(athn_softc_t *sc, const struct ieee80211_rateset *rs,
    boolean_t group, boolean_t data, athn_txdesc_t *d, int pmode,
    boolean_t *probed)
{
	int idx = sc->sc_rc_idx, s = 0, j;

	pick_calls++;
	if (pmode == ATHN_PICK_PROBE && idx + 1 < sc->sc_rc_n) {
		athn_series(d, s++, sc->sc_rc_rate[idx + 1], 2);
		sc->sc_rc_probes++;
		if (probed)
			*probed = B_TRUE;
	}
	athn_series(d, s++, sc->sc_rc_rate[idx], 3);
	for (j = idx - 1; j >= 0 && s < 4; j--)
		athn_series(d, s++, sc->sc_rc_rate[j], 2);
	return (idx);
}

static uint64_t fb_n, fb_ok;

static void
athn_rc_feedback(athn_softc_t *sc, int slot, const athn_txstatus_t *ts,
    uint_t nf, uint_t nok)
{
	fb_n += nf;
	fb_ok += nok;
}

static void
athn_rc_str(uint8_t r, char *buf, size_t len)
{
	buf[0] = 'r';
	buf[1] = 0;
}
#endif

static uint_t bars;

static int
athn_send(ieee80211com_t *ic, mblk_t *m, uint8_t type)
{
	uint8_t *f = m->b_rptr;
	int tid = f[17] >> 4;
	uint16_t ssn = (uint16_t)((f[18] | (f[19] << 8)) >> 4), low;

	bars++;
	if (athn_aq_low(gsc, tid, &low) &&
	    ((ssn - low) & 0xfff) != 0 && ((ssn - low) & 0xfff) < 2048)
		FAIL("BAR to %u passes unfinished seq %u", ssn, low);
	ap_bar(tid, ssn);
	freemsg(m);
	return (0);
}

/* @@EXTRACTED@@ */

/* ---------------------------------------------------- the runs */
static ieee80211_node_t bss;
static uint16_t nextseq[8];
static uint_t to_send[8], sent_n[8];
static int tids[2] = { 0, 6 };
static int ntids = 1;
static int chipp = 40;

static void settle(void);

/* the athn_send() TID-queue path for one data frame */
static int
sim_send(int tid)
{
	athn_softc_t *sc = gsc;
	athn_txdesc_t d;
	int slot, k;
	uint16_t seq = nextseq[tid];
	uint8_t *f;
	uint_t len = (random() % 4 == 0) ? 60 + random() % 120 :
	    1400 + random() % 140;

	athn_tx_reap(sc);
	settle();		/* 6b-8: every reap (the try count check) */
	if (!athn_tx_room(sc, B_TRUE))
		return (0);
	if ((slot = athn_tx_slot(sc, B_TRUE)) < 0)
		return (0);
	f = (uint8_t *)sc->sc_txbuf[slot].db_kaddr + ATHN_TXFRAME_OFF;
	bzero(f, len + 2);
	f[0] = 0x88;
	f[1] = 0x41;
	f[22] = (uint8_t)(seq << 4);
	f[23] = (uint8_t)(seq >> 4);
	f[24] = (uint8_t)tid;
	bzero(&frs[tid][seq], sizeof (fr_t));		/* 6b-8: seq wrap */
	ap[tid].rx[seq] = ap[tid].released[seq] = 0;
	frs[tid][seq].magic = (uint32_t)random();
	bcopy(&frs[tid][seq].magic, f + 28, 4);
	frs[tid][seq].live = 1;
	bzero(&d, sizeof (d));
	sc->sc_txrc[slot] = (int8_t)athn_pick_rates(sc, NULL, 0, 1, &d,
	    ATHN_PICK_NOPROBE, NULL);
	d.pad = 2;
	d.buf_paddr = sc->sc_txbuf[slot].db_paddr + ATHN_TXFRAME_OFF;
	d.buf_len = len + 2;
	if (simkey && seq % 3 != 0) {	/* 6b-10: as athn_send() with hwe 4 */
		d.keyix = 5;
		d.icv = 8;
		keyed++;
	}
	frs[tid][seq].key = (uint8_t)d.keyix;
	sim_dsep();
	athn_txd_place(sc, slot);
	athn_ath9k_txdesc(sc->sc_ah9k, athn_txd_va(sc, slot), &d);
	sc->sc_txbusy[slot] = B_TRUE;
	sc->sc_txlen[slot] = len;
	sc->sc_txtype[slot] = IEEE80211_FC0_TYPE_DATA;
	for (k = 0; k < 4; k++) {
		sc->sc_txser[slot][k] = (uint8_t)d.code[k];
		sc->sc_txtries[slot][k] = (uint8_t)d.tries[k];
	}
	sc->sc_txtid[slot] = (int8_t)tid;
	sc->sc_txseq[slot] = seq;
	sc->sc_txnext[slot] = -1;
	sc->sc_txnsub[slot] = 1;
	sc->sc_txpad[slot] = 2;
	sc->sc_txkey[slot] = (uint8_t)d.keyix;
	sc->sc_txaq[slot] = B_TRUE;
	sc->sc_txswtry[slot] = 0;
	sc->sc_txrq[slot] = B_FALSE;
	if (!(sc->sc_aggr_run & (1 << tid)))
		sc->sc_bar_lastv &= ~(1 << tid);
	sc->sc_aggr_run |= 1 << tid;
	athn_aq_put(sc, tid, slot);
	athn_aggr_sched(sc);
	nextseq[tid] = (seq + 1) & 0xfff;
	sent_n[tid]++;
	return (1);
}

/* a frame outside any session (TCP ACK, management): straight in */
static void
sim_plain(void)
{
	athn_softc_t *sc = gsc;
	athn_txdesc_t d;
	int slot;
	uint8_t *f;

	athn_tx_reap(sc);
	settle();
	if ((slot = athn_tx_slot(sc, B_FALSE)) < 0)
		return;
	f = (uint8_t *)sc->sc_txbuf[slot].db_kaddr + ATHN_TXFRAME_OFF;
	bzero(f, 64);
	f[0] = 0x08;
	bzero(&d, sizeof (d));
	(void) athn_pick_rates(sc, NULL, 0, 1, &d, ATHN_PICK_NOPROBE, NULL);
	d.buf_paddr = sc->sc_txbuf[slot].db_paddr + ATHN_TXFRAME_OFF;
	d.buf_len = 60;
	sim_dsep();
	athn_txd_place(sc, slot);
	athn_ath9k_txdesc(sc->sc_ah9k, athn_txd_va(sc, slot), &d);
	sc->sc_txbusy[slot] = B_TRUE;
	sc->sc_txlen[slot] = 60;
	sc->sc_txtype[slot] = IEEE80211_FC0_TYPE_DATA;
	sc->sc_txrc[slot] = -1;
	sc->sc_txtid[slot] = -1;
	sc->sc_txnext[slot] = -1;
	sc->sc_txnsub[slot] = 1;
	sc->sc_txpad[slot] = 0;
	sc->sc_txkey[slot] = 0;
	sc->sc_txaq[slot] = B_FALSE;
	sc->sc_txswtry[slot] = 0;
	sc->sc_txrq[slot] = B_FALSE;
	athn_tx_submit(sc, slot, slot);
}

/* frames of TID queues that are queued or in flight, by tid/seq */
static uint8_t snap[8][4096];
static uint8_t snaptry[8][4096];

static void
take_snap(uint8_t (*m)[4096])
{
	athn_softc_t *sc = gsc;
	uint_t t, k;
	int s;

	bzero(m, sizeof (snap));
	for (t = 0; t < 8; t++)
		for (k = 0; k < sc->sc_aq_n[t]; k++) {
			s = sc->sc_aq[t][(sc->sc_aq_head[t] + k) % ATHN_AQ_N];
			if (m[t][sc->sc_txseq[s]])
				FAIL("tid %u seq %u queued twice", t,
				    sc->sc_txseq[s]);
			m[t][sc->sc_txseq[s]] = 1;
			snaptry[t][sc->sc_txseq[s]] = sc->sc_txswtry[s];
			if (!sc->sc_txbusy[s])
				FAIL("queued slot %d not busy", s);
		}
	for (k = 0; k < sc->sc_txf_n; k++) {
		int u = sc->sc_txfifo[(sc->sc_txf_head + k) % ATHN_TXBUF_N];

		if (!sc->sc_txaq[u] || sc->sc_txtid[u] < 0)
			continue;
		for (s = u; s >= 0; s = sc->sc_txnext[s]) {
			t = sc->sc_txtid[u];
			if (m[t][sc->sc_txseq[s]])
				FAIL("tid %u seq %u twice (in flight)", t,
				    sc->sc_txseq[s]);
			m[t][sc->sc_txseq[s]] = 1;
			snaptry[t][sc->sc_txseq[s]] = sc->sc_txswtry[s];
		}
	}
}

static uint_t n_acked, n_given, n_flushed;
static int flushing;

/* frames gone from the queues and the air since the last snapshot */
static void
settle(void)
{
	static uint8_t now[8][4096];
	int t, q;

	take_snap(now);
	for (t = 0; t < settle_tmax; t++)
		for (q = 0; q < 4096; q++) {
			fr_t *f = &frs[t][q];

			if (now[t][q] && !f->live)
				FAIL("tid %d seq %u back after it finished",
				    t, q);
			if (!snap[t][q] || now[t][q])
				continue;
			if (!f->live) {
				FAIL("tid %d seq %u vanished twice", t, q);
				continue;
			}
			f->live = 0;
			f->done = 1;
			if (flushing) {
				f->plain = 1;
				n_flushed++;
			} else if (f->lastok) {
				f->acked = 1;
				n_acked++;
				if (!ap[t].rx[q] && !(ap_w < 64 &&
				    ap[t].released[q]))
					FAIL("tid %d seq %u acked, AP never "
					    "got it", t, q);
			} else {
				f->gaveup = 1;
				n_given++;
				if (athn_ampdu_retry > 0 &&
				    snaptry[t][q] + 1 < athn_ampdu_retry &&
				    gsc->sc_rt_clonefail == 0 &&
				    gsc->sc_rt_nosess == 0)
					FAIL("tid %d seq %u given up after %u "
					    "tries", t, q, snaptry[t][q] + 1);
			}
		}
	bcopy(now, snap, sizeof (snap));
}

static void
drv_reap(void)
{
	athn_tx_reap(gsc);
	settle();
}

static uint_t resets;

static void
drv_reset(void)
{
	uint_t k;
	int s;

	for (k = 0; k < gsc->sc_txf_n; k++) {
		int u = gsc->sc_txfifo[(gsc->sc_txf_head + k) % ATHN_TXBUF_N];

		for (s = u; s >= 0; s = gsc->sc_txnext[s])
			if (gsc->sc_txtid[s] >= 0)
				frs[gsc->sc_txtid[s]][gsc->sc_txseq[s]].
				    atreset = 1;
	}
	athn_tx_stop(gsc);
	settle();
	/* the chip reset: whatever athn_tx_stop() still handed over is gone */
	nhwent = 0;
	cur_unit = linkpend = -1;
	chip_stopped = 0;
	s_head = s_n = 0;
	gsc->sc_tx_on = B_TRUE;
	athn_aggr_sched(gsc);
	settle();
	resets++;
}

static void
drv_softint(void)
{
	softint_pending = 0;
	athn_bar_send(gsc);
	settle();
}

static void
setup(void)
{
	athn_softc_t *sc;
	int i;
	static const uint8_t mcs[] = { 0x83, 0x84, 0x85, 0x86, 0x87, 0x8c,
	    0x8d };

	sc = gsc = calloc(1, sizeof (athn_softc_t));
	simkey = getenv("SIMKEY") != NULL ? atoi(getenv("SIMKEY")) : 0;
	simdsep = getenv("SIMDSEP") != NULL ? atoi(getenv("SIMDSEP")) : 0;
	simw40 = getenv("SIMW40") != NULL ? atoi(getenv("SIMW40")) : 0;
	sc->sc_txd.db_kaddr = calloc(1, NSLOT * ATHN_TXDESC_LEN);
	sc->sc_txd.db_paddr = DSEP_BASE;
	sc->sc_txd.db_dmah = (ddi_dma_handle_t)(uintptr_t)0x8888;
	for (i = 0; i < NSLOT; i++) {
		sc->sc_txbuf[i].db_kaddr = calloc(1, ATHN_TXBUF_SIZE);
		sc->sc_txbuf[i].db_paddr = (uint32_t)(i + 1) * 0x10000;
		sc->sc_txbuf[i].db_dmah = (ddi_dma_handle_t)(uintptr_t)(i + 1);
		sc->sc_txnext[i] = -1;
	}
	sc->sc_txsts.db_dmah = (ddi_dma_handle_t)(uintptr_t)0x7777;
	sc->sc_txsts_cur = &sc->sc_txsts;		/* 6b-11 */
	for (i = 0; i < 8; i++)
		sc->sc_batx_wnd[i] = 64;
	sc->sc_tx_stale = -1;
	sc->sc_tx_ready = sc->sc_tx_on = sc->sc_intr_on = B_TRUE;
	sc->sc_softint_ok = B_TRUE;
	sc->sc_txq = 1;
	sc->sc_rc_on = sc->sc_ht_on = B_TRUE;
	sc->sc_rc_n = sizeof (mcs);
	for (i = 0; i < sc->sc_rc_n; i++)
		sc->sc_rc_rate[i] = mcs[i] | (simw40 ? 0x20 : 0);
	sc->sc_rc_idx = 4;
	sc->sc_aggr_maxlen = 65535;
	sc->sc_aggr_dens = 4;
	sc->sc_ic.ic_state = IEEE80211_S_RUN;
	sc->sc_ic.ic_bss = &bss;
	for (i = 0; i < 4; i++)
		bss.in_tx_ampdu[i].txa_flags = IEEE80211_AGGR_RUNNING;
}

#ifdef SIM_RC
/*
 * 6b-8 rate runs: ./simrc rc seed secs l15/l13/l7 [l15/l13/l7 at secs/3]
 * [... at 2secs/3] [rc_ampdu] [series] [fade] [verbose]
 * Saturated TID 0; prints the time at each rate, changes, flips per 5 s,
 * goodput, subframes sent again, and the best rate by the loss model.
 */
static void
parse_loss(const char *a)
{
	int v[3] = { 0, 0, 0 }, i = 0;

	for (; *a && i < 3; a++) {
		if (*a == '/') {
			i++;
			continue;
		}
		v[i] = v[i] * 10 + (*a - '0');
	}
	l15 = v[0] / 100.0;
	l13 = v[1] / 100.0;
	l7 = v[2] / 100.0;
}

static int
oracle(athn_softc_t *sc, double *best)
{
	int k, bi = -1;
	double b = 0;

	for (k = 0; k < sc->sc_rc_n; k++) {
		uint8_t c = sc->sc_rc_rate[k];
		uint_t nf = (c & 0x80) ? 32 : 1, by;
		double g;

		if (c & 0x80) {
			by = mk_kbps(c) / 2;		/* 4 ms */
			if (nf * 1544 > by)
				nf = by / 1544 ? by / 1544 : 1;
		}
		by = nf * 1544;
		g = (1 - mk_loss(c)) * nf * 1500 * 8.0 / mk_air(c, by, nf > 1);
		if (g > b) {
			b = g;
			bi = k;
		}
	}
	*best = b;
	return (bi);
}

static int
rc_main(int argc, char **argv)
{
	athn_softc_t *sc;
	int seed = atoi(argv[2]), secs = atoi(argv[3]), k, i, last = -1;
	const char *ph[3] = { argv[4], argc > 5 && argv[5][0] != '-' ?
	    argv[5] : NULL, argc > 6 && argv[6][0] != '-' ? argv[6] : NULL };
	static const uint8_t ladder[] = { 2, 0x80, 0x81, 0x82, 0x83, 0x84,
	    0x85, 0x86, 0x87, 0x8c, 0x8d, 0x8e, 0x8f };
	uint_t at[20], changes = 0, maxin5 = 0, win[64], nwin, late = 0;
	uint64_t next = 500000, bytes0 = 0, t0 = 0, nping = 0, t13 = 0;
	int ping = 0, kfirst;
	int phase = 0, curph = -1;
	double ob;
	char rs[16];

	bzero(at, sizeof (at));
	bzero(win, sizeof (win));
	if (argc > 7)
		athn_rc_ampdu = atoi(argv[7]);
	if (argc > 8)
		athn_rc_series = atoi(argv[8]);
	if (argc > 9)
		rc_fade = atoi(argv[9]);
	verbose_dev = argc > 10 ? atoi(argv[10]) : 0;
	/* 6b-9: start_hi (default the driver's), ping: one frame / 20 ms */
	if (argc > 11)
		athn_rc_start_hi = atoi(argv[11]);
	if (argc > 12)
		ping = atoi(argv[12]);
	if (argc > 13)
		athn_rc_sprobe = atoi(argv[13]);
	srandom(seed);
	rc_mode = 1;
	settle_tmax = 1;
	p_baloss = 0.001;
	setup();
	sc = gsc;
	sc->sc_rc_n = sizeof (ladder);
	for (k = 0; k < sc->sc_rc_n; k++) {
		sc->sc_rc_rate[k] = ladder[k] |
		    ((simw40 && (ladder[k] & 0x80)) ? 0x20 : 0);
		sc->sc_rc_prob[k] = -1;
	}
	sc->sc_rc_idx = athn_rc9_start(sc, 2);	/* as athn_rc_init() */
	kfirst = sc->sc_rc_idx;
	sc->sc_rc8_nsub = 16;
	sc->sc_rc8_len = 1500;
	sc->sc_rc8_pup = B_TRUE;
	sc->sc_aggr_dens = 4;
	sc->sc_dip = NULL;
	nextseq[0] = 100;
	ap[0].ws = 100;
	to_send[0] = 0xffffffff;
	nwin = (uint_t)secs / 5 + 1;
	while (air_us < (uint64_t)secs * 1000000) {
		int guard;

		phase = (ph[2] && air_us >= (uint64_t)secs * 2000000 / 3) ? 2 :
		    (ph[1] && air_us >= (uint64_t)secs * 1000000 / 3) ? 1 : 0;
		if (phase != curph) {
			if (curph >= 0)
				P("  phase %d: goodput %.1f Mb/s\n", curph,
				    (rc_acked_bytes - bytes0) * 8.0 /
				    (air_us - t0));
			bytes0 = rc_acked_bytes;
			t0 = air_us;
			curph = phase;
			parse_loss(ph[phase]);
			k = oracle(sc, &ob);
			athn_rc_str(sc->sc_rc_rate[k], rs, sizeof (rs));
			P("  phase %d (loss MCS15 %d%% MCS13 %d%% MCS7 %d%%): "
			    "best by the model %s, %.1f Mb/s\n", phase,
			    (int)(l15 * 100), (int)(l13 * 100),
			    (int)(l7 * 100), rs, ob);
		}
		if (!ping) {
			for (guard = 0; guard < 80 && sim_send(0); guard++)
				settle();
		} else if (air_us >= nping && sc->sc_aq_total == 0 &&
		    sc->sc_txf_n == 0) {		/* ping: singles only */
			if (sim_send(0))
				settle();
			nping = air_us + 20000;
		}
		if (!chip_step() && sc->sc_aq_total == 0 && sc->sc_txf_n == 0)
			air_us += 100;
		drv_reap();
		if (softint_pending)
			drv_softint();
		if (sim_fail)
			break;
		if (sc->sc_rc_idx != last) {
			/* 6b-9: never up to a rate under 50% */
			if (last >= 0 && sc->sc_rc_idx > last &&
			    sc->sc_rc_prob[sc->sc_rc_idx] < 500)
				FAIL("up-step %d -> %d to a rate at %d/1000",
				    last, sc->sc_rc_idx,
				    sc->sc_rc_prob[sc->sc_rc_idx]);
			if (t13 == 0 &&
			    (sc->sc_rc_rate[sc->sc_rc_idx] & ~0x20) >= 0x8d)
				t13 = air_us + 1;
			if (last >= 0) {
				changes++;
				win[(air_us / 5000000) % 64]++;
				if (air_us >= 10000000)
					late++;
			}
			last = sc->sc_rc_idx;
		}
		while (air_us >= next) {
			at[sc->sc_rc_idx]++;
			next += 500000;
		}
	}
	P("  phase %d: goodput %.1f Mb/s\n", curph,
	    (rc_acked_bytes - bytes0) * 8.0 / (air_us - t0));
	for (i = 2; i < (int)nwin && i < 64; i++)
		if (win[i] > maxin5)
			maxin5 = win[i];
	if (t13 == 0 && (sc->sc_rc_rate[kfirst] & ~0x20) >= 0x8d)
		t13 = 1;
	P("start %s, ping %d, single probes %u up %u down, refused-under-50%% "
	    "%u, fast waits %u; first at MCS13+ %s%.1f s\n",
	    (athn_rc_str(sc->sc_rc_rate[kfirst], rs, sizeof (rs)), rs), ping,
	    sc->sc_rc9_spu, sc->sc_rc9_spd, sc->sc_rc9_low50,
	    sc->sc_rc9_fwait, t13 ? "" : "never ", t13 ? (t13 - 1) / 1e6 : 0);
	P("seed %d %ds rc_ampdu %d series %d fade %d: goodput %.1f Mb/s; "
	    "changes %u (after 10 s %u, most in a 5 s window then %u; up %u down %u, fast "
	    "%u+%u, held %u); subframes sent again %.1f%% (tries lost "
	    "%.1f%%), given up %u; A-MPDUs %u avg %.1f, probes %u/%u "
	    "cut %u, series 1 %u; half-seconds:", seed, secs,
	    athn_rc_ampdu, athn_rc_series, rc_fade,
	    rc_acked_bytes * 8.0 / air_us, changes, late, maxin5, sc->sc_rc_up,
	    sc->sc_rc_down, sc->sc_rc8_fast50, sc->sc_rc8_fastba,
	    sc->sc_rc8_held, sc->sc_ag_sub ? 100.0 * (sc->sc_ag_badfrm) /
	    (double)sc->sc_ag_sub : 0, rc_sub_tx ? 100.0 * (rc_sub_tx -
	    rc_sub_ok) / (double)rc_sub_tx : 0, sc->sc_rt_given, sc->sc_ag_n,
	    sc->sc_ag_n ? (double)sc->sc_ag_sub / sc->sc_ag_n : 0,
	    sc->sc_rc8_pu, sc->sc_rc8_pd, sc->sc_rc8_pstop, sc->sc_rc8_ser1);
	for (k = 0; k < sc->sc_rc_n; k++)
		if (at[k]) {
			athn_rc_str(sc->sc_rc_rate[k], rs, sizeof (rs));
			P(" %s:%u", rs, at[k]);
		}
	P(" %s\n", sim_fail ? "FAILED" : "ok");
	return (sim_fail ? 1 : 0);
}
#endif

static int tx_main(int, char **);

int
main(int argc, char **argv)
{
#ifdef SIM_RC
	if (argc > 1 && argv[1][0] == 'r')
		return (rc_main(argc, argv));
#endif
	return (tx_main(argc, argv));
}

static int
tx_main(int argc, char **argv)
{
	int seed = atoi(argv[1]), nfr = atoi(argv[2]), t, i;
	int resetp = atoi(argv[5]), plainp = atoi(argv[6]);
	int sessend = argc > 8 ? atoi(argv[8]) : 0;
	long step, idle = 0;
	athn_softc_t *sc;

	if (seed == -1) {	/* unit test: a BAR waits for a lower frame */
		uint_t b0;
		int sl;

		setup();
		sc = gsc;
		nextseq[0] = 10;
		to_send[0] = 1;
		(void) sim_send(0);	/* seq 10, goes to the chip */
		athn_bar_want(sc, 0, 26);
		b0 = bars;
		athn_bar_send(sc);
		P("unit: BAR with seq 10 in flight: sent %u, held mask %x, "
		    "count %u\n", bars - b0, sc->sc_bar_heldm, sc->sc_rt_barheld);
		if (bars != b0 || !(sc->sc_bar_heldm & 1) || !(sc->sc_bar_want & 1))
			FAIL("BAR not held");
		while (chip_step())
			;
		athn_tx_reap(sc);
		sl = sc->sc_aq_n[0];
		P("unit: after the status: queued %d, in flight %u, softint %d\n",
		    sl, sc->sc_txf_n, softint_pending);
		athn_bar_send(sc);
		P("unit: BARs sent %u, held mask %x, want %x, last %u\n",
		    bars - b0, sc->sc_bar_heldm, sc->sc_bar_want,
		    sc->sc_bar_last[0]);
		if (frs[0][10].lastok && (bars - b0 != 1 || sc->sc_bar_last[0] != 26))
			FAIL("BAR not sent after the lower frame finished");
		P("unit: %s\n", sim_fail ? "FAILED" : "ok");
		return (sim_fail);
	}
	srandom(seed);
	abort_on_fail = argc > 12;
	p_loss = atoi(argv[3]) / 100.0;
	ap_w = atoi(argv[4]);
	athn_ampdu_retry = atoi(argv[7]);
	if (argc > 9)
		athn_ampdu_depth = atoi(argv[9]);
	if (argc > 10)
		ntids = atoi(argv[10]);
	if (argc > 11)
		chipp = atoi(argv[11]);
	setup();
	sc = gsc;
	for (t = 0; t < ntids; t++) {
		nextseq[tids[t]] = (uint16_t)((seed * 977 + 4000) & 0xfff);
		ap[tids[t]].ws = nextseq[tids[t]];
		to_send[tids[t]] = nfr;
	}
	for (step = 0; step < 20000000; step++) {
		int busy = 0, r = random() % 100;

		for (t = 0; t < ntids; t++) {
			int tid = tids[t];

			if (sent_n[tid] < to_send[tid])
				busy = 1;
			if (sent_n[tid] < to_send[tid] && r < 45 &&
			    sim_send(tid))
				settle();
		}
		if (plainp && random() % 1000 < plainp && busy)
			sim_plain();
		if (random() % 100 < chipp && chip_step())
			busy = 1;
		if (random() % 100 < 30)
			drv_reap();
		if (softint_pending && random() % 100 < 20)
			drv_softint();
		if (resetp && busy && random() % 100000 < resetp)
			drv_reset();
		if (sessend && sent_n[tids[0]] == (uint_t)sessend &&
		    (sc->sc_aggr_run & (1 << tids[0]))) {
			flushing = 1;
			sc->sc_aggr_run &= ~(1 << tids[0]);
			athn_aq_flush(sc, tids[0], B_TRUE);
			settle();
			flushing = 0;
			bss.in_tx_ampdu[TID_TO_WME_AC(tids[0])].txa_flags = 0;
			to_send[tids[0]] = sent_n[tids[0]];
		}
		if (!busy && sc->sc_aq_total == 0 && sc->sc_txf_n == 0 &&
		    nhwent == 0 && s_n == 0) {
			drv_reap();
			if (softint_pending)
				drv_softint();
			if (++idle > 50)
				break;
		} else {
			idle = 0;
		}
		if (sim_fail)
			break;
	}
	/* drain */
	drv_reap();
	if (step >= 20000000)
		FAIL("stall: %u queued, %u in flight, %d entries",
		    sc->sc_aq_total, sc->sc_txf_n, nhwent);
	for (t = 0; t < ntids; t++) {
		int tid = tids[t];
		uint_t k;

		for (k = 0; k < 4096; k++)
			if (frs[tid][k].live)
				FAIL("tid %d seq %u never finished", tid, k);
	}
	{
		uint_t busy = 0;

		for (i = 0; i < NSLOT; i++)
			if (sc->sc_txbusy[i] && i != sc->sc_tx_stale)
				busy++;
		if (busy)
			FAIL("%u TX buffers leaked", busy);
	}
	if (sc->sc_bar_want && sc->sc_bar_heldm)
		FAIL("BAR still held at the end");
	if (simdsep && dsep_written == 0)
		FAIL("SIMDSEP set but no descriptor written in the block");
	if (simdsep)
		P("[dsep %u] ", dsep_written);
	if (simw40)		/* 6b-14 */
		P("[w40: series %u, delimiter checks %u] ", w40_checked,
		    delim_checked);
	if (getenv("SIMHOLD") != NULL)	/* 6b-15 */
		P("[hold: waits %u (again %u), %u us, longest %u us (seq %u, "
		    "%u tries); window ends %u (start in flight %u, again %u); "
		    "empty %u] ", sc->sc_wh_n, sc->sc_wh_rq,
		    (uint_t)sc->sc_wh_us_sum, sc->sc_wh_us_max,
		    sc->sc_wh_long_seq, sc->sc_wh_long_try, sc->sc_ag_stop_win,
		    sc->sc_ag_win_fly, sc->sc_ag_win_rq, sc->sc_ag_stop_empty);
	P("seed %d loss %d%% apw %d retry %d reset %d plain %d sess %d "
	    "depth %d tids %d: frames %u acked %u given %u plain %u | "
	    "A-MPDUs %u (avg %u, max %u, maxoff %u) singles %u | again %u "
	    "(1:%u 2-3:%u 4+:%u single %u reset %u alone %u) clones %u/%u "
	    "before %u nosess %u BARs %u held %u resets %u probes %u (A-MPDU "
	    "%u/%u cut %u) keyed %u aggr_len checked %u %s\n",
	    seed, (int)(p_loss * 100), ap_w, athn_ampdu_retry, resetp, plainp,
	    sessend, athn_ampdu_depth, ntids,
	    n_acked + n_given + n_flushed, n_acked, n_given, n_flushed,
	    st_ampdu, st_ampdu ? st_sub / st_ampdu : 0, st_maxn, st_maxoff,
	    st_single, sc->sc_rt_try[0] + sc->sc_rt_try[1] + sc->sc_rt_try[2],
	    sc->sc_rt_try[0], sc->sc_rt_try[1], sc->sc_rt_try[2],
	    sc->sc_rt_single, sc->sc_rt_reset, sc->sc_rt_resend1,
	    sc->sc_rt_clone, sc->sc_rt_clonefail, sc->sc_ag_before,
	    sc->sc_rt_nosess, bars, sc->sc_rt_barheld, resets,
	    sc->sc_ag_probe, sc->sc_rc8_pu, sc->sc_rc8_pd, sc->sc_rc8_pstop,
	    keyed, aggr_checked, sim_fail ? "FAILED" : "ok");
	return (sim_fail ? 1 : 0);
}
