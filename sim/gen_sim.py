#!/usr/bin/env python3
"""Build sim.c: athn.c's definitions (up to the tunables), the real
TX/A-MPDU functions extracted by name, then mock.c (chip, AP, tests)."""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from extract import extract

src, mock, out = sys.argv[1], sys.argv[2], sys.argv[3]
rc = len(sys.argv) > 4 and sys.argv[4] == '--rc'   # 6b-8: real rate choice
lines = open(src).read().split('\n')
cut = next(i for i, l in enumerate(lines)
           if l.startswith('static const char *athn_macstr('))
prefix = '\n'.join(lines[:cut])

funcs = """athn_tx_submit athn_tx_done_slot athn_bar_want athn_aq_low
athn_aq_retry athn_aggr_done athn_tx_reap athn_tx_stop athn_hwrate
athn_rc_kbps athn_series athn_tx_nfree athn_aq_max athn_tx_slot athn_tx_room
athn_aq_put athn_aq_get athn_aq_desc1 athn_aq_flush athn_aq_flush_all
athn_aggr_rates athn_aggr_ndelim athn_aggr_desc athn_aggr_form
athn_aggr_sched athn_bar_send athn_rc8_series athn_rc8_mp athn_rc8_probe_dir
athn_rc8_avg athn_rc9_single athn_txd_place athn_txd_va athn_txd_pa
athn_txd_sync athn_tx_push
athn_aq_tries athn_wh_start athn_wh_end athn_tx_lowroom""".split()
if rc:
    funcs += """athn_rc_feedback athn_rc_tp_count athn_rc_choose_tp athn_rc_choose
athn_rc_tput athn_rc_airtime athn_rc8_airtime athn_rc8_nsub athn_rc8_tput
athn_rc8_low athn_rc8_set athn_rc8_choose athn_rc8_aggr athn_pick_rates
athn_rc_probe_pick athn_rs_has athn_rc_str athn_rc9_start""".split()

protos = """
static void athn_rc_feedback(athn_softc_t *, int, const athn_txstatus_t *,
    uint_t, uint_t);
static void athn_aggr_sched(athn_softc_t *);
static void athn_aq_put(athn_softc_t *, int, int);
static void athn_aggr_desc(athn_softc_t *, int, athn_txdesc_t *);
static int athn_hwrate(uint8_t, boolean_t *);
static uint32_t athn_rc_kbps(uint8_t);
static void athn_series(athn_txdesc_t *, int, uint8_t, uint_t);
#define	ATHN_PICK_AUTO		0
#define	ATHN_PICK_NOPROBE	1
#define	ATHN_PICK_PROBE		2
static int athn_pick_rates(athn_softc_t *, const struct ieee80211_rateset *,
    boolean_t, boolean_t, athn_txdesc_t *, int, boolean_t *);
static void athn_rc_str(uint8_t, char *, size_t);
static int athn_send(ieee80211com_t *, mblk_t *, uint8_t);
static boolean_t athn_aq_low(athn_softc_t *, int, uint16_t *);
static void athn_tx_reap(athn_softc_t *);
#define	ATHN_RC8_ON()	(athn_rc_tp && athn_rc_ampdu)
static int athn_rc8_mp(athn_softc_t *, int);
static int athn_rc8_series(athn_softc_t *, athn_txdesc_t *, int);
static int athn_rc8_probe_dir(athn_softc_t *);
static void athn_rc8_avg(athn_softc_t *, uint_t, uint_t);
static uint32_t athn_rc_airtime(uint8_t);
static uint32_t athn_rc8_airtime(uint8_t, uint32_t, uint32_t);
static uint32_t athn_rc8_nsub(athn_softc_t *, int);
static uint32_t athn_rc8_tput(athn_softc_t *, int);
static int athn_rc8_low(athn_softc_t *);
static void athn_rc8_set(athn_softc_t *, int, const char *);
static void athn_rc8_choose(athn_softc_t *);
static void athn_rc8_aggr(athn_softc_t *, int, int, const athn_txstatus_t *);
static uint32_t athn_rc_tput(athn_softc_t *, int);
static void athn_rc_tp_count(athn_softc_t *, int, const athn_txstatus_t *,
    uint_t, uint_t);
static void athn_rc_choose_tp(athn_softc_t *);
static void athn_rc_choose(athn_softc_t *);
static int athn_rc_probe_pick(athn_softc_t *, int);
static boolean_t athn_rs_has(const struct ieee80211_rateset *, uint8_t);
static void athn_rc9_single(athn_softc_t *, int);
static void athn_txd_place(athn_softc_t *, int);
static caddr_t athn_txd_va(athn_softc_t *, int);
static uint32_t athn_txd_pa(athn_softc_t *, int);
static void athn_txd_sync(athn_softc_t *, int);
static void athn_tx_push(athn_softc_t *, int);
static int athn_rc9_start(athn_softc_t *, int);
static uint_t athn_aq_tries(athn_softc_t *, int, uint16_t);
static void athn_wh_start(athn_softc_t *, int, uint16_t);
static void athn_wh_end(athn_softc_t *, int);
static boolean_t athn_tx_lowroom(athn_softc_t *);
"""
body = []
for f in funcs:
    body.append('/* extracted: %s() */\n' % f + extract(src, f) + '\n')
mk = open(mock).read()
head, tail = mk.split('/* @@EXTRACTED@@ */')
with open(out, 'w') as o:
    if rc:
        o.write('#define\tSIM_RC\t1\n')
    o.write(prefix + '\n' + protos + head + '\n' + '\n'.join(body) + tail)
