/*
 * athn - experimental illumos driver for the Qualcomm Atheros AR9462
 * (PCI 168c:0034), written on the Acer Aspire V5 ("openacer").
 *
 * Copyright (c) 2026 Alex (HiFiAlex)
 *
 * Permission to use, copy, modify, and/or distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 * ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 * ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 * OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 *
 * The hardware sequences follow Linux ath9k (ISC, Atheros Communications
 * and Qualcomm Atheros; the copied code is in athn_ath9k.c) and OpenBSD
 * athn(4); the MAC/net80211 glue follows illumos iwn and others.
 *
 * VERSION 0.1 (STAGE 6b-18): release preparation, no radio changes.
 * athn_debug (default 0, /etc/system or live with mdb -kw) sets how much
 * is logged: with 0 a session logs only the attach line ("athn 0.1
 * (stage 6b-18) attach complete: chip, PCI subsystem, MAC, EEPROM
 * regdomain, 5 GHz / HT40"), the country line at each join, the TX
 * power of each channel at its first join (again under a new CTL
 * group), "associated with" (now with the channel width), one "link
 * stopped (#n)" summary, "join attempt given up", and warnings.  With 1,
 * everything earlier stages logged: ATHN_NOTE / sc_verbose reset detail,
 * registers, scans, calibration, initvals, link-stop detail.  A test
 * phase (athn_phase set) still logs its phase lines.  All with "!" (log
 * only).  At attach, hearing nothing on ch 6 (2.4 GHz) or on ch 36/48
 * (5 GHz, HT40) is no longer a failure or a warning: the chip worked and
 * there was no network there.  Only a failed 5 GHz bring-up with nothing
 * heard on either channel warns.  PCI sync events that are CPL aborts
 * alone (a known limitation) are detail too, counted in the link-stopped
 * line; fatal, PERR and timeout causes stay warnings.  Stage numbers are
 * gone from messages (the history stays below); modinfo says "athn
 * AR9462 802.11n 0.1".
 *
 * STAGE 6b-17: regulatory settings from the AP's country element, and
 * a quiet boot console.  athn_rx_mgmt() keeps each BSS's country
 * element (7: ISO code, environment, up to 16 triplets).  When joining
 * (state AUTH) with athn_country 1 (default; live, 0 = 6b-16), athn
 * does what ath9k's regulatory notifier does for cfg80211's country-IE
 * hint: with a world-SKU EEPROM (this card: 0x6c) the code is looked up
 * in ath's own country table, current_rd becomes COUNTRY_ERD_FLAG |
 * country code and __ath_regd_init() picks the regdomain pair, whose
 * CTL groups the TX power then uses (ath_regd_get_band_ctl(): FCC for
 * CA/US, ETSI for most of Europe, MKK for JP, any country in the
 * table) instead of the world's SD_NO_CTL (lowest of all groups).  The
 * tables and functions are ath's, copied by gen.py (athn_ath9k_set_
 * country()).  The cap stays Linux's 20 dBm world rule, lowered to the
 * element's maximum power for the channel when that is lower (as
 * mac80211 takes the AP's limit); never above 6b-16's.  A code ath
 * doesn't know, no element, or athn_country 0: the world settings.
 * Scanning and INIT go back to the world settings (cfg80211 restores
 * them between associations).  A change resets the chip on the channel
 * so the TX power follows, and the TX power lines are logged again,
 * now with the regulatory source and the cap.  Changing athn_country
 * while associated queues a quiet reset (as athn_reset_req) that
 * applies it.  Console: every routine NOTICE (attach, TX power, scans,
 * calibration, TX totals, phase lines) is now log only (cmn_err "!"):
 * /var/adm/messages has them all as before (kern.info), the console
 * shows only warnings.
 *
 * STAGE 6b-16: the receive path, which also carries the TCP ACKs that
 * pace sending.  Measured per test phase ("recv phase" lines) and per
 * session ("recv session"): time from the RX interrupt to
 * ieee80211_input() (average, longest, histogram), the same for small
 * data frames (athn_rx_small, 128 bytes: a TCP ACK with timestamps is
 * 102 bytes here, CCMP header and MIC included), the time from the end
 * of reception to the interrupt (TSF at the interrupt minus the
 * descriptor's timestamp: the RX interrupt mitigation delay), frames per
 * soft-interrupt run, the up-queue high-water mark, and how long frames
 * wait in net80211's A-MPDU reorder queue (Little's law from the queue
 * length over time) with the flushes on timeout.  Two live switches
 * (mdb -kw), 0 = 6b-15: athn_rx_rimt_last / athn_rx_rimt_first set the
 * RX mitigation timers in us (0 = ath9k's 500 / 2000 for AR9300 2.0+,
 * which 6b-15 already used; written at the next interrupt and by every
 * reset), and athn_rx_direct hands frames to net80211 from the interrupt
 * thread after dropping sc_mtx (as iwn): 1 = the up-queue up to its last
 * small data frame, 2 = all data frames; a management frame or BAR, and
 * everything after it, still waits for the soft interrupt, which runs as
 * before (A-MPDU tick, BARs, TX kick).  sc_inmtx now serialises every
 * ieee80211_input() / ieee80211_recv_bar() / athn_ampdu_tick() call, so
 * the reorder queues still see one thread at a time and frames go up in
 * order; it is taken with no other athn lock held (order: sc_inmtx, then
 * whatever net80211 takes: ic_genlock, sc_mtx, sc_keymtx), and the
 * interrupt thread only tries it (busy: the soft interrupt delivers).
 *
 * STAGE 6b-15: send speed at HT40.  Defaults athn_ampdu_max 64 and
 * athn_ampdu_qmax 128 (6b-15a-c: ~95 Mb/s against ~69 with 32/64).
 * Refilling the TID queue (athn_tx_refill, default 1; 0 = 6b-14): the
 * MAC layer is told to send again once per batch of TX completions,
 * after athn_aggr_sched() has run and only when there is room for
 * athn_tx_lowat (16) more frames (6b-14: at every completion, room or
 * not); the soft interrupt does it before handing received frames up,
 * and with athn_tx_kick_intr 1 the hardware interrupt does it itself
 * after dropping sc_mtx (as iwn's TX completion does).  A frame to be
 * sent again already goes to the head of its TID queue in sequence order
 * and into the next unit formed (athn_aq_put(), since 6b-7c, as ath9k's
 * retry_q), so 6b-15 only measures how long the window is held and by
 * which frame.  Also logged: queue-empty ends with the MAC layer waiting,
 * why athn_tx_room() refused (queue, buffers, in flight), and per PCI
 * sync event the state of TX/RX and the time since the last QTXDP push,
 * per test phase ("send phase" and "sync phase" lines) and per session.
 *
 * STAGE 6b-14: HT40 on 5 GHz (athn_ht40, default 1; 0 = 6b-13).  When
 * joining (state AUTH) athn picks 40 MHz as mac80211 would from the AP's
 * latest beacon, which athn_rx_mgmt() now parses for the HT capability
 * and HT operation elements: 5 GHz, secondary channel above or below,
 * "any width" for stations, 40 MHz in the AP's HT caps, and a pair of
 * athn's channels (36/40 44/48 149/153 157/161).  illumos net80211 has
 * one channel entry per channel number, so it can't hold an HT40 entry;
 * athn keeps the decision itself (sc_ht40_freq / sc_ht40_want, used by
 * every reset on that channel, cleared on SCAN and INIT) and sets
 * IEEE80211_FEXT_USEHT40 / SHORTGI40 only then, so the association
 * request offers 40 MHz only on a 40 MHz BSS; 2.4 GHz stays HT20.  The
 * reset per ath9k for an HT40 channel: initvals column 2 (and fast
 * clock column 2), GEN_CTRL DYN2040_EN (+ PRI_CH for HT40+), AR_2040_MODE
 * JOINED_RX_CLEAR, synth and delta slope on the synth centre (control
 * +/- 10 MHz), OFDM spurs within 19 MHz of it with the HT40 sub-channel
 * fields, MAC clock 88 MHz (SIFS, slot, ACK/CTS, EIFS, USEC), TX power
 * with CHANNEL_HT40PLUS/MINUS (HT40 target powers and CTLs), NF loaded
 * and read on the extension channel too.  At RUN, MCS rates carry
 * ATHN_RC_W40 when the association response still says 40 MHz: 40 MHz
 * kb/s and airtime, ath_pkt_duration() and ath_compute_num_delims() with
 * bits_per_symbol[][1], ATH9K_RATESERIES_2040 in the descriptor, short
 * GI on 40 MHz if both sides have it.  Attach adds an HT40 listen on ch
 * 48 (extension below, as Home-5G).  The BSS list and link stop show
 * HT40 (joins, data frames received on 40 MHz).
 *
 * STAGE 6b-13: 5 GHz (claude/ar9462-5ghz-plan.md, items 1-13), HT20.
 * With athn_5ghz 1 (read at attach; 0 = 2.4 GHz only, as 6b-12) net80211
 * gets UNII-1 36-48 and UNII-3 149-165 as 11a channels, all passive
 * (world regdomain 0x6c is no-IR on 5 GHz; net80211 sends no probe
 * request there), no DFS channels.  Every reset step that ath9k does per
 * band now takes the band from the frequency (athn_ch2freq(): 5 GHz is
 * 5000 + 5 * ch): initvals column 1 (5 GHz HT20) plus the fast-clock
 * table, AR_PHY_MODE DYNAMIC | DYN_CCK_DISABLE, synth CHANSEL_5G >> 1
 * with bMode 0, board values from modalHeader5G (attenuation between
 * base_ext2 low/high), OFDM spurs from modal5G spurChans, the 5 GHz
 * fields of the manual peak-detect cal, 5 GHz NF limits (AR9462
 * -127/-127/-60), SIFS 16 us and no 2.4 GHz early-ACK workaround, TX
 * power and calibration_apply for the 5 GHz channel.  No CCK on 5 GHz.
 * Attach (athn_5ghz 1) also listens on ch 36 and 48 after ch 6 (not
 * fatal).  athn_pcie_pmctrl is now 1 by default (6b-12 passed).
 *
 * STAGE 6b-12: 6b-11 found HOST1_PERR's cause: athn's AR_Q_TXE write
 * after every QTXDP push (one PERR per push; none with athn_tx_txe 0,
 * as ath9k, which never writes TXE on EDMA chips).  athn_tx_txe is now 0
 * by default (1 = the old behaviour, for one more stage); the other
 * 6b-11 switches, the phase counters and the link-stop HOST1_PERR line
 * stay.  New switch athn_pcie_pmctrl (default 0): 1 = AR_PCIE_PM_CTRL
 * bit 19 (AR_PCIE_PM_CTRL_ENA, "allow forcing the PCIe core into L1")
 * set as ath9k's ar9003_hw_configpcipowersave() leaves it (Linux reads
 * 0x3a080400, athn 0x3a000400), without the rest of athn_pcie_serdes;
 * 0 = left as the chip has it.  Applied at every interrupt enable and
 * live from the interrupt handler, so it can be changed with mdb while
 * the link runs; the link-stop line shows it and the register.
 *
 * STAGE 6b-11: HOST1_PERR (sync cause 0x40, about one per TX completion
 * interrupt since 5a).  Each difference from ath9k's TX DMA setup is a
 * switch that can be changed while the link runs (echo 'name/W v' |
 * mdb -kw); defaults are 6b-10d's.  athn_tx_txe: athn wrote AR_Q_TXE
 * after every QTXDP push, which ath_tx_txqaddbuf() does only for chips
 * without EDMA (0 = QTXDP only, as ath9k).  athn_tx_crcchk: descriptor
 * checksum check (AR_Q_DESC_CRCCHK) on/off.  athn_tx_dmasz: AR_TXCFG DMA
 * size (5 = 128 bytes, ath9k).  Those two are written only while no
 * frame is with the chip.  athn_tx_dsep: descriptors in a page-aligned
 * block of their own (ath_descdma_setup()) instead of before the frame
 * in its 4 KB buffer; chosen per descriptor write, every use of a slot's
 * descriptor follows where it was written.  athn_txsts_big: the 512-entry
 * page-aligned status ring (ath9k ATH_TXSTATUS_RING_SIZE), taken at the
 * next reset; athn_reset_req 1 asks for a quiet reset now.
 * athn_perr_mask 0: PERR no longer interrupts (still latched and counted
 * at the next interrupt).  athn_phase: a new value logs the phase that
 * ended (switches, PERR, interrupts with TX, PERR alone, QTXDP pushes,
 * TXE writes, statuses, PERR per push and per TX interrupt) and starts
 * counting again; entering phase 1 dumps the TX DMA and host interface
 * registers (as ath9k's debugfs regdump) once.  Attach logs where the
 * TX buffers, descriptor block and rings are; link stop adds a
 * "HOST1_PERR" totals line.  The TX DMA attributes were already right
 * (32-bit addresses, 128-byte alignment, one cookie).
 *
 * STAGE 6b-10: hardware CCMP (ath9k common/key.c ath_key_config(),
 * ath_hw_set_keycache_entry()).  6b-9 kept the key cache empty, so all
 * 91955 protected frames received were decrypted in software (KCF).
 * Now athn hooks net80211's key callbacks (ic_crypto cs_key_alloc/set/
 * delete) and, with athn_hwcrypt_rx 1 (read at attach), tells net80211
 * it does AES-CCM (IEEE80211_C_AES_CCM), so CCMP keys come without
 * IEEE80211_KEY_SWCRYPT and go into the key cache: the pairwise key
 * (net80211 slot 0, AP's MAC) at entry 4 + key id, a group key at its key
 * id with no MAC (ath9k, station).  TKIP/WEP stay in software.  RX: a
 * protected frame without AR_KeyMiss/decrypt-busy was decrypted by the
 * chip; net80211 checks its PN (after the A-MPDU reordering) and strips
 * the CCMP header and MIC.  Its plaintext must start with LLC/SNAP (not
 * an A-MSDU), else it is dropped; a frame the chip did not decrypt with
 * a key in the chip is dropped (net80211 would pass it on undecrypted);
 * one for a software key goes to net80211 as before.  TX: net80211
 * always writes the CCMP header (PN).  athn_hwcrypt_tx 1 (read per
 * frame): the chip encrypts (descriptor key index, AR_EncrType AES,
 * frame length + 8 for the MIC it appends, also in A-MPDU lengths and
 * delimiters); the buffer stays plain, so software retries and
 * stale-buffer copies (which keep the key entry) resend the same PN.
 * athn_hwcrypt_tx 0: net80211 encrypts in software, with SWCRYPT set on
 * the key for that call under ic_genlock.  The key cache is still
 * cleared at every reset, then the keys are written again (quiet BB
 * watchdog reset, channel change); no key writes while the chip is in a
 * reset or asleep.  athn_hwcrypt_rx 0 = 6b-9.  New lines: keys written
 * (entry, key id, MAC, read back), first frame decrypted / encrypted by
 * the chip, frames not decrypted or with bad plaintext (first 3), and at
 * link stop a "hardware crypto" line.
 * 6b-10b: on the laptop the chip decrypted 171144 frames (receive 35.4
 * Mb/s, 6b-9 28.1), but wpad gives the group key a zero MAC, which 6b-10
 * took for a pairwise key (entry 5): all 1841 group frames were dropped
 * as not decrypted.  Pairwise now needs key id 0 and a unicast MAC.
 * Frames with bad plaintext (5, TID 6) are logged with their header.
 * 6b-10c: 6b-10b put the group key at entry 1 with no MAC, and every
 * group frame still came with the key-miss bit: the chip searches
 * multicast frames by sender (MCAST_KSRCH), so the group entry now gets
 * the AP's address with the multicast bit set and no AR_KEYTABLE_VALID
 * (FreeBSD ath).  And a group frame with the key-miss bit whose body is
 * plainly LLC/SNAP is taken as decrypted (ath9k's keymap rule), counted.
 * 6b-10d: 6b-10c passed (chip decrypts 172006 frames, 3959 group frames
 * by the LLC rule, chip encrypts 106966, md5 OK).  The LLC check now
 * applies to first fragments only (the 5 dropped frames were fragments
 * 1-4), and athn_hwcrypt_tx is 1 by default.
 *
 * STAGE 6b-9: rate choice clean-up.  Short GI on by default (athn_ht_sgi
 * 1: send unchanged, receive 42 Mb/s in the A/B).  At join the rate
 * starts at the highest shared MCS (athn_rc_start_hi 1; 2 = one below,
 * 0 = MCS1 as 6b-8); the fast step-down catches a bad start.  Single
 * frames from a TID queue already counted per rate (status, not block
 * ack), but nothing probed while only singles went out (ping), so the
 * rate never moved: now every athn_rc_sprobe (4) such single is a probe
 * (rate above or below in turn, only above while 90% or more get
 * through; series as an A-MPDU's).  No up-step to
 * a rate under 50% smoothed success (6b-8: MCS7 -> MCS15 at 42%).  The
 * "under 50%" fast step-down waits for ATHN_RC9_FAST (32) subframes at
 * the rate since it became current (6b-8: a handful).  Up-steps between
 * two rates both at 90% or more wait ATHN_RC9_QHOLD (300 ms), not 1 s,
 * so the rate climbs faster from low rates.  athn_rc_hyst stays 10:
 * MCS14 -> MCS15 is only an 11% gain at equal loss, so 15 would keep
 * the rate at MCS14.  Link stop: single frames sent/acked per rate, up-
 * steps refused under 50%, single probes, waits before a fast step-down.
 *
 * STAGE 6b-8: rate choice per subframe (minstrel_ht, ath9k
 * ath_tx_rc_status()).  6b-7d's choice flipped between MCS13/14/15
 * every 1-3 s with 21% of subframes sent again.  Now (athn_rc_ampdu 1):
 * each A-MPDU adds, for every series it used, its subframes once per try
 * (no block ack = all lost) and the acked subframes to the rate it ended
 * on; every 100 ms each rate with at least ATHN_RC8_MIN subframes gets a
 * moving average of acked/sent (3/4 old; from fewer than 32 subframes,
 * as a probe brings, the new share weighs less, down to 1/8).  The estimated throughput of a
 * rate is that share times the bytes of an average A-MPDU (subframes and
 * length averaged over what was formed; no more than 4 ms at the rate)
 * over its airtime (preamble, symbols, SIFS, block ack, DIFS, backoff).
 * The rate goes up only to one estimated athn_rc_hyst (10) % better,
 * down to one estimated better, and at once (one down, or to the best
 * lower one) when under 50% of subframes are acked or two A-MPDUs in a
 * row got no block ack; ordinary changes wait ATHN_RC8_HOLD (1 s) after
 * the last unless 25% better.  A-MPDU series (athn_rc_series 1): the rate (2 tries), then the
 * highest lower rate with 90% success whose 4 ms holds at least half
 * the bytes (else one down), then the next one down (2 tries each).
 * Every athn_ampdu_probe (16) A-MPDUs one is a probe A-MPDU, at the rate
 * just above (first series, then the usual ones; every other one two
 * above while 90% get through) or just below (as its series 0), in turn;
 * it never carries a frame being sent again.
 * athn_rc_ampdu 0 = 6b-7d; athn_rc_series 0 = rate, 2 below (3/2/2).
 * New lines: rate changes give subframes OK and estimates; link stop:
 * per rate subframes sent/acked/smoothed %/estimate, switches up/down,
 * held back by the hysteresis, fast step-downs, probes, series 1 used.
 *
 * STAGE 6b-7d: as 6b-7c, but a subframe before the block ack's bitmap
 * start is not acked (sent again, as ath9k; athn_ampdu_before 1 = 6b-7c).
 * STAGE 6b-7c: software retry of A-MPDU subframes (ath9k's
 * ath_tx_complete_aggr()).  In 6b-7b a subframe missing from the block
 * ack was dropped (20% of them), so TCP lost frames and sending fell to
 * 3.3 Mb/s.  Now a frame not acked keeps its buffer, gets the Retry bit
 * (FC1 0x08; CCMP leaves Retry out of the MIC) and goes back into its
 * TID queue in sequence order, ahead of newer frames, up to
 * athn_ampdu_retry (10) times; only then is it dropped and a BAR sent.
 * A frame before the block ack's start had already arrived (the AP's
 * window had passed it) and counts as acked.  A single frame from a TID
 * queue that failed all its hardware tries counts one software try.  The
 * last buffer of a unit that did not end its queue entry is the "stale"
 * one (the chip may still read its link), so a copy of that frame goes
 * back instead (ath_clone_txbuf()).  The block-ack window now follows
 * every frame: it starts at the lowest sequence number of the TID still
 * queued or in flight (and is no wider than the AP's ADDBA buffer size).
 * A BAR never passes a frame still queued or in flight: it waits until
 * the lower frames are done.  Frames in flight at a reset go back into
 * their queue (one try).  A frame sent again alone gets a fresh
 * descriptor.  Rate probes: every athn_ampdu_probe (16) A-MPDUs, never
 * a frame being sent again.  athn_ampdu_retry 0 = drop as 6b-7b.  New
 * link-stop line: frames sent again (by try), given up, acked before the
 * bitmap start, stale-buffer copies, BARs held back.
 *
 * STAGE 6b-7b: A-MPDU transmit (after ath9k's xmit.c).  A data frame of
 * a TID with a running block-ack session (6b-7a) is built and encrypted
 * as before but waits in a per-TID queue (sequence order).  The
 * scheduler keeps athn_ampdu_depth (2) units from these queues in the
 * hardware (ath9k ATH_AGGR_MIN_QDEPTH), so frames pile up while those
 * are in the air; then it takes frames from the head into one A-MPDU
 * (ath_tx_form_aggr()): in sequence order while inside the block-ack
 * window (64 from the oldest frame of the TID in flight), at most
 * athn_ampdu_max (32, ath9k's half window) frames, the AP's length limit
 * (64 KB) and 4 ms at the slowest rate of the series.  Subframes are
 * padded to 4 bytes, with delimiters for frames under 256 bytes and for
 * the AP's minimum spacing at the first rate (ath_compute_num_delims());
 * every subframe's descriptor carries the same rate series (current MCS
 * and up to two below, no legacy fallback), AGGR_BUF_FIRST/MIDDLE/LAST,
 * its pad delimiters, the whole A-MPDU's length (and its airtime as the
 * duration).  A lone frame goes as a normal frame; every athn_ampdu_probe
 * (4th) unit is the head frame alone as a rate probe.  The chip gives
 * one status per A-MPDU with the AP's block-ack bitmap (start sequence
 * number + 64 bits); acked subframes are done, the rest are dropped and
 * a BAR moves the AP's window past the last of them (sending them again
 * is 6b-7c).  Rate choice counts an A-MPDU of n frames as n tries per
 * try and the acked subframes as successes (minstrel_ht).  The queues
 * survive a reset, are sent plain when the session ends and dropped when
 * the link leaves RUN.  TX buffers 64 -> 192.  athn_ampdu_max 0 or 1 =
 * frames one by one, as 6b-7a.  New log lines: first A-MPDU (descriptor
 * words), first block ack, the first few A-MPDUs with lost subframes;
 * at link stop A-MPDUs, subframes (average, most, size spread), block
 * acks, acked/lost subframes, why A-MPDUs ended, queue use.
 *
 * STAGE 6b-7a: block-ack session for sending (first step of A-MPDU
 * transmit).  When a QoS data frame for a TID goes to an HT AP and no
 * session is open or asked for, athn asks the AP for one (ADDBA request:
 * immediate block ack, window 64, no timeout).  net80211's own
 * ieee80211_ampdu_request() always says the window starts at sequence
 * number 0, which an AP takes as "everything after 2048 is old", so athn
 * sends the request itself with the TID's next sequence number, through
 * net80211's state (ic_addba_request: dialog token, 250 ms timer, at
 * most 3 tries then 10 s apart; a refusal is final).  The AP's answer
 * and any end of the session (DELBA, leaving the AP) are logged with the
 * window it gave and its A-MPDU limits (largest size, spacing).  Frames
 * still go out one by one with a normal ACK; inside a session, a data
 * frame that fails (or is lost at a reset) is followed by a BAR (block
 * ack request, built by athn: net80211's ieee80211_send_bar() puts the
 * body after a 24-byte header) that moves the AP's window past it, so
 * the AP doesn't hold later frames back.  athn_ht_ampdu_tx 0 = no
 * sessions, as 6b-6.  New link-stop line: requests, accepted, refused,
 * ended, frames sent in a session (failed), BARs sent (answered).
 *
 * STAGE 6b-6: throughput-based rate choice (athn_rc_tp 1).  In 6b-5,
 * with 32 frames in flight, 35-50% of frames needed a retry at every MCS
 * from 15 down to 5, so AMRR (step down when over a third needed a
 * retry) walked down to MCS3-5 although the lower rates did no better.
 * Now, as minstrel: every finished data frame adds its tries and its
 * success to the rate of each series it used (ts.rateindex, longretry
 * for the last series); every 500 ms each rate's success per try goes
 * into a moving average (3/4 old, 1/4 new; at least 4 tries first), and
 * the estimated throughput of a rate is that probability times 1500
 * bytes over the airtime of one try (preamble, symbols, SIFS, ACK, DIFS,
 * mean backoff).  Every athn_rc_probe'th (10) data frame is a probe: it
 * tries another rate first (2 tries), then the usual series; probes
 * alternate between the rate just above and, in turn, every other rate
 * (not the 1 Mb/s fallback) whose try costs at most twice the airtime
 * of the current one.  The rate then moves to the one estimated fastest
 * from fresh figures (last 5 s), if it beats the current one by 5%; if
 * under 10% of tries succeed at the current rate, to the fastest other
 * one (or one down).  athn_rc_tp 0 = AMRR as 6b-5.  New link-stop
 * lines: tries, OK and smoothed success per rate, probes, half-seconds
 * spent at each rate.
 *
 * STAGE 6b-5: transmit throughput.  The EDMA queue takes 8 entries
 * (ath9k ATH_TXFIFO_DEPTH); 6b-4 put one frame in each, so at most 8
 * frames were waiting and sending stalled at ~470 frames/s.  Now, as
 * ath9k's ath_tx_txqaddbuf(), frames that find all 8 entries busy are
 * linked into a chain (descriptor link field, ar9003_hw_set_desc_link()
 * with its pointer checksum) and the whole chain goes in as one entry
 * when an entry finishes (ath_tx_edma_tasklet()).  A finished frame that
 * is not the last of its chain keeps its buffer one completion longer
 * (ath9k's "stale" buffer: the chip may still read its link).  Up to
 * athn_tx_max (32) frames in flight, 64 TX buffers, a 128-entry status
 * ring.  athn_tx_chain 0 = one frame per entry, 8 at most (6b-4).  New
 * counters at link stop: frames in flight and entries in use (most),
 * chains and their longest, time from the driver to the finished status
 * (average, longest), best second, and how long the MAC layer waits
 * after a "queue full" (EAGAIN) until mac_tx_update().  Also the short
 * guard interval is now off by default (athn_ht_sgi 0): with it on, rate
 * control never got past MCS7 in 6b-4.
 *
 * STAGE 6b-4: HT20 extras.  (1) The "link stopped: HT20" line names the
 * last association correctly (sc_ht_last, set at RUN, kept after it).
 * (2) Short guard interval on 20 MHz: athn advertises SHORTGI20 and,
 * when the AP has it too, sends MCS frames with ath9k's
 * ATH9K_RATESERIES_HALFGI and the 3.6 us symbol time
 * (SYMBOL_TIME_HALFGI) in the duration; rate codes carry ATHN_RC_SGI
 * (0x40), so MCS15 = 144.4 Mb/s.  athn_ht_sgi 0 = long GI (6b-3).
 * (3) A-MPDU receive accepted (athn_ht_ampdu_rx now 1): net80211 answers
 * the AP's ADDBA request and reorders frames per TID; the chip sends
 * block acks itself (ath9k does nothing for RX_START either).  net80211
 * handles a BAR (block ack request) only in AP mode, so athn lets BAR
 * frames through the RX filter (ath9k's COMP_BAR) and hands them to
 * ieee80211_recv_bar() from the soft interrupt.  Frames stuck behind a
 * gap are flushed after athn_ampdu_flush_ms (100 ms, as mac80211; net80211
 * itself only looks after 500 ms and only when a new frame arrives) with
 * a BAR made up by the driver; left-over frames are freed when the link
 * leaves RUN.  Group-addressed QoS frames skip the reorder queue (their
 * sequence numbers are not the block ack session's).  The LP RX ring has
 * athn_rx_lp_nbuf (128, ath9k's hardware depth) buffers for the bursts;
 * athn_ht_ampdu_len (3 = 64 KB) is the largest A-MPDU asked for.
 * athn_ht_ampdu_rx 0 = refuse, as 6b-3.
 *
 * STAGE 6b-3: HT20 (802.11n MCS rates on 20 MHz).  athn now tells
 * net80211 it does HT (ic_htcaps: HT, SM power save off, no 40 MHz, no
 * short GI, no STBC/LDPC, no A-MPDU transmit), so the association request
 * carries an HT capabilities element (MCS 0-15, A-MPDU receive up to
 * 64 KB with 8 us spacing, as ath9k says) and an HT AP marks the node HT.
 * Then data frames are QoS frames (net80211 adds the QoS field); their
 * 26-byte header gets 2 bytes of padding in the DMA buffer, which the
 * chip removes (ath9k's ath_tx_prepare()), and the frame length in the
 * descriptor excludes the pad.  AMRR runs over an HT ladder: the AP's
 * lowest legacy rate (1 Mb/s CCK, or 6 OFDM), MCS 0-7 (one stream,
 * 6.5-65 Mb/s), then MCS 12-15 (two streams, 78-130 Mb/s), limited to
 * the MCS the AP has and athn_ht_mcs_max; it starts at MCS 1.  HT rate
 * codes are 0x80|mcs with ath_pkt_duration()'s timing, both TX chains.
 * A-MPDU receive (block ack sessions the AP asks for) is refused unless
 * athn_ht_ampdu_rx is 1, so the AP sends single frames; net80211 skips
 * its duplicate check for HT nodes, so athn drops retransmitted repeats
 * itself.  Also: AMRR steps down only after at least athn_rc_min_down
 * frames (default 4) in the interval (an idle link no longer drifts down
 * on "1 of 1 retried").  "dladm show-wifi" can't show more than 54 Mb/s
 * (it reports a legacy rate, the highest one at or below the MCS rate);
 * "dladm show-phys" shows the real speed.  athn_ht 0 (in /etc/system) =
 * no HT, exactly the 6b-2 behaviour.
 *
 * STAGE 6b-2: OFDM rates with rate control.  Unicast data frames to the
 * AP now use every legacy rate the AP and athn share (1-54 Mb/s, CCK and
 * OFDM), chosen by AMRR (the algorithm of net80211's ieee80211_amrr.c,
 * Lacage et al., carried in the driver so the module needs no net80211
 * symbols beyond those it uses already).  Each frame gets a retry series:
 * the chosen rate (3 tries), the next two lower rates (2 each) and the
 * lowest rate (4; 8 when it is the chosen rate).  Every 500 ms, AMRR
 * moves up a rate if more than 10 frames went out and under 10% needed
 * a retry, and down if more than a third did.  It starts at 11 Mb/s
 * (CCK) or the AP's lowest rate.  The chosen rate is what "dladm
 * show-wifi" and the link speed report.  Management and group frames
 * stay at the lowest rate.  athn_amrr 0 = the fixed 11/5.5/2/1 Mb/s
 * series of 6b-1; athn_rate_max (500 kb/s units, default 108 = 54 Mb/s)
 * caps the rate.  Rate changes (the first 40 per association) and
 * per-rate counts are logged.
 *
 * STAGE 6b-1: TX IQ calibration post-processing.  The TX IQ
 * measurements made with the AGC calibration at every reset are turned
 * into correction coefficients and written by ath9k's own
 * ar9003_hw_tx_iq_cal_post_proc() (copied into athn_ath9k.c), as
 * ar9003_hw_init_cal_pcoem() does; each chain's coefficients are logged.
 * Rates are unchanged (CCK).  athn_txiq 0 = skip it (the 6a-3 behaviour).
 *
 * STAGE 6a-3: the baseband watchdog interrupt (22 times in a 4 h idle
 * session, each with a 2-3 s receive silence and a beacon miss) now makes
 * a quiet reset on the current channel, queued from the interrupt handler
 * to the task thread, as ath9k's RESET_TYPE_BB_WATCHDOG does.  Each event
 * is logged with AR_PHY_WATCHDOG_STATUS decoded and the time since the
 * last frame from the AP; the resets are counted and added to the "link
 * stopped" summary (athn_bbwd_reset 0 = log and count only).  Protected
 * data frames with the retry bit are counted too, to find out whether
 * net80211's decrypt failures are replay drops.
 *
 * STAGE 5c: WPA2 through wpad with software CCMP/TKIP in net80211 (the
 * kernel crypto framework does AES).  The driver keeps the card's own
 * crypto out of the way: frames go out with no key index (as already in
 * 5b) and the key cache is cleared on every reset (ath_hw_keyreset() for
 * all 128 entries, as ath9k does at init), so protected frames arrive
 * untouched for net80211 to decrypt.  Protected frames, key misses and
 * decryption errors are counted; net80211's own decrypt failures
 * (is_wep_errors) are reported when the link stops.
 *
 * STAGE 5b-2: MAC_STAT_IERRORS no longer includes CRC/PHY errors from
 * the air (in.routed declared the link broken).  5b on the laptop:
 * joined an open Pixel hotspot, link up, DHCP, data both ways.
 *
 * STAGE 5b: data path and association to an open network.  Every
 * management frame net80211 sends now goes out (unicast ones with ACKs
 * and retries), data frames from the MAC layer are completed by
 * ieee80211_encap() and sent, and received data frames (header padding
 * removed as in ath9k) go to net80211 with the management frames.  TX
 * completions now raise an interrupt (TXOK) and free buffers, and the
 * MAC layer is told when a full queue has room again.  On RUN the BSSID
 * and association ID are programmed (ath9k_hw_write_associd).  Legacy
 * CCK rates only for now (11, 5.5, 2, 1 Mb/s as a retry series), since
 * the TX IQ calibration isn't applied yet; an AP without CCK rates gets
 * OFDM 12/6 Mb/s.  No encryption (5c).
 *
 * STAGE 5a-5: Linux on the same laptop has the same PCIe settings
 * (ASPM 0x43, relaxed ordering, MaxReadReq 512) and the same correctable
 * link errors, but its config space shows a cache line size of 64 bytes,
 * which ath_pci_probe() writes when the register reads 0, together with
 * latency timer 0xa8.  athn never did.  Switch athn_pci_cls (default 0,
 * read at link start): 1 = do what ath_pci_probe() does.  The values are
 * logged at every link start either way.
 *
 * STAGE 5a-4: 5a-3 passed its main test (probe responses addressed to
 * us: 12 and 29 per scan) with HOST1_PERR counted instead of fatal; the
 * PERR stays with relaxed ordering off and with ath9k's SERDES values.
 * The card's link has ASPM L0s+L1 on (link control 0x0043), so a fourth
 * switch, athn_pcie_aspm (default 1): 0 = clear the ASPM bits in the
 * link control register of the card and of the root port above it.
 *
 * STAGE 5a-3: experiments.  5a-2 showed the event is HOST1_PERR (a PCI
 * parity error reported by the chip's host interface) the moment each
 * probe request is sent, with a PCIe correctable error logged; the frame
 * itself still goes out and completes.  Three switches, each read when
 * the link starts (i.e. at the next "dladm scan-wifi"):
 *   athn_perr_fatal (default 0): 1 = treat HOST1_PERR as fatal as in
 *     5a/5a-2 (interrupts off); 0 = count it and carry on receiving.
 *   athn_pcie_ro (default 1): 0 = turn off PCIe relaxed ordering and
 *     no-snoop in the card's device control register.
 *   athn_pcie_serdes (default 0): 1 = what ath9k's
 *     ar9003_hw_configpcipowersave() does when ASPM is on (L1 entry
 *     latency fix from config 0x70c, AR_PCIE_PM_CTRL_ENA, AR_WA, and the
 *     AR9462 2.0 PCIe PHY values).
 * Each scan summary counts the sync events during that scan.
 *
 * STAGE 5a-2: diagnosis.  On the laptop every probe request in 5a was
 * followed by a "fatal" host-interface interrupt (PCI sync cause), which
 * turned interrupts off, so nothing more was received.  This build logs
 * every sync cause in detail (raw cause bits, ISR, TX queue state, DMA
 * debug registers, PCI and PCIe error status, time since the last
 * transmit) and adds the tunable athn_tx_enable (set to 0 with mdb to
 * scan without transmitting), so the cause can be pinned down.
 *
 * STAGE 5a: first transmissions.  Transmit power is now programmed on
 * every reset by Linux ath9k's own code (athn_ath9k.c, copied verbatim
 * and generated; see gen/README): the card's calibration target powers,
 * capped by the lowest of its regulatory (CTL) limits for the channel
 * and Linux's 20 dBm world limit, written to the per-rate power
 * registers, plus the closed-loop power-control settings.  One TX queue
 * (ath9k's VO data queue), 16 TX buffers and a 64-entry TX status ring
 * are set up with ath9k's queue, descriptor and status code.  Scans are
 * now active: net80211's probe requests are sent at 1 Mb/s CCK, no ACK
 * expected, and TX completions are collected from the status ring (by
 * polling: TX interrupts come in 5b).  Probe responses received are
 * counted in the scan summary.  Nothing but probe requests is sent.
 *
 * STAGE 4b-3: scanning through net80211, so "dladm scan-wifi" lists
 * networks.  A scan request (from dladm or NWAM) wakes the chip if the
 * link isn't open, then a timer steps through channels 1-11: every
 * 250 ms a task thread calls ieee80211_next_scan(), and the new-state
 * hook retunes the chip (a quiet full reset) to the channel net80211
 * picked.  The interrupt handler copies received management frames
 * (FCS removed) into a small queue and a soft interrupt hands them to
 * ieee80211_input() with their RSSI.  The channels are marked
 * passive-scan only, so net80211 doesn't build probe requests; nothing
 * is transmitted.  When the scan ends the chip goes back to sleep unless
 * the link is open.
 *
 * STAGE 4b-2: the driver registers with illumos's 802.11 layer
 * (net80211) and the GLDv3 MAC layer as a Wi-Fi link, so athn0 shows up
 * in dladm.  Attach still does the hardware bring-up and a short
 * interrupt-driven listen on channel 6 as a check, then puts the chip
 * to sleep.  The MAC start entry point (when the link is opened, e.g. by
 * NWAM or snoop) wakes and resets the chip on the current channel and
 * turns receive and interrupts on; stop puts it back to sleep.  Received
 * frames are counted but not yet passed to net80211, and scan requests
 * are refused (both come in 4b-3).  Nothing is transmitted: frames
 * net80211 asks to send are dropped and counted.
 * Set athn_attach_scan = 1 (e.g. in /etc/system) to scan channels 1-11
 * at attach as in 4a/4b-1 instead of the channel-6 check.
 *
 * STAGE 4b-1: interrupts replace polling.  One fixed (INTx) interrupt is
 * registered with the DDI.  After each channel reset and RX start, the
 * ath9k station interrupt mask for receive is programmed (RX OK high and
 * low priority with mitigation, RX error, RX FIFO empty/overrun, fatal
 * PCI errors, baseband watchdog; no TX yet) and host interrupts are
 * enabled (ath9k_hw_set_interrupts + ath9k_hw_enable_interrupts).  The
 * handler follows ath_isr/ar9003_hw_get_isr (read-and-clear ISR) and
 * drains the RX FIFOs itself.  Interrupts are switched off around every
 * reset.  Same channel 1-11 scan as 4a, with interrupt counts per channel
 * and a count of frames that were still waiting when the dwell ended.
 * Set athn_use_intr = 0 (e.g. in /etc/system) to go back to polling.
 *
 * STAGE 4a: receive without net80211.  The MAC-side reset steps left out
 * of 3c-2 are added in ath9k's order (DCU queue masks, interrupt masks
 * with host interrupts kept off, QoS, global timing, DMA config, RX
 * interrupt mitigation).  Then one EDMA RX setup (16 high-priority and
 * 32 low-priority 4 KB DMA buffers), the scanning RX filter, receive on,
 * and a polled loop (no interrupt handler) that parses beacons and probe
 * responses.  Channels 1 to 11 are visited in turn with a full reset per
 * channel, 400 ms each; nearby networks are logged at the end.  Receive
 * is stopped before attach returns.  Nothing is transmitted.
 *
 * STAGE 3c-2: stage 3c-1, then the PHY side of the rest of
 * ath9k_hw_reset() for 2412 MHz: rfkill GPIO as input, OBS, init_bb
 * (PHY on, synth settle), the AR9462 init_cal path (RTT history clear,
 * TX carrier-leak cal, TX IQ cal on AGC cal, AGC offset/filter/peak cal,
 * manual peak-detector cal per chain), LED/sleep-clock, noise-floor load
 * and NF calibration, BB watchdog; then read the noise floor three times.
 * MAC-side setup (queues, interrupt masks, QoS, DMA, timing) moves to
 * stage 4 with the receive path.  TX IQ post-processing and TX power
 * are left for stage 5 (transmit).  Interrupts stay off throughout.
 *
 * STAGE 3c-1: stage 3b, then the next part of ath9k_hw_reset() for
 * 2412 MHz HT20, station mode: MFP mask, delta slope, spur mitigation,
 * the calibration-data "board values" (antenna switch tables, xPA bias,
 * attenuators, internal regulator, crystal tuning caps, thermometer),
 * opmode (MAC address, BSSID mask), and channel tuning (synthesizer).
 * Still no PHY activation, calibration, DMA or interrupts (stage 3c-2).
 *
 * STAGE 3b: stage 3a, then the first half of ath9k_hw_reset() for
 * 2.4 GHz channel 1 (2412 MHz, HT20): mark the PHY inactive, cold MAC
 * reset, PLL, then the AR9462 v2.0 register tables ("initvals") and the
 * settings ath9k applies right after them.  Every table is read back and
 * mismatches are counted.  No channel tuning, calibration, DMA or
 * interrupts yet (stage 3c).  On detach: ath9k_hw_phy_disable(), then
 * full sleep.
 *
 * Stage 2 did:
 *   - power-on reset and wake the chip (ath9k __ath9k_hw_init order:
 *     set_reset_reg(POWER_ON), then setpower(AWAKE));
 *   - read the PHY chip ID and the enterprise-mode OTP word;
 *   - register write/read self-test on AR_STA_ID0 (ath9k chip_test);
 *   - find the calibration data in EEPROM or OTP, unpack its
 *     compressed blocks (checksums checked) and print the MAC address;
 *   - on detach, put the chip back into full sleep.
 * Stage 3a adds:
 *   - the calibration image is now built the ath9k way: start from the
 *     ar9300_default template, copy the template the OTP block refers
 *     to (h116 on this card), then apply the OTP patches;
 *   - the full 1088-byte image is dumped to the log so it can be decoded
 *     against ath9k's struct ar9300_eeprom;
 *   - the rfkill (wireless switch) GPIO from the calibration data is read.
 *
 * No DMA, no interrupts, no radio/PHY programming yet.
 *
 * Register offsets, bit layouts and sequences follow Linux ath9k
 * (reg.h, hw.c, pci.c, ar9003_eeprom.c/.h), which is ISC-licensed.
 */

#include <sys/types.h>
#include <sys/param.h>
#include <sys/conf.h>
#include <sys/modctl.h>
#include <sys/kmem.h>
#include <sys/cmn_err.h>
#include <sys/pci.h>
#include <sys/ddi.h>
#include <sys/sunddi.h>
#include <sys/systm.h>
#include <sys/ksynch.h>
#include <sys/ddi_intr.h>
#include <sys/stat.h>
#include <sys/strsun.h>
#include <sys/mac_provider.h>
#include <sys/mac_wifi.h>
#include <sys/net80211.h>

/* 6b-18: release version (attach line, modinfo) and the stage it is */
#define	ATHN_VERSION		"0.1"
#define	ATHN_STAGE		"6b-18"

#define	ATHN_PCI_VENDOR		0x168c
#define	ATHN_PCI_AR9462		0x0034

/* PCI power-management capability */
#define	ATHN_PCI_CAP_PM		0x01
#define	ATHN_PCI_PMCSR		0x04
#define	ATHN_PCI_PMCSR_STATE	0x0003

/* Timeouts (ath9k hw.h), microseconds */
#define	AH_WAIT_TIMEOUT		100000
#define	AH_TIME_QUANTUM		10
#define	POWER_UP_TIME		10000

/* Host interface (ath9k reg.h, non-AR9340 offsets) */
#define	AR_RC			0x4000
#define	AR_RC_HOSTIF		0x00000100
#define	AR_WA			0x4004
#define	AR_WA_D3_L1_DISABLE	(1U << 14)
#define	AR_WA_ASPM_TIMER_BASED_DISABLE	(1U << 17)
#define	AR_SREV			0x4020
#define	AR_SREV_ID		0x000000ff
#define	AR_SREV_VERSION2	0xfffc0000
#define	AR_SREV_TYPE2_S		12
#define	AR_SREV_REVISION2	0x00000f00
#define	AR_SREV_REVISION2_S	8
#define	AR_SREV_VERSION_9462	0x280
#define	AR_SREV_REVISION_9462_20	2
#define	AR_SREV_REVISION_9462_21	3
#define	AR_INTR_SYNC_CAUSE	0x4028
#define	AR_INTR_SYNC_ENABLE	0x402c
#define	AR_Q_DESC_CRCCHK	0x0a44	/* 6b-11: ath9k reg.h */
#define	AR_Q_DESC_CRCCHK_EN	1
#define	AR_INTR_SYNC_RADM_CPL_TIMEOUT	0x00001000
#define	AR_INTR_SYNC_LOCAL_TIMEOUT	0x00002000
#define	AR_EEPROM_STATUS_DATA	0x4084	/* AR9300 2.0 and later */
#define	AR_EEPROM_STATUS_DATA_VAL	0x0000ffff
#define	AR_EEPROM_STATUS_DATA_BUSY	0x00010000
#define	AR_EEPROM_STATUS_DATA_PROT_ACCESS	0x00040000
#define	AR_ENT_OTP		0x40d8
#define	AR_ENT_OTP_CHAIN2_DISABLE	0x00020000
#define	AR_ENT_OTP_49GHZ_DISABLE	0x00100000

/* RTC (power) block */
#define	AR_RTC_RC		0x7000
#define	AR_RTC_RC_M		0x00000003
#define	AR_RTC_RC_MAC_WARM	0x00000001
#define	AR_RTC_RESET		0x7040
#define	AR_RTC_RESET_EN		0x00000001
#define	AR_RTC_STATUS		0x7044
#define	AR_RTC_STATUS_M		0x0000000f
#define	AR_RTC_STATUS_SHUTDOWN	0x1
#define	AR_RTC_STATUS_ON	0x2
#define	AR_RTC_FORCE_WAKE	0x704c
#define	AR_RTC_FORCE_WAKE_EN	0x00000001
#define	AR_RTC_FORCE_WAKE_ON_INT	0x00000002

/* MAC and PHY */
#define	AR_STA_ID0		0x8000
#define	AR_STA_ID1		0x8004
#define	AR_STA_ID1_PWR_SAV	0x00040000
#define	AR_PHY_CHIP_ID		0x9818

/* Serial EEPROM window (ath9k eeprom.h) */
#define	AR5416_EEPROM_OFFSET	0x2000
#define	AR5416_EEPROM_S		2

/* OTP (ath9k ar9003_eeprom.h, non-AR9340/9550 offsets) */
#define	AR9300_OTP_BASE		0x14000
#define	AR9300_OTP_STATUS	0x15f18
#define	AR9300_OTP_STATUS_TYPE	0x7
#define	AR9300_OTP_STATUS_VALID	0x4
#define	AR9300_OTP_READ_DATA	0x15f1c

/* Compressed calibration data (ath9k ar9003_eeprom.c/.h) */
#define	AR9300_EEPROM_SIZE	(16 * 1024)
#define	AR9300_BASE_ADDR_4K	0xfff
#define	AR9300_BASE_ADDR	0x3ff
#define	AR9300_BASE_ADDR_512	0x1ff
#define	COMP_HDR_LEN		4
#define	COMP_CKSUM_LEN		2
#define	COMP_NONE		0
#define	COMP_BLOCK		3
#define	MSTATE			100
#define	ATHN_WORDBUF		2048
/* sizeof (struct ar9300_eeprom), packed, from ath9k ar9003_eeprom.h */
#define	AR9300_EEP_SIZE		1088
/* Field offsets inside struct ar9300_eeprom */
#define	EEP_OFF_VERSION		0
#define	EEP_OFF_TEMPLATE	1
#define	EEP_OFF_MAC		2
#define	EEP_OFF_REGDMN0		28
#define	EEP_OFF_REGDMN1		30
#define	EEP_OFF_TXRXMASK	32
#define	EEP_OFF_OPFLAGS		33
#define	EEP_OFF_RFSILENT	35
#define	EEP_OFF_DEVICECAP	37

#include "athn_eep_tmpl.h"
#include "athn_ini.h"
#include "athn_reg.h"
#include "athn_ath9k.h"

/* ath9k hw.h / phy.h / eeprom.h constants */
#define	COEF_SCALE_S		24
#define	INIT_RSSI_THR		0x00000700
#define	ATHN_CHANSEL_2G(f)	(((f) * 0x10000U) / CHANSEL_DIV)
#define	ATHN_FBIN2FREQ_2G(b)	(2300U + (b))
/* 6b-13: ar9003_phy.h CHANSEL_5G(), eeprom.c ath9k_hw_fbin2freq() 5 GHz */
#define	ATHN_CHANSEL_5G(f)	(((f) * 0x8000U) / CHANSEL_DIV)
#define	ATHN_FBIN2FREQ_5G(b)	(4800U + 5U * (b))
/* 6b-13: channel number <-> MHz (2.4 GHz 1-13, 5 GHz 36-165) */
#define	ATHN_IS_5G(f)		((f) > 4900U)
#define	ATHN_CH2FREQ(ch)	((ch) >= 36 ? 5000U + 5U * (uint32_t)(ch) : \
	2407U + 5U * (uint32_t)(ch))
#define	ATHN_FREQ2CH(f)		(ATHN_IS_5G(f) ? ((f) - 5000U) / 5U : \
	((f) - 2407U) / 5U)
#define	AR5416_BCHAN_UNUSED	0xff
#define	ATHN_CLOCK_RATE_2GHZ_OFDM	44
#define	ATHN_CLOCK_FAST_RATE_5GHZ_OFDM	44	/* ath9k, with fast clock */
#define	BASE_ACTIVATE_DELAY	100	/* us, ath9k hw.h */
#define	DELPT			32	/* ath9k ar9003_calib.c */
#define	RTT_ACCESS_TIMEOUT	100	/* us, ath9k ar9003_rtt.c */
#define	MAX_RTT_TABLE_ENTRY	6
#define	MAX_CL_TAB_ENTRY	16
#define	ATHN_BB_WATCHDOG_MS	25	/* ath9k ar9003_hw.c, non-AR9330 */
#define	AR_GPIO_OE_OUT_DRV_MASK	0x3

/* REG_RMW_FIELD(): field mask F and shift F##_S from athn_reg.h */
#define	ATHN_RMW_FIELD(sc, reg, f, v) \
	athn_rmw((sc), (reg), ((uint32_t)(v) << f##_S) & (f), (f))
#define	ATHN_READ_FIELD(sc, reg, f) \
	((athn_read((sc), (reg)) & (f)) >> f##_S)

/*
 * Reset/initvals registers (values evaluated from ath9k reg.h,
 * ar9003_phy.h, reg_mci.h for AR9462 v2.0)
 */
#define	AR_CR			0x0008
#define	AR_CR_RXE		0x0000000c
#define	AR_Q_TXE		0x0840
#define	AR_RTC_RC_MAC_COLD	0x00000002
#define	AR_RTC_PLL_CONTROL	0x7014
#define	AR_RTC_9300_PLL_REFDIV_S	10
#define	AR_RTC_9300_PLL_DIV_S	0
#define	AR_RTC_SLEEP_CLK	0x7048
#define	AR_RTC_FORCE_DERIVED_CLK	0x2
#define	RTC_PLL_SETTLE_DELAY	100
#define	AR_GPIO_INPUT_EN_VAL	0x405c
#define	AR_GPIO_JTAG_DISABLE	0x00020000
#define	AR_PHY_ACTIVE		0xa20c
#define	AR_PHY_ACTIVE_DIS	0x0
#define	AR_DIAG_SW		0x8048
#define	AR_DIAG_RX_DIS		0x00000020
#define	AR_DIAG_RX_ABORT	0x02000000
#define	AR_PCU_MISC_MODE2	0x8344
#define	AR_ADHOC_MCAST_KEYID_ENABLE	0x00000040
#define	AR_AGG_WEP_ENABLE_FIX	0x00000008
#define	AR_AGG_WEP_ENABLE	0x00020000
#define	AR_PCU_MISC_MODE2_CFP_IGNORE	0x00000080
#define	AR_GLB_SWREG_DISCONT_MODE	0x2002c
#define	AR_GLB_SWREG_DISCONT_EN_BT_WLAN	0x3
#define	AR_PHY_TX_IQCAL_CONTROL_0	0xa644
#define	AR_PHY_TX_IQCAL_CONTROL_0_ENABLE_TXIQ_CAL	0x80000000
/* stage 6b-1, for the log (ath9k ar9003_phy.h) */
#define	AR_PHY_TX_IQCAL_CONTROL_3	0x98b0
#define	AR_PHY_RX_IQCAL_CORR_B0		0x98dc
#define	AR_PHY_TX_IQCAL_CORR_COEFF_B0_0	0xa650
#define	AR_PHY_TX_IQCAL_CORR_COEFF_B1_0	0xb650
#define	AR_PHY_CL_CAL_CTL	0xa2d8
#define	AR_PHY_CL_CAL_ENABLE	0x00000002
#define	AR_PHY_GEN_CTRL		0xa204
#define	AR_PHY_GC_ENABLE_DAC_FIFO	0x00000800
#define	AR_PHY_GC_HT_EN		0x00000040
#define	AR_PHY_GC_SHORT_GI_40	0x00000080
#define	AR_PHY_GC_SINGLE_HT_LTF1	0x00000200
#define	AR_PHY_GC_GF_DETECT_EN	0x00000400
#define	AR_2040_MODE		0x8318
#define	AR_2040_JOINED_RX_CLEAR	0x00000001	/* 6b-14 */
#define	AR_PHY_GC_DYN2040_EN	0x00000004	/* 6b-14: dynamic 20/40 */
#define	AR_PHY_GC_DYN2040_PRI_CH	0x00000010	/* 1 = primary below */
#define	AR_PHY_EXT_CCA_0	0x9830		/* 6b-14: extension NF */
#define	AR_PHY_EXT_CCA_1	0xa830
#define	AR_GTXTO		0x0064
#define	AR_GTXTO_TIMEOUT_LIMIT_S	16
#define	AR_CST			0x006c
#define	AR_CST_TIMEOUT_LIMIT_S	16
#define	AR_PHY_RX_CHAINMASK	0xa2a0
#define	AR_PHY_CAL_CHAINMASK	0xa2c0
#define	AR_SELFGEN_MASK		0x832c
#define	AR_PHY_MODE		0xa208
#define	AR_PHY_MODE_DYNAMIC	0x00000004
#define	AR_PHY_MODE_OFDM	0x00000000	/* 6b-13 */
#define	AR_PHY_MODE_DYN_CCK_DISABLE	0x00000100	/* 6b-13 */
#define	AR_TIMER_MODE		0x8240
#define	AR_NDP2_TIMER_MODE	0x81c0
#define	AR_SLP32_INC		0x824c
#define	AR_MCI_INTERRUPT_RX_MSG_EN	0x183c

/* initvals column for 2 GHz HT20 (ath9k modesIndex); 6b-13: 5 GHz HT20 */
#define	ATHN_COL_2G_HT20	4
#define	ATHN_COL_5G_HT20	1
#define	ATHN_COL_5G_HT40	2	/* 6b-14 */

/* Table bookkeeping: name, rows, columns, flat pointer */
typedef struct athn_ini {
	const char	*name;
	int		rows;
	int		cols;
	const uint32_t	*tab;
} athn_ini_t;

#define	ATHN_INI(n, t)	{ n, sizeof (t) / sizeof (t[0]), \
	sizeof (t[0]) / sizeof (t[0][0]), &t[0][0] }

/* rfSilent field (ath9k eeprom.h, AR9462 GPIO select mask) */
#define	EEP_RFSILENT_ENABLED	0x0001
#define	EEP_RFSILENT_POLARITY	0x0002
#define	EEP_RFSILENT_POLARITY_S	1
#define	EEP_RFSILENT_GPIO_SEL	0x00fc
#define	EEP_RFSILENT_GPIO_SEL_S	2

/* GPIO (ath9k reg.h, AR9300 2.0+ offsets) */
#define	AR_GPIO_IN		0x404c
#define	AR_GPIO_OE_OUT		0x4050
#define	AR_GPIO_OE_OUT_DRV	0x3

/* Stage 4a: EDMA receive buffers and scan results */
#define	ATHN_RXBUF_SIZE		4096
#define	ATHN_RXS_LEN		48	/* sizeof (struct ar9003_rxs) */
#define	ATHN_RXQ_HP		0
#define	ATHN_RXQ_LP		1
#define	ATHN_RXQ_HP_NBUF	16	/* ath9k ATH9K_HW_RX_HP_QDEPTH */
#define	ATHN_RXQ_LP_NBUF	128	/* 6b-4: ath9k RX_LP_QDEPTH (was 32) */
#define	ATHN_RXQ_MAXBUF		128
#define	ATHN_MAX_BSS		64
#define	ATHN_DWELL_MS		400
#define	ATHN_SCAN_DWELL_MS	250	/* per channel in a net80211 scan */
#define	ATHN_UPQ_LEN		256	/* frames waiting for the soft int */
#define	ATHN_MAX_RSSI		45	/* as arn: dB above the noise floor */

/* Stage 6a-3: baseband watchdog events queued for the task thread */
#define	ATHN_BBWD_RING		8

/* Stage 5a: transmit */
#define	ATHN_TXBUF_N		192	/* 6b-7b (6b-5: 64) */
#define	ATHN_TXBUF_RESV		12	/* 6b-7b: kept for non-session frames */
#define	ATHN_AQ_N		256	/* 6b-7c: per-TID queue ring (128) */
#define	ATHN_TXFIFO_DEPTH	8	/* ath9k ATH_TXFIFO_DEPTH */
#define	ATHN_TXBUF_SIZE		4096	/* descriptor, then the frame */
#define	ATHN_TXDESC_OFF		0
#define	ATHN_TXFRAME_OFF	128	/* sizeof (struct ar9003_txc) */
#define	ATHN_TXSTS_N		128	/* TX status ring entries (6b-5) */
#define	ATHN_TXSTS_LEN		36	/* sizeof (struct ar9003_txs) */
#define	ATHN_TXSTS2_N		512	/* 6b-11: ath9k ATH_TXSTATUS_RING_SIZE */
#define	ATHN_TXDESC_LEN		128	/* 6b-11: one descriptor in sc_txd */
/* 6b-11: HOST1_PERR counters, per test phase and per session */
#define	ATHN_PC_PERR		0	/* interrupts with HOST1_PERR */
#define	ATHN_PC_INTR		1	/* interrupts claimed */
#define	ATHN_PC_TXINT		2	/* ... with TX completions */
#define	ATHN_PC_PERRTX		3	/* PERR together with TX completions */
#define	ATHN_PC_PERR1		4	/* PERR alone (no other cause) */
#define	ATHN_PC_PUSH		5	/* QTXDP writes */
#define	ATHN_PC_TXE		6	/* AR_Q_TXE writes */
#define	ATHN_PC_STS		7	/* TX status entries */
/* 6b-15: PCI sync events, per test phase and per session */
#define	ATHN_PC_SYNC		8	/* sync events */
#define	ATHN_PC_CPL		9	/* ... with CPL_DLLP/TLP_ABORT */
#define	ATHN_PC_SYFLY		10	/* ... with TX units in flight */
#define	ATHN_PC_SYTX		11	/* ... in an interrupt with TX done */
#define	ATHN_PC_SYRX		12	/* ... in an interrupt with RX */
#define	ATHN_PC_SYQ		13	/* ... with frames in the TID queues */
#define	ATHN_PC_SA0		14	/* last QTXDP push < 10 us before */
#define	ATHN_PC_SA1		15	/* < 100 us */
#define	ATHN_PC_SA2		16	/* < 1 ms */
#define	ATHN_PC_SA3		17	/* < 10 ms */
#define	ATHN_PC_SA4		18	/* 10 ms or more, or no push yet */
#define	ATHN_PC_N		19
#define	ATHN_PC(sc, i)	do { (sc)->sc_ph[i]++; (sc)->sc_pt[i]++; } while (0)
/*
 * 6b-16: receive-path counters, [0] this test phase, [1] this session,
 * under sc_mtx.  Histograms in us: <20, 20-49, 50-99, 100-199, 200-499,
 * 500-999, 1000-1999, 2000 or more.
 */
#define	ATHN_RXH_N		8
#define	ATHN_TSF_L32		0x804c	/* AR_TSF_L32 */
#define	ATHN_UPF_DATA		0x01	/* up-queue entry: a data frame */
#define	ATHN_UPF_SMALL		0x02	/* ... of athn_rx_small bytes or less */
typedef struct athn_rxlat {
	uint_t		up_n;		/* frames handed to net80211 */
	uint64_t	up_ns;		/* ... interrupt to input, sum */
	uint_t		up_max;		/* ... longest, us */
	uint_t		up_h[ATHN_RXH_N];
	uint_t		sm_n;		/* small data frames */
	uint64_t	sm_ns;
	uint_t		sm_max;
	uint_t		sm_h[ATHN_RXH_N];
	uint_t		air_n;		/* data frames with a TSF delay */
	uint64_t	air_us;		/* ... sum */
	uint_t		air_max;
	uint_t		air_h[ATHN_RXH_N];
	uint_t		air_odd;	/* timestamp after the TSF read */
	uint_t		intr_rx;	/* interrupts that polled RX */
	uint_t		rx_hp, rx_lp;	/* good frames from each ring */
	uint_t		up_direct;	/* frames handed up by the interrupt */
	uint_t		s_runs, s_frames, s_most, s_empty;	/* soft int */
	uint_t		d_runs, d_frames, d_most, d_busy;	/* interrupt */
	uint_t		upq_most;	/* up-queue high-water mark */
	uint_t		upq_drop;	/* up-queue full */
	uint_t		ba_held;	/* frames held in a reorder queue */
	uint64_t	ba_ns;		/* ... queue length x time */
	uint_t		ba_holds;	/* holds that ended (queue empty) */
	uint_t		ba_hold_max;	/* ... longest, us */
	uint_t		ba_flushes;	/* stuck queues flushed on timeout */
	uint_t		ba_flushed;	/* ... frames they released */
	uint_t		ba_bar;		/* BARs from the AP, open session */
	uint_t		ba_most;	/* most frames held at once */
} athn_rxlat_t;
/* 6b-16: reorder-queue changes seen without sc_mtx, added under it */
typedef struct athn_baacc {
	uint_t		held, holds, hold_max, flushes, flushed, bar, most;
	uint64_t	ns;
} athn_baacc_t;
#define	ATHN_REG_MAX_DBM	20	/* Linux world rules: 2.4 GHz, 5 GHz UNII-1/3 */
#define	ATHN_RATE_1M		0x1b	/* ath9k hw rate code, CCK 1 Mb/s */
#define	ATHN_RC_MAX		20	/* legacy rates, or (6b-3) HT ladder */
#define	ATHN_RC_HT		0x80	/* rate code: 0x80|mcs = HT MCS */
#define	ATHN_RC_SGI		0x40	/* 6b-4: ... with the short GI */
#define	ATHN_RC_W40		0x20	/* 6b-14: ... on 40 MHz (MCS <= 15) */
#define	ATHN_RC_MCS(c)		((c) & 0x1f)
#define	ATHN_RC_NSS(c)		((((c) & 0x18) >> 3) + 1)
#define	ATHN_RX_AGGR		0x00020000	/* status11: AR_RxAggr */
#define	ATHN_RC_MS		500	/* AMRR decision interval */
#define	ATHN_RC_MIN_THRESH	1	/* IEEE80211_AMRR_MIN_SUCCESS_THRESHOLD */
#define	ATHN_RC_MAX_THRESH	15	/* IEEE80211_AMRR_MAX_SUCCESS_THRESHOLD */
#define	ATHN_RC_LOG_MAX		40	/* rate changes logged per session */
#define	ATHN_RC8_MS		100	/* 6b-8: decision interval */
#ifndef	ATHN_RC8_MIN	/* (the host simulation may set these) */
#define	ATHN_RC8_MIN		8	/* 6b-8: subframes before an update */
#endif
#define	ATHN_RC8_FRESH		50	/* 6b-8: intervals a figure lasts */
#ifndef	ATHN_RC8_HOLD
#define	ATHN_RC8_HOLD		10	/* 6b-8: intervals between changes */
#endif
#ifndef	ATHN_RC8_DOWN
#define	ATHN_RC8_DOWN		5	/* 6b-8: % better to go down */
#endif
#define	ATHN_RC8_JUMP		25	/* 6b-8: % better that skips the hold */
#ifndef	ATHN_RC8_WMIN
#define	ATHN_RC8_WMIN		16	/* 6b-8: least weight of new, /128 */
#endif
#ifndef	ATHN_RC9_FAST
#define	ATHN_RC9_FAST		32	/* 6b-9: subframes before "under 50%" */
#endif
#define	ATHN_RC9_UPMIN		500	/* 6b-9: no up-step below 50% */
#ifndef	ATHN_RC9_QHOLD
#define	ATHN_RC9_QHOLD		3	/* 6b-9: hold, up between 90% rates */
#endif

/* Stage 5c: key cache (ath/reg.h) and key-related RX status (mac.h) */
#define	ATHN_KEYCACHE_SIZE	128
#define	ATHN_KEYTABLE(n)	(0x8800 + ((n) * 32))
#define	ATHN_KEYTABLE_TYPE_CLR	0x00000007
#define	ATHN_RX_DECRYPT_CRC	0x00000008	/* status11 AR_DecryptCRCErr */
#define	ATHN_RX_MICHAEL		0x00000020	/* status11 AR_MichaelErr */
#define	ATHN_RX_KEYMISS		0x80000000	/* status11 AR_KeyMiss */
/* stage 6b-10: hardware CCMP (ath/reg.h, ath9k mac.h, ath/key.c) */
#define	ATHN_KEYTABLE_TYPE_CCM	0x00000006
#define	ATHN_KEYTABLE_VALID	0x00008000	/* MAC1: entry in use */
#define	ATHN_KEY_PAIRWISE	4	/* pairwise key: entry 4 + key id */
#define	ATHN_CCMP_HDR		8	/* PN, key id, ExtIV */
#define	ATHN_CCMP_MIC		8	/* MIC after the body */
#define	ATHN_RX_KEYIDX_VALID	0x00000100	/* status11 AR_RxKeyIdxValid */
#define	ATHN_RX_KEYIDX(s)	(((s) >> 9) & 0x7f)	/* AR_KeyIdx */
#define	ATHN_RX_DECRYPT_BUSY	0x40000000	/* status11 AR_DecryptBusyErr */
/* 6b-10c: the MAC a key entry gets (NULL: none) */
#define	ATHN_HK_MAC(hk)	(((hk)->hk_mac[0] | (hk)->hk_mac[1] | \
	(hk)->hk_mac[2] | (hk)->hk_mac[3] | (hk)->hk_mac[4] | \
	(hk)->hk_mac[5]) != 0 ? (const uint8_t *)(hk)->hk_mac : NULL)
/* bytes the chip appends to a frame of TX buffer s (its MIC) */
#define	ATHN_TXICV(sc, s)	((sc)->sc_txkey[s] != 0 ? ATHN_CCMP_MIC : 0)

/*
 * Stage 6b-10: a CCMP key net80211 gave the chip, by net80211 key slot
 * (key id 0-3), kept so it can be written again after every reset.
 */
typedef struct athn_hwkey {
	boolean_t	hk_valid;
	boolean_t	hk_pairwise;	/* entry 4 + key id, AP's MAC */
	uint8_t		hk_entry;	/* key cache entry */
	uint8_t		hk_key[16];
	uint8_t		hk_mac[6];	/* pairwise: the AP */
} athn_hwkey_t;

typedef struct athn_dmabuf {
	ddi_dma_handle_t	db_dmah;
	ddi_acc_handle_t	db_acch;
	caddr_t			db_kaddr;
	uint32_t		db_paddr;
	size_t			db_len;
} athn_dmabuf_t;

typedef struct athn_txstats {
	uint_t	sent, done, acked, noack_done, xretry, filtered, fifo, other_err,
		bad_status, dropped, lost_at_reset;
} athn_txstats_t;
/* ath9k ATH9K_RX_FILTER_* (mac.h) used while scanning */
#define	ATH9K_RX_FILTER_UCAST		0x00000001
#define	ATH9K_RX_FILTER_MCAST		0x00000002
#define	ATH9K_RX_FILTER_BCAST		0x00000004
#define	ATH9K_RX_FILTER_BEACON		0x00000010
#define	ATH9K_RX_FILTER_PROM		0x00000020
#define	ATH9K_RX_FILTER_CONTROL_WRAPPER	0x00080000
#define	ATH9K_RX_FILTER_COMP_BAR	0x00000400	/* 6b-4 */
#define	AH_RX_STOP_DMA_TIMEOUT	10000	/* us */

typedef struct athn_rxbuf {
	ddi_dma_handle_t	rb_dmah;
	ddi_acc_handle_t	rb_acch;
	caddr_t			rb_kaddr;
	uint32_t		rb_paddr;
} athn_rxbuf_t;

typedef struct athn_rxq {
	int		q_nbuf;
	int		q_head;		/* next buffer the chip fills */
	athn_rxbuf_t	q_buf[ATHN_RXQ_MAXBUF];
} athn_rxq_t;

typedef struct athn_rxstats {
	uint_t	probe_resp_us;	/* stage 5a: addressed to our MAC */
	uint_t	ok, crc, phy, other_err, bad_desc, beacons, probe_resp, mgmt,
		ctl, data, new_bss;
} athn_rxstats_t;

/* stage 4b-1 interrupt counters (per channel) */
typedef struct athn_intrstats {
	uint_t	claimed, unclaimed, nostatus, rxhp, rxlp, rxeol, rxorn,
		bbwd, fatal, sync;
	uint32_t bbwd_status, sync_cause;
} athn_intrstats_t;

#define	ATHN_CC_MAXT	16	/* 6b-17: country triplets kept */

struct athn_bss {
	uint8_t		b_bssid[6];
	char		b_ssid[33];
	uint8_t		b_ssid_len;
	uint8_t		b_ie_chan;	/* from the DS parameter set IE */
	uint8_t		b_rx_chan;	/* channel we heard it on (best) */
	int		b_rssi;		/* best combined RSSI, dB over NF */
	uint_t		b_count;
	uint16_t	b_capinfo;
	boolean_t	b_probe_resp;
	/* 6b-14: HT capabilities / HT operation IEs, last beacon */
	boolean_t	b_ht_seen;
	uint16_t	b_htcap;	/* HT capability info */
	uint8_t		b_htop_chan;	/* HT operation: primary channel */
	uint8_t		b_htop1;	/* ... byte 1: 2nd ch offset, width */
	/* 6b-17: country element (7), last beacon or probe response */
	boolean_t	b_cc_seen;
	char		b_cc[3];	/* ISO code + environment (' ', I, O, X) */
	uint8_t		b_cc_n;		/* triplets kept */
	uint8_t		b_cc_t[ATHN_CC_MAXT][3];	/* first ch, count, dBm */
};

typedef struct athn_softc {
	ieee80211com_t		sc_ic;		/* net80211 state; must be first */
	dev_info_t		*sc_dip;
	int			sc_instance;
	ddi_acc_handle_t	sc_cfgh;
	ddi_acc_handle_t	sc_regh;
	caddr_t			sc_regs;
	uint32_t		sc_mac_version;
	uint32_t		sc_mac_rev;
	uint32_t		sc_wa;		/* ath9k WARegVal */
	boolean_t		sc_awake;
	uint8_t			*sc_eep;	/* AR9300_EEP_SIZE bytes */
	uint8_t			*sc_eep_set;	/* 1 = byte came from chip */
	uint8_t			sc_macaddr[6];
	uint32_t		sc_def_ant;	/* saved AR_DEF_ANTENNA */
	uint32_t		sc_staid1_11b;	/* saved STA_ID1 base rate */
	uint32_t		sc_chan;	/* tuned channel, MHz */
	uint_t			sc_clockrate;	/* ath9k common->clockrate */
	boolean_t		sc_5g;		/* 6b-13: last reset was on 5 GHz */
	/*
	 * 6b-14: HT40.  ext: 0 = 20 MHz, +1 = extension channel above the
	 * primary (ath9k HT40PLUS), -1 = below.  sc_ext is what the chip
	 * is tuned to, sc_ext_req what the next reset uses; a reset on
	 * sc_ht40_freq uses sc_ht40_want, any other channel 20 MHz.
	 */
	int			sc_ext;
	int			sc_ext_req;
	uint32_t		sc_ht40_freq;
	int			sc_ht40_want;
	boolean_t		sc_ht_w40;	/* HT rates on 40 MHz now */
	int16_t			sc_nf_ext[2];	/* extension channel NF */
	uint32_t		sc_txpwr_logged40;
	/*
	 * 6b-18, athn_debug 0: the TX power is logged when joining
	 * (sc_txpwr_join), once per channel and width; sc_txpwr_qctl holds
	 * the CTL logged plus 1 (0: not yet), so a new CTL logs again.
	 */
	boolean_t		sc_txpwr_join;
	uint_t			sc_txpwr_cap, sc_txpwr_bad;	/* last applied */
	const char		*sc_txpwr_capsrc;
	uint16_t		sc_txpwr_qctl[2][32];
	/*
	 * 6b-17: regulatory state (under sc_oplock; sc_cc_sw also read by
	 * the interrupt handler).  sc_regd is what ath's code now uses,
	 * sc_cc_* the country element it came from (sc_cc_on: a country,
	 * not the world settings), sc_cc_sw the athn_country value applied.
	 */
	athn_regd_info_t	sc_regd;
	boolean_t		sc_cc_on;
	char			sc_cc[4];	/* element's 3 chars, "" none */
	uint8_t			sc_cc_n;
	uint8_t			sc_cc_t[ATHN_CC_MAXT][3];
	int			sc_cc_sw;
	uint_t			sc_cc_sets;	/* changes applied */
	uint32_t		sc_led_save;	/* saved AR_CFG_LED bits */
	/* per-channel calibration record (ath9k struct ath9k_hw_cal_data) */
	boolean_t		sc_cal_pkdet_done;
	uint8_t			sc_cal_caldac[2];
	boolean_t		sc_cal_clc_done;
	uint_t			sc_txiq_ok, sc_txiq_fail;	/* 6b-1 */
	athn_txiq_result_t	sc_txiq_last;	/* latest TX IQ result */
	boolean_t		sc_txiq_valid;
	uint8_t			sc_txiq_mask;
	uint32_t		sc_txiq_chan;	/* MHz */
	uint32_t		sc_cal_clcal[2][MAX_CL_TAB_ENTRY];
	int16_t			sc_nf[2];	/* last NF reading per chain */
	boolean_t		sc_verbose;	/* log reset details */
	/* stage 4a receive */
	athn_rxq_t		sc_rxq[2];	/* ATHN_RXQ_HP, ATHN_RXQ_LP */
	boolean_t		sc_rx_on;
	struct athn_bss		*sc_bss;	/* scan results */
	int			sc_nbss;
	uint32_t		sc_chan_req;	/* channel for the next reset, MHz */
	/* stage 4b-1 interrupts */
	kmutex_t		sc_mtx;		/* chip vs. interrupt handler */
	boolean_t		sc_mtx_init;
	ddi_intr_handle_t	sc_ih;
	boolean_t		sc_ih_alloc, sc_ih_added, sc_ih_enabled;
	int			sc_intr_cap;
	uint_t			sc_intr_pri;
	boolean_t		sc_intr_on;	/* handler may touch the chip */
	boolean_t		sc_dead;	/* fatal interrupt seen */
	uint32_t		sc_imask;	/* ATH9K_INT_* */
	uint32_t		sc_imrs2;	/* ath9k imrs2_reg */
	uint_t			sc_rxchan;	/* channel number for RX stats */
	athn_rxstats_t		sc_rxst;
	athn_intrstats_t	sc_ist;
	/* stage 4b-2 net80211 / MAC */
	kmutex_t		sc_oplock;	/* start/stop/reset vs. each other */
	boolean_t		sc_oplock_init;
	boolean_t		sc_hw_ok;	/* bring-up passed */
	boolean_t		sc_net80211;	/* ieee80211_attach() done */
	boolean_t		sc_mac_reg;	/* mac_register() done */
	boolean_t		sc_running;	/* MAC started, RX on */
	boolean_t		sc_promisc;
	int			(*sc_newstate)(ieee80211com_t *,
				    enum ieee80211_state, int);
	uint_t			sc_tx_dropped;
	uint_t			sc_starts;
	/* stage 4b-3: frames to net80211, scanning */
	boolean_t		sc_hw_on;	/* chip awake, RX and intr on */
	boolean_t		sc_scan_hw;	/* woken just for a scan */
	boolean_t		sc_pass_up;	/* hand frames to net80211 */
	ddi_softint_handle_t	sc_softint;
	boolean_t		sc_softint_ok;
	mblk_t			*sc_upq[ATHN_UPQ_LEN];	/* under sc_mtx */
	int			sc_upq_rssi[ATHN_UPQ_LEN];
	uint_t			sc_upq_head, sc_upq_n;
	uint_t			sc_up_passed, sc_up_dropped;
	ddi_taskq_t		*sc_scan_tq;
	timeout_id_t		sc_scan_tid;	/* under sc_oplock */
	/* stage 6a: beacon-miss detection while associated */
	timeout_id_t		sc_bmiss_tid;	/* under sc_oplock */
	boolean_t		sc_bmiss_on;	/* under sc_oplock */
	volatile clock_t	sc_bss_lbolt;	/* last frame from our AP */
	uint_t			sc_bmiss_events;
	uint_t			sc_scans;
	uint_t			sc_scan_chans;	/* channels visited this scan */
	uint_t			sc_scan_up0;	/* sc_up_passed at scan start */
	uint_t			sc_scan_ok0;	/* sc_rxst.ok at scan start */
	/* stage 5a: ath9k code context, transmit */
	void			*sc_ah9k;	/* athn_ath9k_size() bytes */
	athn_ath9k_io_t		sc_io;
	athn_txpwr_result_t	sc_txpwr;	/* last channel's powers */
	uint32_t		sc_txpwr_wr[16];	/* POWER_TX_RATE writes */
	uint_t			sc_txpwr_chk;	/* read-back mismatches */
	int			sc_txq;		/* hardware queue, -1 none */
	athn_dmabuf_t		sc_txbuf[ATHN_TXBUF_N];
	boolean_t		sc_txbusy[ATHN_TXBUF_N];
	uint_t			sc_txfifo[ATHN_TXBUF_N];	/* in flight */
	uint_t			sc_txf_head, sc_txf_n;
	athn_dmabuf_t		sc_txsts;
	boolean_t		sc_tx_ready;	/* buffers, ring, queue set up */
	athn_txstats_t		sc_txst;
	uint_t			sc_scan_tx0, sc_scan_txdone0, sc_scan_pr0;
	uint_t			sc_scan_prus0, sc_scan_acked0;
	uint32_t		sc_txpwr_logged;	/* channels reported */
	boolean_t		sc_tx_on;	/* queue usable (sc_mtx) */
	/* stage 5a-2 diagnosis */
	uint8_t			sc_pcie_cap;	/* PCIe capability offset */
	uint_t			sc_sync_logged;
	clock_t			sc_last_tx;	/* lbolt of the last send */
	uint_t			sc_tx_off_drops;	/* athn_tx_enable 0 */
	uint_t			sc_sync_total, sc_perr_total;
	uint_t			sc_scan_sync0, sc_scan_perr0;
	uint32_t		sc_aspm_l1_fix;	/* PCI config 0x70c */
	/* stage 6a */
	uint_t			sc_tx_prot, sc_rx_prot, sc_rx_keymiss;
	uint_t			sc_rx_decrypt_err, sc_rx_mic_err;
	boolean_t		sc_first_prot_tx, sc_first_prot_rx;
	boolean_t		sc_keycache_logged;
	/* stage 5b */
	uint_t			sc_txlen[ATHN_TXBUF_N];
	uint8_t			sc_txtype[ATHN_TXBUF_N];	/* FC0 type */
	boolean_t		sc_tx_need_update;	/* m_tx was refused */
	boolean_t		sc_tx_kick;	/* call mac_tx_update */
	uint_t			sc_tx_data, sc_tx_data_ok, sc_tx_data_fail;
	uint_t			sc_tx_mgt, sc_tx_mgt_ok, sc_tx_mgt_fail;
	uint_t			sc_tx_full, sc_tx_retries;
	uint_t			sc_rx_data, sc_rx_padded;
	uint_t			sc_tx_intr;
	uint32_t		sc_tx_kbps;	/* top data rate in use */
	/* stage 6b-2: AMRR rate control (rates/state under sc_mtx) */
	uint8_t			sc_rc_rate[ATHN_RC_MAX];	/* 500 kb/s */
	int			sc_rc_n;	/* usable rates, ascending */
	volatile int		sc_rc_idx;	/* current rate index */
	boolean_t		sc_rc_on;	/* associated, AMRR running */
	uint_t			sc_rc_success, sc_rc_recovery;
	uint_t			sc_rc_thresh, sc_rc_txcnt, sc_rc_retrycnt;
	clock_t			sc_rc_last;	/* last AMRR decision */
	uint_t			sc_rc_up, sc_rc_down, sc_rc_logged;
	uint_t			sc_rc_ok[ATHN_RC_MAX];	/* sent OK at rate */
	uint_t			sc_rc_first[ATHN_RC_MAX];	/* ... 1st try */
	uint_t			sc_rc_fail;	/* data frames failed */
	int8_t			sc_txrc[ATHN_TXBUF_N];	/* series rc idx */
	uint8_t			sc_txser[ATHN_TXBUF_N][4];	/* rates */
	/* stage 6b-6: throughput rate choice (under sc_mtx) */
	uint8_t			sc_txtries[ATHN_TXBUF_N][4];	/* tries */
	uint_t			sc_rc_att[ATHN_RC_MAX];	/* tries, interval */
	uint_t			sc_rc_suc[ATHN_RC_MAX];	/* OK, interval */
	uint64_t		sc_rc_tatt[ATHN_RC_MAX];	/* tries, total */
	uint64_t		sc_rc_tsuc[ATHN_RC_MAX];	/* OK, total */
	int			sc_rc_prob[ATHN_RC_MAX];	/* 1/1000, -1 */
	uint_t			sc_rc_pupd[ATHN_RC_MAX];	/* updated at */
	uint_t			sc_rc_iv[ATHN_RC_MAX];	/* intervals at */
	uint_t			sc_rc_ivn;	/* decision intervals */
	volatile uint_t		sc_rc_pctr;	/* probe counter */
	uint_t			sc_rc_prr;	/* probe round robin */
	boolean_t		sc_rc_pflip;	/* next probe: rate above */
	uint_t			sc_rc_probes;	/* probe frames */
	/* stage 6b-8: rate choice per subframe (under sc_mtx) */
	uint8_t			sc_txpr8[ATHN_TXBUF_N];	/* 1 probe up, 2 down */
	uint32_t		sc_rc8_nsub;	/* subframes per unit, x16 */
	uint32_t		sc_rc8_len;	/* bytes per subframe */
	uint_t			sc_rc8_noba;	/* A-MPDUs without BA in a row */
	uint_t			sc_rc8_lastsw;	/* interval of the last change */
	uint_t			sc_rc8_ivs;	/* intervals with traffic */
	boolean_t		sc_rc8_pup;	/* next probe: rate above */
	boolean_t		sc_rc8_p2;	/* next probe up: two above */
	uint_t			sc_rc8_held;	/* up held by the hysteresis */
	uint_t			sc_rc8_fast50, sc_rc8_fastba;
	uint_t			sc_rc8_pu, sc_rc8_pd, sc_rc8_pstop;
	uint_t			sc_rc8_ser1, sc_rc8_aggrs;
	/* stage 6b-9 (under sc_mtx) */
	uint_t			sc_rc9_nsw;	/* subframes at the rate since */
	uint_t			sc_rc9_spctr;	/* session singles since probe */
	uint_t			sc_rc9_spu, sc_rc9_spd;	/* single probes */
	uint_t			sc_rc9_low50;	/* up-steps refused, under 50% */
	uint_t			sc_rc9_fwait;	/* fast step-downs waited */
	uint64_t		sc_rc9_s1att[ATHN_RC_MAX];	/* singles: tries */
	uint64_t		sc_rc9_s1suc[ATHN_RC_MAX];	/* ... acked */
	boolean_t		sc_first_data_tx, sc_first_data_rx;
	/* stage 6a-3: baseband watchdog -> quiet reset; retry-bit counts */
	uint32_t		sc_bbwd_st[ATHN_BBWD_RING];	/* under sc_mtx */
	clock_t			sc_bbwd_when[ATHN_BBWD_RING];
	uint_t			sc_bbwd_pend;		/* events waiting */
	uint_t			sc_bbwd_lost;		/* ring was full */
	boolean_t		sc_bbwd_queued;		/* task dispatched */
	uint_t			sc_bbwd_seq;		/* events logged (oplock) */
	uint_t			sc_bbwd_resets;		/* quiet resets done (oplock) */
	uint_t			sc_bbwd_failed;		/* quiet resets failed */
	uint_t			sc_bbwd_ignored;	/* events without a reset */
	uint_t			sc_bbwd_nodispatch;	/* taskq refused the task */
	volatile clock_t	sc_ap_last;		/* last frame from the AP */
	uint_t			sc_rx_prot_data;	/* protected data frames */
	uint_t			sc_rx_prot_retry;	/* ... with the retry bit */
	uint_t			sc_rx_prot_dup;		/* ... same sequence number */
	uint_t			sc_rx_last_pseq;
	boolean_t		sc_rx_last_pseq_ok;
	/* stage 6b-3: HT20 (sc_ht_on and the RX counts under sc_mtx) */
	boolean_t		sc_ht_caps;	/* HT advertised (attach) */
	boolean_t		sc_ht_on;	/* this association is HT */
	uint_t			sc_ht_nmcs;	/* MCS the AP has */
	uint_t			sc_rx_ht;	/* data frames to us at MCS */
	int			sc_rx_ht_max;	/* highest MCS heard, -1 none */
	uint_t			sc_rx_ht40;	/* 6b-14: data frames at 40 MHz */
	uint_t			sc_ht40_joins;	/* 6b-14: joins tuned to 40 MHz */
	uint_t			sc_rx_aggr;	/* ... inside an A-MPDU */
	uint_t			sc_rx_dupdrop;	/* repeats dropped */
	uint16_t		sc_rx_seq[17];	/* last seq ctl per TID+1 */
	uint32_t		sc_rx_seq_ok;	/* bit per sc_rx_seq entry */
	uint_t			sc_tx_padded;	/* data frames with a pad */
	uint_t			sc_rc_nodown;	/* step-downs held back */
	boolean_t		sc_first_ht_tx;
	/* stage 6b-4 */
	boolean_t		sc_ht_last;	/* last association was HT */
	boolean_t		sc_ht_sgi;	/* short GI in use now */
	boolean_t		sc_ampdu_on;	/* A-MPDU receive (attach) */
	uint32_t		sc_ba_open;	/* TIDs with a session (softint) */
	uint_t			sc_ba_sessions;	/* sessions seen open */
	uint_t			sc_ba_ended;	/* ... seen closed again */
	uint_t			sc_ba_logged;
	uint_t			sc_rx_bar;	/* BARs to us received */
	uint_t			sc_rx_bar_used;	/* ... for an open session */
	uint_t			sc_ba_flushes;	/* stuck queues flushed */
	uint_t			sc_ba_flushed;	/* ... frames in them */
	uint_t			sc_ba_purged;	/* frames freed off RUN */
	uint_t			sc_rx_grpqos;	/* group QoS around reorder */
	uint_t			sc_ba_maxq;	/* most frames held at once */
	/* stage 6b-5: chained TX queue (under sc_mtx) */
	boolean_t		sc_txlast[ATHN_TXBUF_N];	/* ends an entry */
	hrtime_t		sc_txt0[ATHN_TXBUF_N];	/* handed to the chip */
	uint_t			sc_tx_hwent;	/* queue entries in use */
	int			sc_tx_pend_head, sc_tx_pend_tail;
	uint_t			sc_tx_pend_n;	/* frames in the waiting chain */
	int			sc_tx_stale;	/* buffer held one more, -1 */
	uint_t			sc_tx_hiwat;	/* most frames in flight */
	uint_t			sc_tx_hwent_max;	/* most entries in use */
	uint_t			sc_tx_chains;	/* chains handed over */
	uint_t			sc_tx_chained;	/* frames in them */
	uint_t			sc_tx_chain_max;	/* longest chain */
	uint64_t		sc_tx_lat_sum;	/* us, driver -> status */
	uint_t			sc_tx_lat_n, sc_tx_lat_max;
	hrtime_t		sc_tx_sec_t0;
	uint_t			sc_tx_sec_n, sc_tx_sec_best;
	hrtime_t		sc_tx_wait0;	/* EAGAIN given, 0 = none */
	uint64_t		sc_tx_wait_sum;	/* us until mac_tx_update */
	uint_t			sc_tx_wait_n, sc_tx_wait_max;
	/* stage 6b-7a: block-ack sessions for sending (under sc_mtx) */
	int			(*sc_addba_response0)(ieee80211_node_t *,
				    struct ieee80211_tx_ampdu *, int, int, int);
	void			(*sc_addba_stop0)(ieee80211_node_t *,
				    struct ieee80211_tx_ampdu *);
	boolean_t		sc_batx_hooked;	/* hooks above in place */
	uint8_t			sc_ba_token;	/* last dialog token */
	int8_t			sc_txtid[ATHN_TXBUF_N];	/* TID in a session */
	uint16_t		sc_txseq[ATHN_TXBUF_N];	/* its sequence no. */
	uint16_t		sc_bar_ssn[8];	/* BAR to send: start seq */
	uint8_t			sc_bar_want;	/* bit per TID */
	uint_t			sc_batx_req, sc_batx_ok, sc_batx_nak;
	uint_t			sc_batx_end, sc_batx_logged;
	uint_t			sc_batx_frames, sc_batx_fail;
	uint_t			sc_bar_sent, sc_bar_ok, sc_bar_fail;
	uint_t			sc_bar_lost;	/* in flight at a reset */
	/* stage 6b-7b: A-MPDU transmit (under sc_mtx) */
	int16_t			sc_txnext[ATHN_TXBUF_N];	/* next subframe */
	uint8_t			sc_txnsub[ATHN_TXBUF_N];	/* first: count */
	uint8_t			sc_txpad[ATHN_TXBUF_N];	/* header pad */
	boolean_t		sc_txaq[ATHN_TXBUF_N];	/* via a TID queue */
	int16_t			sc_aq[8][ATHN_AQ_N];	/* per TID, seq order */
	uint_t			sc_aq_head[8], sc_aq_n[8];
	uint_t			sc_aq_total;	/* frames in all TID queues */
	uint_t			sc_aggr_hwq;	/* TID-queue units in flight */
	uint8_t			sc_aggr_run;	/* TIDs whose queue may send */
	uint_t			sc_aggr_pctr;	/* units since the last probe */
	uint_t			sc_aggr_maxlen;	/* AP's largest A-MPDU, bytes */
	uint_t			sc_aggr_dens;	/* AP's spacing, us (ath9k) */
	uint_t			sc_ag_n, sc_ag_sub, sc_ag_max, sc_ag_maxlen;
	uint_t			sc_ag_single, sc_ag_probe, sc_ag_behind;
	uint_t			sc_ag_ba, sc_ag_noba, sc_ag_xretry;
	uint_t			sc_ag_okfrm, sc_ag_badfrm, sc_ag_before;
	uint_t			sc_ag_outside;	/* 6b-7c: beyond the bitmap */
	uint_t			sc_ag_allok, sc_ag_none;
	uint_t			sc_ag_stop_win, sc_ag_stop_len, sc_ag_stop_cnt;
	uint_t			sc_ag_stop_empty, sc_ag_wait;
	/* stage 6b-15 (under sc_mtx) */
	uint_t			sc_ag_empty_macw;	/* empty, MAC waiting */
	uint_t			sc_ag_win_fly;	/* window end, start flying */
	uint_t			sc_ag_win_rq;	/* ... being sent again */
	uint8_t			sc_wh_on;	/* TIDs whose head waits */
	hrtime_t		sc_wh_t0[8];	/* since when */
	uint16_t		sc_wh_seq[8];	/* the frame holding it */
	uint8_t			sc_wh_try[8];	/* its failed sends then */
	uint_t			sc_wh_n, sc_wh_rq, sc_wh_us_max;
	uint64_t		sc_wh_us_sum;
	uint_t			sc_wh_long_seq, sc_wh_long_try;
	uint_t			sc_kick_held;	/* MAC waits, room < lowat */
	uint_t			sc_kick_noroom;	/* kicked, but still no room */
	uint_t			sc_kick_n, sc_kick_intr;
	uint_t			sc_full_q, sc_full_buf, sc_full_fly;
	boolean_t		sc_kick_now;	/* hardware interrupt kicks */
	boolean_t		sc_kick_fresh;	/* kicked, nothing taken yet */
	hrtime_t		sc_push_t;	/* last QTXDP push */
	uint_t			sc_sync_brief;	/* short sync lines logged */
	uint_t			sc_ph_c0[20];	/* athn_ph_ctr() at its start */
	uint_t			sc_ag_qmax, sc_ag_flush_sent, sc_ag_flush_drop;
	uint_t			sc_ag_underrun, sc_ag_logged, sc_ag_errlog;
	uint_t			sc_ag_retries;	/* long retries of aggregates */
	uint_t			sc_ag_hist[5];	/* 2-7 8-15 16-23 24-31 32+ */
	boolean_t		sc_ag_ba_logged;
	/* stage 6b-7c: software retry (under sc_mtx) */
	uint8_t			sc_txswtry[ATHN_TXBUF_N];	/* failed sends */
	boolean_t		sc_txrq[ATHN_TXBUF_N];	/* back in a TID queue */
	uint8_t			sc_batx_wnd[8];	/* AP's window, frames */
	uint16_t		sc_bar_last[8];	/* last BAR start sent */
	uint8_t			sc_bar_lastv;	/* ... valid, bit per TID */
	uint8_t			sc_bar_heldm;	/* BAR held back, bit per TID */
	uint_t			sc_rt_try[3];	/* sent again after 1, 2-3, 4+ */
	uint_t			sc_rt_single;	/* ... of them single frames */
	uint_t			sc_rt_reset;	/* put back at a reset */
	uint_t			sc_rt_given;	/* tries used up: dropped */
	uint_t			sc_rt_nosess;	/* dropped: session gone */
	uint_t			sc_rt_clone, sc_rt_clonefail;
	uint_t			sc_rt_barheld;	/* BARs held for a lower frame */
	uint_t			sc_rt_resend1;	/* retried frames sent alone */
	uint_t			sc_rt_logged;
	/*
	 * stage 6b-10: hardware CCMP.  Keys under sc_keymtx (a leaf lock:
	 * taken under ic_genlock, sc_oplock or sc_mtx, never the reverse);
	 * counters and sc_txkey under sc_mtx.
	 */
	kmutex_t		sc_keymtx;
	boolean_t		sc_keymtx_init;
	boolean_t		sc_hwc;		/* athn_hwcrypt_rx at attach */
	boolean_t		sc_key_hwok;	/* key cache may be written */
	athn_hwkey_t		sc_hwkey[IEEE80211_KEY_MAX];
	uint8_t			sc_txkey[ATHN_TXBUF_N];	/* entry + 1, 0 none */
	uint_t			sc_key_writes, sc_key_dels, sc_key_soft;
	uint_t			sc_key_reloads;	/* resets that rewrote keys */
	boolean_t		sc_key_reload_logged;
	uint_t			sc_hwc_rx_dec;	/* decrypted by the chip */
	uint_t			sc_hwc_rx_kiv;	/* ... key index valid in status */
	uint_t			sc_hwc_rx_nodec;	/* not decrypted: dropped */
	uint_t			sc_hwc_rx_busy;	/* ... decrypt busy */
	uint_t			sc_hwc_rx_badllc;	/* bad plaintext: dropped */
	uint_t			sc_hwc_rx_soft;	/* to net80211 to decrypt */
	uint_t			sc_hwc_rx_grpmiss;	/* 6b-10c: see rx_hwcrypt */
	boolean_t		sc_hwc_grpmiss_logged;
	uint_t			sc_hwc_tx_hw, sc_hwc_tx_sw;
	boolean_t		sc_hwc_rx_logged, sc_hwc_tx_logged;
	uint_t			sc_hwc_nodec_logged, sc_hwc_badllc_logged;
	/* stage 6b-11: HOST1_PERR experiments */
	athn_dmabuf_t		sc_txd;		/* descriptor block (dsep) */
	athn_dmabuf_t		sc_txsts2;	/* 512-entry status ring */
	athn_dmabuf_t		*sc_txsts_cur;	/* ring in use */
	boolean_t		sc_txdsep[ATHN_TXBUF_N];	/* desc in sc_txd */
	boolean_t		sc_dsep_now;	/* athn_tx_dsep, sampled */
	int			sc_crcchk_cur, sc_dmasz_cur;	/* as written */
	int			sc_perrmask_cur, sc_txsts_big_cur;
	int			sc_pmctrl_cur;	/* 6b-12: athn_pcie_pmctrl applied */
	uint32_t		sc_pmctrl0;	/* 6b-12: 0x4014 before the first set */
	uint32_t		sc_pmctrl_reg;	/* 6b-12: 0x4014 as last written */
	boolean_t		sc_rreq_queued;	/* requested reset queued */
	uint_t			sc_rreq_done, sc_rreq_failed;
	uint_t			sc_phase;	/* athn_phase last seen */
	hrtime_t		sc_ph_t0;	/* when it started */
	int			sc_ph_sw[6];	/* switches at its start */
	int			sc_ph_refill;	/* 6b-15: refill, kick_intr */
	uint_t			sc_ph[ATHN_PC_N];	/* counters this phase */
	uint_t			sc_pt[ATHN_PC_N];	/* ... this session */
	boolean_t		sc_regdumped;
	/* stage 6b-16: receive path */
	kmutex_t		sc_inmtx;	/* ieee80211_input() callers */
	boolean_t		sc_inmtx_init;
	hrtime_t		sc_upq_t[ATHN_UPQ_LEN];	/* RX interrupt time */
	uint8_t			sc_upq_fl[ATHN_UPQ_LEN];	/* ATHN_UPF_* */
	uint_t			sc_upq_in, sc_upq_out;	/* frames queued, taken */
	uint_t			sc_upq_tgt;	/* interrupt hands up to here */
	hrtime_t		sc_rx_tin;	/* this interrupt (0: none) */
	uint32_t		sc_rx_tsf;	/* TSF read in this interrupt */
	boolean_t		sc_rx_tsf_ok;
	uint_t			sc_rimt_last, sc_rimt_first;	/* written */
	int			sc_ph_rxsw[4];	/* rx switches at phase start */
	athn_rxlat_t		sc_rxl[2];	/* phase, session */
	int			sc_ba_q[WME_NUM_TID];	/* under sc_inmtx */
	hrtime_t		sc_ba_tl[WME_NUM_TID];	/* last change */
	hrtime_t		sc_ba_t0[WME_NUM_TID];	/* hold start */
} athn_softc_t;

/*
 * 6b-18: athn_debug (/etc/system "set athn:athn_debug = 1", or live with
 * mdb -kw "athn_debug/W 1"): 0 (default) = a session logs only the
 * attach line, the country at each join, the TX power of each channel
 * at its first join, the associated and link-stopped summaries, a
 * join given up, and warnings; 1 = everything earlier stages logged
 * (phases, registers, scans, calibration, initvals, resets, link-stop
 * detail).  All of it goes to /var/adm/messages only (the "!" prefix),
 * never to the console; warnings go to both.
 */
int athn_debug = 0;

/* Detail log line, only with athn_debug */
#define	ATHN_DBG(dip, ...)	do {					\
	if (athn_debug != 0)						\
		dev_err((dip), CE_NOTE, "!" __VA_ARGS__);		\
	} while (0)

/* Reset detail, only with athn_debug and while sc_verbose is set */
#define	ATHN_NOTE(sc, ...)	do {					\
	if (athn_debug != 0 && (sc)->sc_verbose)			\
		dev_err((sc)->sc_dip, CE_NOTE, "!" __VA_ARGS__);	\
	} while (0)

typedef boolean_t (*athn_nvread_t)(athn_softc_t *, int, uint8_t *, int);

static void *athn_state;

/* Set to 1 (e.g. in /etc/system) to dump the whole calibration image */
int athn_dump_eep = 0;

/* Set to 0 (e.g. in /etc/system) to receive by polling as in stage 4a */
int athn_use_intr = 1;

/* Set to 1 (e.g. in /etc/system) to scan channels 1-11 at attach */
int athn_attach_scan = 0;

/* Stage 5a-2: set to 0 (mdb -kw: athn_tx_enable/W 0) to stop transmitting */
int athn_tx_enable = 1;

/* Stage 5a-2: how many sync-cause (PCI error) events to describe per scan */
int athn_sync_log_max = 3;
/* stage 6b-15: one line for each later PCI sync event, up to this many */
int athn_sync_brief_max = 64;

/* Stage 5a-3 experiments (see the top of the file) */
int athn_perr_fatal = 0;
int athn_pcie_ro = 1;
int athn_pcie_serdes = 0;
int athn_pcie_aspm = 1;
int athn_pci_cls = 0;
/* stage 6a: silence from the AP (ms) that counts as a beacon miss */
int athn_bmiss_ms = 2000;
/* stage 6a-3: 1 = quiet reset on a baseband watchdog interrupt, 0 = only log it */
int athn_bbwd_reset = 1;
/* stage 6b-1: 1 = apply the TX IQ calibration coefficients, 0 = skip */
int athn_txiq = 1;
/* stage 6b-2: 1 = AMRR rate control for data, 0 = fixed CCK series */
int athn_amrr = 1;
/* stage 6b-2: highest data rate, 500 kb/s units (108 = 54 Mb/s) */
int athn_rate_max = 108;
/* stage 6b-3: 1 = advertise HT20 (read at attach), 0 = legacy only (6b-2) */
int athn_ht = 1;
/* stage 6b-3: highest MCS used for sending (15; 7 = one stream only) */
int athn_ht_mcs_max = 15;
/* 1 = accept A-MPDU (block ack) sessions from the AP (6b-4: on; 0 = 6b-3) */
int athn_ht_ampdu_rx = 1;
/* stage 6b-4: 1 = short guard interval on 20 MHz (read at attach) */
int athn_ht_sgi = 1;			/* 6b-9: on (6b-5 to 6b-8: 0) */
/*
 * stage 6b-14: 1 = HT40 on 5 GHz when the AP's BSS is 40 MHz wide (read
 * when joining; 0 = HT20 everywhere, as 6b-13).  2.4 GHz stays HT20.
 */
int athn_ht40 = 1;
/* stage 6b-5: 1 = chain frames into the 8 queue entries, 0 = 6b-4 */
int athn_tx_chain = 1;
/* stage 6b-5: most frames in flight with chaining (8-62) */
int athn_tx_max = 32;
/* stage 6b-4: flush a reorder queue stuck behind a gap after this (ms) */
int athn_ampdu_flush_ms = 100;
/* stage 6b-4: LP receive buffers (16-128; 32 = 6b-3), read at attach */
int athn_rx_lp_nbuf = 128;
/* stage 6b-4: largest A-MPDU we ask for: 0 8 KB, 1 16, 2 32, 3 64 KB */
int athn_ht_ampdu_len = 3;
/* stage 6b-3: frames needed in an AMRR interval before stepping down */
int athn_rc_min_down = 4;
/* stage 6b-6: 1 = throughput-based rate choice, 0 = AMRR (6b-5) */
int athn_rc_tp = 1;
/* stage 6b-6: every Nth data frame tries the next rate up (0 = never) */
int athn_rc_probe = 10;
/* stage 6b-7a: 1 = ask the AP for block-ack sessions (A-MPDU transmit) */
int athn_ht_ampdu_tx = 1;
/* stage 6b-7b: most frames in one A-MPDU (2-64; 0 or 1 = one by one, 6b-7a) */
int athn_ampdu_max = 64;		/* 6b-15: 64 (6b-7b to 6b-14: 32) */
/* stage 6b-7b: A-MPDUs (and session singles) in the hardware at once */
int athn_ampdu_depth = 2;
/* stage 6b-7b: most frames waiting in the TID queues (16-128) */
int athn_ampdu_qmax = 128;		/* 6b-15: 128 (6b-7b to 6b-14: 64) */
/* stage 6b-7c: every Nth A-MPDU is followed by a probe frame (0 never; 6b-7b: 4 units) */
int athn_ampdu_probe = 16;
/* stage 6b-7c: software tries of a frame not acked (0 = drop at once, 6b-7b) */
int athn_ampdu_retry = 10;
/* stage 6b-7d: a subframe before the bitmap start: 0 = not acked, sent again (ath9k), 1 = acked (6b-7c) */
int athn_ampdu_before = 0;
/* stage 6b-8: 1 = rate choice per subframe (A-MPDU aware), 0 = 6b-7d */
int athn_rc_ampdu = 1;
/* stage 6b-8: 1 = A-MPDU series 1 at the best lower rate with 90% success */
int athn_rc_series = 1;
/* stage 6b-8: % an estimate must beat the current rate's to go up */
int athn_rc_hyst = 10;
/* stage 6b-9: start at 1 the highest shared MCS, 2 one below, 0 MCS1 (6b-8) */
int athn_rc_start_hi = 1;
/* stage 6b-9: every Nth single from a TID queue is a probe (0 never, 6b-8) */
int athn_rc_sprobe = 4;
/* stage 6b-10: 1 = the chip decrypts CCMP (read at attach), 0 = software (6b-9) */
int athn_hwcrypt_rx = 1;
/* stage 6b-10: 1 = the chip encrypts CCMP too (needs athn_hwcrypt_rx 1; read per frame) */
int athn_hwcrypt_tx = 1;	/* 6b-10d: default on (6b-10c passed) */
/*
 * Stage 6b-11: HOST1_PERR experiments, each one difference from ath9k;
 * all can be changed while the link runs (mdb -kw).  Defaults = 6b-10d.
 */
/* 1 = write AR_Q_TXE after every QTXDP push (6b-10d); 0 = QTXDP only (ath9k EDMA) */
int athn_tx_txe = 0;		/* 6b-12: default 0 (6b-11 found the PERR cause) */
/* AR_Q_DESC_CRCCHK: 1 = descriptor checksum checked (ath9k), 0 = off; written when TX is idle */
int athn_tx_crcchk = 1;
/* AR_TXCFG DMA size code: 5 = 128 bytes (ath9k), 4 = 64, 3 = 32, 6 = 256; written when TX is idle */
int athn_tx_dmasz = 5;
/* 1 = TX descriptors in their own page-aligned block (ath9k), 0 = in the frame buffer */
int athn_tx_dsep = 0;
/* 1 = 512-entry page-aligned TX status ring (ath9k), 0 = 128 entries; taken at a reset */
int athn_txsts_big = 0;
/* 0 = HOST1_PERR no longer raises an interrupt (still counted at the next one) */
int athn_perr_mask = 1;
/* 6b-12: 1 = AR_PCIE_PM_CTRL_ENA (bit 19 of 0x4014) set as ath9k, 0 = as the chip has it */
int athn_pcie_pmctrl = 1;	/* 6b-13: default 1 (6b-12 passed) */
/* 6b-13: 1 = 5 GHz channels 36-48 and 149-165 too (read at attach), 0 = 2.4 GHz only */
int athn_5ghz = 1;
/*
 * Stage 6b-15: refilling the TID queue (live, mdb -kw).  athn_tx_refill
 * 1: after TX completions the MAC layer is told to send again only once
 * the schedule has run and there is room for athn_tx_lowat more frames
 * (6b-14, 0: at every completion, room or not), and the soft interrupt
 * does that before it hands received frames up; athn_tx_kick_intr 1
 * (with athn_tx_refill 1): the hardware interrupt tells the MAC layer
 * itself, after dropping sc_mtx, without waiting for the soft interrupt.
 */
int athn_tx_refill = 1;
int athn_tx_kick_intr = 1;
int athn_tx_lowat = 16;
/*
 * Stage 6b-16 (live, mdb -kw; 0 = 6b-15).  athn_rx_rimt_last /
 * athn_rx_rimt_first: RX interrupt mitigation timers in us after the last
 * / first frame (0 = 500 / 2000, ath9k for AR9300 2.0+), written at the
 * next interrupt.  athn_rx_direct: 1 = the interrupt thread hands the
 * up-queue to net80211 up to its last small data frame (athn_rx_small
 * bytes or less, as handed up), 2 = all its data frames; 0 = only the
 * soft interrupt does (6b-15).
 */
int athn_rx_rimt_last = 0;
int athn_rx_rimt_first = 0;
int athn_rx_direct = 0;
int athn_rx_small = 128;
/* athn_5ghz as read at attach (the channel list net80211 got) */
static int athn_5ghz_on = 0;
/* 1 = quiet reset on the current channel now (set back to 0 when queued) */
int athn_reset_req = 0;
/*
 * Stage 6b-17 (live, mdb -kw): 1 = the TX power uses the CTL group of
 * the country in the AP's country element, as ath9k does after
 * cfg80211's country hint (FCC for CA/US, ETSI for most of Europe, MKK
 * for JP; ath's own country table), and is capped by the element's
 * maximum power for the channel; 0 = the world settings (6b-16).  Read
 * when joining; a change while associated takes effect at a quiet reset
 * queued by the next interrupt.
 */
int athn_country = 1;
/* a new value ends a test phase: its counters are logged and start again */
int athn_phase = 0;
static const char *athn_macstr(const uint8_t *, char *);

static ddi_device_acc_attr_t athn_reg_attr = {
	DDI_DEVICE_ATTR_V0,
	DDI_STRUCTURE_LE_ACC,
	DDI_STRICTORDER_ACC,
	DDI_DEFAULT_ACC
};

/*
 * Register access
 */
static uint32_t
athn_read(athn_softc_t *sc, uint32_t off)
{
	return (ddi_get32(sc->sc_regh,
	    (uint32_t *)(void *)(sc->sc_regs + off)));
}

static void
athn_write(athn_softc_t *sc, uint32_t off, uint32_t val)
{
	ddi_put32(sc->sc_regh, (uint32_t *)(void *)(sc->sc_regs + off), val);
}

/* ath9k REG_RMW(): clear clr, then set set */
static void
athn_rmw(athn_softc_t *sc, uint32_t off, uint32_t set, uint32_t clr)
{
	athn_write(sc, off, (athn_read(sc, off) & ~clr) | set);
}

static void
athn_set_bit(athn_softc_t *sc, uint32_t off, uint32_t bits)
{
	athn_write(sc, off, athn_read(sc, off) | bits);
}

static void
athn_clr_bit(athn_softc_t *sc, uint32_t off, uint32_t bits)
{
	athn_write(sc, off, athn_read(sc, off) & ~bits);
}

/* ath9k_hw_wait(): poll until (reg & mask) == val */
static boolean_t
athn_wait(athn_softc_t *sc, uint32_t reg, uint32_t mask, uint32_t val,
    uint32_t timeout_us)
{
	uint32_t i;

	for (i = 0; i < timeout_us / AH_TIME_QUANTUM; i++) {
		if ((athn_read(sc, reg) & mask) == val)
			return (B_TRUE);
		drv_usecwait(AH_TIME_QUANTUM);
	}
	dev_err(sc->sc_dip, CE_WARN, "timeout (%u us) on reg 0x%x: "
	    "0x%08x & 0x%08x != 0x%08x", timeout_us, reg,
	    athn_read(sc, reg), mask, val);
	return (B_FALSE);
}

static const char *
athn_rtc_name(uint32_t st)
{
	switch (st) {
	case 0x1:
		return ("shutdown");
	case 0x2:
		return ("on");
	case 0x4:
		return ("sleep");
	case 0x8:
		return ("wakeup");
	default:
		return ("unknown");
	}
}

static void
athn_log_rtc(athn_softc_t *sc, const char *when)
{
	uint32_t rtc = athn_read(sc, AR_RTC_STATUS);

	ATHN_NOTE(sc, "%s: AR_RTC_STATUS 0x%08x (%s)", when,
	    rtc, athn_rtc_name(rtc & AR_RTC_STATUS_M));
}

/*
 * Power control (ath9k hw.c, AR9300 2.0+ paths only, MCI/BT-coex off)
 */

/* ath9k_hw_set_reset(ah, ATH9K_RESET_WARM or ATH9K_RESET_COLD) */
static boolean_t
athn_reset_mac(athn_softc_t *sc, boolean_t cold)
{
	uint32_t tmp, rst;

	athn_write(sc, AR_WA, sc->sc_wa);
	drv_usecwait(10);

	athn_write(sc, AR_RTC_FORCE_WAKE,
	    AR_RTC_FORCE_WAKE_EN | AR_RTC_FORCE_WAKE_ON_INT);

	tmp = athn_read(sc, AR_INTR_SYNC_CAUSE) &
	    (AR_INTR_SYNC_LOCAL_TIMEOUT | AR_INTR_SYNC_RADM_CPL_TIMEOUT);
	if (tmp != 0) {
		ATHN_DBG(sc->sc_dip, "pending host timeout 0x%x, "
		    "resetting host interface", tmp);
		athn_write(sc, AR_INTR_SYNC_ENABLE, 0);
		athn_write(sc, AR_RC, AR_RC_HOSTIF);
	}

	rst = AR_RTC_RC_MAC_WARM;
	if (cold)
		rst |= AR_RTC_RC_MAC_COLD;
	athn_write(sc, AR_RTC_RC, rst);
	drv_usecwait(50);

	athn_write(sc, AR_RTC_RC, 0);
	if (!athn_wait(sc, AR_RTC_RC, AR_RTC_RC_M, 0, AH_WAIT_TIMEOUT)) {
		dev_err(sc->sc_dip, CE_WARN, "RTC stuck in MAC reset");
		return (B_FALSE);
	}

	athn_write(sc, AR_RC, 0);
	return (B_TRUE);
}

/* ath9k_hw_set_reset_reg(ah, ATH9K_RESET_POWER_ON) */
static boolean_t
athn_reset_power_on(athn_softc_t *sc)
{
	athn_write(sc, AR_WA, sc->sc_wa);
	drv_usecwait(10);
	athn_write(sc, AR_RTC_FORCE_WAKE,
	    AR_RTC_FORCE_WAKE_EN | AR_RTC_FORCE_WAKE_ON_INT);

	/* ath9k_hw_set_reset_power_on() */
	athn_write(sc, AR_WA, sc->sc_wa);
	drv_usecwait(10);
	athn_write(sc, AR_RTC_FORCE_WAKE,
	    AR_RTC_FORCE_WAKE_EN | AR_RTC_FORCE_WAKE_ON_INT);
	athn_write(sc, AR_RTC_RESET, 0);
	drv_usecwait(2);
	athn_write(sc, AR_RTC_RESET, 1);

	if (!athn_wait(sc, AR_RTC_STATUS, AR_RTC_STATUS_M, AR_RTC_STATUS_ON,
	    AH_WAIT_TIMEOUT)) {
		dev_err(sc->sc_dip, CE_WARN, "RTC not waking up");
		return (B_FALSE);
	}

	return (athn_reset_mac(sc, B_FALSE));
}

/*
 * ath9k_hw_set_reset_reg(ah, WARM or COLD) once the power-on reset has
 * been done.
 */
static boolean_t
athn_reset_reg(athn_softc_t *sc, boolean_t cold)
{
	athn_write(sc, AR_WA, sc->sc_wa);
	drv_usecwait(10);
	athn_write(sc, AR_RTC_FORCE_WAKE,
	    AR_RTC_FORCE_WAKE_EN | AR_RTC_FORCE_WAKE_ON_INT);
	return (athn_reset_mac(sc, cold));
}

/* ath9k_hw_set_power_awake() */
static boolean_t
athn_power_awake(athn_softc_t *sc)
{
	uint32_t val;
	int i;

	athn_write(sc, AR_WA, sc->sc_wa);
	drv_usecwait(10);

	if ((athn_read(sc, AR_RTC_STATUS) & AR_RTC_STATUS_M) ==
	    AR_RTC_STATUS_SHUTDOWN) {
		if (!athn_reset_power_on(sc))
			return (B_FALSE);
	}

	athn_set_bit(sc, AR_RTC_FORCE_WAKE, AR_RTC_FORCE_WAKE_EN);
	drv_usecwait(50);

	for (i = POWER_UP_TIME / 50; i > 0; i--) {
		val = athn_read(sc, AR_RTC_STATUS) & AR_RTC_STATUS_M;
		if (val == AR_RTC_STATUS_ON)
			break;
		drv_usecwait(50);
		athn_set_bit(sc, AR_RTC_FORCE_WAKE, AR_RTC_FORCE_WAKE_EN);
	}
	if (i == 0) {
		dev_err(sc->sc_dip, CE_WARN, "failed to wake up in %u us",
		    POWER_UP_TIME);
		return (B_FALSE);
	}

	athn_clr_bit(sc, AR_STA_ID1, AR_STA_ID1_PWR_SAV);
	return (B_TRUE);
}

/* ath9k_set_power_sleep() (full sleep), AR9462 path, MCI off */
static void
athn_power_sleep(athn_softc_t *sc)
{
	athn_set_bit(sc, AR_STA_ID1, AR_STA_ID1_PWR_SAV);
	athn_clr_bit(sc, AR_TIMER_MODE, 0xff);
	athn_clr_bit(sc, AR_NDP2_TIMER_MODE, 0xff);
	athn_clr_bit(sc, AR_SLP32_INC, 0xfffff);
	athn_write(sc, AR_MCI_INTERRUPT_RX_MSG_EN, 0);
	drv_usecwait(100);
	athn_clr_bit(sc, AR_RTC_FORCE_WAKE, AR_RTC_FORCE_WAKE_EN);
	athn_clr_bit(sc, AR_RTC_RESET, AR_RTC_RESET_EN);
	drv_usecwait(2);
	athn_write(sc, AR_WA, sc->sc_wa & ~AR_WA_D3_L1_DISABLE);
}

/* ath9k_hw_chip_test(): AR9300 2.0+ tests AR_STA_ID0 only */
static boolean_t
athn_chip_test(athn_softc_t *sc)
{
	static const uint32_t pattern[4] = {
		0x55555555, 0xaaaaaaaa, 0x66666666, 0x99999999
	};
	uint32_t hold, wr, rd;
	int j;

	hold = athn_read(sc, AR_STA_ID0);
	for (j = 0; j < 0x100 + 4; j++) {
		wr = (j < 0x100) ? (((uint32_t)j << 16) | j) :
		    pattern[j - 0x100];
		athn_write(sc, AR_STA_ID0, wr);
		rd = athn_read(sc, AR_STA_ID0);
		if (rd != wr) {
			dev_err(sc->sc_dip, CE_WARN, "register test failed "
			    "at 0x%x: wrote 0x%08x, read 0x%08x",
			    AR_STA_ID0, wr, rd);
			athn_write(sc, AR_STA_ID0, hold);
			return (B_FALSE);
		}
	}
	athn_write(sc, AR_STA_ID0, hold);
	drv_usecwait(100);
	return (B_TRUE);
}

/*
 * Calibration data access (ath9k ar9003_eeprom.c)
 */

/* ath_pci_eeprom_read(): one 16-bit word from the serial EEPROM */
static boolean_t
athn_eeprom_word(athn_softc_t *sc, uint32_t off, uint16_t *data)
{
	(void) athn_read(sc, AR5416_EEPROM_OFFSET + (off << AR5416_EEPROM_S));
	if (!athn_wait(sc, AR_EEPROM_STATUS_DATA,
	    AR_EEPROM_STATUS_DATA_BUSY | AR_EEPROM_STATUS_DATA_PROT_ACCESS,
	    0, AH_WAIT_TIMEOUT))
		return (B_FALSE);
	*data = athn_read(sc, AR_EEPROM_STATUS_DATA) &
	    AR_EEPROM_STATUS_DATA_VAL;
	return (B_TRUE);
}

static boolean_t
athn_eeprom_byte(athn_softc_t *sc, int addr, uint8_t *buf)
{
	uint16_t val;

	if (!athn_eeprom_word(sc, addr / 2, &val))
		return (B_FALSE);
	*buf = (val >> (8 * (addr % 2))) & 0xff;
	return (B_TRUE);
}

static boolean_t
athn_eeprom_word2(athn_softc_t *sc, int addr, uint8_t *buf)
{
	uint16_t val;

	if (!athn_eeprom_word(sc, addr / 2, &val))
		return (B_FALSE);
	buf[0] = val >> 8;
	buf[1] = val & 0xff;
	return (B_TRUE);
}

/* ar9300_read_eeprom(): reads count bytes downwards from addr */
static boolean_t
athn_read_eeprom(athn_softc_t *sc, int addr, uint8_t *buf, int count)
{
	int i;

	if (addr < 0 || (addr + count) / 2 > AR9300_EEPROM_SIZE - 1)
		return (B_FALSE);

	if (addr % 2 == 0) {
		if (!athn_eeprom_byte(sc, addr--, buf++))
			return (B_FALSE);
		count--;
	}
	for (i = 0; i < count / 2; i++) {
		if (!athn_eeprom_word2(sc, addr, buf))
			return (B_FALSE);
		addr -= 2;
		buf += 2;
	}
	if (count % 2) {
		if (!athn_eeprom_byte(sc, addr, buf))
			return (B_FALSE);
	}
	return (B_TRUE);
}

/* ar9300_otp_read_word() */
static boolean_t
athn_otp_word(athn_softc_t *sc, int addr, uint32_t *data)
{
	(void) athn_read(sc, AR9300_OTP_BASE + (4 * addr));
	if (!athn_wait(sc, AR9300_OTP_STATUS, AR9300_OTP_STATUS_TYPE,
	    AR9300_OTP_STATUS_VALID, 1000))
		return (B_FALSE);
	*data = athn_read(sc, AR9300_OTP_READ_DATA);
	return (B_TRUE);
}

/* ar9300_read_otp(): reads count bytes downwards from addr */
static boolean_t
athn_read_otp(athn_softc_t *sc, int addr, uint8_t *buf, int count)
{
	uint32_t data;
	int i, shift;

	if (addr - count + 1 < 0)
		return (B_FALSE);
	for (i = 0; i < count; i++) {
		shift = 8 * ((addr - i) % 4);
		if (!athn_otp_word(sc, (addr - i) / 4, &data))
			return (B_FALSE);
		buf[i] = (data >> shift) & 0xff;
	}
	return (B_TRUE);
}

/* ar9300_check_header(): first 4 bytes not all-0 and not all-1 */
static boolean_t
athn_header_ok(const uint8_t *h)
{
	uint32_t w = (uint32_t)h[0] | ((uint32_t)h[1] << 8) |
	    ((uint32_t)h[2] << 16) | ((uint32_t)h[3] << 24);

	return (w != 0 && w != 0xffffffff);
}

/* ar9300_uncompress_block(): apply (offset, length, bytes...) patches */
static void
athn_mark_set(athn_softc_t *sc, int spot, int length)
{
	int i;

	for (i = 0; i < length; i++)
		sc->sc_eep_set[spot + i] = 1;
}

static boolean_t
athn_uncompress_block(athn_softc_t *sc, const uint8_t *block, int size)
{
	int it, spot = 0, offset, length = 0;

	for (it = 0; it < size; it += (length + 2)) {
		offset = block[it];
		spot += offset;
		length = block[it + 1];
		if (length > 0 && spot >= 0 && spot + length <= AR9300_EEP_SIZE) {
			bcopy(&block[it + 2], &sc->sc_eep[spot], length);
			athn_mark_set(sc, spot, length);
			spot += length;
		} else if (length > 0) {
			dev_err(sc->sc_dip, CE_WARN, "bad patch at %d: spot=%d "
			    "offset=%d length=%d", it, spot, offset, length);
			return (B_FALSE);
		}
	}
	return (B_TRUE);
}

/* ar9003_eeprom_struct_find_by_id(): match on templateVersion */
static const uint8_t *
athn_eep_template(int id)
{
	if (athn_eep_default[EEP_OFF_TEMPLATE] == id)
		return (athn_eep_default);
	if (athn_eep_h116[EEP_OFF_TEMPLATE] == id)
		return (athn_eep_h116);
	return (NULL);
}

/*
 * ar9300_eeprom_restore_internal(): sc_eep starts as a copy of the
 * ar9300_default template, a block with a non-zero reference first
 * copies that template, then the block's patches are applied.
 * sc_eep_set marks which bytes the chip actually supplied.  Returns the
 * number of good blocks applied, or -1 if no calibration data was found.
 */
static int
athn_eeprom_restore(athn_softc_t *sc)
{
	static const struct {
		athn_nvread_t	rd;
		int		addr;
		const char	*name;
	} probe[] = {
		{ athn_read_eeprom, AR9300_BASE_ADDR, "EEPROM" },
		{ athn_read_eeprom, AR9300_BASE_ADDR_4K, "EEPROM" },
		{ athn_read_eeprom, AR9300_BASE_ADDR_512, "EEPROM" },
		{ athn_read_otp, AR9300_BASE_ADDR, "OTP" },
		{ athn_read_otp, AR9300_BASE_ADDR_512, "OTP" },
	};
	uint8_t *word;
	uint8_t hdr[COMP_HDR_LEN];
	athn_nvread_t rd = NULL;
	int cptr = 0, p, it, code, ref, length, major, minor, good = 0;
	uint16_t cksum, mcksum;
	int i;

	for (p = 0; p < (int)(sizeof (probe) / sizeof (probe[0])); p++) {
		boolean_t ok = probe[p].rd(sc, probe[p].addr, hdr,
		    COMP_HDR_LEN);
		ATHN_DBG(sc->sc_dip, "probe %s at 0x%03x: %s "
		    "%02x %02x %02x %02x", probe[p].name, probe[p].addr,
		    !ok ? "read failed" :
		    athn_header_ok(hdr) ? "found" : "empty",
		    hdr[0], hdr[1], hdr[2], hdr[3]);
		if (ok && athn_header_ok(hdr)) {
			rd = probe[p].rd;
			cptr = probe[p].addr;
			break;
		}
		bzero(hdr, sizeof (hdr));
	}
	if (rd == NULL)
		return (-1);

	bcopy(athn_eep_default, sc->sc_eep, AR9300_EEP_SIZE);
	word = kmem_zalloc(ATHN_WORDBUF, KM_SLEEP);

	for (it = 0; it < MSTATE; it++) {
		if (!rd(sc, cptr, word, COMP_HDR_LEN))
			break;
		if (!athn_header_ok(word))
			break;

		/* ar9300_comp_hdr_unpack() */
		code = (word[0] >> 5) & 0x07;
		ref = (word[0] & 0x1f) | ((word[1] >> 2) & 0x20);
		length = ((word[1] << 4) & 0x07f0) | ((word[2] >> 4) & 0x0f);
		major = word[2] & 0x0f;
		minor = word[3];

		if (length >= 1024 || length > cptr) {
			ATHN_DBG(sc->sc_dip, "block %d at 0x%x: bad "
			    "header (length %d), skipping", it, cptr, length);
			cptr -= COMP_HDR_LEN;
			continue;
		}

		if (!rd(sc, cptr, word,
		    COMP_HDR_LEN + length + COMP_CKSUM_LEN)) {
			dev_err(sc->sc_dip, CE_WARN, "block %d at 0x%x: read "
			    "failed", it, cptr);
			break;
		}
		cksum = 0;
		for (i = 0; i < length; i++)
			cksum = (cksum + word[COMP_HDR_LEN + i]) & 0xffff;
		mcksum = word[COMP_HDR_LEN + length] |
		    (word[COMP_HDR_LEN + length + 1] << 8);

		ATHN_DBG(sc->sc_dip, "block %d at 0x%x: code %d, "
		    "reference %d, length %d, version %d.%d, checksum %s "
		    "(0x%04x/0x%04x)", it, cptr, code, ref, length, major,
		    minor, cksum == mcksum ? "ok" : "BAD", cksum, mcksum);

		if (cksum == mcksum) {
			if (code == COMP_NONE) {
				if (length == AR9300_EEP_SIZE) {
					bcopy(word + COMP_HDR_LEN, sc->sc_eep,
					    length);
					athn_mark_set(sc, 0, length);
					good++;
				} else {
					dev_err(sc->sc_dip, CE_WARN,
					    "uncompressed size %d != %d",
					    length, AR9300_EEP_SIZE);
				}
			} else if (code == COMP_BLOCK) {
				const uint8_t *tmpl = NULL;

				if (ref != 0) {
					tmpl = athn_eep_template(ref);
					if (tmpl == NULL) {
						dev_err(sc->sc_dip, CE_WARN,
						    "no template %d built in, "
						    "skipping block", ref);
						goto next;
					}
					bcopy(tmpl, sc->sc_eep,
					    AR9300_EEP_SIZE);
					ATHN_DBG(sc->sc_dip,
					    "applied reference template %d "
					    "(%s)", ref,
					    tmpl == athn_eep_h116 ? "h116" :
					    "default");
				}
				if (athn_uncompress_block(sc,
				    word + COMP_HDR_LEN, length))
					good++;
			} else {
				dev_err(sc->sc_dip, CE_WARN, "unknown "
				    "compression code %d", code);
			}
		}
next:
		cptr -= (COMP_HDR_LEN + length + COMP_CKSUM_LEN);
	}

	kmem_free(word, ATHN_WORDBUF);
	return (good);
}

static void
athn_eeprom_report(athn_softc_t *sc)
{
	uint8_t *e = sc->sc_eep, *s = sc->sc_eep_set;
	uint8_t *m = sc->sc_macaddr;
	int i, nset = 0;
	boolean_t mac_from_chip = B_TRUE, mac_valid;
	char line[64];

	for (i = 0; i < AR9300_EEP_SIZE; i++)
		nset += s[i];
	ATHN_DBG(sc->sc_dip, "calibration data: %d of %d bytes "
	    "supplied by the chip, the rest from the templates",
	    nset, AR9300_EEP_SIZE);

	for (i = 0; i < 6; i++) {
		m[i] = e[EEP_OFF_MAC + i];
		if (!s[EEP_OFF_MAC + i])
			mac_from_chip = B_FALSE;
	}
	mac_valid = !(m[0] & 1) &&
	    (m[0] | m[1] | m[2] | m[3] | m[4] | m[5]) != 0;
	ATHN_DBG(sc->sc_dip, "MAC address %02x:%02x:%02x:%02x:%02x:%02x"
	    " (%s, %s)", m[0], m[1], m[2], m[3], m[4], m[5],
	    mac_from_chip ? "from chip" : "NOT all from chip",
	    mac_valid ? "valid" : "INVALID");

	ATHN_DBG(sc->sc_dip, "eepromVersion %u, templateVersion %u",
	    e[EEP_OFF_VERSION], e[EEP_OFF_TEMPLATE]);
	ATHN_DBG(sc->sc_dip, "regDmn 0x%04x 0x%04x, txrxMask 0x%02x, "
	    "opFlags 0x%02x, rfSilent 0x%02x, deviceCap 0x%02x",
	    e[EEP_OFF_REGDMN0] | (e[EEP_OFF_REGDMN0 + 1] << 8),
	    e[EEP_OFF_REGDMN1] | (e[EEP_OFF_REGDMN1 + 1] << 8),
	    e[EEP_OFF_TXRXMASK], e[EEP_OFF_OPFLAGS], e[EEP_OFF_RFSILENT],
	    e[EEP_OFF_DEVICECAP]);

	/* Whole image, 16 bytes per line, for decoding offline */
	for (i = 0; athn_dump_eep && i < AR9300_EEP_SIZE; i += 16) {
		int j, n = 0;

		for (j = 0; j < 16 && i + j < AR9300_EEP_SIZE; j++) {
			(void) snprintf(line + n, sizeof (line) - n,
			    "%02x%s", e[i + j], j == 15 ? "" : " ");
			n += 3;
		}
		ATHN_DBG(sc->sc_dip, "eep %03x: %s", i, line);
	}
}

/*
 * Stage 3b: the first half of ath9k_hw_reset() for 2412 MHz HT20
 */

/* ath9k_hw_init_pll() with ar9003_hw_compute_pll_control(), full rate */
static void
athn_init_pll(athn_softc_t *sc)
{
	uint32_t pll = (0x5U << AR_RTC_9300_PLL_REFDIV_S) |
	    (0x2cU << AR_RTC_9300_PLL_DIV_S);

	athn_write(sc, AR_RTC_PLL_CONTROL, pll);
	drv_usecwait(RTC_PLL_SETTLE_DELAY);
	athn_write(sc, AR_RTC_SLEEP_CLK, AR_RTC_FORCE_DERIVED_CLK);
}

/*
 * ar9003_hw_prog_ini() / ath9k_hw_write_array(): write one column of a
 * table (2-column tables always use column 1), 1 us pause every 64
 * writes, then read every register back and count differences.  Some
 * registers are write-only, self-clearing or status registers, so a few
 * differences are normal; the log shows the first three of each table.
 */
static void
athn_write_ini(athn_softc_t *sc, const athn_ini_t *ini, int col)
{
	int r, bad = 0;
	uint32_t reg, val, rd;

	if (col >= ini->cols)
		col = 1;
	for (r = 0; r < ini->rows; r++) {
		reg = ini->tab[r * ini->cols];
		val = ini->tab[r * ini->cols + col];
		athn_write(sc, reg, val);
		if (((r + 1) % 64) == 0)
			drv_usecwait(1);
	}
	for (r = 0; r < ini->rows; r++) {
		reg = ini->tab[r * ini->cols];
		val = ini->tab[r * ini->cols + col];
		rd = athn_read(sc, reg);
		if (rd != val) {
			if (bad < 3)
				ATHN_NOTE(sc, "  %s: reg 0x%05x "
				    "wrote 0x%08x read 0x%08x", ini->name,
				    reg, val, rd);
			bad++;
		}
	}
	ATHN_NOTE(sc, "initvals %-14s %3d writes (column %d), "
	    "%d read back different", ini->name, ini->rows, col, bad);
}

/* ar9003_hw_override_ini() */
static void
athn_override_ini(athn_softc_t *sc)
{
	uint32_t val;

	athn_set_bit(sc, AR_DIAG_SW, AR_DIAG_RX_DIS | AR_DIAG_RX_ABORT);

	val = athn_read(sc, AR_PCU_MISC_MODE2) & ~AR_ADHOC_MCAST_KEYID_ENABLE;
	val |= AR_AGG_WEP_ENABLE_FIX | AR_AGG_WEP_ENABLE |
	    AR_PCU_MISC_MODE2_CFP_IGNORE;
	athn_write(sc, AR_PCU_MISC_MODE2, val);

	athn_write(sc, AR_GLB_SWREG_DISCONT_MODE,
	    AR_GLB_SWREG_DISCONT_EN_BT_WLAN);

	ATHN_NOTE(sc, "override_ini: TX IQ cal %s, TX carrier "
	    "leak cal %s (as set by the initvals)",
	    (athn_read(sc, AR_PHY_TX_IQCAL_CONTROL_0) &
	    AR_PHY_TX_IQCAL_CONTROL_0_ENABLE_TXIQ_CAL) ? "enabled" : "disabled",
	    (athn_read(sc, AR_PHY_CL_CAL_CTL) & AR_PHY_CL_CAL_ENABLE) ?
	    "enabled" : "disabled");
}

/*
 * ar9003_hw_set_channel_regs() + ath9k_hw_set11nmac2040(); 6b-14: HT40
 * (dynamic 20/40, primary channel below the extension for HT40+, MAC
 * clear-channel from both halves).
 */
static void
athn_set_channel_regs(athn_softc_t *sc)
{
	uint32_t phymode, dacfifo;
	int ext = sc->sc_ext_req;

	dacfifo = athn_read(sc, AR_PHY_GEN_CTRL) & AR_PHY_GC_ENABLE_DAC_FIFO;
	phymode = AR_PHY_GC_HT_EN | AR_PHY_GC_SHORT_GI_40 | dacfifo |
	    AR_PHY_GC_SINGLE_HT_LTF1;
	if (ext != 0) {
		phymode |= AR_PHY_GC_DYN2040_EN;
		if (ext > 0)
			phymode |= AR_PHY_GC_DYN2040_PRI_CH;
	}
	phymode |= athn_read(sc, AR_PHY_GEN_CTRL);
	phymode &= ~AR_PHY_GC_GF_DETECT_EN;
	athn_write(sc, AR_PHY_GEN_CTRL, phymode);

	athn_write(sc, AR_2040_MODE, ext != 0 ? AR_2040_JOINED_RX_CLEAR : 0);
	athn_write(sc, AR_GTXTO, 25U << AR_GTXTO_TIMEOUT_LIMIT_S);
	athn_write(sc, AR_CST, 0xfU << AR_CST_TIMEOUT_LIMIT_S);
}

/* ar9003_hw_set_chain_masks() */
static void
athn_set_chain_masks(athn_softc_t *sc, uint8_t rx, uint8_t tx)
{
	athn_write(sc, AR_PHY_RX_CHAINMASK, rx);
	athn_write(sc, AR_PHY_CAL_CHAINMASK, rx);
	athn_write(sc, AR_SELFGEN_MASK, tx);
}

/*
 * Stage 5a: transmit power and transmit, through Linux ath9k's own code
 * in athn_ath9k.c (see athn_ath9k.h).  The ath9k functions reach the
 * chip through these three callbacks.
 */

static unsigned int
athn_io_rd(void *arg, unsigned int reg)
{
	return (athn_read((athn_softc_t *)arg, reg));
}

static void
athn_io_wr(void *arg, unsigned int reg, unsigned int val)
{
	athn_softc_t *sc = arg;

	/* remember what ath9k put in the per-rate power registers */
	if (reg >= AR_PHY_POWER_TX_RATE1 && reg <= AR_PHY_POWER_TX_RATE1 +
	    4 * 15 && (reg & 3) == 0)
		sc->sc_txpwr_wr[(reg - AR_PHY_POWER_TX_RATE1) / 4] = val;
	athn_write(sc, reg, val);
}

static void
athn_io_delay(void *arg, unsigned int us)
{
	drv_usecwait(us);
}

/*
 * 6b-17: the TX power cap for a channel, dBm: Linux's 20 dBm world rule
 * (ATHN_REG_MAX_DBM), lowered to the AP's country element maximum for
 * the channel while a country is in use (mac80211 takes the lower of
 * the channel's limit and the AP's).  Only the element's triplets for
 * the channel's band count; on 5 GHz a triplet's channels go in steps
 * of 4 (mac80211's chan_increment); an operating-extension triplet
 * (first byte 201 or more) is skipped.  *src says where the cap came
 * from.  Never above 6b-16's 20 dBm.
 */
static uint_t
athn_txpwr_cap(athn_softc_t *sc, uint_t ch, boolean_t g5, const char **src)
{
	uint_t i, k, step = g5 ? 4 : 1;

	*src = "world rule";
	if (!sc->sc_cc_on)
		return (ATHN_REG_MAX_DBM);
	for (i = 0; i < sc->sc_cc_n; i++) {
		const uint8_t *t = sc->sc_cc_t[i];
		int p = (int)(int8_t)t[2];

		if (t[0] >= 201 || (g5 ? t[0] < 32 : t[0] > 14))
			continue;
		for (k = 0; k < t[1]; k++) {
			if (t[0] + k * step != ch)
				continue;
			if (p > 0 && p < ATHN_REG_MAX_DBM) {
				*src = "country element";
				return ((uint_t)p);
			}
			*src = "world rule, element allows more";
			return (ATHN_REG_MAX_DBM);
		}
	}
	*src = "world rule, channel not in the element";
	return (ATHN_REG_MAX_DBM);
}

/* 6b-17: name of an ath CTL group (ath_regd_get_band_ctl()) */
static const char *
athn_ctl_name(uint_t ctl)
{
	switch (ctl) {
	case 0x10:
		return ("FCC");
	case 0x30:
		return ("ETSI");
	case 0x40:
		return ("MKK");
	case 0xe0:
		return ("lowest of all groups, world");
	case 0xff:
		return ("none");
	default:
		return ("other");
	}
}

/*
 * ath9k_hw_apply_txpower(), as at the end of ar9003_hw_process_ini():
 * the calibration target powers for this channel, capped by the lowest
 * CTL (regulatory test) limit that applies and by 20 dBm, written to the
 * per-rate power registers, plus closed-loop power control.  Each rate
 * register is read back.  Logged by athn_txpower_log().
 */
static void athn_txpower_log(athn_softc_t *);

static void
athn_apply_txpower(athn_softc_t *sc)
{
	athn_txpwr_result_t *r = &sc->sc_txpwr;
	uint_t ch = ATHN_FREQ2CH(sc->sc_chan_req), i, bad = 0, cap;
	boolean_t g5 = ATHN_IS_5G(sc->sc_chan_req);
	const char *capsrc;
	uint32_t v;

	if (sc->sc_ah9k == NULL)
		return;
	cap = athn_txpwr_cap(sc, ch, g5, &capsrc);	/* 6b-17 */
	for (i = 0; i < 16; i++)
		sc->sc_txpwr_wr[i] = 0xdeadbeef;
	(void) athn_ath9k_txpower(sc->sc_ah9k, sc->sc_chan_req,
	    sc->sc_ext_req, cap, r);	/* 6b-14: ext; 6b-17: cap */
	for (i = 0; i < 16; i++) {
		if (sc->sc_txpwr_wr[i] == 0xdeadbeef)
			continue;
		v = athn_read(sc, AR_PHY_POWER_TX_RATE1 + 4 * i);
		if (v != sc->sc_txpwr_wr[i]) {
			bad++;
			dev_err(sc->sc_dip, CE_WARN, "TX power register 0x%x "
			    "reads 0x%08x, wrote 0x%08x",
			    AR_PHY_POWER_TX_RATE1 + 4 * i, v,
			    sc->sc_txpwr_wr[i]);
		}
	}
	sc->sc_txpwr_chk += bad;
	sc->sc_txpwr_cap = cap;
	sc->sc_txpwr_capsrc = capsrc;
	sc->sc_txpwr_bad = bad;
	athn_txpower_log(sc);
}

/*
 * The TX power just applied (sc_txpwr, for sc_chan_req and sc_ext_req).
 * athn_debug 1: the first time each channel is set (6b-17: and again
 * after the regulatory settings change).  6b-18, athn_debug 0: only
 * while joining, once per channel and width (again with a new CTL).
 */
static void
athn_txpower_log(athn_softc_t *sc)
{
	athn_txpwr_result_t *r = &sc->sc_txpwr;
	uint_t ch = ATHN_FREQ2CH(sc->sc_chan_req), bit;
	uint_t cap = sc->sc_txpwr_cap, bad = sc->sc_txpwr_bad;
	boolean_t g5 = ATHN_IS_5G(sc->sc_chan_req);
	const char *capsrc = sc->sc_txpwr_capsrc;
	const char *reg = sc->sc_cc_on ? sc->sc_regd.alpha2 : "world";

	if (sc->sc_ah9k == NULL || capsrc == NULL)
		return;
	/* 6b-13: bits 0-15 2.4 GHz ch 0-15, 16-19 ch 36-48, 20-24 149-165 */
	if (!g5)
		bit = ch;
	else if (ch >= 36 && ch <= 48)
		bit = 16 + (ch - 36) / 4;
	else if (ch >= 149 && ch <= 165)
		bit = 20 + (ch - 149) / 4;
	else
		bit = 32;
	if (bit >= 32)
		return;
	/*
	 * 6b-18: with athn_debug 0, only when joining, the first time for
	 * this channel and width (or with a new CTL group)
	 */
	if (athn_debug == 0) {
		uint16_t *q = &sc->sc_txpwr_qctl[sc->sc_ext_req != 0][bit];

		if (!sc->sc_txpwr_join || *q == (uint16_t)r->ctl + 1)
			return;
		*q = (uint16_t)r->ctl + 1;
	}
	if (sc->sc_ext_req != 0) {	/* 6b-14: 40 MHz, logged on its own */
		if (athn_debug != 0 &&
		    (sc->sc_txpwr_logged40 & (1U << bit)) != 0)
			return;
		sc->sc_txpwr_logged40 |= 1U << bit;
		/* rate table: 22 = HT40 MCS0, 27 = MCS7, 31 = MCS15 */
		dev_err(sc->sc_dip, CE_NOTE, "!TX power ch %u HT40%c (%u MHz, "
		    "5 GHz), 0.5 dB units per chain: OFDM 6-24 %u (cal %u), "
		    "HT40 MCS0 %u (cal %u), MCS7 %u (cal %u), MCS15 %u (cal "
		    "%u); HT20 MCS0 %u; CTL 0x%02x (%s, %s), cap %u dBm (%s), "
		    "antenna gain %d, limit %u, max %u; %u register writes, "
		    "rate registers %s", ch,
		    sc->sc_ext_req > 0 ? '+' : '-', sc->sc_chan_req,
		    r->limited[0], r->target[0], r->limited[22],
		    r->target[22], r->limited[27], r->target[27],
		    r->limited[31], r->target[31], r->limited[8], r->ctl,
		    reg, athn_ctl_name(r->ctl & 0xf0), cap, capsrc,
		    r->antenna_gain, r->power_limit, r->max_power_level,
		    r->nwrites, bad == 0 ? "read back OK" :
		    "DID NOT read back");
		return;
	}
	if (athn_debug != 0 && (sc->sc_txpwr_logged & (1U << bit)) != 0)
		return;
	sc->sc_txpwr_logged |= 1U << bit;
	/* ar9300 rate table: 0 = OFDM 6-24, 4 = CCK 1L, 8 = HT20 MCS0 */
	if (g5)
		dev_err(sc->sc_dip, CE_NOTE, "!TX power ch %u (%u MHz, 5 GHz), "
		    "0.5 dB units per chain: OFDM 6-24 %u (cal %u), HT20 MCS0 "
		    "%u (cal %u), MCS7 %u (cal %u); CTL 0x%02x (%s, %s), cap "
		    "%u dBm (%s), antenna gain %d, limit %u, max %u; %u "
		    "register writes, rate registers %s", ch, sc->sc_chan_req,
		    r->limited[0], r->target[0],
		    r->limited[8], r->target[8], r->limited[13],
		    r->target[13], r->ctl, reg, athn_ctl_name(r->ctl & 0xf0),
		    cap, capsrc, r->antenna_gain, r->power_limit,
		    r->max_power_level, r->nwrites,
		    bad == 0 ? "read back OK" : "DID NOT read back");
	else
		dev_err(sc->sc_dip, CE_NOTE, "!TX power ch %u (%u MHz), 0.5 dB "
		    "units per chain: OFDM 6-24 %u (cal %u), CCK 1 Mb/s %u "
		    "(cal %u), HT20 MCS0 %u (cal %u); CTL 0x%02x (%s, %s), cap "
		    "%u dBm (%s), antenna gain %d, limit %u, max %u; %u "
		    "register writes, rate registers %s", ch, sc->sc_chan_req,
		    r->limited[0], r->target[0],
		    r->limited[4], r->target[4], r->limited[8], r->target[8],
		    r->ctl, reg, athn_ctl_name(r->ctl & 0xf0), cap, capsrc,
		    r->antenna_gain, r->power_limit,
		    r->max_power_level, r->nwrites,
		    bad == 0 ? "read back OK" : "DID NOT read back");
	if (ch == 6 || ch == 48)
		ATHN_DBG(sc->sc_dip, "TX power ch %u registers: "
		    "a3c0 %08x a3c4 %08x a3c8 %08x a3cc %08x a3d0 %08x "
		    "a3d4 %08x a3e0 %08x a3e4 %08x; a420 %08x b420 %08x "
		    "a43c %08x 80e8 %08x", ch, athn_read(sc, 0xa3c0),
		    athn_read(sc, 0xa3c4), athn_read(sc, 0xa3c8),
		    athn_read(sc, 0xa3cc), athn_read(sc, 0xa3d0),
		    athn_read(sc, 0xa3d4), athn_read(sc, 0xa3e0),
		    athn_read(sc, 0xa3e4), athn_read(sc, 0xa420),
		    athn_read(sc, 0xb420), athn_read(sc, 0xa43c),
		    athn_read(sc, 0x80e8));
}

/*
 * Stage 6b-17: ath's regulatory settings as Linux has them by now.
 * Joining (or athn_country changed while associated) with athn_country
 * 1: the country in this AP's latest country element, through ath's
 * country table (athn_ath9k_set_country(), __ath_reg_dyn_country());
 * otherwise (scan, INIT, athn_country 0, no element, a code ath doesn't
 * know) the world settings, as cfg80211 restores them between
 * associations.  Logged at every join and whenever the result changes;
 * a change also lets the TX power lines be logged again.  Returns
 * B_TRUE when the result changed (the caller resets the chip to apply
 * it).  sc_oplock held.
 */
static boolean_t
athn_country_set(athn_softc_t *sc, boolean_t join, const char *why)
{
	ieee80211com_t *ic = &sc->sc_ic;
	struct ieee80211_node *in = ic->ic_bss;
	athn_regd_info_t ri;
	uint8_t t[ATHN_CC_MAXT][3];
	char ap[4], tb[ATHN_CC_MAXT * 24 + 8];
	const char *res;
	uint_t n = 0, nseen = 0, i, len = 0;
	int sw = athn_country, rv;
	boolean_t seen = B_FALSE, on, changed;

	ASSERT(MUTEX_HELD(&sc->sc_oplock));
	if (sc->sc_ah9k == NULL)
		return (B_FALSE);
	ap[0] = '\0';
	bzero(t, sizeof (t));
	if (join && in != NULL && sc->sc_mtx_init) {
		mutex_enter(&sc->sc_mtx);
		for (i = 0; i < (uint_t)sc->sc_nbss; i++) {
			struct athn_bss *b = &sc->sc_bss[i];

			if (bcmp(b->b_bssid, in->in_bssid, 6) != 0)
				continue;
			if (b->b_cc_seen) {
				seen = B_TRUE;
				bcopy(b->b_cc, ap, 3);
				ap[3] = '\0';
				nseen = n = b->b_cc_n;
				bcopy(b->b_cc_t, t, sizeof (t));
			}
			break;
		}
		mutex_exit(&sc->sc_mtx);
	}
	on = join && sw != 0 && seen;
	bzero(&ri, sizeof (ri));
	rv = athn_ath9k_set_country(sc->sc_ah9k, on ? ap : NULL, &ri);
	if (!join)
		res = "world settings (not joining)";
	else if (sw == 0)
		res = "world settings (athn_country 0)";
	else if (!seen)
		res = "world settings (no country element from this AP)";
	else if (rv == -1)
		res = "world settings (country not in ath's table)";
	else if (rv == -2)
		res = "world settings (EEPROM regdomain is not a world SKU)";
	else if (rv == -3)
		res = "world settings (no regdomain pair for the country)";
	else if (ri.world)
		res = "world settings (ath maps the code to a world regdomain)";
	else
		res = "country in use";
	on = on && rv == 0 && !ri.world;
	if (!on)
		n = 0;
	changed = on != sc->sc_cc_on || ri.current_rd != sc->sc_regd.current_rd ||
	    ri.regpair != sc->sc_regd.regpair || ri.ctl_2g != sc->sc_regd.ctl_2g ||
	    ri.ctl_5g != sc->sc_regd.ctl_5g || n != sc->sc_cc_n ||
	    (on && bcmp(t, sc->sc_cc_t, n * 3) != 0);
	sc->sc_cc_sw = sw;
	sc->sc_regd = ri;
	sc->sc_cc_on = on;
	sc->sc_cc_n = (uint8_t)n;
	bzero(sc->sc_cc_t, sizeof (sc->sc_cc_t));
	if (on)
		bcopy(t, sc->sc_cc_t, n * 3);
	(void) strlcpy(sc->sc_cc, on ? ap : "", sizeof (sc->sc_cc));
	if (changed) {
		sc->sc_cc_sets++;
		sc->sc_txpwr_logged = 0;
		sc->sc_txpwr_logged40 = 0;
	}
	if (!changed && !join)
		return (B_FALSE);
	/* 6b-18: athn_debug 0 logs the joins only */
	if (athn_debug == 0 && strcmp(why, "join") != 0)
		return (changed);
	tb[0] = '\0';
	for (i = 0; i < nseen && len < sizeof (tb); i++)
		len += snprintf(tb + len, sizeof (tb) - len, "%s%s %u x%u %d dBm",
		    i == 0 ? "" : ", ", t[i][0] >= 201 ? "ext" : "ch", t[i][0],
		    t[i][1], (int)(int8_t)t[i][2]);
	dev_err(sc->sc_dip, CE_NOTE, "!country (%s): AP element %s%s%s "
	    "(%u triplet(s)%s%s) -> %s; ath code %s, country code %u, "
	    "regdomain 0x%04x, pair 0x%02x, CTL group 2.4 GHz 0x%02x (%s), "
	    "5 GHz 0x%02x (%s); %s; athn_country %d", why, seen ? "'" : "",
	    seen ? ap : "none", seen ? "'" : "", nseen,
	    tb[0] != '\0' ? ": " : "", tb, res, ri.alpha2, ri.country_code,
	    ri.current_rd, ri.regpair, ri.ctl_2g, athn_ctl_name(ri.ctl_2g),
	    ri.ctl_5g, athn_ctl_name(ri.ctl_5g),
	    changed ? "changed, TX power follows at the reset" : "unchanged",
	    sw);
	return (changed);
}

static ddi_dma_attr_t athn_tx_dma_attr = {
	DMA_ATTR_V0,
	0,
	0xffffffffULL,		/* descriptors hold 32-bit addresses */
	0xffffffffULL,
	128,			/* dma_attr_align */
	0xfff,
	1,
	0xffffffffULL,
	0xffffffffULL,
	1,			/* one segment */
	1,
	0
};

/* 6b-11: the same, page-aligned (descriptor block, ath9k-size status ring) */
static ddi_dma_attr_t athn_txpg_dma_attr = {
	DMA_ATTR_V0,
	0,
	0xffffffffULL,
	0xffffffffULL,
	0x1000,			/* dma_attr_align: a page, as dma_alloc_coherent */
	0xfff,
	1,
	0xffffffffULL,
	0xffffffffULL,
	1,
	1,
	0
};

static ddi_device_acc_attr_t athn_tx_acc_attr = {
	DDI_DEVICE_ATTR_V0,
	DDI_NEVERSWAP_ACC,	/* ath9k's code stores the words itself */
	DDI_STRICTORDER_ACC,
	DDI_DEFAULT_ACC
};

static void
athn_dmabuf_free(athn_dmabuf_t *db)
{
	if (db->db_paddr != 0)
		(void) ddi_dma_unbind_handle(db->db_dmah);
	if (db->db_acch != NULL)
		ddi_dma_mem_free(&db->db_acch);
	if (db->db_dmah != NULL)
		ddi_dma_free_handle(&db->db_dmah);
	bzero(db, sizeof (*db));
}

static boolean_t
athn_dmabuf_alloc(athn_softc_t *sc, athn_dmabuf_t *db, size_t size,
    ddi_dma_attr_t *attr)
{
	ddi_dma_cookie_t cookie;
	uint_t ccount;
	size_t len;

	bzero(db, sizeof (*db));
	if (ddi_dma_alloc_handle(sc->sc_dip, attr, DDI_DMA_SLEEP,
	    NULL, &db->db_dmah) != DDI_SUCCESS) {
		db->db_dmah = NULL;
		return (B_FALSE);
	}
	if (ddi_dma_mem_alloc(db->db_dmah, size, &athn_tx_acc_attr,
	    DDI_DMA_CONSISTENT, DDI_DMA_SLEEP, NULL, &db->db_kaddr, &len,
	    &db->db_acch) != DDI_SUCCESS) {
		db->db_acch = NULL;
		athn_dmabuf_free(db);
		return (B_FALSE);
	}
	if (ddi_dma_addr_bind_handle(db->db_dmah, NULL, db->db_kaddr, size,
	    DDI_DMA_RDWR | DDI_DMA_CONSISTENT, DDI_DMA_SLEEP, NULL, &cookie,
	    &ccount) != DDI_DMA_MAPPED || ccount != 1) {
		athn_dmabuf_free(db);
		return (B_FALSE);
	}
	db->db_paddr = (uint32_t)cookie.dmac_laddress;
	db->db_len = size;
	bzero(db->db_kaddr, size);
	return (B_TRUE);
}

static void
athn_tx_free(athn_softc_t *sc)
{
	int i;

	for (i = 0; i < ATHN_TXBUF_N; i++)
		athn_dmabuf_free(&sc->sc_txbuf[i]);
	athn_dmabuf_free(&sc->sc_txsts);
	athn_dmabuf_free(&sc->sc_txsts2);		/* 6b-11 */
	athn_dmabuf_free(&sc->sc_txd);
	sc->sc_txsts_cur = NULL;
	if (sc->sc_ah9k != NULL)
		kmem_free(sc->sc_ah9k, athn_ath9k_size());
	sc->sc_ah9k = NULL;
	sc->sc_tx_ready = B_FALSE;
}

/*
 * ath9k's per-device state (struct ath_hw) from the calibration data,
 * one TX queue (ath_txq_setup(DATA, VO)), the TX buffers and the TX
 * status ring (ath_tx_edma_init()).  No register is written here: the
 * queue and the ring are programmed by every reset.
 */
static const char *
athn_tx_attach(athn_softc_t *sc)
{
	uint8_t txmask = (sc->sc_eep[EEP_OFF_TXRXMASK] >> 4) & 0xf;
	uint_t regdmn = sc->sc_eep[28] | (sc->sc_eep[29] << 8);
	int i;

	if (athn_ath9k_txdesc_size() != ATHN_TXFRAME_OFF)
		return ("TX descriptor size mismatch (build problem)");
	sc->sc_io.arg = sc;
	sc->sc_io.rd = athn_io_rd;
	sc->sc_io.wr = athn_io_wr;
	sc->sc_io.delay_us = athn_io_delay;
	sc->sc_ah9k = kmem_zalloc(athn_ath9k_size(), KM_SLEEP);
	if (athn_ath9k_init(sc->sc_ah9k, &sc->sc_io, sc->sc_eep,
	    AR9300_EEP_SIZE, txmask, regdmn) != 0)
		return ("ath9k TX power setup (calibration data size)");
	/* 6b-17: the world settings to start with */
	(void) athn_ath9k_set_country(sc->sc_ah9k, NULL, &sc->sc_regd);
	sc->sc_cc_sw = athn_country;
	sc->sc_txq = athn_ath9k_txq_setup(sc->sc_ah9k);
	if (sc->sc_txq < 0)
		return ("ath9k TX queue setup");
	for (i = 0; i < ATHN_TXBUF_N; i++)
		if (!athn_dmabuf_alloc(sc, &sc->sc_txbuf[i], ATHN_TXBUF_SIZE,
		    &athn_tx_dma_attr))
			return ("TX buffer allocation");
	if (!athn_dmabuf_alloc(sc, &sc->sc_txsts,
	    ATHN_TXSTS_N * ATHN_TXSTS_LEN, &athn_tx_dma_attr))
		return ("TX status ring allocation");
	athn_ath9k_txsts_setup(sc->sc_ah9k, sc->sc_txsts.db_kaddr,
	    sc->sc_txsts.db_paddr, ATHN_TXSTS_N);
	sc->sc_txsts_cur = &sc->sc_txsts;
	sc->sc_txsts_big_cur = 0;
	/*
	 * 6b-11: ath9k's layout too (descriptors in one coherent block of
	 * their own, a 512-entry status ring), page-aligned; optional, so a
	 * failed allocation only turns the switch off.
	 */
	if (!athn_dmabuf_alloc(sc, &sc->sc_txd, ATHN_TXBUF_N * ATHN_TXDESC_LEN,
	    &athn_txpg_dma_attr))
		dev_err(sc->sc_dip, CE_WARN, "TX descriptor block allocation "
		    "failed: athn_tx_dsep has no effect");
	if (!athn_dmabuf_alloc(sc, &sc->sc_txsts2,
	    ATHN_TXSTS2_N * ATHN_TXSTS_LEN, &athn_txpg_dma_attr))
		dev_err(sc->sc_dip, CE_WARN, "512-entry TX status ring "
		    "allocation failed: athn_txsts_big has no effect");
	{
		uint32_t lo = 0xffffffffU, hi = 0;

		for (i = 0; i < ATHN_TXBUF_N; i++) {
			if (sc->sc_txbuf[i].db_paddr < lo)
				lo = sc->sc_txbuf[i].db_paddr;
			if (sc->sc_txbuf[i].db_paddr > hi)
				hi = sc->sc_txbuf[i].db_paddr;
		}
		ATHN_DBG(sc->sc_dip, "TX DMA: %d buffers of %d "
		    "bytes at 0x%08x-0x%08x (frame at +%d), descriptor block "
		    "0x%08x (%d bytes), status rings 0x%08x (%d) and 0x%08x "
		    "(%d)", ATHN_TXBUF_N, ATHN_TXBUF_SIZE, lo, hi,
		    ATHN_TXFRAME_OFF, sc->sc_txd.db_paddr,
		    ATHN_TXBUF_N * ATHN_TXDESC_LEN, sc->sc_txsts.db_paddr,
		    ATHN_TXSTS_N, sc->sc_txsts2.db_paddr, ATHN_TXSTS2_N);
	}
	sc->sc_tx_stale = -1;				/* 6b-5 */
	for (i = 0; i < ATHN_TXBUF_N; i++)		/* 6b-7b */
		sc->sc_txnext[i] = -1;
	for (i = 0; i < 8; i++)				/* 6b-7c */
		sc->sc_batx_wnd[i] = 64;
	sc->sc_tx_ready = B_TRUE;
	ATHN_DBG(sc->sc_dip, "TX: hardware queue %d (ath9k VO), %d "
	    "buffers, status ring of %d at 0x%08x, regulatory domain 0x%04x, "
	    "TX chainmask 0x%x", sc->sc_txq, ATHN_TXBUF_N, ATHN_TXSTS_N,
	    sc->sc_txsts.db_paddr, regdmn, txmask);
	return (NULL);
}

static void athn_rc_feedback(athn_softc_t *, int, const athn_txstatus_t *,
    uint_t, uint_t);
static void athn_aggr_sched(athn_softc_t *);

/*
 * Stage 6b-11: where a slot's TX descriptor is.  athn_tx_dsep 0: at the
 * start of the slot's 4 KB buffer, the frame after it (6b-10d); 1: in
 * sc_txd, a page-aligned block of descriptors only (ath9k's
 * ath_descdma_setup()).  Each descriptor write places its slot by
 * sc_dsep_now (sampled from athn_tx_dsep under sc_mtx in athn_send()),
 * and every later use of the slot's descriptor (link, QTXDP, logs)
 * follows that, so the switch can change while frames are queued.
 */
static void
athn_txd_place(athn_softc_t *sc, int slot)
{
	sc->sc_txdsep[slot] = sc->sc_dsep_now && sc->sc_txd.db_kaddr != NULL;
}

static caddr_t
athn_txd_va(athn_softc_t *sc, int slot)
{
	if (sc->sc_txdsep[slot])
		return (sc->sc_txd.db_kaddr + slot * ATHN_TXDESC_LEN);
	return (sc->sc_txbuf[slot].db_kaddr + ATHN_TXDESC_OFF);
}

static uint32_t
athn_txd_pa(athn_softc_t *sc, int slot)
{
	if (sc->sc_txdsep[slot])
		return (sc->sc_txd.db_paddr + slot * ATHN_TXDESC_LEN);
	return (sc->sc_txbuf[slot].db_paddr + ATHN_TXDESC_OFF);
}

static void
athn_txd_sync(athn_softc_t *sc, int slot)
{
	if (sc->sc_txdsep[slot])
		(void) ddi_dma_sync(sc->sc_txd.db_dmah, slot * ATHN_TXDESC_LEN,
		    ATHN_TXDESC_LEN, DDI_DMA_SYNC_FORDEV);
	else
		(void) ddi_dma_sync(sc->sc_txbuf[slot].db_dmah, ATHN_TXDESC_OFF,
		    ATHN_TXFRAME_OFF, DDI_DMA_SYNC_FORDEV);
}

/* 6b-11: one QTXDP push (ath9k_hw_puttxbuf()), with AR_Q_TXE if asked */
static void
athn_tx_push(athn_softc_t *sc, int slot)
{
	int txe = athn_tx_txe != 0;

	athn_ath9k_txstart(sc->sc_ah9k, sc->sc_txq, athn_txd_pa(sc, slot), txe);
	sc->sc_push_t = gethrtime();			/* 6b-15 */
	ATHN_PC(sc, ATHN_PC_PUSH);
	if (txe)
		ATHN_PC(sc, ATHN_PC_TXE);
}

/*
 * Stage 6b-5: hand a prepared frame to the chip (ath_tx_txqaddbuf() for
 * EDMA): into a free queue entry, else onto the waiting chain, linked
 * from the chain's last descriptor.  6b-7b: a unit is one frame or a
 * whole A-MPDU (first .. last, linked through sc_txnext and the
 * descriptors); it gets one status.  sc_mtx held.
 */
static void
athn_tx_submit(athn_softc_t *sc, int first, int last)
{
	sc->sc_txfifo[(sc->sc_txf_head + sc->sc_txf_n) % ATHN_TXBUF_N] = first;
	sc->sc_txf_n++;
	if (sc->sc_txf_n > sc->sc_tx_hiwat)
		sc->sc_tx_hiwat = sc->sc_txf_n;
	sc->sc_txt0[first] = gethrtime();
	sc->sc_txlast[last] = B_TRUE;
	if (!athn_tx_chain || (sc->sc_tx_hwent < ATHN_TXFIFO_DEPTH &&
	    sc->sc_tx_pend_n == 0)) {
		athn_tx_push(sc, first);			/* 6b-11 */
		sc->sc_tx_hwent++;
		if (sc->sc_tx_hwent > sc->sc_tx_hwent_max)
			sc->sc_tx_hwent_max = sc->sc_tx_hwent;
		return;
	}
	if (sc->sc_tx_pend_n > 0) {
		int tl = sc->sc_tx_pend_tail;

		athn_ath9k_set_link(sc->sc_ah9k, athn_txd_va(sc, tl),
		    athn_txd_pa(sc, first));
		athn_txd_sync(sc, tl);
		sc->sc_txlast[tl] = B_FALSE;
	} else {
		sc->sc_tx_pend_head = first;
	}
	sc->sc_tx_pend_tail = last;
	sc->sc_tx_pend_n++;
}

/*
 * Stage 6b-5: one unit's status is in.  Its buffers are free, except the
 * last one when it was not the last of its queue entry (then held until
 * the next completion, ath9k's stale buffer).  The last unit of an entry
 * frees the entry; a waiting chain then takes it.  sc_mtx held.
 */
static void
athn_tx_done_slot(athn_softc_t *sc, int slot)
{
	hrtime_t now = gethrtime();
	uint_t us = (uint_t)((now - sc->sc_txt0[slot]) / 1000);
	uint_t nsub = sc->sc_txnsub[slot] > 0 ? sc->sc_txnsub[slot] : 1;

	sc->sc_tx_lat_sum += us;
	sc->sc_tx_lat_n++;
	if (us > sc->sc_tx_lat_max)
		sc->sc_tx_lat_max = us;
	if (now - sc->sc_tx_sec_t0 >= 1000000000LL) {
		if (sc->sc_tx_sec_n > sc->sc_tx_sec_best)
			sc->sc_tx_sec_best = sc->sc_tx_sec_n;
		sc->sc_tx_sec_n = 0;
		sc->sc_tx_sec_t0 = now;
	}
	sc->sc_tx_sec_n += nsub;
	if (sc->sc_tx_stale >= 0) {
		sc->sc_txbusy[sc->sc_tx_stale] = B_FALSE;
		sc->sc_tx_stale = -1;
	}
	while (sc->sc_txnext[slot] >= 0) {		/* 6b-7b: subframes */
		int nx = sc->sc_txnext[slot];

		sc->sc_txnext[slot] = -1;
		if (sc->sc_txrq[slot])			/* 6b-7c: queued again */
			sc->sc_txrq[slot] = B_FALSE;
		else
			sc->sc_txbusy[slot] = B_FALSE;
		slot = nx;
	}
	if (!sc->sc_txlast[slot]) {	/* never queued again: a copy went */
		sc->sc_tx_stale = slot;
		return;
	}
	if (sc->sc_txrq[slot])				/* 6b-7c */
		sc->sc_txrq[slot] = B_FALSE;
	else
		sc->sc_txbusy[slot] = B_FALSE;
	if (sc->sc_tx_hwent > 0)
		sc->sc_tx_hwent--;
	if (sc->sc_tx_pend_n > 0) {
		athn_tx_push(sc, sc->sc_tx_pend_head);		/* 6b-11 */
		sc->sc_tx_hwent++;
		sc->sc_tx_chains++;
		sc->sc_tx_chained += sc->sc_tx_pend_n;
		if (sc->sc_tx_pend_n > sc->sc_tx_chain_max)
			sc->sc_tx_chain_max = sc->sc_tx_pend_n;
		sc->sc_tx_pend_n = 0;
	}
}

/*
 * Stage 6b-7a/b: a BAR is wanted for a TID with this start sequence
 * number; a later start wins over one still waiting.  sc_mtx held.
 */
static void
athn_bar_want(athn_softc_t *sc, int tid, uint16_t ssn)
{
	ssn &= 0xfff;
	if ((sc->sc_bar_want & (1 << tid)) &&
	    ((ssn - sc->sc_bar_ssn[tid]) & 0xfff) >= 2048)
		return;			/* the waiting one is later */
	sc->sc_bar_ssn[tid] = ssn;
	sc->sc_bar_want |= 1 << tid;
	if (sc->sc_softint_ok)
		(void) ddi_intr_trigger_softint(sc->sc_softint, NULL);
}

static void athn_aq_put(athn_softc_t *, int, int);
static boolean_t athn_tx_lowroom(athn_softc_t *);	/* 6b-15 */

/*
 * Stage 6b-7c: the lowest sequence number of a TID's frames not finished
 * yet: the head of its queue (kept in order) and every subframe in
 * flight.  B_FALSE: none.  sc_mtx held.
 */
static boolean_t
athn_aq_low(athn_softc_t *sc, int tid, uint16_t *low)
{
	boolean_t found = B_FALSE;
	uint16_t lo = 0;
	uint_t k;
	int s;

	if (sc->sc_aq_n[tid] > 0) {
		lo = sc->sc_txseq[sc->sc_aq[tid][sc->sc_aq_head[tid]]];
		found = B_TRUE;
	}
	for (k = 0; k < sc->sc_txf_n; k++) {
		int u = sc->sc_txfifo[(sc->sc_txf_head + k) % ATHN_TXBUF_N];

		if (!sc->sc_txaq[u] || sc->sc_txtid[u] != tid)
			continue;
		for (s = u; s >= 0; s = sc->sc_txnext[s]) {
			if (!found || ((sc->sc_txseq[s] - lo) & 0xfff) >= 2048)
				lo = sc->sc_txseq[s];
			found = B_TRUE;
		}
	}
	*low = lo;
	return (found);
}

/*
 * Stage 6b-7c: a frame of a TID queue was not acked: count the try and,
 * while tries are left and the session runs, put it back into its queue
 * (sequence order) with the Retry bit set (FC1 0x08: CCMP masks it out of
 * the MIC).  The last buffer of a unit that did not end its queue entry
 * stays as the stale buffer (the chip may still read its link), so a copy
 * of the frame goes back instead (ath_clone_txbuf()).  Other buffers are
 * marked sc_txrq so that athn_tx_done_slot() keeps them.  B_FALSE: give
 * the frame up.  sc_mtx held.
 */
static boolean_t
athn_aq_retry(athn_softc_t *sc, int s, boolean_t stale)
{
	int tid = sc->sc_txtid[s], c, k;
	athn_dmabuf_t *db;
	uint_t t;

	if (athn_ampdu_retry <= 0 || tid < 0 || tid >= 8 || !sc->sc_txaq[s])
		return (B_FALSE);
	if (!(sc->sc_aggr_run & (1 << tid))) {
		sc->sc_rt_nosess++;
		return (B_FALSE);
	}
	if (sc->sc_txswtry[s] >= (uint_t)athn_ampdu_retry ||
	    sc->sc_txswtry[s] >= 250)
		return (B_FALSE);
	sc->sc_txswtry[s]++;
	if (stale) {
		for (c = 0; c < ATHN_TXBUF_N && sc->sc_txbusy[c]; c++)
			;
		if (c == ATHN_TXBUF_N) {
			sc->sc_rt_clonefail++;
			return (B_FALSE);
		}
		bcopy(sc->sc_txbuf[s].db_kaddr + ATHN_TXFRAME_OFF,
		    sc->sc_txbuf[c].db_kaddr + ATHN_TXFRAME_OFF,
		    sc->sc_txlen[s] + sc->sc_txpad[s]);
		sc->sc_txlen[c] = sc->sc_txlen[s];
		sc->sc_txtype[c] = sc->sc_txtype[s];
		sc->sc_txrc[c] = sc->sc_txrc[s];
		sc->sc_txpr8[c] = sc->sc_txpr8[s];		/* 6b-8 */
		for (k = 0; k < 4; k++) {
			sc->sc_txser[c][k] = sc->sc_txser[s][k];
			sc->sc_txtries[c][k] = sc->sc_txtries[s][k];
		}
		sc->sc_txtid[c] = sc->sc_txtid[s];
		sc->sc_txseq[c] = sc->sc_txseq[s];
		sc->sc_txpad[c] = sc->sc_txpad[s];
		sc->sc_txkey[c] = sc->sc_txkey[s];		/* 6b-10 */
		sc->sc_txaq[c] = B_TRUE;
		sc->sc_txswtry[c] = sc->sc_txswtry[s];
		sc->sc_txnext[c] = -1;
		sc->sc_txnsub[c] = 1;
		sc->sc_txrq[c] = B_FALSE;
		sc->sc_txbusy[c] = B_TRUE;
		sc->sc_rt_clone++;
		s = c;
	} else {
		sc->sc_txrq[s] = B_TRUE;
	}
	db = &sc->sc_txbuf[s];
	db->db_kaddr[ATHN_TXFRAME_OFF + 1] |= IEEE80211_FC1_RETRY;
	(void) ddi_dma_sync(db->db_dmah, ATHN_TXFRAME_OFF,
	    stale ? sc->sc_txlen[s] + sc->sc_txpad[s] : 4,
	    DDI_DMA_SYNC_FORDEV);
	athn_aq_put(sc, tid, s);
	t = sc->sc_txswtry[s];
	sc->sc_rt_try[t <= 1 ? 0 : t <= 3 ? 1 : 2]++;
	return (B_TRUE);
}

/*
 * Stage 6b-7b: an A-MPDU's status (ath_tx_complete_aggr()): with a block
 * ack (ATH9K_TX_BA) the bitmap says which subframes arrived, bit n for
 * sequence number ts.seqnum + n; without one (all tries failed, or sent
 * but no block ack seen) none did.  6b-7c: a subframe before the bitmap
 * start had arrived (the AP's window passed it) -- 6b-7d: wrong, this AP
 * starts the bitmap at the first subframe it received, so one before it
 * was lost; as ath9k it is not acked (athn_ampdu_before 0); a subframe not acked
 * goes back into its queue (athn_aq_retry()) until its tries are used
 * up; only then is it dropped and a BAR moves the AP's window past the
 * last one dropped.  sc_mtx held.
 */
static void
athn_aggr_done(athn_softc_t *sc, int first, const athn_txstatus_t *ts)
{
	int tid = sc->sc_txtid[first], s, nx, bar = -1;
	boolean_t txok = (ts->status == 0);
	boolean_t ba = (txok && (ts->flags & ATHN_TX_BA));
	uint32_t bm[2];
	uint_t n = 0, nok = 0, before = 0, outside = 0, nrq = 0, idx;

	bm[0] = ts->ba_low;
	bm[1] = ts->ba_high;
	for (s = first; s >= 0; s = nx) {
		nx = sc->sc_txnext[s];
		n++;
		idx = (sc->sc_txseq[s] - ts->seqnum) & 0xfff;
		if (ba && idx >= 2048)
			before++;			/* 6b-7d */
		if (ba && ((idx >= 2048 && athn_ampdu_before) ||
		    (idx < 64 && (bm[idx >> 5] & (1U << (idx & 31)))))) {
			nok++;
			sc->sc_tx_data_ok++;
			sc->sc_ic.ic_stats.is_tx_frags++;
			sc->sc_ic.ic_stats.is_tx_bytes += sc->sc_txlen[s];
			continue;
		}
		if (ba && idx >= 64 && idx < 2048)
			outside++;
		if (athn_aq_retry(sc, s, nx < 0 && !sc->sc_txlast[s])) {
			nrq++;
			continue;
		}
		if (athn_ampdu_retry > 0 && sc->sc_txswtry[s] >=
		    (uint_t)athn_ampdu_retry)
			sc->sc_rt_given++;
		sc->sc_batx_fail++;
		sc->sc_tx_data_fail++;
		sc->sc_ic.ic_stats.is_tx_failed++;
		if (bar < 0 || ((((sc->sc_txseq[s] + 1) & 0xfff) - bar) &
		    0xfff) < 2048)
			bar = (sc->sc_txseq[s] + 1) & 0xfff;
	}
	sc->sc_batx_frames += n;
	sc->sc_ag_okfrm += nok;
	sc->sc_ag_badfrm += n - nok;
	sc->sc_ag_before += before;
	sc->sc_ag_outside += outside;
	sc->sc_ag_retries += ts->longretry;
	if (ba)
		sc->sc_ag_ba++;
	else if (txok)
		sc->sc_ag_noba++;
	else
		sc->sc_ag_xretry++;
	if (nok == n)
		sc->sc_ag_allok++;
	else if (nok == 0)
		sc->sc_ag_none++;
	if (ts->flags & (ATHN_TX_DATA_UNDERRUN | ATHN_TX_DELIM_UNDERRUN))
		sc->sc_ag_underrun++;
	if (bar >= 0 && tid >= 0)
		athn_bar_want(sc, tid, (uint16_t)bar);
	athn_rc_feedback(sc, first, ts, n, nok);
	if (ba && !sc->sc_ag_ba_logged) {
		sc->sc_ag_ba_logged = B_TRUE;
		ATHN_DBG(sc->sc_dip, "A-MPDU transmit: first block ack: "
		    "%u subframes, seq %u-%u; bitmap start %u, bitmap %08x "
		    "%08x; %u acked; series %u, %u long retries",
		    n, sc->sc_txseq[first], (sc->sc_txseq[first] + n - 1) &
		    0xfff, ts->seqnum, bm[1], bm[0], nok, ts->rateindex,
		    ts->longretry);
	}
	if (nok < n && sc->sc_ag_errlog < 6) {
		sc->sc_ag_errlog++;
		ATHN_DBG(sc->sc_dip, "A-MPDU transmit: aggregate of %u "
		    "(seq %u-%u): %u acked, %u before the bitmap start (error "
		    "0x%x, flags 0x%x, block ack %s, start %u, bitmap %08x "
		    "%08x, series %u, %u long retries); %u sent again, %u "
		    "given up, BAR from %d", n, sc->sc_txseq[first],
		    (sc->sc_txseq[first] + n - 1) & 0xfff, nok, before,
		    ts->status, ts->flags, ba ? "yes" : "NO", ts->seqnum,
		    bm[1], bm[0], ts->rateindex, ts->longretry, nrq,
		    n - nok - nrq, bar);
	}
}

/*
 * Collect finished transmissions from the status ring (ath9k's
 * ath_tx_edma_tasklet()).  EDMA completes a queue's units in order, so
 * each status belongs to the oldest unit in flight.  6b-7b: then form
 * and send more A-MPDUs.  sc_mtx held.
 */
static void
athn_tx_reap(athn_softc_t *sc)
{
	athn_txstatus_t ts;
	athn_txstats_t *st = &sc->sc_txst;
	int r, slot;

	if (!sc->sc_tx_ready)
		return;
	for (;;) {
		(void) ddi_dma_sync(sc->sc_txsts_cur->db_dmah, 0, 0,
		    DDI_DMA_SYNC_FORKERNEL);
		r = athn_ath9k_txstatus(sc->sc_ah9k, &ts);
		if (r != 0) {		/* 1: nothing new, -1: bad entry */
			if (r < 0)
				st->bad_status++;
			break;
		}
		(void) ddi_dma_sync(sc->sc_txsts_cur->db_dmah, 0, 0,
		    DDI_DMA_SYNC_FORDEV);
		ATHN_PC(sc, ATHN_PC_STS);			/* 6b-11 */
		if (ts.qid != (uint_t)sc->sc_txq || sc->sc_txf_n == 0) {
			st->bad_status++;
			continue;
		}
		slot = sc->sc_txfifo[sc->sc_txf_head];
		sc->sc_txf_head = (sc->sc_txf_head + 1) % ATHN_TXBUF_N;
		sc->sc_txf_n--;
		st->done++;
		sc->sc_tx_retries += ts.longretry;
		if (sc->sc_txaq[slot] && sc->sc_aggr_hwq > 0)	/* 6b-7b */
			sc->sc_aggr_hwq--;
		if (sc->sc_txnsub[slot] > 1) {			/* 6b-7b */
			athn_aggr_done(sc, slot, &ts);
		} else if (sc->sc_txtype[slot] == IEEE80211_FC0_TYPE_DATA) {
			boolean_t rq = B_FALSE;

			athn_rc_feedback(sc, slot, &ts, 1,
			    ts.status == 0 ? 1 : 0);		/* 6b-2 */
			/* 6b-7c: a single from a TID queue: one try */
			if (ts.status != 0 && sc->sc_txaq[slot] &&
			    (rq = athn_aq_retry(sc, slot,
			    !sc->sc_txlast[slot])))
				sc->sc_rt_single++;
			if (ts.status == 0) {
				sc->sc_tx_data_ok++;
				sc->sc_ic.ic_stats.is_tx_frags++;
				sc->sc_ic.ic_stats.is_tx_bytes +=
				    sc->sc_txlen[slot];
			} else if (!rq) {
				sc->sc_tx_data_fail++;
				sc->sc_ic.ic_stats.is_tx_failed++;
			}
			if (sc->sc_txtid[slot] >= 0) {		/* 6b-7a */
				sc->sc_batx_frames++;
				if (ts.status != 0 && !rq) {
					sc->sc_batx_fail++;
					if (sc->sc_txaq[slot] &&
					    athn_ampdu_retry > 0 &&
					    sc->sc_txswtry[slot] >=
					    (uint_t)athn_ampdu_retry)
						sc->sc_rt_given++;
					athn_bar_want(sc, sc->sc_txtid[slot],
					    sc->sc_txseq[slot] + 1);
				}
			}
		} else if (sc->sc_txtype[slot] == IEEE80211_FC0_TYPE_MGT) {
			if (ts.status == 0)
				sc->sc_tx_mgt_ok++;
			else
				sc->sc_tx_mgt_fail++;
		} else if (sc->sc_txtype[slot] == IEEE80211_FC0_TYPE_CTL) {
			if (ts.status == 0)			/* 6b-7a: BAR */
				sc->sc_bar_ok++;
			else
				sc->sc_bar_fail++;
		}
		if (sc->sc_tx_need_update && !athn_tx_refill) {
			sc->sc_tx_need_update = B_FALSE;
			sc->sc_tx_kick = B_TRUE;
			if (sc->sc_softint_ok)
				(void) ddi_intr_trigger_softint(sc->sc_softint,
				    NULL);
		}
		if (ts.status & ATHN_TXERR_XRETRY)
			st->xretry++;
		else if (ts.status & ATHN_TXERR_FILT)
			st->filtered++;
		else if (ts.status & ATHN_TXERR_FIFO)
			st->fifo++;
		else if (ts.status != 0)
			st->other_err++;
		else if (ts.flags & ATHN_TX_ACKED)
			st->acked++;
		else
			st->noack_done++;
		if (ts.status != 0 && st->xretry + st->filtered + st->fifo +
		    st->other_err <= 5)
			ATHN_DBG(sc->sc_dip, "TX status: error 0x%x, "
			    "flags 0x%x, retries %u/%u, seq %u (%s)",
			    ts.status, ts.flags, ts.shortretry, ts.longretry,
			    ts.seqnum, sc->sc_txnsub[slot] > 1 ? "A-MPDU" :
			    sc->sc_txtype[slot] == IEEE80211_FC0_TYPE_DATA ?
			    "data frame" : sc->sc_txtype[slot] ==
			    IEEE80211_FC0_TYPE_CTL ? "BAR" : "management frame");
		athn_tx_done_slot(sc, slot);		/* 6b-5, frees */
	}
	athn_aggr_sched(sc);				/* 6b-7b */
	/*
	 * 6b-15: the MAC layer waits; now that the queues have been
	 * scheduled, is there room for athn_tx_lowat frames?  The hardware
	 * interrupt then tells it at once (athn_tx_kick_intr), the soft
	 * interrupt otherwise (and whichever comes second finds nothing).
	 */
	if (athn_tx_refill && sc->sc_tx_need_update) {
		if (athn_tx_lowroom(sc)) {
			sc->sc_tx_need_update = B_FALSE;
			sc->sc_tx_kick = B_TRUE;
			if (athn_tx_kick_intr)
				sc->sc_kick_now = B_TRUE;
			if (sc->sc_softint_ok)
				(void) ddi_intr_trigger_softint(sc->sc_softint,
				    NULL);
		} else {
			sc->sc_kick_held++;
		}
	}
	/* 6b-7c: a BAR held for a lower frame: look again */
	if (sc->sc_bar_heldm != 0 && sc->sc_softint_ok)
		(void) ddi_intr_trigger_softint(sc->sc_softint, NULL);
}

/*
 * Before a reset or sleep: stop the queue (ath9k_hw_stop_dma_queue()),
 * collect what finished, forget the rest.  Frames waiting in the TID
 * queues (6b-7b) stay there for after the reset; 6b-7c: so do frames of
 * those queues that were in flight (one try counted).  sc_mtx held,
 * chip awake.
 */
static void
athn_tx_stop(athn_softc_t *sc)
{
	uint_t i, k, t;

	if (!sc->sc_tx_on)
		return;
	sc->sc_tx_on = B_FALSE;
	if (athn_ath9k_stop_txq(sc->sc_ah9k, sc->sc_txq) != 0)
		dev_err(sc->sc_dip, CE_WARN, "TX queue %d did not stop "
		    "(%u pending)", sc->sc_txq,
		    athn_ath9k_numtxpending(sc->sc_ah9k, sc->sc_txq));
	athn_tx_reap(sc);
	/* 6b-7a: frames lost inside a session -> BAR past them */
	for (i = 0; i < sc->sc_txf_n; i++) {
		int slot = sc->sc_txfifo[(sc->sc_txf_head + i) %
		    ATHN_TXBUF_N];
		int tid = sc->sc_txtid[slot], s;

		for (s = slot; s >= 0; s = sc->sc_txnext[s]) {
			sc->sc_txst.lost_at_reset++;
			if (sc->sc_txtype[s] != IEEE80211_FC0_TYPE_DATA ||
			    tid < 0)
				continue;
			if (sc->sc_txaq[s] && athn_aq_retry(sc, s, B_FALSE)) {
				sc->sc_rt_reset++;		/* 6b-7c */
				continue;
			}
			sc->sc_bar_lost++;
			athn_bar_want(sc, tid, sc->sc_txseq[s] + 1);
		}
	}
	bzero(sc->sc_txbusy, sizeof (sc->sc_txbusy));
	for (i = 0; i < ATHN_TXBUF_N; i++) {
		sc->sc_txnext[i] = -1;
		sc->sc_txrq[i] = B_FALSE;		/* 6b-7c */
	}
	for (t = 0; t < 8; t++)				/* 6b-7b: kept */
		for (k = 0; k < sc->sc_aq_n[t]; k++)
			sc->sc_txbusy[sc->sc_aq[t][(sc->sc_aq_head[t] + k) %
			    ATHN_AQ_N]] = B_TRUE;
	sc->sc_txf_head = sc->sc_txf_n = 0;
	sc->sc_tx_hwent = sc->sc_tx_pend_n = 0;		/* 6b-5 */
	sc->sc_tx_stale = -1;
	sc->sc_aggr_hwq = 0;
	if (sc->sc_tx_need_update) {
		sc->sc_tx_need_update = B_FALSE;
		sc->sc_tx_kick = B_TRUE;
		if (sc->sc_softint_ok)
			(void) ddi_intr_trigger_softint(sc->sc_softint, NULL);
	}
	/* 6b-7a: a BAR waits for the queue to come back (next soft intr) */
}

/* Legacy rates: 500 kb/s units -> ath9k hardware code (long preamble) */
static int
athn_hwrate(uint8_t r500, boolean_t *cck)
{
	static const struct { uint8_t r; uint8_t hw; boolean_t cck; } t[] = {
		{ 2, 0x1b, B_TRUE }, { 4, 0x1a, B_TRUE }, { 11, 0x19, B_TRUE },
		{ 22, 0x18, B_TRUE }, { 12, 0x0b, B_FALSE },
		{ 18, 0x0f, B_FALSE }, { 24, 0x0a, B_FALSE },
		{ 36, 0x0e, B_FALSE }, { 48, 0x09, B_FALSE },
		{ 72, 0x0d, B_FALSE }, { 96, 0x08, B_FALSE },
		{ 108, 0x0c, B_FALSE }
	};
	int i;

	for (i = 0; i < (int)(sizeof (t) / sizeof (t[0])); i++)
		if (t[i].r == r500) {
			*cck = t[i].cck;
			return (t[i].hw);
		}
	return (-1);
}

static boolean_t
athn_rs_has(const struct ieee80211_rateset *rs, uint8_t r500)
{
	int i;

	for (i = 0; i < rs->ir_nrates; i++)
		if ((rs->ir_rates[i] & IEEE80211_RATE_VAL) == r500)
			return (B_TRUE);
	return (B_FALSE);
}

/*
 * Stage 6b-3: kb/s of a rate code (legacy 500 kb/s units, or 0x80|mcs);
 * 6b-14: 40 MHz with ATHN_RC_W40 (108 data subcarriers instead of 52)
 */
static uint32_t
athn_rc_kbps(uint8_t code)
{
	static const uint32_t ht20[8] = {	/* one stream, long GI */
		6500, 13000, 19500, 26000, 39000, 52000, 58500, 65000
	};
	static const uint32_t ht40[8] = {
		13500, 27000, 40500, 54000, 81000, 108000, 121500, 135000
	};

	if (code & ATHN_RC_HT) {
		uint32_t k = ((code & ATHN_RC_W40) ? ht40 : ht20)[code & 7] *
		    ATHN_RC_NSS(code);

		/* 6b-4: short GI: 4 us symbols become 3.6 us */
		return ((code & ATHN_RC_SGI) ? (k * 10 + 4) / 9 : k);
	}
	return ((uint32_t)code * 500);
}

static void
athn_series(athn_txdesc_t *d, int i, uint8_t code, uint_t tries)
{
	boolean_t cck = B_TRUE;
	int hw;

	if (code & ATHN_RC_HT) {		/* 6b-3: MCS */
		/* ath9k: rix | 0x80 */
		d->rate[i] = code & ~(ATHN_RC_SGI | ATHN_RC_W40);
		d->tries[i] = tries;
		d->cck[i] = 0;
		d->ht[i] = 1;
		d->sgi[i] = (code & ATHN_RC_SGI) ? 1 : 0;	/* 6b-4 */
		d->w40[i] = (code & ATHN_RC_W40) ? 1 : 0;	/* 6b-14 */
		d->kbps[i] = athn_rc_kbps(code);
		d->code[i] = code;
		return;
	}
	if ((hw = athn_hwrate(code, &cck)) < 0)
		return;
	d->rate[i] = hw;
	d->tries[i] = tries;
	d->cck[i] = cck;
	d->w40[i] = 0;			/* 6b-14: legacy is 20 MHz */
	d->kbps[i] = code * 500;
	d->code[i] = code;
}

static uint32_t athn_rc_airtime(uint8_t);

/* Stage 6b-7b: athn_pick_rates() probe modes */
#define	ATHN_PICK_AUTO		0	/* every athn_rc_probe'th frame */
#define	ATHN_PICK_NOPROBE	1
#define	ATHN_PICK_PROBE		2

/*
 * Stage 6b-6: rate for the next probe frame: every other probe the rate
 * just above the current one; the rest go in turn to every other rate
 * except the lowest (the 1 Mb/s / 6 Mb/s fallback) whose try costs at
 * most twice the airtime of one at the current rate.  -1 = none.
 */
static int
athn_rc_probe_pick(athn_softc_t *sc, int idx)
{
	int n = sc->sc_rc_n, i, k;
	uint32_t lim = 2 * athn_rc_airtime(sc->sc_rc_rate[idx]);

	sc->sc_rc_pflip = !sc->sc_rc_pflip;
	if (!sc->sc_rc_pflip && idx < n - 1)
		return (idx + 1);
	for (i = 0; i < n; i++) {
		sc->sc_rc_prr = (sc->sc_rc_prr + 1) % (uint_t)n;
		k = (int)sc->sc_rc_prr;
		if (k == 0 || k == idx ||
		    athn_rc_airtime(sc->sc_rc_rate[k]) > lim)
			continue;
		return (k);
	}
	return (idx < n - 1 ? idx + 1 : -1);
}

/*
 * Rate series for one frame.  Stage 6b-2: unicast data while associated
 * goes through AMRR (below); the rest is as before.  Group frames:
 * one try at the lowest rate.  Management frames: the lowest rate the
 * AP has, 8 tries.  Data: 11/5.5/2/1 Mb/s CCK (4+2+2+4 tries) when the AP
 * has CCK rates, else OFDM 12 then 6 Mb/s (also all data with
 * athn_amrr 0).  6b-13: on 5 GHz never CCK.
 */
static int
athn_pick_rates(athn_softc_t *sc, const struct ieee80211_rateset *rs,
    boolean_t group, boolean_t data, athn_txdesc_t *d, int pmode,
    boolean_t *probed)
{
	/* 6b-13: never CCK on 5 GHz (no rate set yet: OFDM 6 Mb/s) */
	boolean_t cckok = !sc->sc_5g && (rs == NULL || rs->ir_nrates == 0 ||
	    athn_rs_has(rs, 2));
	uint8_t low = cckok ? 2 : 12;
	int idx, n, s, j, last;

	/*
	 * Stage 6b-2: unicast data while associated: AMRR's rate (3 tries),
	 * the two rates below it (2 each), the lowest rate (4 tries; 8 when
	 * it is AMRR's rate).  Returns
	 * the rate index the frame was chosen at (for the feedback), or -1.
	 */
	if (athn_amrr && data && !group && sc->sc_rc_on && sc->sc_rc_n > 0) {
		n = sc->sc_rc_n;
		idx = sc->sc_rc_idx;
		if (idx < 0 || idx >= n)
			idx = 0;
		s = 0;
		/*
		 * 6b-6: a probe frame tries the rate above first (2 tries),
		 * then the usual series, cut to 4 entries (the lowest rate
		 * stays last).
		 */
		/*
		 * 6b-7b: pmode ATHN_PICK_NOPROBE for frames that wait in a TID
		 * queue (probes are then per unit), ATHN_PICK_PROBE from it.
		 */
		if (athn_rc_tp && athn_rc_probe > 0 && n > 2 &&
		    (pmode == ATHN_PICK_PROBE || (pmode == ATHN_PICK_AUTO &&
		    ++sc->sc_rc_pctr >= (uint_t)athn_rc_probe))) {
			int pk = athn_rc_probe_pick(sc, idx);

			if (pmode == ATHN_PICK_AUTO)
				sc->sc_rc_pctr = 0;
			if (pk >= 0) {
				sc->sc_rc_probes++;
				athn_series(d, s++, sc->sc_rc_rate[pk], 2);
				if (probed != NULL)
					*probed = B_TRUE;
			}
		}
		athn_series(d, s++, sc->sc_rc_rate[idx], idx == 0 ? 8 : 3);
		last = idx;
		for (j = idx - 1; j >= 0 && j >= idx - 2 && s < 3; j--) {
			athn_series(d, s++, sc->sc_rc_rate[j], j == 0 ? 4 : 2);
			last = j;
		}
		if (last > 0)
			athn_series(d, s, sc->sc_rc_rate[0], 4);
		sc->sc_tx_kbps = athn_rc_kbps(sc->sc_rc_rate[idx]);
		return (idx);
	}

	if (group) {
		athn_series(d, 0, low, 1);
		d->noack = 1;
	} else if (!data) {
		athn_series(d, 0, low, 8);
	} else if (cckok && (rs == NULL || athn_rs_has(rs, 22))) {
		athn_series(d, 0, 22, 4);
		athn_series(d, 1, 11, 2);
		athn_series(d, 2, 4, 2);
		athn_series(d, 3, 2, 4);
		sc->sc_tx_kbps = 11000;
	} else if (cckok) {
		athn_series(d, 0, 2, 8);
		sc->sc_tx_kbps = 1000;
	} else {
		athn_series(d, 0, 24, 4);
		athn_series(d, 1, 12, 6);
		sc->sc_tx_kbps = 12000;
	}
	return (-1);
}

/*
 * Stage 6b-9: rate index to start at on an HT ladder (MCS above index
 * 0): the highest (athn_rc_start_hi 1), one below it (2), or def (0,
 * MCS1 as 6b-8).
 */
static int
athn_rc9_start(athn_softc_t *sc, int def)
{
	int n = sc->sc_rc_n, k;

	if (athn_rc_start_hi <= 0 || n < 2 ||
	    !(sc->sc_rc_rate[n - 1] & ATHN_RC_HT))
		return (def);
	k = n - athn_rc_start_hi;
	if (k < 1)
		k = 1;
	return (k);
}

/*
 * Stage 6b-2: on joining, the rates athn can send that the AP has
 * (ascending, no duplicates, up to athn_rate_max), AMRR state reset
 * (ieee80211_amrr_node_init()), start at 11 Mb/s CCK if the AP has it,
 * else at its lowest rate.  sc_mtx held.
 */
static void
athn_rc_init(athn_softc_t *sc, const struct ieee80211_rateset *rs,
    const struct ieee80211_htrateset *hrs)
{
	boolean_t cck;
	uint8_t r, tmp;
	int i, j, n = 0;

	/*
	 * Stage 6b-3: HT ladder when the association is HT: the AP's lowest
	 * legacy rate (last-resort fallback), MCS 0-7, then MCS 12-15 (the
	 * two-stream rates faster than MCS 7), as far as the AP has them and
	 * athn_ht_mcs_max allows.  Starts at MCS 1 (or the lowest MCS).
	 */
	if (hrs != NULL) {
		static const uint8_t ladder[] = {
			0, 1, 2, 3, 4, 5, 6, 7, 12, 13, 14, 15
		};
		uint8_t low = athn_rs_has(rs, 2) ? 2 : 12;
		int k;

		sc->sc_rc_rate[n++] = low;
		for (k = 0; k < (int)sizeof (ladder); k++) {
			if (ladder[k] > athn_ht_mcs_max)
				continue;
			for (i = 0; i < hrs->rs_nrates; i++)
				if ((hrs->rs_rates[i] & IEEE80211_RATE_VAL) ==
				    ladder[k])
					break;
			if (i < hrs->rs_nrates && n < ATHN_RC_MAX)
				sc->sc_rc_rate[n++] = ATHN_RC_HT |
				    (sc->sc_ht_sgi ? ATHN_RC_SGI : 0) |
				    (sc->sc_ht_w40 ? ATHN_RC_W40 : 0) |
				    ladder[k];
		}
		if (n == 1)		/* no usable MCS: legacy after all */
			n = 0;
		else
			goto ladder_done;
	}

	for (i = 0; i < rs->ir_nrates && n < ATHN_RC_MAX; i++) {
		r = rs->ir_rates[i] & IEEE80211_RATE_VAL;
		if (athn_hwrate(r, &cck) < 0 || r > athn_rate_max)
			continue;
		for (j = 0; j < n; j++)
			if (sc->sc_rc_rate[j] == r)
				break;
		if (j == n)
			sc->sc_rc_rate[n++] = r;
	}
	for (i = 1; i < n; i++)		/* insertion sort, ascending */
		for (j = i; j > 0 && sc->sc_rc_rate[j - 1] >
		    sc->sc_rc_rate[j]; j--) {
			tmp = sc->sc_rc_rate[j];
			sc->sc_rc_rate[j] = sc->sc_rc_rate[j - 1];
			sc->sc_rc_rate[j - 1] = tmp;
		}
ladder_done:
	sc->sc_rc_n = n;			/* (athn_rc9_start() reads it) */
	sc->sc_rc_idx = 0;
	for (i = 0; i < n; i++)
		if (sc->sc_rc_rate[i] == 22 ||
		    (sc->sc_rc_rate[i] & ~(ATHN_RC_SGI | ATHN_RC_W40)) ==
		    (ATHN_RC_HT | 1))
			sc->sc_rc_idx = i;
	if (hrs != NULL && n > 1 && sc->sc_rc_idx == 0)
		sc->sc_rc_idx = 1;		/* lowest MCS the AP has */
	sc->sc_rc_idx = athn_rc9_start(sc, sc->sc_rc_idx);	/* 6b-9 */
	sc->sc_rc_success = 0;
	sc->sc_rc_recovery = 0;
	sc->sc_rc_thresh = ATHN_RC_MIN_THRESH;
	sc->sc_rc_txcnt = sc->sc_rc_retrycnt = 0;
	sc->sc_rc_last = ddi_get_lbolt();
	sc->sc_rc_logged = 0;
	bzero(sc->sc_rc_ok, sizeof (sc->sc_rc_ok));
	bzero(sc->sc_rc_first, sizeof (sc->sc_rc_first));
	sc->sc_rc_up = sc->sc_rc_down = sc->sc_rc_fail = 0;
	sc->sc_rc_nodown = 0;
	bzero(sc->sc_rc_att, sizeof (sc->sc_rc_att));		/* 6b-6 */
	bzero(sc->sc_rc_suc, sizeof (sc->sc_rc_suc));
	bzero(sc->sc_rc_tatt, sizeof (sc->sc_rc_tatt));
	bzero(sc->sc_rc_tsuc, sizeof (sc->sc_rc_tsuc));
	bzero(sc->sc_rc_pupd, sizeof (sc->sc_rc_pupd));
	bzero(sc->sc_rc_iv, sizeof (sc->sc_rc_iv));
	for (i = 0; i < ATHN_RC_MAX; i++)
		sc->sc_rc_prob[i] = -1;
	sc->sc_rc_ivn = sc->sc_rc_pctr = sc->sc_rc_probes = 0;
	sc->sc_rc_prr = 0;
	sc->sc_rc_pflip = B_TRUE;
	sc->sc_rc8_nsub = 16;					/* 6b-8 */
	sc->sc_rc8_len = 1500;
	sc->sc_rc8_noba = sc->sc_rc8_lastsw = sc->sc_rc8_ivs = 0;
	sc->sc_rc8_pup = B_TRUE;
	sc->sc_rc8_p2 = B_FALSE;
	sc->sc_rc8_held = 0;
	sc->sc_rc8_fast50 = sc->sc_rc8_fastba = 0;
	sc->sc_rc8_pu = sc->sc_rc8_pd = sc->sc_rc8_pstop = 0;
	sc->sc_rc8_ser1 = sc->sc_rc8_aggrs = 0;
	sc->sc_rc9_nsw = sc->sc_rc9_spctr = 0;			/* 6b-9 */
	sc->sc_rc9_spu = sc->sc_rc9_spd = 0;
	sc->sc_rc9_low50 = sc->sc_rc9_fwait = 0;
	bzero(sc->sc_rc9_s1att, sizeof (sc->sc_rc9_s1att));
	bzero(sc->sc_rc9_s1suc, sizeof (sc->sc_rc9_s1suc));
	sc->sc_rc_on = (n > 0);
	if (n > 0)
		sc->sc_tx_kbps = athn_rc_kbps(sc->sc_rc_rate[sc->sc_rc_idx]);
}

/* "1 2 5.5 11 6 ..." style text for a rate code; 6b-3: "MCS7=65" */
static void
athn_rc_str(uint8_t r, char *buf, size_t len)
{
	if (r & ATHN_RC_HT) {
		uint32_t t = (athn_rc_kbps(r) + 50) / 100;	/* 0.1 Mb/s */

		/* 6b-14: "MCS15/40=300" on 40 MHz */
		if (t % 10)
			(void) snprintf(buf, len, "MCS%u%s=%u.%u",
			    ATHN_RC_MCS(r), (r & ATHN_RC_W40) ? "/40" : "",
			    t / 10, t % 10);
		else
			(void) snprintf(buf, len, "MCS%u%s=%u",
			    ATHN_RC_MCS(r), (r & ATHN_RC_W40) ? "/40" : "",
			    t / 10);
	} else if (r & 1)
		(void) snprintf(buf, len, "%u.5", r / 2);
	else
		(void) snprintf(buf, len, "%u", r / 2);
}

/*
 * Stage 6b-2: ieee80211_amrr_choose(), every ATHN_RC_MS.  sc_mtx held.
 */
static void
athn_rc_choose(athn_softc_t *sc)
{
	int old = sc->sc_rc_idx, idx = old;
	boolean_t change = B_FALSE;
	uint_t tx = sc->sc_rc_txcnt, rt = sc->sc_rc_retrycnt;
	char a[16], b[16];

	if (rt < tx / 10 && tx > 10) {			/* success, enough */
		sc->sc_rc_success++;
		if (sc->sc_rc_success >= sc->sc_rc_thresh &&
		    idx < sc->sc_rc_n - 1) {
			sc->sc_rc_recovery = 1;
			sc->sc_rc_success = 0;
			idx++;
			change = B_TRUE;
		} else {
			sc->sc_rc_recovery = 0;
		}
	} else if (rt > tx / 3 && tx < (uint_t)athn_rc_min_down) {
		/* 6b-3: too few frames to judge; keep counting */
		if (idx > 0)
			sc->sc_rc_nodown++;
	} else if (rt > tx / 3) {			/* failure */
		sc->sc_rc_success = 0;
		if (idx > 0) {
			if (sc->sc_rc_recovery) {
				sc->sc_rc_thresh *= 2;
				if (sc->sc_rc_thresh > ATHN_RC_MAX_THRESH)
					sc->sc_rc_thresh = ATHN_RC_MAX_THRESH;
			} else {
				sc->sc_rc_thresh = ATHN_RC_MIN_THRESH;
			}
			idx--;
			change = B_TRUE;
		}
		sc->sc_rc_recovery = 0;
	}
	if (tx > 10 || change)
		sc->sc_rc_txcnt = sc->sc_rc_retrycnt = 0;
	if (!change)
		return;
	sc->sc_rc_idx = idx;
	sc->sc_tx_kbps = athn_rc_kbps(sc->sc_rc_rate[idx]);
	if (idx > old)
		sc->sc_rc_up++;
	else
		sc->sc_rc_down++;
	if (sc->sc_rc_logged < ATHN_RC_LOG_MAX) {
		sc->sc_rc_logged++;
		athn_rc_str(sc->sc_rc_rate[old], a, sizeof (a));
		athn_rc_str(sc->sc_rc_rate[idx], b, sizeof (b));
		ATHN_DBG(sc->sc_dip, "rate: %s -> %s Mb/s (%u of %u "
		    "frames needed a retry; next step up after %u good "
		    "intervals)%s", a, b, rt, tx, sc->sc_rc_thresh,
		    sc->sc_rc_logged == ATHN_RC_LOG_MAX ?
		    "; further changes not logged" : "");
	}
}

/*
 * Stage 6b-6: airtime (us) of one try of a 1500-byte frame at a rate
 * code, with its share of the exchange: preamble and symbols, SIFS (10
 * us + 6 us signal extension), ACK (28 us), DIFS (28 us) and the mean
 * backoff at CWmin 15 (67 us).
 */
static uint32_t
athn_rc_airtime(uint8_t code)
{
	uint32_t kbps = athn_rc_kbps(code), bits = 8 * 1538 + 22, sym, us;

	if (kbps == 0)
		return (1000000);
	if (code & ATHN_RC_HT) {
		uint32_t nss = ATHN_RC_NSS(code);
		uint32_t bps = athn_rc_kbps(code & ~ATHN_RC_SGI) * 4 / 1000;

		sym = (bits + bps - 1) / bps;
		us = 32 + 4 * nss + ((code & ATHN_RC_SGI) ?
		    (sym * 36 + 9) / 10 : sym * 4);
	} else if (code == 2 || code == 4 || code == 11 || code == 22) {
		us = 192 + (uint32_t)(((uint64_t)bits * 1000 + kbps - 1) /
		    kbps);
	} else {
		uint32_t bps = kbps * 4 / 1000;

		sym = (bits + bps - 1) / bps;
		us = 20 + sym * 4;
	}
	return (us + 16 + 28 + 28 + 67);
}

/* Stage 6b-6: estimated kb/s at a rate index from its smoothed success */
static uint32_t
athn_rc_tput(athn_softc_t *sc, int k)
{
	if (k < 0 || k >= sc->sc_rc_n || sc->sc_rc_prob[k] < 0)
		return (0);
	return ((uint32_t)((uint64_t)sc->sc_rc_prob[k] * 12000 /
	    athn_rc_airtime(sc->sc_rc_rate[k])));
}

/*
 * Stage 6b-6: count the tries and the success of one finished data frame
 * per rate: every series before the last one used all its tries and
 * failed; the last one (ts.rateindex) used longretry + 1 tries when the
 * frame got through, longretry when it did not.  6b-7b: an A-MPDU of nf
 * subframes counts nf tries per try (minstrel_ht) and nok successes, nok
 * being the subframes the block ack named.  sc_mtx held.
 */
static void
athn_rc_tp_count(athn_softc_t *sc, int slot, const athn_txstatus_t *ts,
    uint_t nf, uint_t nok)
{
	uint_t ri = ts->rateindex, i, t;
	int k;

	if (ri > 3)
		return;
	for (i = 0; i <= ri; i++) {
		t = sc->sc_txtries[slot][i];
		if (t == 0)
			return;
		for (k = 0; k < sc->sc_rc_n; k++)
			if (sc->sc_rc_rate[k] == sc->sc_txser[slot][i])
				break;
		if (k == sc->sc_rc_n)
			continue;
		if (i == ri) {
			uint_t u = ts->longretry + (ts->status == 0 ? 1 : 0);

			if (u > t)
				u = t;
			if (u == 0)
				u = 1;
			t = u;
			if (ts->status == 0) {
				sc->sc_rc_suc[k] += nok;
				sc->sc_rc_tsuc[k] += nok;
			}
		}
		sc->sc_rc_att[k] += t * nf;
		sc->sc_rc_tatt[k] += t * nf;
		if (nf == 1) {					/* 6b-9 */
			sc->sc_rc9_s1att[k] += t;
			if (i == ri && ts->status == 0)
				sc->sc_rc9_s1suc[k] += nok;
		}
	}
}

/*
 * Stage 6b-6: every ATHN_RC_MS: fold each rate's tries into its moving
 * average (at least 4 tries; else they wait for the next interval),
 * then move to the neighbour estimated faster.  sc_mtx held.
 */
static void
athn_rc_choose_tp(athn_softc_t *sc)
{
	int c = sc->sc_rc_idx, n = sc->sc_rc_n, k, to = c;
	uint_t now, any = 0;
	uint32_t tc, tb;
	char a[16], b[16];

	if (c < 0 || c >= n)
		return;
	now = ++sc->sc_rc_ivn;
	for (k = 0; k < n; k++) {
		int p;

		any += sc->sc_rc_att[k];
		if (sc->sc_rc_att[k] < 4)
			continue;
		p = (int)((uint64_t)sc->sc_rc_suc[k] * 1000 /
		    sc->sc_rc_att[k]);
		if (sc->sc_rc_prob[k] < 0)
			sc->sc_rc_prob[k] = p;
		else
			sc->sc_rc_prob[k] = (sc->sc_rc_prob[k] * 3 + p) / 4;
		sc->sc_rc_pupd[k] = now;
		sc->sc_rc_att[k] = sc->sc_rc_suc[k] = 0;
	}
	if (any == 0)
		return;
	sc->sc_rc_iv[c]++;
#define	ATHN_RC_FRESH(k)	(sc->sc_rc_prob[k] >= 0 && \
	now - sc->sc_rc_pupd[k] < 10)
	if (!ATHN_RC_FRESH(c))
		return;
	tc = athn_rc_tput(sc, c);
	tb = tc;
	for (k = 0; k < n; k++) {
		uint32_t t;

		if (k == c || !ATHN_RC_FRESH(k))
			continue;
		t = athn_rc_tput(sc, k);
		if (t > tb) {
			tb = t;
			to = k;
		}
	}
#undef	ATHN_RC_FRESH
	if (sc->sc_rc_prob[c] < 100) {
		if (to == c && c > 0)
			to = c - 1;
	} else if ((uint64_t)tb * 100 <= (uint64_t)tc * 105) {
		to = c;
	}
	if (to == c)
		return;
	sc->sc_rc_idx = to;
	sc->sc_tx_kbps = athn_rc_kbps(sc->sc_rc_rate[to]);
	if (to > c)
		sc->sc_rc_up++;
	else
		sc->sc_rc_down++;
	if (sc->sc_rc_logged < ATHN_RC_LOG_MAX) {
		sc->sc_rc_logged++;
		athn_rc_str(sc->sc_rc_rate[c], a, sizeof (a));
		athn_rc_str(sc->sc_rc_rate[to], b, sizeof (b));
		ATHN_DBG(sc->sc_dip, "rate: %s -> %s Mb/s (tries OK: "
		    "%s %d%%, %s %d%%; estimated %u and %u Mb/s)%s", a, b, a,
		    sc->sc_rc_prob[c] / 10, b, sc->sc_rc_prob[to] / 10,
		    tc / 1000, athn_rc_tput(sc, to) / 1000,
		    sc->sc_rc_logged == ATHN_RC_LOG_MAX ?
		    "; further changes not logged" : "");
	}
}

/* Stage 6b-8: rate choice per subframe in use (athn_rc_ampdu) */
#define	ATHN_RC8_ON()	(athn_rc_tp && athn_rc_ampdu)

/*
 * Stage 6b-8: airtime (us) of one unit of nsub16 / 16 subframes of len
 * bytes each (delimiter and pad in) at an MCS: HT preamble, symbols,
 * SIFS, block ack (32 us at 24 Mb/s; ACK 28 us for one frame), DIFS and
 * the mean backoff.  A legacy rate: athn_rc_airtime().
 */
static uint32_t
athn_rc8_airtime(uint8_t code, uint32_t nsub16, uint32_t len)
{
	uint64_t bits;
	uint32_t bps, sym, us, nss;

	if (!(code & ATHN_RC_HT))
		return (athn_rc_airtime(code));
	nss = ATHN_RC_NSS(code);
	bits = (uint64_t)nsub16 * len * 8 / 16 + 22;
	bps = athn_rc_kbps(code & ~ATHN_RC_SGI) * 4 / 1000;
	if (bps == 0)
		return (1000000);
	sym = (uint32_t)((bits + bps - 1) / bps);
	us = 32 + 4 * nss + ((code & ATHN_RC_SGI) ? (sym * 36 + 9) / 10 :
	    sym * 4);
	return (us + 16 + (nsub16 > 16 ? 32 : 28) + 28 + 67);
}

/*
 * Stage 6b-8: subframes (x16) of an average unit at rate index k: the
 * average formed, no more than 4 ms at the rate, at least one.
 */
static uint32_t
athn_rc8_nsub(athn_softc_t *sc, int k)
{
	uint8_t code = sc->sc_rc_rate[k];
	uint32_t n16 = sc->sc_rc8_nsub, len = sc->sc_rc8_len, cap;

	if (!(code & ATHN_RC_HT) || len == 0)
		return (16);
	cap = (athn_rc_kbps(code) / 2) * 16 / len;	/* bytes in 4 ms */
	if (n16 > cap)
		n16 = cap;
	return (n16 < 16 ? 16 : n16);
}

/*
 * Stage 6b-8: estimated kb/s at rate index k: share of subframes acked
 * times the bytes of an average unit over its airtime.
 */
static uint32_t
athn_rc8_tput(athn_softc_t *sc, int k)
{
	uint32_t n16, len = sc->sc_rc8_len;

	if (k < 0 || k >= sc->sc_rc_n || sc->sc_rc_prob[k] < 0 || len == 0)
		return (0);
	n16 = athn_rc8_nsub(sc, k);
	return ((uint32_t)((uint64_t)sc->sc_rc_prob[k] * n16 * len * 8 /
	    (16ULL * athn_rc8_airtime(sc->sc_rc_rate[k], n16, len))));
}

/* Stage 6b-8: lowest HT rate index while HT, else 0 */
static int
athn_rc8_low(athn_softc_t *sc)
{
	int k;

	if (!sc->sc_ht_on)
		return (0);
	for (k = 0; k < sc->sc_rc_n; k++)
		if (sc->sc_rc_rate[k] & ATHN_RC_HT)
			return (k);
	return (0);
}

/*
 * Stage 6b-8: rate for A-MPDU series 1 below index r0 (athn_rc_series
 * 1): the highest lower MCS with fresh figures and at least 90% of
 * subframes acked whose 4 ms holds at least half of r0's (so the A-MPDU
 * length limit at most halves); else one down.  -1: no lower MCS.
 */
static int
athn_rc8_mp(athn_softc_t *sc, int r0)
{
	uint32_t half = athn_rc_kbps(sc->sc_rc_rate[r0]) / 2;
	int k;

	if (r0 < 1 || !(sc->sc_rc_rate[r0 - 1] & ATHN_RC_HT))
		return (-1);
	if (athn_rc_series) {
		for (k = r0 - 1; k >= 0; k--) {
			if (!(sc->sc_rc_rate[k] & ATHN_RC_HT) ||
			    athn_rc_kbps(sc->sc_rc_rate[k]) < half)
				break;
			if (sc->sc_rc_prob[k] >= 900 &&
			    sc->sc_rc_ivn - sc->sc_rc_pupd[k] < ATHN_RC8_FRESH)
				return (k);
		}
	}
	return (r0 - 1);
}

/*
 * Stage 6b-8: rate series of an A-MPDU.  pr 0: the current rate (2
 * tries; 3 with athn_rc_series 0), then athn_rc8_mp() and the MCS below
 * it (2 each; athn_rc_series 0: the two rates below the current one).
 * pr 1, a probe up: the rate above first (2 tries; pr 3: two above),
 * then as pr 0.  pr 2,
 * a probe down: as pr 0 from one rate lower.  MCS only.  Returns the
 * current rate index, -1 when it is not an MCS now.
 */
static int
athn_rc8_series(athn_softc_t *sc, athn_txdesc_t *d, int pr)
{
	int c = sc->sc_rc_idx, r0 = c, mp, s = 0;
	uint8_t lo;

	if (!sc->sc_rc_on || !sc->sc_ht_on || c < 0 || c >= sc->sc_rc_n ||
	    !(sc->sc_rc_rate[c] & ATHN_RC_HT))
		return (-1);
	if (pr == 3 && c + 2 < sc->sc_rc_n &&
	    (sc->sc_rc_rate[c + 2] & ATHN_RC_HT))
		athn_series(d, s++, sc->sc_rc_rate[c + 2], 2);
	else if (pr == 1 && c + 1 < sc->sc_rc_n &&
	    (sc->sc_rc_rate[c + 1] & ATHN_RC_HT))
		athn_series(d, s++, sc->sc_rc_rate[c + 1], 2);
	else if (pr == 2 && c > 0 && (sc->sc_rc_rate[c - 1] & ATHN_RC_HT))
		r0 = c - 1;
	athn_series(d, s++, sc->sc_rc_rate[r0], athn_rc_series ? 2 : 3);
	if ((mp = athn_rc8_mp(sc, r0)) >= 0) {
		athn_series(d, s++, sc->sc_rc_rate[mp], 2);
		lo = mp > 0 ? sc->sc_rc_rate[mp - 1] : 0;
		if (s < ATHN_TX_SERIES && (lo & ATHN_RC_HT) &&
		    (!athn_rc_series || athn_rc_kbps(lo) * 2 >=
		    athn_rc_kbps(sc->sc_rc_rate[r0])))
			athn_series(d, s++, lo, 2);
	}
	sc->sc_tx_kbps = athn_rc_kbps(sc->sc_rc_rate[c]);
	return (c);
}

/*
 * Stage 6b-8: direction of the next probe A-MPDU: up and down in turn
 * (only one when the other is not an MCS); 1 = the rate above, 3 = two
 * above (every other probe up while 90% or more are acked at the current
 * rate, so the rate climbs faster), 2 = the rate below.  0: none.
 */
static int
athn_rc8_probe_dir(athn_softc_t *sc)
{
	int c = sc->sc_rc_idx, n = sc->sc_rc_n;
	boolean_t up, dn;

	if (c < 0 || c >= n || !(sc->sc_rc_rate[c] & ATHN_RC_HT))
		return (0);
	up = (c + 1 < n && (sc->sc_rc_rate[c + 1] & ATHN_RC_HT));
	dn = (c > 0 && (sc->sc_rc_rate[c - 1] & ATHN_RC_HT));
	if (up && (sc->sc_rc8_pup || !dn)) {
		sc->sc_rc8_pup = B_FALSE;
		sc->sc_rc8_p2 = !sc->sc_rc8_p2;
		if (sc->sc_rc8_p2 && sc->sc_rc_prob[c] >= 900 && c + 2 < n &&
		    (sc->sc_rc_rate[c + 2] & ATHN_RC_HT))
			return (3);
		return (1);
	}
	if (dn) {
		sc->sc_rc8_pup = B_TRUE;
		return (2);
	}
	return (0);
}

/* Stage 6b-8: move to rate index to and log it.  sc_mtx held. */
static void
athn_rc8_set(athn_softc_t *sc, int to, const char *why)
{
	int c = sc->sc_rc_idx;
	uint32_t tc = athn_rc8_tput(sc, c), tt = athn_rc8_tput(sc, to);
	char a[16], b[16];

	if (to == c || to < 0 || to >= sc->sc_rc_n)
		return;
	sc->sc_rc_idx = to;
	sc->sc_rc8_lastsw = sc->sc_rc_ivn;
	sc->sc_rc8_noba = 0;
	sc->sc_rc9_nsw = 0;				/* 6b-9 */
	sc->sc_tx_kbps = athn_rc_kbps(sc->sc_rc_rate[to]);
	if (to > c)
		sc->sc_rc_up++;
	else
		sc->sc_rc_down++;
	if (sc->sc_rc_logged < ATHN_RC_LOG_MAX) {
		sc->sc_rc_logged++;
		athn_rc_str(sc->sc_rc_rate[c], a, sizeof (a));
		athn_rc_str(sc->sc_rc_rate[to], b, sizeof (b));
		ATHN_DBG(sc->sc_dip, "rate: %s -> %s Mb/s (%s; "
		    "subframes OK: %s %d%%, %s %d%%; estimated %u and %u Mb/s "
		    "at %u.%u subframes per A-MPDU)%s", a, b, why, a,
		    sc->sc_rc_prob[c] < 0 ? -1 : sc->sc_rc_prob[c] / 10, b,
		    sc->sc_rc_prob[to] < 0 ? -1 : sc->sc_rc_prob[to] / 10,
		    tc / 1000, tt / 1000, sc->sc_rc8_nsub / 16,
		    (sc->sc_rc8_nsub % 16) * 10 / 16,
		    sc->sc_rc_logged == ATHN_RC_LOG_MAX ?
		    "; further changes not logged" : "");
	}
}

/*
 * Stage 6b-8: every ATHN_RC8_MS: fold each rate's subframes into its
 * moving average (at least ATHN_RC8_MIN; else they wait; weight 1/4 from
 * 32 subframes on, n/128 below, at least ATHN_RC8_WMIN/128), then choose:
 * under 50% acked at the current rate = at once to the lower MCS
 * estimated best (else one down); otherwise, at most once per
 * ATHN_RC8_HOLD (sooner when ATHN_RC8_JUMP % better), up to the rate
 * estimated best if athn_rc_hyst % better, or down to it.  Only rates with fresh figures count.  sc_mtx held.
 */
static void
athn_rc8_choose(athn_softc_t *sc)
{
	int c = sc->sc_rc_idx, n = sc->sc_rc_n, lo, k, best, bl;
	uint_t now, any = 0, hold;
	uint32_t tc, tb, tl, t;
	boolean_t refused = B_FALSE;

	if (c < 0 || c >= n)
		return;
	now = ++sc->sc_rc_ivn;
	for (k = 0; k < n; k++) {
		int p, w;

		any += sc->sc_rc_att[k];
		if (sc->sc_rc_att[k] < ATHN_RC8_MIN)
			continue;
		if (k == c)					/* 6b-9 */
			sc->sc_rc9_nsw += sc->sc_rc_att[k];
		p = (int)((uint64_t)sc->sc_rc_suc[k] * 1000 /
		    sc->sc_rc_att[k]);
		/* 1/4 new from 32 subframes on, less for fewer (probes) */
		w = sc->sc_rc_att[k] < 32 ? (int)sc->sc_rc_att[k] : 32;
		if (w < ATHN_RC8_WMIN)
			w = ATHN_RC8_WMIN;
		if (sc->sc_rc_prob[k] < 0)
			sc->sc_rc_prob[k] = p;
		else
			sc->sc_rc_prob[k] = (sc->sc_rc_prob[k] * (128 - w) +
			    p * w) / 128;
		sc->sc_rc_pupd[k] = now;
		sc->sc_rc_att[k] = sc->sc_rc_suc[k] = 0;
	}
	if (any == 0)
		return;
	if (++sc->sc_rc8_ivs % 5 == 0)
		sc->sc_rc_iv[c]++;		/* half-seconds with traffic */
#define	ATHN_RC8_FR(k)	(sc->sc_rc_prob[k] >= 0 && \
	now - sc->sc_rc_pupd[k] < ATHN_RC8_FRESH)
	if (!ATHN_RC8_FR(c))
		return;
	lo = athn_rc8_low(sc);
	tc = athn_rc8_tput(sc, c);
	best = c;
	tb = tc;
	bl = -1;
	tl = 0;
	for (k = lo; k < n; k++) {
		if (k == c || !ATHN_RC8_FR(k))
			continue;
		t = athn_rc8_tput(sc, k);
		/* 6b-9: never up to a rate under 50% */
		if (t > tb && k > c && sc->sc_rc_prob[k] < ATHN_RC9_UPMIN) {
			refused = B_TRUE;
		} else if (t > tb) {
			tb = t;
			best = k;
		}
		if (k < c && (bl < 0 || t > tl)) {
			tl = t;
			bl = k;
		}
	}
#undef	ATHN_RC8_FR
	if (refused && best == c)	/* 6b-9: intervals it mattered */
		sc->sc_rc9_low50++;
	if (sc->sc_rc_prob[c] < 500) {
		if (c <= lo)
			return;
		if (sc->sc_rc9_nsw < ATHN_RC9_FAST) {		/* 6b-9 */
			sc->sc_rc9_fwait++;
			return;
		}
		sc->sc_rc8_fast50++;
		athn_rc8_set(sc, bl >= 0 ? bl : c - 1,
		    "fast step-down: under 50% acked");
		return;
	}
	/* 6b-9: up between two rates at 90% or more: a shorter hold */
	hold = (best > c && sc->sc_rc_prob[c] >= 900 &&
	    sc->sc_rc_prob[best] >= 900) ? ATHN_RC9_QHOLD : ATHN_RC8_HOLD;
	if (best == c || (now - sc->sc_rc8_lastsw < hold &&
	    (uint64_t)tb * 100 < (uint64_t)tc * (100 + ATHN_RC8_JUMP)))
		return;
	if (best > c) {
		if ((uint64_t)tb * 100 < (uint64_t)tc * (uint64_t)(100 +
		    (athn_rc_hyst < 0 ? 0 : athn_rc_hyst))) {
			sc->sc_rc8_held++;
			return;
		}
		athn_rc8_set(sc, best, "up");
	} else if ((uint64_t)tb * 100 > (uint64_t)tc * (100 + ATHN_RC8_DOWN)) {
		athn_rc8_set(sc, best, "down");
	}
}

/*
 * Stage 6b-8: an A-MPDU at the current rate (not a probe) that got no
 * block ack: two in a row = one MCS down at once.  sc_mtx held.
 */
static void
athn_rc8_aggr(athn_softc_t *sc, int slot, int rci,
    const athn_txstatus_t *ts)
{
	uint_t pr = sc->sc_txpr8[slot];
	boolean_t ba = (ts->status == 0 && (ts->flags & ATHN_TX_BA));

	sc->sc_rc8_aggrs++;
	if (ba && ts->rateindex == (pr == 1 || pr == 3 ? 2U : 1U))
		sc->sc_rc8_ser1++;
	if (pr != 0 || rci != sc->sc_rc_idx)
		return;
	if (ba) {
		sc->sc_rc8_noba = 0;
		return;
	}
	if (++sc->sc_rc8_noba >= 2 && rci > athn_rc8_low(sc)) {
		sc->sc_rc8_fastba++;
		athn_rc8_set(sc, rci - 1,
		    "fast step-down: 2 A-MPDUs without a block ack");
	}
}

/*
 * Stage 6b-2: one data frame finished.  ts.rateindex is the series it
 * ended on; "needed a retry" = not sent OK on the first try at the
 * chosen rate.  6b-7b: or an A-MPDU of nf subframes, nok of them acked.
 * sc_mtx held.
 */
static void
athn_rc_feedback(athn_softc_t *sc, int slot, const athn_txstatus_t *ts,
    uint_t nf, uint_t nok)
{
	int rci = sc->sc_txrc[slot];
	uint_t ri = ts->rateindex;
	boolean_t retry;
	uint8_t r;
	int k;

	if (rci < 0 || !sc->sc_rc_on)
		return;
	if (athn_rc_tp)
		athn_rc_tp_count(sc, slot, ts, nf, nok);	/* 6b-6 */
	if (ATHN_RC8_ON() && nf > 1)
		athn_rc8_aggr(sc, slot, rci, ts);		/* 6b-8 */
	retry = (nok == 0 || ri != 0 || ts->longretry != 0);
	if (nok > 0 && ri < 4) {
		r = sc->sc_txser[slot][ri];
		for (k = 0; k < sc->sc_rc_n; k++)
			if (sc->sc_rc_rate[k] == r) {
				sc->sc_rc_ok[k] += nok;
				if (!retry)
					sc->sc_rc_first[k] += nok;
				break;
			}
	}
	sc->sc_rc_fail += nf - nok;
	if (rci == sc->sc_rc_idx) {	/* only frames sent at today's rate */
		sc->sc_rc_txcnt++;
		if (retry)
			sc->sc_rc_retrycnt++;
	}
	if (ddi_get_lbolt() - sc->sc_rc_last >=
	    drv_usectohz((ATHN_RC8_ON() ? ATHN_RC8_MS : ATHN_RC_MS) * 1000)) {
		sc->sc_rc_last = ddi_get_lbolt();
		if (ATHN_RC8_ON())
			athn_rc8_choose(sc);		/* 6b-8 */
		else if (athn_rc_tp)
			athn_rc_choose_tp(sc);		/* 6b-6 */
		else
			athn_rc_choose(sc);
	}
}

/* Stage 6b-7a: AP's minimum A-MPDU start spacing (HT params bits 2-4) */
static const char *
athn_density_str(uint_t d)
{
	static const char *const s[8] = {
		"no", "1/4 us", "1/2 us", "1 us", "2 us", "4 us", "8 us", "16 us"
	};

	return (s[d & 7]);
}

/*
 * Stage 6b-2: on reaching RUN: set up AMRR for the AP's rates and log
 * them.  sc_oplock held (sc_mtx taken here).
 */
static void
athn_rc_start(athn_softc_t *sc, struct ieee80211_node *in)
{
	const struct ieee80211_rateset *rs = &in->in_rates;
	const struct ieee80211_htrateset *hrs = &in->in_htrates;
	boolean_t ht = (sc->sc_ht_caps && (in->in_flags & IEEE80211_NODE_HT) &&
	    hrs->rs_nrates > 0);
	boolean_t sgi, w40;
	char buf[256], r[16], rc8[160];
	size_t n = 0;
	int k;

	if (!sc->sc_mtx_init)
		return;
	(void) snprintf(rc8, sizeof (rc8), "rate choice per subframe "
	    "(athn_rc_ampdu 1, series %d, hysteresis %d%%, start_hi %d, "
	    "single probe every %d)", athn_rc_series, athn_rc_hyst,
	    athn_rc_start_hi, athn_rc_sprobe);
	/*
	 * Stage 6b-3: HT association?  Refuse the AP's A-MPDU (block ack)
	 * requests unless athn_ht_ampdu_rx: net80211 accepts an ADDBA
	 * request only while the node has NODE_AMPDU_RX.
	 */
	if (ht && !athn_ht_ampdu_rx)
		in->in_flags &= ~IEEE80211_NODE_AMPDU_RX;
	/*
	 * 6b-14: 40 MHz rates when the chip is on 40 MHz for this BSS and
	 * the AP's association response still says 40 MHz
	 */
	w40 = (ht && sc->sc_ext != 0 && sc->sc_ht40_want == sc->sc_ext &&
	    (in->in_htcap & IEEE80211_HTCAP_CHWIDTH40));
	/* 6b-4: short GI when both sides have it on 20 MHz (6b-14: 40) */
	sgi = (ht && athn_ht_sgi && (w40 ? ((sc->sc_ic.ic_htcaps &
	    IEEE80211_HTCAP_SHORTGI40) &&
	    (in->in_htcap & IEEE80211_HTCAP_SHORTGI40)) :
	    ((sc->sc_ic.ic_htcaps & IEEE80211_HTCAP_SHORTGI20) &&
	    (in->in_htcap & IEEE80211_HTCAP_SHORTGI20))));
	if (ht) {
		uint_t nm = 0;

		for (k = 0; k < hrs->rs_nrates && n < sizeof (buf); k++) {
			n += snprintf(buf + n, sizeof (buf) - n, " %u",
			    hrs->rs_rates[k] & IEEE80211_RATE_VAL);
			nm++;
		}
		ATHN_DBG(sc->sc_dip, "HT20: AP is HT (HT caps 0x%04x, "
		    "params 0x%02x, opmode %u, ch width %u); %u MCS:%s; "
		    "A-MPDU receive %s (athn_ht_ampdu_rx %d)", in->in_htcap,
		    in->in_htparam, in->in_htopmode, in->in_chw, nm, buf,
		    (in->in_flags & IEEE80211_NODE_AMPDU_RX) ? "accepted" :
		    "refused", athn_ht_ampdu_rx);
		n = 0;
		sc->sc_ht_nmcs = nm;
		ATHN_DBG(sc->sc_dip, "HT40: chip on %s, AP's "
		    "association HT caps %s 40 MHz; data rates on %s (athn_ht40 "
		    "%d)", sc->sc_ext > 0 ? "40 MHz (extension above)" :
		    sc->sc_ext < 0 ? "40 MHz (extension below)" : "20 MHz",
		    (in->in_htcap & IEEE80211_HTCAP_CHWIDTH40) ? "have" :
		    "lack", w40 ? "40 MHz" : "20 MHz", athn_ht40);
		ATHN_DBG(sc->sc_dip, "HT20: short GI %s (athn_ht_sgi "
		    "%d, AP %s it); A-MPDU receive: largest asked %u KB "
		    "(athn_ht_ampdu_len %d), LP RX buffers %d, BARs %s, stuck "
		    "queue flush after %d ms", sgi ? "ON" : "off", athn_ht_sgi,
		    (in->in_htcap & (w40 ? IEEE80211_HTCAP_SHORTGI40 :
		    IEEE80211_HTCAP_SHORTGI20)) ? "has" : "lacks", 8U << (athn_ht_ampdu_len & 3), athn_ht_ampdu_len,
		    sc->sc_rxq[ATHN_RXQ_LP].q_nbuf, sc->sc_ampdu_on ?
		    "passed to net80211" : "not received",
		    athn_ampdu_flush_ms);
		ATHN_DBG(sc->sc_dip, "HT20: A-MPDU transmit: block "
		    "ack sessions %s (athn_ht_ampdu_tx %d); the AP takes "
		    "A-MPDUs up to %u KB with %s spacing (HT params 0x%02x); "
		    "%s (athn_ampdu_max %d, depth %d, queue %d, probe every "
		    "%d A-MPDUs); frames not acked sent again up to %d times "
		    "(athn_ampdu_retry)", (athn_ht_ampdu_tx &&
		    sc->sc_batx_hooked) ? "will be asked for" : "OFF",
		    athn_ht_ampdu_tx,
		    8U << (in->in_htparam & IEEE80211_HTCAP_MAXRXAMPDU),
		    athn_density_str((in->in_htparam &
		    IEEE80211_HTCAP_MPDUDENSITY) >> IEEE80211_HTCAP_MPDUDENSITY_S),
		    in->in_htparam, athn_ampdu_max > 1 ?
		    "frames of a TID in a session go as A-MPDUs" :
		    "frames still sent one by one", athn_ampdu_max,
		    athn_ampdu_depth, athn_ampdu_qmax, athn_ampdu_probe,
		    athn_ampdu_retry);
	} else if (sc->sc_ht_caps) {
		ATHN_DBG(sc->sc_dip, "HT20: AP did not agree to HT "
		    "(node flags 0x%x, %d MCS); legacy rates",
		    in->in_flags, hrs->rs_nrates);
	}
	mutex_enter(&sc->sc_mtx);
	if (ht) {	/* 6b-7b: AP's A-MPDU length and spacing (ath9k units) */
		static const uint8_t dus[8] = { 0, 1, 1, 1, 2, 4, 8, 16 };

		sc->sc_aggr_maxlen = (8192U << (in->in_htparam &
		    IEEE80211_HTCAP_MAXRXAMPDU)) - 1;
		sc->sc_aggr_dens = dus[(in->in_htparam &
		    IEEE80211_HTCAP_MPDUDENSITY) >> IEEE80211_HTCAP_MPDUDENSITY_S];
	}
	sc->sc_aggr_pctr = 0;
	sc->sc_ht_on = ht;
	sc->sc_ht_last = ht;		/* 6b-4: kept after leaving RUN */
	sc->sc_ht_sgi = sgi;
	sc->sc_ht_w40 = w40;		/* 6b-14 */
	sc->sc_rx_seq_ok = 0;
	athn_rc_init(sc, rs, ht ? hrs : NULL);
	mutex_exit(&sc->sc_mtx);
	buf[0] = '\0';
	for (k = 0; k < sc->sc_rc_n && n < sizeof (buf); k++) {
		athn_rc_str(sc->sc_rc_rate[k], r, sizeof (r));
		n += snprintf(buf + n, sizeof (buf) - n, " %s", r);
	}
	if (sc->sc_rc_n > 0)
		athn_rc_str(sc->sc_rc_rate[sc->sc_rc_idx], r, sizeof (r));
	else
		(void) snprintf(r, sizeof (r), "-");
	ATHN_DBG(sc->sc_dip, "rate control: %s; %d rates shared with "
	    "the AP (Mb/s):%s; starting at %s Mb/s",
	    !athn_amrr ? "OFF (athn_amrr 0, fixed CCK series)" : ATHN_RC8_ON() ?
	    rc8 : athn_rc_tp ? "throughput choice on (athn_rc_tp 1)" :
	    "AMRR on (athn_rc_tp 0)", sc->sc_rc_n, buf, r);
	if (ht && !athn_amrr)
		ATHN_DBG(sc->sc_dip, "HT20: athn_amrr 0, so data goes "
		    "out at the fixed legacy series");
}

/* Stage 6b-2: per-rate summary for "link stopped".  sc_mtx held. */
static void
athn_rc_report(athn_softc_t *sc)
{
	char buf[800], rs[16];
	size_t n = 0;
	int k;

	buf[0] = '\0';
	for (k = 0; k < sc->sc_rc_n && n < sizeof (buf); k++) {
		if (sc->sc_rc_ok[k] == 0)
			continue;
		athn_rc_str(sc->sc_rc_rate[k], rs, sizeof (rs));
		n += snprintf(buf + n, sizeof (buf) - n, " %s:%u/%u", rs,
		    sc->sc_rc_ok[k], sc->sc_rc_first[k]);
	}
	if (sc->sc_rc_n > 0)
		athn_rc_str(sc->sc_rc_rate[sc->sc_rc_idx], rs, sizeof (rs));
	else
		(void) snprintf(rs, sizeof (rs), "-");
	ATHN_DBG(sc->sc_dip, "link stopped: rate control (athn_amrr "
	    "%d, max %d): last rate %s Mb/s, %u steps up, %u down; data "
	    "frames sent OK per rate (Mb/s:total/first try):%s; %u failed",
	    athn_amrr, athn_rate_max, rs, sc->sc_rc_up, sc->sc_rc_down,
	    n > 0 ? buf : " none", sc->sc_rc_fail);
	/* 6b-6: tries / OK / smoothed success per rate; intervals at each */
	n = 0;
	buf[0] = '\0';
	for (k = 0; k < sc->sc_rc_n && n < sizeof (buf); k++) {
		if (sc->sc_rc_tatt[k] == 0)
			continue;
		athn_rc_str(sc->sc_rc_rate[k], rs, sizeof (rs));
		n += snprintf(buf + n, sizeof (buf) - n, " %s:%llu/%llu/%d%%",
		    rs, (unsigned long long)sc->sc_rc_tatt[k],
		    (unsigned long long)sc->sc_rc_tsuc[k],
		    sc->sc_rc_prob[k] < 0 ? -1 : sc->sc_rc_prob[k] / 10);
	}
	if (!ATHN_RC8_ON())
		ATHN_DBG(sc->sc_dip, "link stopped: throughput rate choice "
		    "(athn_rc_tp %d, probe every %d): %u probe frames; per "
		    "rate (Mb/s:tries/OK/smoothed %% OK):%s", athn_rc_tp,
		    athn_rc_probe, sc->sc_rc_probes, n > 0 ? buf : " none");
	if (ATHN_RC8_ON()) {				/* 6b-8 */
		n = 0;
		buf[0] = '\0';
		for (k = 0; k < sc->sc_rc_n && n < sizeof (buf); k++) {
			if (sc->sc_rc_tatt[k] == 0)
				continue;
			athn_rc_str(sc->sc_rc_rate[k], rs, sizeof (rs));
			n += snprintf(buf + n, sizeof (buf) - n,
			    " %s:%llu/%llu/%d%%/%u/%llu/%llu", rs,
			    (unsigned long long)sc->sc_rc_tatt[k],
			    (unsigned long long)sc->sc_rc_tsuc[k],
			    sc->sc_rc_prob[k] < 0 ? -1 :
			    sc->sc_rc_prob[k] / 10,
			    athn_rc8_tput(sc, k) / 1000,
			    (unsigned long long)sc->sc_rc9_s1att[k],
			    (unsigned long long)sc->sc_rc9_s1suc[k]);
		}
		ATHN_DBG(sc->sc_dip, "link stopped: per-subframe rate choice "
		    "(athn_rc_ampdu %d, series %d, hysteresis %d%%): per rate "
		    "(Mb/s: subframes sent/acked/smoothed %%/est Mb/s/single "
		    "frames sent/acked):%s",
		    athn_rc_ampdu, athn_rc_series, athn_rc_hyst,
		    n > 0 ? buf : " none");
		ATHN_DBG(sc->sc_dip, "link stopped: per-subframe rate choice: "
		    "switches up %u, down %u (fast step-downs %u: under 50%% "
		    "acked %u, no block ack twice %u; waited for %d subframes "
		    "%u times); held back by hysteresis %u; up-step refused "
		    "(rate under 50%%) in %u intervals; probe A-MPDUs %u up, "
		    "%u down (cut at a frame sent again %u); single probes in "
		    "a session %u up, %u down (athn_rc_sprobe %d); series 1 "
		    "used %u times in %u A-MPDUs; average %u.%u subframes of "
		    "%u bytes; %u single probes outside a session",
		    sc->sc_rc_up, sc->sc_rc_down, sc->sc_rc8_fast50 +
		    sc->sc_rc8_fastba, sc->sc_rc8_fast50, sc->sc_rc8_fastba,
		    ATHN_RC9_FAST, sc->sc_rc9_fwait,
		    sc->sc_rc8_held, sc->sc_rc9_low50, sc->sc_rc8_pu,
		    sc->sc_rc8_pd, sc->sc_rc8_pstop, sc->sc_rc9_spu,
		    sc->sc_rc9_spd, athn_rc_sprobe, sc->sc_rc8_ser1,
		    sc->sc_rc8_aggrs,
		    sc->sc_rc8_nsub / 16, (sc->sc_rc8_nsub % 16) * 10 / 16,
		    sc->sc_rc8_len, sc->sc_rc_probes);
	}
	n = 0;
	buf[0] = '\0';
	for (k = 0; k < sc->sc_rc_n && n < sizeof (buf); k++) {
		if (sc->sc_rc_iv[k] == 0)
			continue;
		athn_rc_str(sc->sc_rc_rate[k], rs, sizeof (rs));
		n += snprintf(buf + n, sizeof (buf) - n, " %s:%u", rs,
		    sc->sc_rc_iv[k]);
	}
	ATHN_DBG(sc->sc_dip, "link stopped: rate choice %s: "
	    "half-seconds with traffic spent at each rate:%s",
	    ATHN_RC8_ON() ? "per subframe" : "throughput", n > 0 ? buf : " none");
	ATHN_DBG(sc->sc_dip, "link stopped: HT20 (athn_ht %d, "
	    "mcs_max %d, ampdu_rx %d): last association %s; %u step-downs "
	    "held back (under %d frames); TX data frames with header pad %u; "
	    "RX data to us at MCS %u (highest MCS %d), in an A-MPDU %u, "
	    "repeats dropped %u", athn_ht, athn_ht_mcs_max, athn_ht_ampdu_rx,
	    sc->sc_ht_last ? (sc->sc_ht_w40 ? (sc->sc_ht_sgi ?
	    "HT40, short GI" : "HT40") : (sc->sc_ht_sgi ? "HT, short GI" :
	    "HT")) : "legacy", sc->sc_rc_nodown,
	    athn_rc_min_down, sc->sc_tx_padded, sc->sc_rx_ht,
	    sc->sc_rx_ht_max, sc->sc_rx_aggr, sc->sc_rx_dupdrop);
	ATHN_DBG(sc->sc_dip, "link stopped: HT40 (athn_ht40 "
	    "%d): joins on 40 MHz %u; data frames received on 40 MHz %u",
	    athn_ht40, sc->sc_ht40_joins, sc->sc_rx_ht40);
	ATHN_DBG(sc->sc_dip, "link stopped: A-MPDU receive (athn_ht_"
	    "ampdu_rx %d, flush %d ms): %u sessions opened, %u closed; BARs to "
	    "us %u (%u for an open session); stuck queues flushed %u (%u "
	    "frames); most frames held at once %u; freed at link stop %u; "
	    "group QoS frames past the reorder queue %u", athn_ht_ampdu_rx,
	    athn_ampdu_flush_ms, sc->sc_ba_sessions, sc->sc_ba_ended,
	    sc->sc_rx_bar, sc->sc_rx_bar_used, sc->sc_ba_flushes,
	    sc->sc_ba_flushed, sc->sc_ba_maxq, sc->sc_ba_purged,
	    sc->sc_rx_grpqos);
	ATHN_DBG(sc->sc_dip, "link stopped: A-MPDU transmit requests "
	    "(athn_ht_ampdu_tx %d): %u ADDBA requests, %u accepted, %u "
	    "refused, %u sessions ended; data frames sent in a session %u (%u "
	    "failed, %u lost at a reset); BARs sent %u (%u answered, %u not)",
	    athn_ht_ampdu_tx, sc->sc_batx_req, sc->sc_batx_ok, sc->sc_batx_nak,
	    sc->sc_batx_end, sc->sc_batx_frames, sc->sc_batx_fail,
	    sc->sc_bar_lost, sc->sc_bar_sent, sc->sc_bar_ok, sc->sc_bar_fail);
	ATHN_DBG(sc->sc_dip, "link stopped: A-MPDU transmit queues "
	    "(athn_ampdu_max %d, depth %d, queue %d, probe every %d): %u "
	    "A-MPDUs, %u subframes (average %u.%u, most %u, largest %u "
	    "bytes; 2-7: %u, 8-15: %u, 16-23: %u, 24-31: %u, 32+: %u); %u "
	    "sent alone from a TID queue (%u probes, %u behind the window); "
	    "block acks: %u with a bitmap, %u sent but no bitmap, %u not "
	    "sent (retries exceeded); %u all acked, %u none; subframes %u "
	    "acked, %u not (%u outside the bitmap); %u long retries; "
	    "underruns %u", athn_ampdu_max, athn_ampdu_depth,
	    athn_ampdu_qmax, athn_ampdu_probe, sc->sc_ag_n, sc->sc_ag_sub,
	    sc->sc_ag_n ? sc->sc_ag_sub / sc->sc_ag_n : 0,
	    sc->sc_ag_n ? (sc->sc_ag_sub * 10 / sc->sc_ag_n) % 10 : 0,
	    sc->sc_ag_max, sc->sc_ag_maxlen, sc->sc_ag_hist[0],
	    sc->sc_ag_hist[1], sc->sc_ag_hist[2], sc->sc_ag_hist[3],
	    sc->sc_ag_hist[4], sc->sc_ag_single, sc->sc_ag_probe,
	    sc->sc_ag_behind, sc->sc_ag_ba, sc->sc_ag_noba, sc->sc_ag_xretry,
	    sc->sc_ag_allok, sc->sc_ag_none, sc->sc_ag_okfrm, sc->sc_ag_badfrm,
	    sc->sc_ag_outside, sc->sc_ag_retries, sc->sc_ag_underrun);
	ATHN_DBG(sc->sc_dip, "link stopped: A-MPDU transmit queues: "
	    "an A-MPDU ended at the window %u times, the length limit %u, "
	    "athn_ampdu_max %u, an empty queue %u; head waited for the "
	    "window %u times; most frames queued %u; at session end %u sent "
	    "plain, %u dropped; still queued %u", sc->sc_ag_stop_win,
	    sc->sc_ag_stop_len, sc->sc_ag_stop_cnt, sc->sc_ag_stop_empty,
	    sc->sc_ag_wait, sc->sc_ag_qmax, sc->sc_ag_flush_sent,
	    sc->sc_ag_flush_drop, sc->sc_aq_total);
	ATHN_DBG(sc->sc_dip, "link stopped: A-MPDU transmit sending "
	    "(athn_tx_refill %d, kick_intr %d, lowat %d): ended on an empty "
	    "queue with the MAC layer waiting %u; at the window with its start "
	    "in flight %u (being sent again %u); head waits %u (for a frame "
	    "being sent again %u), %u ms in all, longest %u us (seq %u, %u "
	    "failed sends); MAC layer told %u times (%u from the hardware "
	    "interrupt), held for room %u, no room when it sent %u; refused: "
	    "queue full %u, buffers %u, in flight %u", athn_tx_refill,
	    athn_tx_kick_intr, athn_tx_lowat, sc->sc_ag_empty_macw,
	    sc->sc_ag_win_fly, sc->sc_ag_win_rq, sc->sc_wh_n, sc->sc_wh_rq,
	    (uint_t)(sc->sc_wh_us_sum / 1000), sc->sc_wh_us_max,
	    sc->sc_wh_long_seq, sc->sc_wh_long_try, sc->sc_kick_n,
	    sc->sc_kick_intr, sc->sc_kick_held, sc->sc_kick_noroom,
	    sc->sc_full_q, sc->sc_full_buf, sc->sc_full_fly);
	ATHN_DBG(sc->sc_dip, "link stopped: A-MPDU transmit retries "
	    "(athn_ampdu_retry %d, athn_ampdu_before %d): frames sent again %u (after try 1: %u, "
	    "2-3: %u, 4+: %u; singles %u; put back at a reset %u; sent "
	    "again alone %u); given up after all tries %u, dropped as the "
	    "session was gone %u; before the bitmap start %u (%s); copies "
	    "of the stale buffer %u (%u failed, no buffer); BARs held for a "
	    "lower frame %u", athn_ampdu_retry, athn_ampdu_before,
	    sc->sc_rt_try[0] +
	    sc->sc_rt_try[1] + sc->sc_rt_try[2], sc->sc_rt_try[0],
	    sc->sc_rt_try[1], sc->sc_rt_try[2], sc->sc_rt_single,
	    sc->sc_rt_reset, sc->sc_rt_resend1, sc->sc_rt_given,
	    sc->sc_rt_nosess, sc->sc_ag_before, athn_ampdu_before ?
	    "counted acked" : "sent again", sc->sc_rt_clone,
	    sc->sc_rt_clonefail, sc->sc_rt_barheld);
}

/*
 * 802.11 header length of a data frame (as ath9k's ieee80211_hdrlen()):
 * 24, +6 with four addresses, +2 QoS, +4 HT control (QoS with Order).
 */
static uint_t
athn_hdrlen(const uint8_t *f)
{
	uint_t hdr = 24;

	if ((f[1] & 0x03) == 0x03)		/* ToDS and FromDS */
		hdr += 6;
	if (f[0] & 0x80) {			/* QoS data */
		hdr += 2;
		if (f[1] & 0x80)		/* order: HT control */
			hdr += 4;
	}
	return (hdr);
}

/* Stage 6b-7b: free TX buffers; sc_mtx held */
static uint_t
athn_tx_nfree(athn_softc_t *sc)
{
	uint_t n = 0;
	int slot;

	for (slot = 0; slot < ATHN_TXBUF_N; slot++)
		if (!sc->sc_txbusy[slot])
			n++;
	return (n);
}

/* Stage 6b-7b: athn_ampdu_qmax within 16 .. ATHN_AQ_N */
static uint_t
athn_aq_max(void)
{
	return (athn_ampdu_qmax < 16 ? 16 : athn_ampdu_qmax > 128 ?
	    128 : (uint_t)athn_ampdu_qmax);
}

/*
 * Find a free TX slot; sc_mtx held.  Frames sent straight away: at most
 * athn_tx_max units in flight besides those from the TID queues.  6b-7b:
 * a frame for a TID queue (aq): the queue has room and a few buffers
 * stay free for the rest.
 */
static int
athn_tx_slot(athn_softc_t *sc, boolean_t aq)
{
	int slot;

	int max = ATHN_TXFIFO_DEPTH;		/* 6b-4: one per entry */

	if (athn_tx_chain)			/* 6b-5: chains */
		max = athn_tx_max < ATHN_TXFIFO_DEPTH ? ATHN_TXFIFO_DEPTH :
		    (athn_tx_max > ATHN_TXBUF_N - 2 ? ATHN_TXBUF_N - 2 :
		    athn_tx_max);
	if (aq) {
		if (sc->sc_aq_total >= athn_aq_max() + 8 ||
		    athn_tx_nfree(sc) <= ATHN_TXBUF_RESV / 2)
			return (-1);
	} else if (sc->sc_txf_n - sc->sc_aggr_hwq >= (uint_t)max) {
		return (-1);
	}
	for (slot = 0; slot < ATHN_TXBUF_N; slot++)
		if (!sc->sc_txbusy[slot])
			return (slot);
	return (-1);
}

/*
 * Stage 6b-7b: room for one more frame before it is built?  Data: room
 * to send it straight away and, in case it ends up in a TID queue, room
 * there too.  sc_mtx held.
 */
static boolean_t
athn_tx_room(athn_softc_t *sc, boolean_t data)
{
	if (athn_tx_slot(sc, B_FALSE) < 0)
		return (B_FALSE);
	if (data && (sc->sc_aq_total >= athn_aq_max() ||
	    athn_tx_nfree(sc) <= ATHN_TXBUF_RESV))
		return (B_FALSE);
	return (B_TRUE);
}

/*
 * Stage 6b-15: room for athn_tx_lowat more data frames (at most half the
 * TID queue limit), or for one when nothing is in flight (no completion
 * would come to look again).  sc_mtx held.
 */
static boolean_t
athn_tx_lowroom(athn_softc_t *sc)
{
	uint_t lw = athn_tx_lowat < 1 ? 1 : (uint_t)athn_tx_lowat;

	if (lw > athn_aq_max() / 2)
		lw = athn_aq_max() / 2;
	if (!athn_tx_room(sc, B_TRUE))
		return (B_FALSE);
	if (sc->sc_txf_n == 0)
		return (B_TRUE);
	return (sc->sc_aq_total + lw <= athn_aq_max() &&
	    athn_tx_nfree(sc) > ATHN_TXBUF_RESV + lw);
}

/*
 * Let the MAC layer send again: from the soft interrupt, or (6b-15) the
 * hardware interrupt after sc_mtx is dropped; never from mc_tx.
 * B_TRUE: it was told.
 */
static boolean_t
athn_tx_kick(athn_softc_t *sc, boolean_t hw)
{
	boolean_t kick;

	mutex_enter(&sc->sc_mtx);
	kick = sc->sc_tx_kick;
	sc->sc_tx_kick = B_FALSE;
	sc->sc_kick_now = B_FALSE;
	if (kick) {					/* 6b-15 */
		sc->sc_kick_n++;
		if (hw)
			sc->sc_kick_intr++;
		sc->sc_kick_fresh = B_TRUE;
	}
	if (kick && sc->sc_tx_wait0 != 0) {		/* 6b-5 */
		uint_t us = (uint_t)((gethrtime() - sc->sc_tx_wait0) / 1000);

		sc->sc_tx_wait_sum += us;
		sc->sc_tx_wait_n++;
		if (us > sc->sc_tx_wait_max)
			sc->sc_tx_wait_max = us;
		sc->sc_tx_wait0 = 0;
	}
	mutex_exit(&sc->sc_mtx);
	if (kick && sc->sc_mac_reg)
		mac_tx_update(sc->sc_ic.ic_mach);
	return (kick);
}

/*
 * Stage 6b-7b: A-MPDU transmit, after ath9k's xmit.c.  A data frame of a
 * TID with a running block-ack session is built and encrypted by
 * athn_send() as before (descriptor for sending it alone included), but
 * waits in the TID's queue (sequence order).  athn_aggr_sched(), run
 * after each send and each completion, keeps athn_ampdu_depth units from
 * the queues in the hardware (ath9k ATH_AGGR_MIN_QDEPTH), so the queue
 * fills while they are in the air; athn_aggr_form() then takes frames
 * from the head into one A-MPDU (ath_tx_form_aggr()) and rewrites their
 * descriptors as subframes.  sc_mtx held throughout.
 */

/* Put a frame into a TID queue, in sequence number order */
static void
athn_aq_put(athn_softc_t *sc, int tid, int slot)
{
	uint_t n = sc->sc_aq_n[tid], h = sc->sc_aq_head[tid], k;
	uint16_t seq = sc->sc_txseq[slot];

	/* frames come in order; one handed over late moves forward */
	for (k = n; k > 0; k--) {
		int prev = sc->sc_aq[tid][(h + k - 1) % ATHN_AQ_N];

		if (((seq - sc->sc_txseq[prev]) & 0xfff) < 2048)
			break;
		sc->sc_aq[tid][(h + k) % ATHN_AQ_N] = (int16_t)prev;
	}
	sc->sc_aq[tid][(h + k) % ATHN_AQ_N] = (int16_t)slot;
	sc->sc_aq_n[tid]++;
	sc->sc_aq_total++;
	if (sc->sc_aq_total > sc->sc_ag_qmax)
		sc->sc_ag_qmax = sc->sc_aq_total;
}

static void athn_aggr_desc(athn_softc_t *, int, athn_txdesc_t *);

/*
 * Stage 6b-7c: a frame sent again alone: its descriptor may be a
 * subframe's or carry a link from a chain, so write a single frame's
 * afresh (the usual series, no probe).
 */
static void
athn_aq_desc1(athn_softc_t *sc, int slot)
{
	athn_txdesc_t d;
	int rci;

	bzero(&d, sizeof (d));
	rci = athn_pick_rates(sc, NULL, B_FALSE, B_TRUE, &d,
	    ATHN_PICK_NOPROBE, NULL);
	athn_aggr_desc(sc, slot, &d);
	sc->sc_txrc[slot] = (int8_t)rci;
	sc->sc_txpr8[slot] = 0;				/* 6b-8 */
	sc->sc_txnext[slot] = -1;
	sc->sc_txnsub[slot] = 1;
	sc->sc_rt_resend1++;
}

/*
 * Stage 6b-15: failed sends of a TID's frame with this sequence number,
 * queued or in flight (0 when none is found).  sc_mtx held.
 */
static uint_t
athn_aq_tries(athn_softc_t *sc, int tid, uint16_t seq)
{
	uint_t k;
	int s;

	for (k = 0; k < sc->sc_aq_n[tid]; k++) {
		s = sc->sc_aq[tid][(sc->sc_aq_head[tid] + k) % ATHN_AQ_N];
		if (sc->sc_txseq[s] == seq)
			return (sc->sc_txswtry[s]);
	}
	for (k = 0; k < sc->sc_txf_n; k++) {
		int u = sc->sc_txfifo[(sc->sc_txf_head + k) % ATHN_TXBUF_N];

		if (!sc->sc_txaq[u] || sc->sc_txtid[u] != tid)
			continue;
		for (s = u; s >= 0; s = sc->sc_txnext[s])
			if (sc->sc_txseq[s] == seq)
				return (sc->sc_txswtry[s]);
	}
	return (0);
}

/*
 * Stage 6b-15: a TID's head starts waiting for the window, held by the
 * frame wseq (the TID's lowest unfinished one, in flight) ...
 */
static void
athn_wh_start(athn_softc_t *sc, int tid, uint16_t wseq)
{
	if (sc->sc_wh_on & (1 << tid))
		return;
	sc->sc_wh_on |= (uint8_t)(1 << tid);
	sc->sc_wh_t0[tid] = gethrtime();
	sc->sc_wh_seq[tid] = wseq;
	sc->sc_wh_try[tid] = (uint8_t)athn_aq_tries(sc, tid, wseq);
	sc->sc_wh_n++;
	if (sc->sc_wh_try[tid] > 0)
		sc->sc_wh_rq++;
}

/* ... and stops waiting (or its queue is emptied) */
static void
athn_wh_end(athn_softc_t *sc, int tid)
{
	uint_t us = (uint_t)((gethrtime() - sc->sc_wh_t0[tid]) / 1000);

	sc->sc_wh_on &= (uint8_t)~(1 << tid);
	sc->sc_wh_us_sum += us;
	if (us > sc->sc_wh_us_max) {
		sc->sc_wh_us_max = us;
		sc->sc_wh_long_seq = sc->sc_wh_seq[tid];
		sc->sc_wh_long_try = sc->sc_wh_try[tid];
	}
}

/* Take the frame at the head of a TID queue */
static int
athn_aq_get(athn_softc_t *sc, int tid)
{
	int slot = sc->sc_aq[tid][sc->sc_aq_head[tid]];

	sc->sc_aq_head[tid] = (sc->sc_aq_head[tid] + 1) % ATHN_AQ_N;
	sc->sc_aq_n[tid]--;
	sc->sc_aq_total--;
	return (slot);
}

/*
 * Empty a TID queue when its session is gone: send the frames plain (no
 * session, no BAR) when the queue is usable, else drop them.
 */
static void
athn_aq_flush(athn_softc_t *sc, int tid, boolean_t send)
{
	if (sc->sc_wh_on & (1 << tid))			/* 6b-15 */
		athn_wh_end(sc, tid);
	while (sc->sc_aq_n[tid] > 0) {
		int slot = athn_aq_get(sc, tid);

		if (send && sc->sc_tx_on && sc->sc_intr_on) {
			if (sc->sc_txswtry[slot] > 0)		/* 6b-7c */
				athn_aq_desc1(sc, slot);
			sc->sc_txtid[slot] = -1;
			sc->sc_txaq[slot] = B_FALSE;
			athn_tx_submit(sc, slot, slot);
			sc->sc_ag_flush_sent++;
		} else {
			sc->sc_txbusy[slot] = B_FALSE;
			sc->sc_ag_flush_drop++;
			sc->sc_txst.dropped++;
		}
	}
	if (sc->sc_tx_need_update) {
		sc->sc_tx_need_update = B_FALSE;
		sc->sc_tx_kick = B_TRUE;
		if (sc->sc_softint_ok)
			(void) ddi_intr_trigger_softint(sc->sc_softint, NULL);
	}
}

/* All TID queues, e.g. when the link leaves RUN */
static void
athn_aq_flush_all(athn_softc_t *sc, boolean_t send)
{
	int tid;

	sc->sc_aggr_run = 0;
	for (tid = 0; tid < 8; tid++)
		athn_aq_flush(sc, tid, send);
}

/*
 * Rate series for an A-MPDU (all subframes share it): the current rate
 * (3 tries) and up to two below it (2 each), MCS only (an A-MPDU can't
 * go at a legacy rate, so no 1 Mb/s fallback; ath9k aggregates nothing
 * with a legacy series either).  Rate index, or -1 when not HT now.
 */
static int
athn_aggr_rates(athn_softc_t *sc, athn_txdesc_t *d)
{
	int idx = sc->sc_rc_idx, j, s = 0;

	if (!sc->sc_rc_on || !sc->sc_ht_on || idx < 0 || idx >= sc->sc_rc_n ||
	    !(sc->sc_rc_rate[idx] & ATHN_RC_HT))
		return (-1);
	athn_series(d, s++, sc->sc_rc_rate[idx], 3);
	for (j = idx - 1; j >= 0 && j >= idx - 2; j--) {
		if (!(sc->sc_rc_rate[j] & ATHN_RC_HT))
			break;
		athn_series(d, s++, sc->sc_rc_rate[j], 2);
	}
	sc->sc_tx_kbps = athn_rc_kbps(sc->sc_rc_rate[idx]);
	return (idx);
}

/*
 * ath_compute_num_delims(): pad delimiters after a subframe of frmlen
 * bytes (FCS in): the chip wants 256 bytes per subframe at least, and
 * the AP's minimum start spacing at the first series' rate (software
 * encryption here, so no ATH_AGGR_ENCRYPTDELIM; the first-subframe rule
 * is for chips before the AR9580).
 */
static uint_t
athn_aggr_ndelim(athn_softc_t *sc, uint8_t code, uint_t frmlen)
{
	/* xmit.c bits_per_symbol[][0] and (6b-14) [][1] for 40 MHz */
	static const uint16_t bps20[8] = {
		26, 52, 78, 104, 156, 208, 234, 260
	};
	static const uint16_t bps40[8] = {
		54, 108, 162, 216, 324, 432, 486, 540
	};
	uint_t nd = frmlen >= 256 ? 0 : (256 - frmlen + 3) / 4;
	uint_t us = sc->sc_aggr_dens, mcs = ATHN_RC_MCS(code), nsym, minlen;

	if (us == 0)
		return (nd);
	nsym = (code & ATHN_RC_SGI) ? (us * 5 - 4) / 18 : us >> 2;
	if (nsym == 0)
		nsym = 1;
	minlen = nsym * ((code & ATHN_RC_W40) ? bps40 : bps20)[mcs % 8] *
	    ATHN_RC_NSS(code) / 8;
	if (frmlen < minlen && (minlen - frmlen) / 4 > nd)
		nd = (minlen - frmlen) / 4;
	return (nd);
}

/* Write a frame's descriptor afresh (series in d) and push it out */
static void
athn_aggr_desc(athn_softc_t *sc, int slot, athn_txdesc_t *d)
{
	athn_dmabuf_t *db = &sc->sc_txbuf[slot];
	int k;

	d->buf_paddr = db->db_paddr + ATHN_TXFRAME_OFF;
	d->pad = sc->sc_txpad[slot];
	d->buf_len = sc->sc_txlen[slot] + d->pad;
	d->qcu = sc->sc_txq;
	d->keyix = sc->sc_txkey[slot];			/* 6b-10 */
	d->icv = ATHN_TXICV(sc, slot);
	athn_txd_place(sc, slot);			/* 6b-11 */
	athn_ath9k_txdesc(sc->sc_ah9k, athn_txd_va(sc, slot), d);
	athn_txd_sync(sc, slot);
	for (k = 0; k < 4; k++) {
		sc->sc_txser[slot][k] = (uint8_t)d->code[k];
		sc->sc_txtries[slot][k] = (uint8_t)d->tries[k];
	}
}

/*
 * Stage 6b-8: running averages of the units formed from the TID queues
 * (1/16 new): subframes per unit (x16) and bytes per subframe on the
 * air (delimiters, pads), for athn_rc8_tput().
 */
static void
athn_rc8_avg(athn_softc_t *sc, uint_t n, uint_t len)
{
	sc->sc_rc8_nsub = (sc->sc_rc8_nsub * 15 + n * 16 + 8) / 16;
	sc->sc_rc8_len = (sc->sc_rc8_len * 15 + len + 8) / 16;
}

/*
 * Stage 6b-9: every athn_rc_sprobe'th single from a TID queue (not one
 * being sent again) is a probe: its descriptor is written afresh with
 * an A-MPDU's series for a probe up or down (athn_rc8_series()), so
 * light traffic (ping) also tries the rates around the current one.
 */
static void
athn_rc9_single(athn_softc_t *sc, int slot)
{
	athn_txdesc_t d;
	int pr, rci;

	if (!ATHN_RC8_ON() || athn_rc_sprobe <= 0 || !sc->sc_rc_on ||
	    !sc->sc_ht_on || sc->sc_txswtry[slot] != 0 ||
	    ++sc->sc_rc9_spctr < (uint_t)athn_rc_sprobe)
		return;
	sc->sc_rc9_spctr = 0;
	pr = athn_rc8_probe_dir(sc);
	/* at 90% or more, no probe down: climb (ping starts low) */
	if (pr == 2 && sc->sc_rc_prob[sc->sc_rc_idx] >= 900)
		pr = athn_rc8_probe_dir(sc);
	if (pr == 0)
		return;
	bzero(&d, sizeof (d));
	if ((rci = athn_rc8_series(sc, &d, pr)) < 0)
		return;
	athn_aggr_desc(sc, slot, &d);
	sc->sc_txrc[slot] = (int8_t)rci;
	sc->sc_txpr8[slot] = (uint8_t)pr;
	sc->sc_txnext[slot] = -1;
	sc->sc_txnsub[slot] = 1;
	if (pr != 2)
		sc->sc_rc9_spu++;
	else
		sc->sc_rc9_spd++;
}

/*
 * One unit from the head of a TID queue: an A-MPDU of frames in order
 * while each is inside the block-ack window (6b-7c: from the lowest
 * sequence number of the TID not finished, queued or in flight; no wider
 * than the AP's buffer), up to athn_ampdu_max frames, the AP's length
 * limit and 4 ms at the series' lowest rate (ath_lookup_rate()); a lone
 * frame, a probe or a frame behind the AP's window (after a BAR) go
 * alone.  B_FALSE: wait (the head is beyond the window until a unit in
 * flight finishes).
 */
static boolean_t
athn_aggr_form(athn_softc_t *sc, int tid)
{
	int slots[64];
	uint8_t nd[64];
	athn_txdesc_t d;
	int head = sc->sc_aq[tid][sc->sc_aq_head[tid]], rci = -1, i, n, maxn;
	uint16_t wstart = sc->sc_txseq[head];
	uint_t off, al = 0, bpad = 0, limit, kmin, wnd;
	boolean_t probed = B_FALSE;
	int pr8 = 0;					/* 6b-8 */

	/* 6b-7c: the window starts at the TID's lowest unfinished frame */
	(void) athn_aq_low(sc, tid, &wstart);
	wnd = sc->sc_batx_wnd[tid];
	if (wnd == 0 || wnd > 64)
		wnd = 64;
	off = (sc->sc_txseq[head] - wstart) & 0xfff;
	if (off >= wnd && off < 2048) {
		sc->sc_ag_wait++;
		athn_wh_start(sc, tid, wstart);		/* 6b-15 */
		return (B_FALSE);
	}
	if (sc->sc_wh_on & (1 << tid))			/* 6b-15 */
		athn_wh_end(sc, tid);
	maxn = athn_ampdu_max > 64 ? 64 : athn_ampdu_max;
	if (sc->sc_bar_lastv & (1 << tid)) {	/* behind the AP's window */
		if (((sc->sc_txseq[head] - sc->sc_bar_last[tid]) & 0xfff) >=
		    2048) {
			sc->sc_ag_behind++;
			maxn = 1;
		} else {
			sc->sc_bar_lastv &= ~(1 << tid);
		}
	}
	/*
	 * every athn_ampdu_probe'th A-MPDU (6b-7c; 6b-7b: unit) is followed
	 * by the head alone as a probe; never a frame being sent again
	 */
	if (!ATHN_RC8_ON() && maxn > 1 && athn_rc_tp && athn_ampdu_probe > 0 &&
	    sc->sc_rc_on && sc->sc_txswtry[head] == 0 &&
	    sc->sc_aggr_pctr >= (uint_t)athn_ampdu_probe) {
		sc->sc_aggr_pctr = 0;
		bzero(&d, sizeof (d));
		rci = athn_pick_rates(sc, NULL, B_FALSE, B_TRUE, &d,
		    ATHN_PICK_PROBE, &probed);
		if (probed) {
			athn_aggr_desc(sc, head, &d);
			sc->sc_txrc[head] = (int8_t)rci;
			sc->sc_ag_probe++;
			maxn = 1;
		}
	}
	/*
	 * 6b-8: every athn_ampdu_probe'th A-MPDU is a probe A-MPDU at the
	 * rate above or below, in turn; never with a frame being sent again
	 */
	if (ATHN_RC8_ON() && maxn > 1 && athn_ampdu_probe > 0 &&
	    sc->sc_rc_on && sc->sc_txswtry[head] == 0 &&
	    sc->sc_aq_n[tid] >= 2 &&
	    sc->sc_aggr_pctr >= (uint_t)athn_ampdu_probe)
		pr8 = athn_rc8_probe_dir(sc);
	bzero(&d, sizeof (d));
	if (maxn > 1 && (rci = ATHN_RC8_ON() ? athn_rc8_series(sc, &d, pr8) :
	    athn_aggr_rates(sc, &d)) < 0)
		maxn = 1;
	if (maxn <= 1 || sc->sc_aq_n[tid] < 2) {
		(void) athn_aq_get(sc, tid);	/* as athn_send() built it */
		if (sc->sc_txswtry[head] > 0 && !probed)	/* 6b-7c */
			athn_aq_desc1(sc, head);
		else if (maxn > 1 && !probed)
			athn_rc9_single(sc, head);		/* 6b-9 */
		athn_rc8_avg(sc, 1, sc->sc_txlen[head] + 4 +	/* 6b-8 */
		    ATHN_TXICV(sc, head));
		athn_tx_submit(sc, head, head);
		sc->sc_aggr_hwq++;
		sc->sc_ag_single++;
		if (maxn > 1) {
			sc->sc_ag_stop_empty++;
			if (sc->sc_tx_need_update)	/* 6b-15 */
				sc->sc_ag_empty_macw++;
		}
		return (B_TRUE);
	}

	/* length limit: the AP's, 64 KB, 4 ms at the slowest series rate */
	for (kmin = d.kbps[0], i = 1; i < ATHN_TX_SERIES; i++)
		if (d.tries[i] != 0 && d.kbps[i] < kmin)
			kmin = d.kbps[i];
	limit = kmin / 2;			/* bytes in 4 ms */
	if (limit > 65535)
		limit = 65535;
	if (sc->sc_aggr_maxlen != 0 && limit > sc->sc_aggr_maxlen)
		limit = sc->sc_aggr_maxlen;

	for (n = 0; (uint_t)n < sc->sc_aq_n[tid]; n++) {
		int sl = sc->sc_aq[tid][(sc->sc_aq_head[tid] + n) % ATHN_AQ_N];
		/* 6b-10: + the MIC when the chip encrypts (fi->framelen) */
		uint_t flen = sc->sc_txlen[sl] + 4 + ATHN_TXICV(sc, sl);
		uint_t delta = 4 + flen;

		if (((sc->sc_txseq[sl] - wstart) & 0xfff) >= wnd) {
			sc->sc_ag_stop_win++;
			if (wstart != sc->sc_txseq[head]) {	/* 6b-15 */
				sc->sc_ag_win_fly++;
				if (athn_aq_tries(sc, tid, wstart) > 0)
					sc->sc_ag_win_rq++;
			}
			break;
		}
		if (n >= maxn) {
			sc->sc_ag_stop_cnt++;
			break;
		}
		if (pr8 != 0 && n > 0 && sc->sc_txswtry[sl] > 0) {
			sc->sc_rc8_pstop++;		/* 6b-8 */
			break;
		}
		if (n > 0 && limit < al + bpad + delta) {
			sc->sc_ag_stop_len++;
			break;
		}
		al += bpad + delta;
		nd[n] = (uint8_t)athn_aggr_ndelim(sc, (uint8_t)d.code[0], flen);
		bpad = ((4 - (delta % 4)) % 4) + 4 * nd[n];
		slots[n] = sl;
	}
	if ((uint_t)n == sc->sc_aq_n[tid] && n < maxn) {
		sc->sc_ag_stop_empty++;
		if (sc->sc_tx_need_update)		/* 6b-15 */
			sc->sc_ag_empty_macw++;
	}
	if (n < 2) {
		(void) athn_aq_get(sc, tid);
		if (sc->sc_txswtry[head] > 0)		/* 6b-7c */
			athn_aq_desc1(sc, head);
		athn_rc8_avg(sc, 1, sc->sc_txlen[head] + 4 +	/* 6b-8 */
		    ATHN_TXICV(sc, head));
		athn_tx_submit(sc, head, head);
		sc->sc_aggr_hwq++;
		sc->sc_ag_single++;
		return (B_TRUE);
	}
	for (i = 0; i < n; i++)		/* 6b-11: links need the places */
		athn_txd_place(sc, slots[i]);
	for (i = 0; i < n; i++) {
		athn_txdesc_t ds = d;

		(void) athn_aq_get(sc, tid);
		ds.link = (i < n - 1) ? athn_txd_pa(sc, slots[i + 1]) : 0;
		ds.aggr = (i == 0) ? ATHN_AGGR_FIRST : (i == n - 1) ?
		    ATHN_AGGR_LAST : ATHN_AGGR_MIDDLE;
		ds.ndelim = nd[i];
		ds.aggr_len = al;
		athn_aggr_desc(sc, slots[i], &ds);
		sc->sc_txnext[slots[i]] = (i < n - 1) ? (int16_t)slots[i + 1] :
		    -1;
		sc->sc_txnsub[slots[i]] = 1;
	}
	sc->sc_txnsub[head] = (uint8_t)n;
	sc->sc_txrc[head] = (int8_t)rci;
	sc->sc_txpr8[head] = (uint8_t)pr8;		/* 6b-8 */
	athn_tx_submit(sc, head, slots[n - 1]);
	sc->sc_aggr_hwq++;
	athn_rc8_avg(sc, (uint_t)n, al / (uint_t)n);	/* 6b-8 */
	if (pr8 != 0) {
		sc->sc_aggr_pctr = 0;
		if (pr8 != 2)
			sc->sc_rc8_pu++;
		else
			sc->sc_rc8_pd++;
	} else {
		sc->sc_aggr_pctr++;			/* 6b-7c */
	}
	sc->sc_ag_n++;
	sc->sc_ag_sub += n;
	if ((uint_t)n > sc->sc_ag_max)
		sc->sc_ag_max = n;
	if (al > sc->sc_ag_maxlen)
		sc->sc_ag_maxlen = al;
	sc->sc_ag_hist[n < 8 ? 0 : n < 16 ? 1 : n < 24 ? 2 : n < 32 ? 3 : 4]++;
	if (sc->sc_ag_logged == 0) {
		uint32_t *w = (uint32_t *)(void *)athn_txd_va(sc, head);
		uint32_t *v = (uint32_t *)(void *)athn_txd_va(sc, slots[n - 1]);
		char r[16];

		sc->sc_ag_logged++;
		athn_rc_str((uint8_t)d.code[0], r, sizeof (r));
		ATHN_DBG(sc->sc_dip, "A-MPDU transmit: first A-MPDU: "
		    "TID %d, %d subframes, seq %u-%u, %u bytes (limit %u), "
		    "delimiters after the first %u, at %s Mb/s; first ctl11 "
		    "%08x ctl12 %08x ctl13 %08x ctl14 %08x ctl15 %08x ctl17 "
		    "%08x ctl18 %08x; last ctl11 %08x ctl12 %08x ctl17 %08x "
		    "link %08x", tid, n, sc->sc_txseq[head],
		    sc->sc_txseq[slots[n - 1]], al, limit, nd[0], r, w[11],
		    w[12], w[13], w[14], w[15], w[17], w[18], v[11], v[12],
		    v[17], v[1]);
	}
	return (B_TRUE);
}

/* Keep athn_ampdu_depth units from the TID queues in the hardware */
static void
athn_aggr_sched(athn_softc_t *sc)
{
	uint_t depth = athn_ampdu_depth < 1 ? 1 : athn_ampdu_depth > 8 ? 8 :
	    (uint_t)athn_ampdu_depth;
	int tid;

	if (sc->sc_aq_total == 0 || !sc->sc_tx_on || !sc->sc_intr_on)
		return;
	for (tid = 0; tid < 8; tid++) {
		while (sc->sc_aq_n[tid] > 0 && sc->sc_aggr_hwq < depth) {
			if (!(sc->sc_aggr_run & (1 << tid))) {
				athn_aq_flush(sc, tid, B_TRUE);
				break;
			}
			if (!athn_aggr_form(sc, tid))
				break;
		}
	}
}

static void athn_batx_check(athn_softc_t *, const uint8_t *, int);

/*
 * Stage 6b-10: net80211 adds the CCMP header (its PN) to a protected
 * data frame; who encrypts?  A key in the chip (athn_hwcrypt_rx 1, no
 * IEEE80211_KEY_SWCRYPT): with athn_hwcrypt_tx 1 the chip, at the key's
 * entry (returned; net80211 leaves the body plain and adds no MIC, the
 * chip appends it); otherwise net80211 in software as before, with
 * SWCRYPT set on the key just for this call.  ic_genlock covers that
 * (net80211 decrypts received frames under it, and the key callbacks run
 * under it), so the flag is never seen set elsewhere.  -1: software,
 * -2: failed (no key).  No athn lock held.
 */
static int
athn_tx_encap(athn_softc_t *sc, mblk_t *m)
{
	ieee80211com_t *ic = &sc->sc_ic;
	struct ieee80211_key *k = NULL;
	boolean_t lock, hwk = B_FALSE, ok;
	int e = -1;
	uint_t kid;

	if (!sc->sc_hwc)		/* 6b-9: software only */
		return (ieee80211_crypto_encap(ic, m) != NULL ? -1 : -2);
	lock = !mutex_owned(&ic->ic_genlock);
	if (lock)
		mutex_enter(&ic->ic_genlock);
	kid = ic->ic_def_txkey;
	if (kid < IEEE80211_KEY_MAX) {
		k = &ic->ic_nw_keys[kid];
		hwk = (k->wk_cipher != NULL &&
		    k->wk_cipher->ic_cipher == IEEE80211_CIPHER_AES_CCM &&
		    !(k->wk_flags & IEEE80211_KEY_SWCRYPT));
	}
	if (hwk && athn_hwcrypt_tx) {
		mutex_enter(&sc->sc_keymtx);
		if (sc->sc_hwkey[kid].hk_valid && sc->sc_key_hwok)
			e = sc->sc_hwkey[kid].hk_entry;
		mutex_exit(&sc->sc_keymtx);
	}
	if (hwk && e < 0) {
		k->wk_flags |= IEEE80211_KEY_SWCRYPT;
		ok = (ieee80211_crypto_encap(ic, m) != NULL);
		k->wk_flags &= ~IEEE80211_KEY_SWCRYPT;
	} else {
		ok = (ieee80211_crypto_encap(ic, m) != NULL);
	}
	if (lock)
		mutex_exit(&ic->ic_genlock);
	return (ok ? e : -2);
}

/*
 * net80211's ic_xmit, and the MAC transmit path for data.  Management
 * and control frames come complete from net80211; data frames come from
 * the MAC layer (wifi plugin) with an 802.11 header and are finished by
 * ieee80211_encap() (sequence number etc.).  A data frame that finds the
 * queue full is left with the caller (EAGAIN) and the MAC layer is told
 * when there is room (mac_tx_update); anything else is dropped then.
 */
/*
 * Stage 6b-15: why athn_tx_room() said no: the TID queues hold
 * athn_ampdu_qmax frames, too few buffers are free, or athn_tx_max
 * frames sent straight away are in flight; and was it right after the
 * MAC layer was told there was room.  sc_mtx held.
 */
static void
athn_tx_full_why(athn_softc_t *sc, boolean_t data)
{
	if (data && sc->sc_aq_total >= athn_aq_max())
		sc->sc_full_q++;
	else if (data && athn_tx_nfree(sc) <= ATHN_TXBUF_RESV)
		sc->sc_full_buf++;
	else
		sc->sc_full_fly++;
	if (data && sc->sc_kick_fresh) {
		sc->sc_kick_fresh = B_FALSE;
		sc->sc_kick_noroom++;
	}
}

static int
athn_send(ieee80211com_t *ic, mblk_t *mp, uint8_t type)
{
	athn_softc_t *sc = (athn_softc_t *)ic;
	boolean_t data = ((type & IEEE80211_FC0_TYPE_MASK) ==
	    IEEE80211_FC0_TYPE_DATA);
	struct ieee80211_frame *wh;
	struct ieee80211_node *in = NULL;
	const struct ieee80211_rateset *rs = NULL;
	athn_txdesc_t d;
	athn_dmabuf_t *db;
	mblk_t *m, *m0;
	size_t len = msgdsize(mp);
	boolean_t group;
	int slot, rci, k;
	uint_t hdr = 0;
	int batid = -1, qtid = -1;		/* 6b-7a */
	uint16_t qseq = 0;
	boolean_t ask = B_FALSE;
	boolean_t aq = B_FALSE;			/* 6b-7b: via a TID queue */
	int hwe = -1;			/* 6b-10: key entry the chip uses */
	uint8_t ra[6];
	/* 6b-7a: a BAR (control frame) has a 16-byte header */
	size_t minlen = ((type & IEEE80211_FC0_TYPE_MASK) ==
	    IEEE80211_FC0_TYPE_CTL) ? 16 : sizeof (struct ieee80211_frame);

	if (len < minlen ||
	    len + 64 > ATHN_TXBUF_SIZE - ATHN_TXFRAME_OFF) {
		mutex_enter(&sc->sc_mtx);
		sc->sc_tx_dropped++;
		mutex_exit(&sc->sc_mtx);
		freemsg(mp);
		return (0);
	}

	/* room?  (checked again below, after the frame is built) */
	mutex_enter(&sc->sc_mtx);
	if (!athn_tx_enable || !sc->sc_tx_on || !sc->sc_intr_on) {
		if (!athn_tx_enable)
			sc->sc_tx_off_drops++;
		else
			sc->sc_txst.dropped++;
		mutex_exit(&sc->sc_mtx);
		freemsg(mp);
		return (0);
	}
	athn_tx_reap(sc);
	if (!athn_tx_room(sc, data)) {			/* 6b-7b */
		sc->sc_tx_full++;
		athn_tx_full_why(sc, data);		/* 6b-15 */
		if (data) {
			sc->sc_tx_need_update = B_TRUE;
			if (sc->sc_tx_wait0 == 0)		/* 6b-5 */
				sc->sc_tx_wait0 = gethrtime();
			mutex_exit(&sc->sc_mtx);
			return (EAGAIN);
		}
		sc->sc_txst.dropped++;
		mutex_exit(&sc->sc_mtx);
		freemsg(mp);
		return (0);
	}
	mutex_exit(&sc->sc_mtx);

	/* one contiguous copy, with room for net80211 to grow it */
	if ((m = allocb(len + 64, BPRI_MED)) == NULL) {
		if (data)
			return (EAGAIN);
		freemsg(mp);
		return (0);
	}
	for (m0 = mp; m0 != NULL; m0 = m0->b_cont) {
		bcopy(m0->b_rptr, m->b_wptr, MBLKL(m0));
		m->b_wptr += MBLKL(m0);
	}
	freemsg(mp);
	wh = (struct ieee80211_frame *)(void *)m->b_rptr;
	group = IEEE80211_IS_MULTICAST(wh->i_addr1);

	in = ieee80211_find_txnode(ic, wh->i_addr1);
	if (data) {
		if (in == NULL) {
			mutex_enter(&sc->sc_mtx);
			sc->sc_txst.dropped++;
			mutex_exit(&sc->sc_mtx);
			freemsg(m);
			return (0);
		}
		(void) ieee80211_encap(ic, m, in);
		if (wh->i_fc[1] & IEEE80211_FC1_WEP) {	/* 5c */
			/* 6b-10: or the chip encrypts (entry hwe) */
			if ((hwe = athn_tx_encap(sc, m)) == -2) {
				ieee80211_free_node(in);
				freemsg(m);
				return (0);
			}
			wh = (struct ieee80211_frame *)(void *)m->b_rptr;
		}
		/*
		 * Stage 6b-7a: a unicast QoS data frame: its TID and sequence
		 * number; is its TID in a block-ack session, or should one be
		 * asked for (after this frame is queued)?
		 */
		if (!group && MBLKL(m) >= 26 && (m->b_rptr[0] & 0x80)) {
			uint_t qo = ((m->b_rptr[1] & 0x03) == 0x03) ? 30 : 24;
			int t = (MBLKL(m) > qo) ? (m->b_rptr[qo] & 0x0f) : 8;

			if (t < 8) {
				struct ieee80211_tx_ampdu *tap =
				    &in->in_tx_ampdu[TID_TO_WME_AC(t)];

				qtid = t;
				qseq = (uint16_t)((m->b_rptr[22] |
				    (m->b_rptr[23] << 8)) >> 4);
				if (IEEE80211_AMPDU_RUNNING(tap))
					batid = t;
				else if (athn_ht_ampdu_tx &&
				    sc->sc_batx_hooked &&
				    !IEEE80211_AMPDU_REQUESTED(tap))
					ask = B_TRUE;
			}
		}
	}
	if (wh->i_fc[1] & IEEE80211_FC1_WEP) {
		mutex_enter(&sc->sc_mtx);
		sc->sc_tx_prot++;
		if (hwe >= 0)					/* 6b-10 */
			sc->sc_hwc_tx_hw++;
		else
			sc->sc_hwc_tx_sw++;
		if (!sc->sc_first_prot_tx) {
			const uint8_t *iv = m->b_rptr +
			    ieee80211_hdrspace(ic, m->b_rptr);

			sc->sc_first_prot_tx = B_TRUE;
			ATHN_DBG(sc->sc_dip, "first protected TX: "
			    "%u bytes, IV %02x %02x %02x %02x (key id %u), "
			    "encrypted %s", (uint_t)MBLKL(m), iv[0], iv[1],
			    iv[2], iv[3], iv[3] >> 6, hwe >= 0 ?
			    "by the chip" : "in software");
		}
		mutex_exit(&sc->sc_mtx);
	}
	if (in != NULL)
		rs = &in->in_rates;
	else if (ic->ic_bss != NULL)
		rs = &ic->ic_bss->in_rates;
	/* 6b-7b: a frame of a TID in a session waits in the TID's queue */
	aq = (batid >= 0 && athn_ampdu_max > 1);
	bzero(&d, sizeof (d));
	rci = athn_pick_rates(sc, rs, group, data, &d, aq ?
	    ATHN_PICK_NOPROBE : ATHN_PICK_AUTO, NULL);
	if (in != NULL && rci >= 0) {	/* 6b-2: for dladm show-wifi */
		/* 6b-3: the highest legacy rate at or below an MCS rate */
		uint32_t want = d.kbps[0] / 500, best = 0, rv;

		for (k = 0; k < in->in_rates.ir_nrates; k++) {
			rv = in->in_rates.ir_rates[k] & IEEE80211_RATE_VAL;
			if (rv <= want && rv > best) {
				best = rv;
				in->in_txrate = k;
			}
		}
	}
	if (in != NULL)
		ieee80211_free_node(in);
	len = MBLKL(m);
	/*
	 * Stage 6b-3: the chip wants the 802.11 header padded to a multiple
	 * of 4 bytes (QoS data: 26 + 2), as ath9k's ath_tx_prepare() does;
	 * the descriptor's frame length leaves the pad out.
	 */
	if (data && (hdr = athn_hdrlen(m->b_rptr)) < len)
		d.pad = hdr & 3;

	mutex_enter(&sc->sc_mtx);
	sc->sc_dsep_now = athn_tx_dsep != 0;		/* 6b-11 */
	/*
	 * 6b-7b: a TID whose queue was in use but whose session has gone
	 * (no ic_addba_stop seen): what waits there goes out first, plain.
	 */
	if (data && qtid >= 0 && batid < 0 &&
	    (sc->sc_aggr_run & (1 << qtid))) {
		sc->sc_aggr_run &= ~(1 << qtid);
		athn_aq_flush(sc, qtid, B_TRUE);
	}
	if (!sc->sc_tx_on || !sc->sc_intr_on ||
	    (slot = athn_tx_slot(sc, aq)) < 0) {
		sc->sc_txst.dropped++;		/* lost a race with a reset */
		mutex_exit(&sc->sc_mtx);
		freemsg(m);
		return (0);
	}
	db = &sc->sc_txbuf[slot];
	if (d.pad != 0) {			/* 6b-3 */
		bcopy(m->b_rptr, db->db_kaddr + ATHN_TXFRAME_OFF, hdr);
		bzero(db->db_kaddr + ATHN_TXFRAME_OFF + hdr, d.pad);
		bcopy(m->b_rptr + hdr, db->db_kaddr + ATHN_TXFRAME_OFF + hdr +
		    d.pad, len - hdr);
		sc->sc_tx_padded++;
	} else {
		bcopy(m->b_rptr, db->db_kaddr + ATHN_TXFRAME_OFF, len);
	}
	d.buf_paddr = db->db_paddr + ATHN_TXFRAME_OFF;
	d.buf_len = (uint_t)len + d.pad;
	d.qcu = sc->sc_txq;
	if (hwe >= 0) {			/* 6b-10: the chip encrypts, adds MIC */
		d.keyix = (uint_t)hwe + 1;
		d.icv = ATHN_CCMP_MIC;
	}
	athn_txd_place(sc, slot);			/* 6b-11 */
	athn_ath9k_txdesc(sc->sc_ah9k, athn_txd_va(sc, slot), &d);
	(void) ddi_dma_sync(db->db_dmah, ATHN_TXFRAME_OFF, len + d.pad,
	    DDI_DMA_SYNC_FORDEV);
	athn_txd_sync(sc, slot);

	sc->sc_txbusy[slot] = B_TRUE;
	sc->sc_txlen[slot] = (uint_t)len;
	sc->sc_txtype[slot] = wh->i_fc[0] & IEEE80211_FC0_TYPE_MASK;
	sc->sc_txrc[slot] = (int8_t)rci;			/* 6b-2 */
	sc->sc_txpr8[slot] = 0;				/* 6b-8 */
	for (k = 0; k < 4; k++) {
		sc->sc_txser[slot][k] = (uint8_t)d.code[k];	/* 6b-3 */
		sc->sc_txtries[slot][k] = (uint8_t)d.tries[k];	/* 6b-6 */
	}
	sc->sc_txtid[slot] = (int8_t)batid;			/* 6b-7a */
	sc->sc_txseq[slot] = qseq;
	sc->sc_txnext[slot] = -1;				/* 6b-7b */
	sc->sc_txnsub[slot] = 1;
	sc->sc_txpad[slot] = (uint8_t)d.pad;
	sc->sc_txkey[slot] = (uint8_t)d.keyix;			/* 6b-10 */
	sc->sc_txaq[slot] = aq;
	sc->sc_txswtry[slot] = 0;				/* 6b-7c */
	sc->sc_txrq[slot] = B_FALSE;
	if (aq) {
		if (!(sc->sc_aggr_run & (1 << batid)))		/* 6b-7c */
			sc->sc_bar_lastv &= ~(1 << batid);
		sc->sc_aggr_run |= 1 << batid;
		athn_aq_put(sc, batid, slot);
	} else {
		athn_tx_submit(sc, slot, slot);		/* 6b-5 */
	}
	sc->sc_txst.sent++;
	sc->sc_last_tx = ddi_get_lbolt();
	if (data) {
		sc->sc_tx_data++;
		sc->sc_kick_fresh = B_FALSE;		/* 6b-15 */
	} else {
		sc->sc_tx_mgt++;
	}
	if (hwe >= 0 && !sc->sc_hwc_tx_logged) {		/* 6b-10 */
		uint32_t *w = (uint32_t *)(void *)athn_txd_va(sc, slot);

		sc->sc_hwc_tx_logged = B_TRUE;
		ATHN_DBG(sc->sc_dip, "first frame the chip encrypts: "
		    "%u bytes + %u MIC, key cache entry %d%s: ctl11 %08x "
		    "ctl12 %08x ctl17 %08x", (uint_t)len, ATHN_CCMP_MIC, hwe,
		    aq ? " (TID queue)" : "", w[11], w[12], w[17]);
	}
	if (data && d.ht[0] && !sc->sc_first_ht_tx) {	/* 6b-3 */
		uint32_t *w = (uint32_t *)(void *)athn_txd_va(sc, slot);

		sc->sc_first_ht_tx = B_TRUE;
		ATHN_DBG(sc->sc_dip, "first HT data TX: %u bytes (fc "
		    "%02x %02x, pad %u, QoS %02x): ctl11 %08x ctl12 %08x ctl13 "
		    "%08x ctl14 %08x ctl15 %08x ctl16 %08x ctl17 %08x ctl18 "
		    "%08x", (uint_t)len, wh->i_fc[0], wh->i_fc[1], d.pad,
		    hdr >= 26 ? m->b_rptr[24] : 0xff, w[11], w[12], w[13],
		    w[14], w[15], w[16], w[17], w[18]);
	}
	if (sc->sc_txst.sent == 1 || (data && !sc->sc_first_data_tx)) {
		uint32_t *w = (uint32_t *)(void *)athn_txd_va(sc, slot);
		char mb[18];

		if (data)
			sc->sc_first_data_tx = B_TRUE;
		ATHN_DBG(sc->sc_dip, "first %s TX: %u bytes (fc "
		    "%02x %02x, pad %u) to %s on ch %u: ctl11 %08x ctl12 %08x "
		    "ctl13 %08x ctl14 %08x ctl15 %08x ctl16 %08x ctl18 %08x",
		    data ? "data" : "management", (uint_t)len, wh->i_fc[0],
		    wh->i_fc[1], d.pad, athn_macstr(wh->i_addr1, mb),
		    sc->sc_rxchan, w[11], w[12], w[13], w[14], w[15], w[16],
		    w[18]);
	}
	if (aq)
		athn_aggr_sched(sc);				/* 6b-7b */
	mutex_exit(&sc->sc_mtx);
	bcopy(wh->i_addr1, ra, sizeof (ra));
	freemsg(m);
	if (ask)				/* 6b-7a */
		athn_batx_check(sc, ra, qtid);
	return (0);
}

/*
 * Stage 6b-7a: block-ack sessions for sending.
 */

/*
 * Ask the AP for a block-ack session for a TID (ieee80211_ampdu_request()
 * with the TID's next sequence number as the window start, not 0).  The
 * state (token, timer, tries) is net80211's, through its default
 * ic_addba_request, so its ADDBA response handling accepts the answer.
 * Called from athn_send() after a frame of that TID is queued; no lock.
 */
static void
athn_batx_check(athn_softc_t *sc, const uint8_t *ra, int tid)
{
	ieee80211com_t *ic = &sc->sc_ic;
	struct ieee80211_node *in;
	struct ieee80211_tx_ampdu *tap;
	uint16_t args[4];
	uint16_t ssn;
	uint_t n, tries;
	int token, ac;
	clock_t now = ddi_get_lbolt();

	if (ic->ic_state != IEEE80211_S_RUN || tid < 0 || tid >= 8)
		return;
	in = ieee80211_find_txnode(ic, ra);
	if (in == NULL)
		return;
	ac = TID_TO_WME_AC(tid);
	tap = &in->in_tx_ampdu[ac];
	mutex_enter(&sc->sc_mtx);
	if (!sc->sc_ht_on || !(in->in_flags & IEEE80211_NODE_HT) ||
	    WME_AC_TO_TID(ac) != tid || IEEE80211_AMPDU_REQUESTED(tap) ||
	    (tap->txa_attempts >= 3 &&
	    now - tap->txa_lastrequest < drv_usectohz(10000000))) {
		mutex_exit(&sc->sc_mtx);
		ieee80211_free_node(in);
		return;
	}
	token = sc->sc_ba_token = (uint8_t)((sc->sc_ba_token % 63) + 1);
	tries = tap->txa_attempts;
	if (tries >= 3)
		tap->txa_attempts = 0;
	n = ++sc->sc_batx_req;
	ssn = in->in_txseqs[tid] & 0xfff;
	args[0] = (uint16_t)token;
	args[1] = IEEE80211_BAPS_POLICY_IMMEDIATE |
	    (tid << IEEE80211_BAPS_TID_S) |
	    (IEEE80211_AGGR_BAWMAX << IEEE80211_BAPS_BUFSIZ_S);
	args[2] = 0;				/* no timeout */
	args[3] = ssn << IEEE80211_BASEQ_START_S;
	tap->txa_flags |= IEEE80211_AGGR_SETUP;
	tap->txa_flags &= ~IEEE80211_AGGR_NAK;
	/* net80211's default: token, window, 250 ms timer (XCHGPEND) */
	(void) ic->ic_addba_request(in, tap, token, args[1], args[2]);
	tap->txa_start = tap->txa_seqstart = ssn;
	mutex_exit(&sc->sc_mtx);
	if (n <= 8)
		ATHN_DBG(sc->sc_dip, "A-MPDU transmit: asking the AP "
		    "for a block ack session, TID %d (dialog %d, window start "
		    "%u, size 64, earlier tries %u)", tid, token, ssn, tries);
	(void) ic->ic_send_action(in, IEEE80211_ACTION_CAT_BA,
	    IEEE80211_ACTION_BA_ADDBA_REQUEST, args);
	ieee80211_free_node(in);
}

/* net80211 ic_addba_response: the AP's answer to our ADDBA request */
static int
athn_addba_response(ieee80211_node_t *in, struct ieee80211_tx_ampdu *tap,
    int status, int baparamset, int batimeout)
{
	athn_softc_t *sc = (athn_softc_t *)in->in_ic;
	int r = sc->sc_addba_response0(in, tap, status, baparamset, batimeout);
	uint_t bufsiz = ((uint_t)baparamset & IEEE80211_BAPS_BUFSIZ) >>
	    IEEE80211_BAPS_BUFSIZ_S;
	boolean_t log;

	mutex_enter(&sc->sc_mtx);
	if (status == IEEE80211_STATUS_SUCCESS) {
		int t = WME_AC_TO_TID(tap->txa_ac);

		sc->sc_batx_ok++;
		if (t >= 0 && t < 8)		/* 6b-7c: the AP's buffer */
			sc->sc_batx_wnd[t] = (bufsiz == 0 || bufsiz > 64) ?
			    64 : (uint8_t)bufsiz;
	} else {
		sc->sc_batx_nak++;
	}
	log = (++sc->sc_batx_logged <= 8);
	mutex_exit(&sc->sc_mtx);
	if (log)
		ATHN_DBG(sc->sc_dip, "A-MPDU transmit: AP %s the block "
		    "ack session for TID %d (status %d): window %u frames "
		    "(asked 64; AP said %u, %s), immediate %s, timeout %d TU, "
		    "start %u; AP takes A-MPDUs up to %u KB with %s spacing "
		    "(HT params 0x%02x)", status == IEEE80211_STATUS_SUCCESS ?
		    "ACCEPTED" : "REFUSED", WME_AC_TO_TID(tap->txa_ac), status,
		    tap->txa_wnd, bufsiz, bufsiz == 0 ? "0 = up to us" : "used",
		    (baparamset & IEEE80211_BAPS_POLICY) ? "yes" : "NO",
		    batimeout, tap->txa_start,
		    8U << (in->in_htparam & IEEE80211_HTCAP_MAXRXAMPDU),
		    athn_density_str((in->in_htparam &
		    IEEE80211_HTCAP_MPDUDENSITY) >> IEEE80211_HTCAP_MPDUDENSITY_S),
		    in->in_htparam);
	return (r);
}

/* net80211 ic_addba_stop: DELBA from the AP, node cleanup, no answer */
static void
athn_addba_stop(ieee80211_node_t *in, struct ieee80211_tx_ampdu *tap)
{
	athn_softc_t *sc = (athn_softc_t *)in->in_ic;
	boolean_t was = IEEE80211_AMPDU_RUNNING(tap);
	boolean_t log = B_FALSE;

	sc->sc_addba_stop0(in, tap);
	mutex_enter(&sc->sc_mtx);
	{	/* 6b-7b: what waits in the TID's queue goes out plain */
		int tid = WME_AC_TO_TID(tap->txa_ac);

		if (tid >= 0 && tid < 8 && (sc->sc_aggr_run & (1 << tid))) {
			sc->sc_aggr_run &= ~(1 << tid);
			athn_aq_flush(sc, tid, B_TRUE);
		}
	}
	if (was) {
		sc->sc_batx_end++;
		log = (++sc->sc_batx_logged <= 8);
	}
	mutex_exit(&sc->sc_mtx);
	if (log)
		ATHN_DBG(sc->sc_dip, "A-MPDU transmit: block ack session "
		    "for TID %d ended", WME_AC_TO_TID(tap->txa_ac));
}

/*
 * Send the BARs asked for by failed or lost frames inside a session:
 * the AP moves its window to the given start and passes up what it held
 * before it.  Built here: net80211's ieee80211_send_bar() leaves 8 bytes
 * of gap after the 16-byte control header.  Soft interrupt; no lock.
 */
static void
athn_bar_send(athn_softc_t *sc)
{
	ieee80211com_t *ic = &sc->sc_ic;
	struct ieee80211_node *in;
	uint16_t ssn[8];
	uint8_t want;
	mblk_t *m;
	uint8_t *f;
	int tid;

	mutex_enter(&sc->sc_mtx);
	want = sc->sc_bar_want;
	if (want == 0 || !sc->sc_tx_on || !sc->sc_intr_on) {
		mutex_exit(&sc->sc_mtx);
		return;
	}
	/*
	 * 6b-7c: a BAR never moves the AP's window past a frame still queued
	 * or in flight (being sent again): it waits until those are done.
	 */
	for (tid = 0; tid < 8; tid++) {
		uint16_t low;
		uint_t d;

		if (!(want & (1 << tid)) || !athn_aq_low(sc, tid, &low))
			continue;
		d = (sc->sc_bar_ssn[tid] - low) & 0xfff;
		if (d == 0 || d >= 2048)
			continue;
		want &= ~(1 << tid);
		if (!(sc->sc_bar_heldm & (1 << tid))) {
			sc->sc_bar_heldm |= 1 << tid;
			sc->sc_rt_barheld++;
		}
	}
	sc->sc_bar_want &= ~want;
	sc->sc_bar_heldm &= ~want;
	bcopy(sc->sc_bar_ssn, ssn, sizeof (ssn));
	for (tid = 0; tid < 8; tid++)
		if (want & (1 << tid)) {
			sc->sc_bar_last[tid] = ssn[tid];
			sc->sc_bar_lastv |= 1 << tid;
		}
	mutex_exit(&sc->sc_mtx);
	if (want == 0)
		return;
	if (ic->ic_state != IEEE80211_S_RUN || (in = ic->ic_bss) == NULL)
		return;
	for (tid = 0; tid < 8; tid++) {
		struct ieee80211_tx_ampdu *tap;

		if (!(want & (1 << tid)))
			continue;
		tap = &in->in_tx_ampdu[TID_TO_WME_AC(tid)];
		if (!IEEE80211_AMPDU_RUNNING(tap))
			continue;
		if ((m = allocb(20, BPRI_MED)) == NULL)
			continue;
		f = m->b_wptr;
		bzero(f, 20);
		f[0] = IEEE80211_FC0_VERSION_0 | IEEE80211_FC0_TYPE_CTL |
		    IEEE80211_FC0_SUBTYPE_BAR;			/* 0x84 */
		IEEE80211_ADDR_COPY(f + 4, in->in_macaddr);	/* RA */
		IEEE80211_ADDR_COPY(f + 10, ic->ic_macaddr);	/* TA */
		/* BAR control: normal ack, compressed bitmap, TID */
		f[16] = 0x04;
		f[17] = (uint8_t)(tid << 4);
		f[18] = (uint8_t)(ssn[tid] << 4);
		f[19] = (uint8_t)(ssn[tid] >> 4);
		m->b_wptr += 20;
		tap->txa_start = ssn[tid];
		mutex_enter(&sc->sc_mtx);
		sc->sc_bar_sent++;
		mutex_exit(&sc->sc_mtx);
		(void) athn_send(ic, m, IEEE80211_FC0_TYPE_CTL);
	}
}

static const char *
athn_reset_3b(athn_softc_t *sc)
{
	const athn_ini_t soc_pre = ATHN_INI("soc_pre", athn_ini_soc_pre);
	const athn_ini_t soc_post = ATHN_INI("soc_post", athn_ini_soc_post);
	const athn_ini_t mac_core = ATHN_INI("mac_core", athn_ini_mac_core);
	const athn_ini_t mac_post = ATHN_INI("mac_post", athn_ini_mac_post);
	const athn_ini_t bb_core = ATHN_INI("bb_core", athn_ini_bb_core);
	const athn_ini_t bb_post = ATHN_INI("bb_post", athn_ini_bb_post);
	const athn_ini_t radio_core = ATHN_INI("radio_core",
	    athn_ini_radio_core);
	const athn_ini_t radio_post = ATHN_INI("radio_post",
	    athn_ini_radio_post);
	const athn_ini_t sys2ant = ATHN_INI("radio_sys2ant",
	    athn_ini_radio_post_sys2ant);
	const athn_ini_t rxgain = ATHN_INI("rxgain", athn_ini_rxgain);
	const athn_ini_t txgain = ATHN_INI("txgain", athn_ini_txgain);
	const athn_ini_t fastclk = ATHN_INI("fast_clock",
	    athn_ini_fast_clock);
	uint8_t txrx = sc->sc_eep[EEP_OFF_TXRXMASK];
	uint8_t txmask = (txrx >> 4) & 0xf, rxmask = txrx & 0xf;
	uint32_t q, cr;
	/*
	 * 6b-13: ar9003_hw_process_ini() modesIndex, 5 GHz HT20 = 1;
	 * 6b-14: 5 GHz HT40 = 2 (never 40 MHz on 2.4 GHz)
	 */
	boolean_t g5 = ATHN_IS_5G(sc->sc_chan_req);
	int col;

	if (!g5)
		sc->sc_ext_req = 0;
	col = g5 ? (sc->sc_ext_req != 0 ? ATHN_COL_5G_HT40 :
	    ATHN_COL_5G_HT20) : ATHN_COL_2G_HT20;
	sc->sc_5g = g5;
	ATHN_NOTE(sc, "reset for %u MHz %s (%s GHz, initvals "
	    "column %d), chainmask tx 0x%x rx 0x%x", sc->sc_chan_req,
	    sc->sc_ext_req > 0 ? "HT40+" : sc->sc_ext_req < 0 ? "HT40-" :
	    "HT20", g5 ? "5" : "2.4", col, txmask, rxmask);

	/* ath9k_hw_reset(): awake, PHY inactive, chip reset */
	if (!athn_power_awake(sc))
		return ("3b wake up");
	athn_write(sc, AR_PHY_ACTIVE, AR_PHY_ACTIVE_DIS);

	/* ath9k_hw_reset() saves these before the chip reset */
	sc->sc_def_ant = athn_read(sc, AR_DEF_ANTENNA);
	if (sc->sc_def_ant == 0)
		sc->sc_def_ant = 1;
	sc->sc_staid1_11b = athn_read(sc, AR_STA_ID1) &
	    AR_STA_ID1_BASE_RATE_11B;
	sc->sc_led_save = athn_read(sc, AR_CFG_LED) & (AR_CFG_LED_ASSOC_CTL |
	    AR_CFG_LED_MODE_SEL | AR_CFG_LED_BLINK_THRESH_SEL |
	    AR_CFG_LED_BLINK_SLOW);

	/* ath9k_hw_chip_reset(): cold, since the chip came from sleep */
	q = athn_read(sc, AR_Q_TXE);
	cr = athn_read(sc, AR_CR);
	ATHN_NOTE(sc, "before chip reset: AR_Q_TXE 0x%08x, AR_CR "
	    "0x%08x (RX %s)", q, cr, (cr & AR_CR_RXE) ? "on" : "off");
	if (!athn_reset_reg(sc, B_TRUE))
		return ("3b cold reset");
	if (!athn_power_awake(sc))
		return ("3b wake up after cold reset");
	athn_init_pll(sc);
	ATHN_NOTE(sc, "cold reset done, AR_RTC_PLL_CONTROL 0x%08x, "
	    "AR_RTC_SLEEP_CLK 0x%08x", athn_read(sc, AR_RTC_PLL_CONTROL),
	    athn_read(sc, AR_RTC_SLEEP_CLK));
	athn_log_rtc(sc, "after PLL");

	athn_set_bit(sc, AR_GPIO_INPUT_EN_VAL, AR_GPIO_JTAG_DISABLE);

	/* ar9003_hw_process_ini(): PRE, CORE, POST for SOC, MAC, BB, RADIO */
	athn_write_ini(sc, &soc_pre, col);
	athn_write_ini(sc, &mac_core, col);
	athn_write_ini(sc, &bb_core, col);
	athn_write_ini(sc, &radio_core, col);
	athn_write_ini(sc, &soc_post, col);
	athn_write_ini(sc, &mac_post, col);
	athn_write_ini(sc, &bb_post, col);
	athn_write_ini(sc, &radio_post, col);
	athn_write_ini(sc, &sys2ant, col);
	athn_write_ini(sc, &rxgain, 1);
	athn_write_ini(sc, &txgain, col);
	/* 6b-13: IS_CHAN_A_FAST_CLOCK (AR9300 2.0+ has ATH9K_HW_CAP_FASTCLOCK) */
	if (g5)
		athn_write_ini(sc, &fastclk, col);

	athn_override_ini(sc);
	athn_set_channel_regs(sc);
	athn_set_chain_masks(sc, rxmask, txmask);
	athn_apply_txpower(sc);		/* stage 5a */

	/*
	 * ar9003_hw_set_rfmode(): 2 GHz DYNAMIC; 6b-13: 5 GHz OFDM, plus
	 * DYNAMIC | DYN_CCK_DISABLE for the fast clock
	 */
	athn_write(sc, AR_PHY_MODE, g5 ? (AR_PHY_MODE_OFDM |
	    AR_PHY_MODE_DYNAMIC | AR_PHY_MODE_DYN_CCK_DISABLE) :
	    AR_PHY_MODE_DYNAMIC);

	ATHN_NOTE(sc, "after initvals: AR_PHY_GEN_CTRL 0x%08x, "
	    "AR_PHY_MODE 0x%08x, RX/CAL/SELFGEN chainmask 0x%x/0x%x/0x%x",
	    athn_read(sc, AR_PHY_GEN_CTRL), athn_read(sc, AR_PHY_MODE),
	    athn_read(sc, AR_PHY_RX_CHAINMASK),
	    athn_read(sc, AR_PHY_CAL_CHAINMASK),
	    athn_read(sc, AR_SELFGEN_MASK));
	athn_log_rtc(sc, "after initvals");

	/* The chip must still answer normally */
	if ((athn_read(sc, AR_SREV) & AR_SREV_ID) != 0xff)
		return ("3b AR_SREV unreadable after initvals");
	if (!athn_chip_test(sc))
		return ("3b register self-test after initvals");
	ATHN_NOTE(sc, "register self-test after initvals passed");

	return (NULL);
}

/*
 * Stage 3c-1
 */

static uint16_t
athn_eep16(athn_softc_t *sc, int off)
{
	return (sc->sc_eep[off] | (sc->sc_eep[off + 1] << 8));
}

static uint32_t
athn_eep32(athn_softc_t *sc, int off)
{
	return ((uint32_t)athn_eep16(sc, off) |
	    ((uint32_t)athn_eep16(sc, off + 2) << 16));
}

/* 2 GHz modal header field */
#define	ATHN_M2G(f)	(EEP_MODAL_2G + (f))
/* 6b-13: ar9003_modal_header(ah, is2ghz): the band's modal header field */
#define	ATHN_MOD(g5, f)	((g5) ? EEP_MODAL_5G + (f) : EEP_MODAL_2G + (f))

/* ath9k_hw_get_delta_slope_vals() */
static void
athn_delta_slope_vals(uint32_t coef_scaled, uint32_t *man, uint32_t *exp)
{
	uint32_t coef_exp, coef_man;

	for (coef_exp = 31; coef_exp > 0; coef_exp--)
		if ((coef_scaled >> coef_exp) & 0x1)
			break;
	coef_exp = 14 - (coef_exp - COEF_SCALE_S);
	coef_man = coef_scaled + (1U << (COEF_SCALE_S - coef_exp - 1));
	*man = coef_man >> (COEF_SCALE_S - coef_exp);
	*exp = coef_exp - 16;
}

/* ar9003_hw_set_delta_slope(), full rate; freq = synth centre (6b-14) */
static void
athn_set_delta_slope(athn_softc_t *sc, uint32_t freq)
{
	uint32_t coef, man, exp;

	coef = 0x64000000U / freq;
	athn_delta_slope_vals(coef, &man, &exp);
	ATHN_RMW_FIELD(sc, AR_PHY_TIMING3, AR_PHY_TIMING3_DSC_MAN, man);
	ATHN_RMW_FIELD(sc, AR_PHY_TIMING3, AR_PHY_TIMING3_DSC_EXP, exp);

	coef = (9 * coef) / 10;		/* short GI */
	athn_delta_slope_vals(coef, &man, &exp);
	ATHN_RMW_FIELD(sc, AR_PHY_SGI_DELTA, AR_PHY_SGI_DSC_MAN, man);
	ATHN_RMW_FIELD(sc, AR_PHY_SGI_DELTA, AR_PHY_SGI_DSC_EXP, exp);
}

/* ar9003_hw_spur_mitigate_mrc_cck(), AR9462, 2 GHz HT20 */
static void
athn_spur_mrc_cck(athn_softc_t *sc, int freq)
{
	static const int spur_freq[4] = { 2420, 2440, 2464, 2480 };
	int i, cur, negative, cck, range = 5;

	for (i = 0; i < 4; i++) {
		if (i == 0 || i == 3)		/* AR9462 skips these */
			continue;
		negative = 0;
		cur = spur_freq[i] - freq;
		if (cur < 0) {
			negative = 1;
			cur = -cur;
		}
		if (cur < range) {
			cck = (int)((cur << 19) / 11);
			if (negative)
				cck = -cck;
			cck &= 0xfffff;
			ATHN_RMW_FIELD(sc, AR_PHY_AGC_CONTROL,
			    AR_PHY_AGC_CONTROL_YCOK_MAX, 0x7);
			ATHN_RMW_FIELD(sc, AR_PHY_CCK_SPUR_MIT,
			    AR_PHY_CCK_SPUR_MIT_SPUR_RSSI_THR, 0x7f);
			ATHN_RMW_FIELD(sc, AR_PHY_CCK_SPUR_MIT,
			    AR_PHY_CCK_SPUR_MIT_SPUR_FILTER_TYPE, 0x2);
			ATHN_RMW_FIELD(sc, AR_PHY_CCK_SPUR_MIT,
			    AR_PHY_CCK_SPUR_MIT_USE_CCK_SPUR_MIT, 0x1);
			ATHN_RMW_FIELD(sc, AR_PHY_CCK_SPUR_MIT,
			    AR_PHY_CCK_SPUR_MIT_CCK_SPUR_FREQ, cck);
			ATHN_NOTE(sc, "spur: CCK spur at %d MHz "
			    "mitigated", spur_freq[i]);
			return;
		}
	}
	ATHN_RMW_FIELD(sc, AR_PHY_AGC_CONTROL, AR_PHY_AGC_CONTROL_YCOK_MAX, 0x5);
	ATHN_RMW_FIELD(sc, AR_PHY_CCK_SPUR_MIT,
	    AR_PHY_CCK_SPUR_MIT_USE_CCK_SPUR_MIT, 0x0);
	ATHN_RMW_FIELD(sc, AR_PHY_CCK_SPUR_MIT,
	    AR_PHY_CCK_SPUR_MIT_CCK_SPUR_FREQ, 0x0);
}

/* ar9003_hw_spur_ofdm_clear() */
static void
athn_spur_ofdm_clear(athn_softc_t *sc)
{
	ATHN_RMW_FIELD(sc, AR_PHY_TIMING4, AR_PHY_TIMING4_ENABLE_SPUR_FILTER, 0);
	ATHN_RMW_FIELD(sc, AR_PHY_TIMING11, AR_PHY_TIMING11_SPUR_FREQ_SD, 0);
	ATHN_RMW_FIELD(sc, AR_PHY_TIMING11, AR_PHY_TIMING11_SPUR_DELTA_PHASE, 0);
	ATHN_RMW_FIELD(sc, AR_PHY_SFCORR_EXT,
	    AR_PHY_SFCORR_EXT_SPUR_SUBCHANNEL_SD, 0);
	ATHN_RMW_FIELD(sc, AR_PHY_TIMING11,
	    AR_PHY_TIMING11_USE_SPUR_FILTER_IN_AGC, 0);
	ATHN_RMW_FIELD(sc, AR_PHY_TIMING11,
	    AR_PHY_TIMING11_USE_SPUR_FILTER_IN_SELFCOR, 0);
	ATHN_RMW_FIELD(sc, AR_PHY_TIMING4, AR_PHY_TIMING4_ENABLE_SPUR_RSSI, 0);
	ATHN_RMW_FIELD(sc, AR_PHY_SPUR_REG, AR_PHY_SPUR_REG_EN_VIT_SPUR_RSSI, 0);
	ATHN_RMW_FIELD(sc, AR_PHY_SPUR_REG,
	    AR_PHY_SPUR_REG_ENABLE_NF_RSSI_SPUR_MIT, 0);
	ATHN_RMW_FIELD(sc, AR_PHY_SPUR_REG, AR_PHY_SPUR_REG_ENABLE_MASK_PPM, 0);
	ATHN_RMW_FIELD(sc, AR_PHY_TIMING4, AR_PHY_TIMING4_ENABLE_PILOT_MASK, 0);
	ATHN_RMW_FIELD(sc, AR_PHY_TIMING4, AR_PHY_TIMING4_ENABLE_CHAN_MASK, 0);
	ATHN_RMW_FIELD(sc, AR_PHY_PILOT_SPUR_MASK,
	    AR_PHY_PILOT_SPUR_MASK_CF_PILOT_MASK_IDX_A, 0);
	ATHN_RMW_FIELD(sc, AR_PHY_SPUR_MASK_A,
	    AR_PHY_SPUR_MASK_A_CF_PUNC_MASK_IDX_A, 0);
	ATHN_RMW_FIELD(sc, AR_PHY_CHAN_SPUR_MASK,
	    AR_PHY_CHAN_SPUR_MASK_CF_CHAN_MASK_IDX_A, 0);
	ATHN_RMW_FIELD(sc, AR_PHY_PILOT_SPUR_MASK,
	    AR_PHY_PILOT_SPUR_MASK_CF_PILOT_MASK_A, 0);
	ATHN_RMW_FIELD(sc, AR_PHY_CHAN_SPUR_MASK,
	    AR_PHY_CHAN_SPUR_MASK_CF_CHAN_MASK_A, 0);
	ATHN_RMW_FIELD(sc, AR_PHY_SPUR_MASK_A,
	    AR_PHY_SPUR_MASK_A_CF_PUNC_MASK_A, 0);
	ATHN_RMW_FIELD(sc, AR_PHY_SPUR_REG, AR_PHY_SPUR_REG_MASK_RATE_CNTL, 0);
}

/*
 * ar9003_hw_spur_ofdm_work() + ar9003_hw_spur_ofdm(); 6b-14: HT40 (the
 * offset is from the synth centre, the subchannel from the half the
 * spur is in, as ath9k reads it from AR_PHY_GC_DYN2040_PRI_CH)
 */
static void
athn_spur_ofdm_set(athn_softc_t *sc, int freq_offset, int ext)
{
	int sd, dphase, subch = 0;
	int mask_index;

	if (ext != 0) {
		/* PRI_CH 0 (ext < 0): the primary is the upper half */
		if (freq_offset < 0) {
			subch = (ext < 0) ? 1 : 0;
			sd = ((freq_offset + 10) << 9) / 11;
		} else {
			subch = (ext < 0) ? 0 : 1;
			sd = ((freq_offset - 10) << 9) / 11;
		}
		dphase = (freq_offset << 17) / 5;
	} else {
		sd = (freq_offset << 9) / 11;
		dphase = (freq_offset << 18) / 5;
	}
	sd &= 0x3ff;
	dphase &= 0xfffff;

	ATHN_RMW_FIELD(sc, AR_PHY_TIMING4, AR_PHY_TIMING4_ENABLE_SPUR_FILTER, 1);
	ATHN_RMW_FIELD(sc, AR_PHY_TIMING11, AR_PHY_TIMING11_SPUR_FREQ_SD, sd);
	ATHN_RMW_FIELD(sc, AR_PHY_TIMING11, AR_PHY_TIMING11_SPUR_DELTA_PHASE,
	    dphase);
	ATHN_RMW_FIELD(sc, AR_PHY_SFCORR_EXT,
	    AR_PHY_SFCORR_EXT_SPUR_SUBCHANNEL_SD, subch);
	ATHN_RMW_FIELD(sc, AR_PHY_TIMING11,
	    AR_PHY_TIMING11_USE_SPUR_FILTER_IN_AGC, 1);
	ATHN_RMW_FIELD(sc, AR_PHY_TIMING11,
	    AR_PHY_TIMING11_USE_SPUR_FILTER_IN_SELFCOR, 1);
	ATHN_RMW_FIELD(sc, AR_PHY_TIMING4, AR_PHY_TIMING4_ENABLE_SPUR_RSSI, 1);
	ATHN_RMW_FIELD(sc, AR_PHY_SPUR_REG, AR_PHY_SPUR_REG_SPUR_RSSI_THRESH,
	    34);
	ATHN_RMW_FIELD(sc, AR_PHY_SPUR_REG, AR_PHY_SPUR_REG_EN_VIT_SPUR_RSSI, 1);
	if (ATHN_READ_FIELD(sc, AR_PHY_MODE, AR_PHY_MODE_DYNAMIC) == 0x1)
		ATHN_RMW_FIELD(sc, AR_PHY_SPUR_REG,
		    AR_PHY_SPUR_REG_ENABLE_NF_RSSI_SPUR_MIT, 1);

	mask_index = (freq_offset << 4) / 5;
	if (mask_index < 0)
		mask_index = mask_index - 1;
	mask_index &= 0x7f;

	ATHN_RMW_FIELD(sc, AR_PHY_SPUR_REG, AR_PHY_SPUR_REG_ENABLE_MASK_PPM, 1);
	ATHN_RMW_FIELD(sc, AR_PHY_TIMING4, AR_PHY_TIMING4_ENABLE_PILOT_MASK, 1);
	ATHN_RMW_FIELD(sc, AR_PHY_TIMING4, AR_PHY_TIMING4_ENABLE_CHAN_MASK, 1);
	ATHN_RMW_FIELD(sc, AR_PHY_PILOT_SPUR_MASK,
	    AR_PHY_PILOT_SPUR_MASK_CF_PILOT_MASK_IDX_A, mask_index);
	ATHN_RMW_FIELD(sc, AR_PHY_SPUR_MASK_A,
	    AR_PHY_SPUR_MASK_A_CF_PUNC_MASK_IDX_A, mask_index);
	ATHN_RMW_FIELD(sc, AR_PHY_CHAN_SPUR_MASK,
	    AR_PHY_CHAN_SPUR_MASK_CF_CHAN_MASK_IDX_A, mask_index);
	ATHN_RMW_FIELD(sc, AR_PHY_PILOT_SPUR_MASK,
	    AR_PHY_PILOT_SPUR_MASK_CF_PILOT_MASK_A, 0xc);
	ATHN_RMW_FIELD(sc, AR_PHY_CHAN_SPUR_MASK,
	    AR_PHY_CHAN_SPUR_MASK_CF_CHAN_MASK_A, 0xc);
	ATHN_RMW_FIELD(sc, AR_PHY_SPUR_MASK_A,
	    AR_PHY_SPUR_MASK_A_CF_PUNC_MASK_A, 0xa0);
	ATHN_RMW_FIELD(sc, AR_PHY_SPUR_REG, AR_PHY_SPUR_REG_MASK_RATE_CNTL, 0xff);
}

/*
 * ar9003_hw_spur_mitigate_ofdm(); 6b-13: 5 GHz from modalHeader5G;
 * 6b-14: HT40 looks 19 MHz either side of the synth centre
 */
static void
athn_spur_ofdm(athn_softc_t *sc, int freq, int ext)
{
	boolean_t g5 = ATHN_IS_5G((uint32_t)freq);
	const uint8_t *spur = &sc->sc_eep[ATHN_MOD(g5, MOD_SPUR_CHANS)];
	int i, off, range = (ext != 0) ? 19 : 10;
	int synth = freq + 10 * ext;

	if (spur[0] == 0)
		return;
	athn_spur_ofdm_clear(sc);
	for (i = 0; i < 5 && spur[i] != 0; i++) {
		if (spur[i] == AR5416_BCHAN_UNUSED)
			off = AR5416_BCHAN_UNUSED - synth;
		else
			off = (int)(g5 ? ATHN_FBIN2FREQ_5G(spur[i]) :
			    ATHN_FBIN2FREQ_2G(spur[i])) - synth;
		if (off > -range && off < range) {
			athn_spur_ofdm_set(sc, off, ext);
			ATHN_NOTE(sc, "spur: OFDM spur at %d MHz "
			    "masked (offset %d from %d MHz)", synth + off, off,
			    synth);
			return;
		}
	}
}

/*
 * 6b-13: ar9003_hw_power_interpolate() with ar9003_eeprom.c interpolate():
 * the y of the nearest x at or below and at or above, linear between.
 */
static int
athn_interp(int x, const int *px, const int *py, int np)
{
	int ip, dx, lx = 0, ly = 0, hx = 0, hy = 0, bf;
	boolean_t lhave = B_FALSE, hhave = B_FALSE;

	for (ip = 0; ip < np; ip++) {
		dx = x - px[ip];
		if (dx <= 0 && (!hhave || dx > (x - hx))) {
			hx = px[ip];
			hy = py[ip];
			hhave = B_TRUE;
		}
		if (dx >= 0 && (!lhave || dx < (x - lx))) {
			lx = px[ip];
			ly = py[ip];
			lhave = B_TRUE;
		}
	}
	if (lhave && hhave) {
		if (hx == lx)
			return (ly);
		bf = 2 * (hy - ly) * (x - lx) / (hx - lx);
		return (ly + bf / 2 + (bf % 2));
	}
	if (lhave)
		return (ly);
	if (hhave)
		return (hy);
	return (-(1 << 30));
}

/*
 * 6b-13: ar9003_hw_atten_chain_get() / _get_margin(): 2 GHz from
 * modalHeader2G; 5 GHz from modalHeader5G, or interpolated between
 * base_ext2's low (5180), modal5G (5500) and high (5785) values when
 * the low one is set.
 */
static uint8_t
athn_atten_get(athn_softc_t *sc, int chain, boolean_t margin, uint32_t freq)
{
	int f[3] = { 5180, 5500, 5785 }, t[3];
	int lo = margin ? EEP_BASE_EXT2_XATTEN1_MARGIN_LOW :
	    EEP_BASE_EXT2_XATTEN1_DB_LOW;
	int hi = margin ? EEP_BASE_EXT2_XATTEN1_MARGIN_HIGH :
	    EEP_BASE_EXT2_XATTEN1_DB_HIGH;
	int mf = margin ? MOD_XATTEN1_MARGIN : MOD_XATTEN1_DB;

	if (!ATHN_IS_5G(freq))
		return (sc->sc_eep[ATHN_M2G(mf) + chain]);
	if (sc->sc_eep[lo + chain] == 0)
		return (sc->sc_eep[EEP_MODAL_5G + mf + chain]);
	t[0] = sc->sc_eep[lo + chain];
	t[1] = sc->sc_eep[EEP_MODAL_5G + mf + chain];
	t[2] = sc->sc_eep[hi + chain];
	return ((uint8_t)athn_interp((int)freq, f, t, 3));
}

/* ath9k_hw_ar9300_set_board_values() for this AR9462; 6b-13: both bands */
static void
athn_set_board_values(athn_softc_t *sc, uint8_t txmask, uint8_t rxmask)
{
	static const uint32_t sw_chain[3] = {
		AR_PHY_SWITCH_CHAIN_0, AR_PHY_SWITCH_CHAIN_1,
		AR_PHY_SWITCH_CHAIN_2
	};
	static const uint32_t ext_atten[3] = {
		AR_PHY_EXT_ATTEN_CTL_0, AR_PHY_EXT_ATTEN_CTL_1,
		AR_PHY_EXT_ATTEN_CTL_2
	};
	static const uint32_t cca_ctrl[2] = {
		AR_PHY_CCA_CTRL_0, AR_PHY_CCA_CTRL_1
	};
	uint8_t fe = sc->sc_eep[EEP_FEATURE_ENABLE];
	uint8_t misc = sc->sc_eep[EEP_MISC_CONFIG];
	uint32_t data = 0, ko, kg;
	int chain, therm;
	uint8_t on;
	uint32_t freq = sc->sc_chan_req;
	boolean_t g5 = ATHN_IS_5G(freq);

	/* ar9003_hw_xpa_timing_control_apply(): not for AR9462 */

	/* ar9003_hw_xpa_bias_level_apply() */
	ATHN_RMW_FIELD(sc, AR_CH0_TOP, AR_CH0_TOP_XPABIASLVL,
	    sc->sc_eep[ATHN_MOD(g5, MOD_XPA_BIAS_LVL)]);

	/* ar9003_hw_ant_ctrl_apply() */
	ATHN_RMW_FIELD(sc, AR_PHY_SWITCH_COM, AR_SWITCH_TABLE_COM_AR9462_ALL,
	    athn_eep32(sc, ATHN_MOD(g5, MOD_ANT_CTRL_COMMON)));
	ATHN_RMW_FIELD(sc, AR_PHY_GLB_CONTROL, AR_SWITCH_TABLE_COM_SPDT_ALL,
	    athn_eep16(sc, ATHN_MOD(g5, MOD_SWITCHCOMSPDT)));
	athn_set_bit(sc, AR_PHY_GLB_CONTROL, AR_BTCOEX_CTRL_SPDT_ENABLE);
	ATHN_RMW_FIELD(sc, AR_PHY_SWITCH_COM_2, AR_SWITCH_TABLE_COM2_ALL,
	    athn_eep32(sc, ATHN_MOD(g5, MOD_ANT_CTRL_COMMON2)));
	if (rxmask == 0x2)
		ATHN_RMW_FIELD(sc, sw_chain[0], AR_SWITCH_TABLE_ALL,
		    athn_eep16(sc, ATHN_MOD(g5, MOD_ANT_CTRL_CHAIN) + 2));
	for (chain = 0; chain < 3; chain++) {
		if (((rxmask | txmask) >> chain) & 1)
			ATHN_RMW_FIELD(sc, sw_chain[chain], AR_SWITCH_TABLE_ALL,
			    athn_eep16(sc, ATHN_MOD(g5, MOD_ANT_CTRL_CHAIN) +
			    2 * chain));
	}

	/* ar9003_hw_drive_strength_apply(): miscConfiguration bit 0 */
	if (misc & 0x01)
		dev_err(sc->sc_dip, CE_WARN, "board: drive-strength override "
		    "requested but not ported, skipped");

	/* ar9003_hw_xlna_bias_strength_apply(): AR9300 only */

	/* ar9003_hw_atten_apply() (6b-13: 5 GHz values interpolated) */
	if (rxmask == 0x2) {
		ATHN_RMW_FIELD(sc, ext_atten[0],
		    AR_PHY_EXT_ATTEN_CTL_XATTEN1_DB,
		    athn_atten_get(sc, 1, B_FALSE, freq));
		ATHN_RMW_FIELD(sc, ext_atten[0],
		    AR_PHY_EXT_ATTEN_CTL_XATTEN1_MARGIN,
		    athn_atten_get(sc, 1, B_TRUE, freq));
	}
	for (chain = 0; chain < 3; chain++) {
		if (!((txmask >> chain) & 1))
			continue;
		ATHN_RMW_FIELD(sc, ext_atten[chain],
		    AR_PHY_EXT_ATTEN_CTL_XATTEN1_DB,
		    athn_atten_get(sc, chain, B_FALSE, freq));
		ATHN_RMW_FIELD(sc, ext_atten[chain],
		    AR_PHY_EXT_ATTEN_CTL_XATTEN1_MARGIN,
		    athn_atten_get(sc, chain, B_TRUE, freq));
	}

	/* ar9003_hw_quick_drop_apply(): AR9300/9580/9340 only */

	/* ar9003_hw_internal_regulator_apply(), AR9462 path */
	if (fe & 0x10)
		athn_write(sc, AR_PHY_PMU1, athn_eep32(sc, EEP_SWREG));
	else
		ATHN_RMW_FIELD(sc, AR_PHY_PMU1, AR_PHY_PMU1_PWD, 0x1);

	/* ar9003_hw_apply_tuning_caps() */
	if (fe & 0x40) {
		uint8_t caps = sc->sc_eep[EEP_TUNING_CAPS] & 0x7f;

		ATHN_RMW_FIELD(sc, AR_CH0_XTAL, AR_CH0_XTAL_CAPINDAC, caps);
		ATHN_RMW_FIELD(sc, AR_CH0_XTAL, AR_CH0_XTAL_CAPOUTDAC, caps);
	}

	/* ar9003_hw_apply_minccapwr_thresh(): misc_enable bit 2 (2 GHz), 3 (5 GHz) */
	if (sc->sc_eep[EEP_BASE_EXT1_MISC_ENABLE] & (g5 ? 0x08 : 0x04)) {
		for (chain = 0; chain < 2; chain++) {
			if (!((txmask >> chain) & 1))
				continue;
			ATHN_RMW_FIELD(sc, cca_ctrl[chain],
			    AR_PHY_EXT_CCA0_THRESH62_1,
			    sc->sc_eep[ATHN_MOD(g5, MOD_NF_THRESH_CH) + chain]);
		}
	}

	/* ar9003_hw_txend_to_xpa_off_apply() */
	ATHN_RMW_FIELD(sc, AR_PHY_XPA_TIMING_CTL,
	    AR_PHY_XPA_TIMING_CTL_TX_END_XPAB_OFF,
	    sc->sc_eep[ATHN_MOD(g5, MOD_TX_END_TO_XPA_OFF)]);
	ATHN_RMW_FIELD(sc, AR_PHY_XPA_TIMING_CTL,
	    AR_PHY_XPA_TIMING_CTL_TX_END_XPAA_OFF,
	    sc->sc_eep[ATHN_MOD(g5, MOD_TX_END_TO_XPA_OFF)]);

	/* ar9003_hw_thermometer_apply(), chip chainmask 3 */
	therm = ((misc >> 1) & 0x3) - 1;
	on = (therm < 0) ? 0 : 1;
	ATHN_RMW_FIELD(sc, AR_PHY_65NM_CH0_RXTX4,
	    AR_PHY_65NM_CH0_RXTX4_THERM_ON_OVR, on);
	ATHN_RMW_FIELD(sc, AR_PHY_65NM_CH1_RXTX4,
	    AR_PHY_65NM_CH0_RXTX4_THERM_ON_OVR, on);
	ATHN_RMW_FIELD(sc, AR_PHY_65NM_CH0_RXTX4,
	    AR_PHY_65NM_CH0_RXTX4_THERM_ON, therm == 0);
	ATHN_RMW_FIELD(sc, AR_PHY_65NM_CH1_RXTX4,
	    AR_PHY_65NM_CH0_RXTX4_THERM_ON, therm == 1);

	/* ar9003_hw_thermo_cal_apply(): OTP word 1 */
	if (!athn_otp_word(sc, 1, &data))
		data = 0;
	ko = data & 0xff;
	kg = (data >> 8) & 0xff;
	if (ko || kg) {
		ATHN_RMW_FIELD(sc, AR_PHY_BB_THERM_ADC_3,
		    AR_PHY_BB_THERM_ADC_3_THERM_ADC_OFFSET, ko);
		ATHN_RMW_FIELD(sc, AR_PHY_BB_THERM_ADC_3,
		    AR_PHY_BB_THERM_ADC_3_THERM_ADC_SCALE_GAIN, kg + 256);
	}

	ATHN_NOTE(sc, "board (%s GHz modal header): featureEnable 0x%02x, "
	    "misc 0x%02x, regulator %s (PMU1 0x%08x), tuning caps %s (XTAL "
	    "0x%08x)", g5 ? "5" : "2.4", fe, misc, (fe & 0x10) ? "programmed" : "off",
	    athn_read(sc, AR_PHY_PMU1), (fe & 0x40) ? "set" : "unchanged",
	    athn_read(sc, AR_CH0_XTAL));
	ATHN_NOTE(sc, "board: SWITCH_COM 0x%08x, COM_2 0x%08x, "
	    "CHAIN_0 0x%08x, CHAIN_1 0x%08x, GLB_CONTROL 0x%08x, CH0_TOP "
	    "0x%08x, EXT_ATTEN_CTL_0 0x%08x _1 0x%08x, XPA_TIMING_CTL 0x%08x",
	    athn_read(sc, AR_PHY_SWITCH_COM), athn_read(sc, AR_PHY_SWITCH_COM_2),
	    athn_read(sc, AR_PHY_SWITCH_CHAIN_0),
	    athn_read(sc, AR_PHY_SWITCH_CHAIN_1),
	    athn_read(sc, AR_PHY_GLB_CONTROL), athn_read(sc, AR_CH0_TOP),
	    athn_read(sc, AR_PHY_EXT_ATTEN_CTL_0),
	    athn_read(sc, AR_PHY_EXT_ATTEN_CTL_1),
	    athn_read(sc, AR_PHY_XPA_TIMING_CTL));
	ATHN_NOTE(sc, "board: thermometer %d, OTP word 1 0x%08x "
	    "(ko %u, kg %u), THERM_ADC_3 0x%08x, RXTX4 ch0 0x%08x ch1 0x%08x",
	    therm, data, ko, kg, athn_read(sc, AR_PHY_BB_THERM_ADC_3),
	    athn_read(sc, AR_PHY_65NM_CH0_RXTX4),
	    athn_read(sc, AR_PHY_65NM_CH1_RXTX4));
}

/* ath9k_hw_reset_opmode() for station mode, not associated */
static void
athn_reset_opmode(athn_softc_t *sc)
{
	const uint8_t *m = sc->sc_macaddr;
	uint32_t id1;

	athn_rmw(sc, AR_STA_ID1, sc->sc_staid1_11b | AR_STA_ID1_RTS_USE_DEF |
	    AR_STA_ID1_CRPT_MIC_ENABLE | AR_STA_ID1_MCAST_KSRCH,
	    ~AR_STA_ID1_SADH_MASK);

	/* ath_hw_setbssidmask(): our address, mask all ones */
	athn_write(sc, AR_STA_ID0, (uint32_t)m[0] | ((uint32_t)m[1] << 8) |
	    ((uint32_t)m[2] << 16) | ((uint32_t)m[3] << 24));
	id1 = athn_read(sc, AR_STA_ID1) & ~AR_STA_ID1_SADH_MASK;
	id1 |= (uint32_t)m[4] | ((uint32_t)m[5] << 8);
	athn_write(sc, AR_STA_ID1, id1);
	athn_write(sc, AR_BSSMSKL, 0xffffffff);
	athn_write(sc, AR_BSSMSKU, 0xffff);

	athn_write(sc, AR_DEF_ANTENNA, sc->sc_def_ant);
	athn_write(sc, AR_BSS_ID0, 0);		/* ath9k_hw_write_associd() */
	athn_write(sc, AR_BSS_ID1, 0);
	athn_write(sc, AR_ISR, 0xffffffff);
	athn_write(sc, AR_RSSI_THR, INIT_RSSI_THR);

	/* ath9k_hw_set_operating_mode(NL80211_IFTYPE_STATION) */
	athn_clr_bit(sc, AR_CFG, AR_CFG_AP_ADHOC_INDICATION);
	athn_rmw(sc, AR_STA_ID1, AR_STA_ID1_KSRCH_MODE,
	    AR_STA_ID1_STA_AP | AR_STA_ID1_ADHOC);
}

/*
 * ar9003_hw_set_channel(), AR9462, 40 MHz reference.  6b-13: 5 GHz:
 * channelSel = CHANSEL_5G(freq) >> 1 (doubler on), bMode 0; fractional
 * mode and the load sequence are the same.
 */
static void
athn_set_channel(athn_softc_t *sc, uint32_t freq, int ext)
{
	boolean_t g5 = ATHN_IS_5G(freq);
	/* 6b-14: ar9003_hw_set_channel() tunes to centers.synth_center */
	uint32_t sf = (uint32_t)((int)freq + 10 * ext);
	uint32_t sel = g5 ? ATHN_CHANSEL_5G(sf) >> 1 : ATHN_CHANSEL_2G(sf);
	uint32_t reg;

	/* bMode << 29: 1 = 2 GHz, 0 = 5 GHz */
	athn_write(sc, AR_PHY_SYNTH_CONTROL, g5 ? 0 : 1U << 29);
	ATHN_RMW_FIELD(sc, AR_PHY_65NM_CH0_SYNTH4,
	    AR_PHY_SYNTH4_LONG_SHIFT_SELECT, 1);
	reg = (sel << 2) | (1U << 30);			/* fractional mode */
	athn_write(sc, AR_PHY_65NM_CH0_SYNTH7, reg);
	athn_write(sc, AR_PHY_65NM_CH0_SYNTH7, reg | (1U << 31));	/* load */
	sc->sc_chan = freq;
	sc->sc_ext = ext;

	ATHN_NOTE(sc, "channel: %u MHz%s (synth %u MHz), channelSel 0x%06x, "
	    "SYNTH_CONTROL 0x%08x, SYNTH7 0x%08x, GEN_CTRL 0x%08x, "
	    "2040_MODE 0x%x", freq, ext > 0 ? " HT40+" : ext < 0 ? " HT40-" :
	    "", sf, sel, athn_read(sc, AR_PHY_SYNTH_CONTROL),
	    athn_read(sc, AR_PHY_65NM_CH0_SYNTH7),
	    athn_read(sc, AR_PHY_GEN_CTRL), athn_read(sc, AR_2040_MODE));
}

static const char *
athn_reset_3c1(athn_softc_t *sc)
{
	uint8_t txrx = sc->sc_eep[EEP_OFF_TXRXMASK];
	uint8_t txmask = (txrx >> 4) & 0xf, rxmask = txrx & 0xf;
	const uint32_t freq = sc->sc_chan_req;
	/* 6b-14: ath9k_hw_get_channel_centers(): synth 10 MHz off for HT40 */
	const int ext = sc->sc_ext_req;
	const uint32_t synth = (uint32_t)((int)freq + 10 * ext);

	ATHN_NOTE(sc, "board values, opmode and "
	    "channel tuning for %u MHz (synth centre %u MHz)", freq, synth);

	/* ath9k_hw_init_mfp() */
	ATHN_RMW_FIELD(sc, AR_AES_MUTE_MASK1, AR_AES_MUTE_MASK1_FC_MGMT,
	    0xc7ff);

	athn_set_delta_slope(sc, synth);
	ATHN_NOTE(sc, "delta slope: TIMING3 0x%08x, SGI_DELTA 0x%08x",
	    athn_read(sc, AR_PHY_TIMING3), athn_read(sc, AR_PHY_SGI_DELTA));

	/*
	 * ar9003_hw_spur_mitigate(); 6b-13: on 5 GHz no CCK spur is in
	 * range, so the MRC CCK part only clears its fields, as in ath9k
	 */
	athn_spur_mrc_cck(sc, freq);
	athn_spur_ofdm(sc, freq, ext);
	ATHN_NOTE(sc, "spur: CCK_SPUR_MIT 0x%08x, TIMING4 0x%08x, "
	    "SPUR_REG 0x%08x", athn_read(sc, AR_PHY_CCK_SPUR_MIT),
	    athn_read(sc, AR_PHY_TIMING4), athn_read(sc, AR_PHY_SPUR_REG));

	athn_set_board_values(sc, txmask, rxmask);

	athn_reset_opmode(sc);
	ATHN_NOTE(sc, "opmode: STA_ID0 0x%08x, STA_ID1 0x%08x, "
	    "DEF_ANTENNA 0x%x, CFG 0x%08x", athn_read(sc, AR_STA_ID0),
	    athn_read(sc, AR_STA_ID1), athn_read(sc, AR_DEF_ANTENNA),
	    athn_read(sc, AR_CFG));

	athn_set_channel(sc, freq, ext);
	/*
	 * ath9k_hw_set_clockrate(): 44 MHz on both (5 GHz with fast clock);
	 * 6b-14: twice that on 40 MHz
	 */
	sc->sc_clockrate = ATHN_IS_5G(freq) ? ATHN_CLOCK_FAST_RATE_5GHZ_OFDM :
	    ATHN_CLOCK_RATE_2GHZ_OFDM;
	if (ext != 0)
		sc->sc_clockrate *= 2;

	athn_log_rtc(sc, "after channel tuning");
	if ((athn_read(sc, AR_SREV) & AR_SREV_ID) != 0xff)
		return ("AR_SREV unreadable after the board values");
	return (NULL);
}

/*
 * Stage 4a: MAC-side parts of ath9k_hw_reset() that 3c-2 left out
 */

/*
 * Stage 6b-10: ath_hw_set_keycache_entry() for a CCMP key, in its pairs
 * of 32-bit writes (the key cache needs both halves), then
 * ath_hw_keysetmac(): the MAC shifted right by one, with
 * AR_KEYTABLE_VALID (a NULL MAC, as ath9k for a station's group keys:
 * zero).  sc_keymtx held, chip awake.
 */
static void
athn_key_write(athn_softc_t *sc, uint_t e, const uint8_t *k,
    const uint8_t *mac)
{
	uint32_t base = ATHN_KEYTABLE(e), lo = 0, hi = 0;

	athn_write(sc, base + 0, (uint32_t)k[0] | ((uint32_t)k[1] << 8) |
	    ((uint32_t)k[2] << 16) | ((uint32_t)k[3] << 24));
	athn_write(sc, base + 4, (uint32_t)k[4] | ((uint32_t)k[5] << 8));
	athn_write(sc, base + 8, (uint32_t)k[6] | ((uint32_t)k[7] << 8) |
	    ((uint32_t)k[8] << 16) | ((uint32_t)k[9] << 24));
	athn_write(sc, base + 12, (uint32_t)k[10] | ((uint32_t)k[11] << 8));
	athn_write(sc, base + 16, (uint32_t)k[12] | ((uint32_t)k[13] << 8) |
	    ((uint32_t)k[14] << 16) | ((uint32_t)k[15] << 24));
	athn_write(sc, base + 20, ATHN_KEYTABLE_TYPE_CCM);
	if (mac != NULL) {
		hi = (uint32_t)mac[4] | ((uint32_t)mac[5] << 8);
		lo = (uint32_t)mac[0] | ((uint32_t)mac[1] << 8) |
		    ((uint32_t)mac[2] << 16) | ((uint32_t)mac[3] << 24);
		lo = (lo >> 1) | ((hi & 1) << 31);
		hi >>= 1;
	}
	athn_write(sc, base + 24, lo);
	/*
	 * ath_hw_keysetmac(): AR_KEYTABLE_VALID says the MAC is a unicast
	 * sender that must match; a multicast MAC goes in without it
	 * (6b-10c: group key, multicast key search)
	 */
	athn_write(sc, base + 28, hi | ((mac != NULL && (mac[0] & 0x01)) ?
	    0 : ATHN_KEYTABLE_VALID));
}

/* ath_hw_keyreset(): no key, type "clear", no MAC, not valid */
static void
athn_key_clear(athn_softc_t *sc, uint_t e)
{
	uint32_t base = ATHN_KEYTABLE(e);

	athn_write(sc, base + 0, 0);
	athn_write(sc, base + 4, 0);
	athn_write(sc, base + 8, 0);
	athn_write(sc, base + 12, 0);
	athn_write(sc, base + 16, 0);
	athn_write(sc, base + 20, ATHN_KEYTABLE_TYPE_CLR);
	athn_write(sc, base + 24, 0);
	athn_write(sc, base + 28, 0);
}

/*
 * Stage 5c: ath_hw_keyreset() for every key cache entry: no keys, type
 * "clear", no MAC, not valid.  ath9k does this once at init; athn does
 * it on every reset.  Stage 6b-10: then the CCMP keys net80211 gave the
 * chip are written again (a reset clears them anyway), and from here on
 * a new key goes straight into the chip.
 */
static void
athn_keycache_reset(athn_softc_t *sc)
{
	uint32_t e;
	uint_t n = 0;

	if (sc->sc_keymtx_init)
		mutex_enter(&sc->sc_keymtx);
	for (e = 0; e < ATHN_KEYCACHE_SIZE; e++)
		athn_key_clear(sc, e);
	if (!sc->sc_keycache_logged) {
		sc->sc_keycache_logged = B_TRUE;
		ATHN_DBG(sc->sc_dip, "key cache cleared: %u entries, "
		    "entry 0 type 0x%x MAC1 0x%08x, entry 127 type 0x%x",
		    ATHN_KEYCACHE_SIZE, athn_read(sc, ATHN_KEYTABLE(0) + 20),
		    athn_read(sc, ATHN_KEYTABLE(0) + 28),
		    athn_read(sc, ATHN_KEYTABLE(127) + 20));
	}
	if (!sc->sc_keymtx_init)
		return;
	for (e = 0; e < IEEE80211_KEY_MAX; e++) {
		athn_hwkey_t *hk = &sc->sc_hwkey[e];

		if (!hk->hk_valid)
			continue;
		athn_key_write(sc, hk->hk_entry, hk->hk_key,
		    ATHN_HK_MAC(hk));
		n++;
	}
	sc->sc_key_hwok = B_TRUE;
	if (n > 0) {
		sc->sc_key_reloads++;
		if (!sc->sc_key_reload_logged) {
			sc->sc_key_reload_logged = B_TRUE;
			ATHN_DBG(sc->sc_dip, "key cache: %u key(s) "
			    "written again after a reset (first time; counted "
			    "from here on)", n);
		}
	}
	mutex_exit(&sc->sc_keymtx);
}

/* Stage 6b-10: the chip is going down or into a reset: no key writes */
static void
athn_key_hwoff(athn_softc_t *sc)
{
	if (!sc->sc_keymtx_init)
		return;
	mutex_enter(&sc->sc_keymtx);
	sc->sc_key_hwok = B_FALSE;
	mutex_exit(&sc->sc_keymtx);
}

/*
 * Stage 6b-10: net80211's key callbacks (ic_crypto), as arn's and
 * ath9k's ath_key_config().  net80211 here has only the four global key
 * slots: wpad puts the pairwise key in slot 0 (the AP's MAC) and the
 * group key in slot 1 or 2 (broadcast address), and wl_set_wpakey()
 * fixes wk_keyix to the slot, so cs_key_alloc is not asked for WPA keys
 * (it answers as net80211's default does).  With athn_hwcrypt_rx 1
 * net80211 sees IEEE80211_C_AES_CCM and leaves IEEE80211_KEY_SWCRYPT
 * off for CCMP keys: those go into the chip, the pairwise key at entry
 * 4 + key id with the AP's MAC (unicast frames are matched by the
 * sender), a group key at its key id with no MAC, as ath9k does for a
 * station.  Every other key stays in software (no entry).  Called with
 * ic_genlock held.
 */
static int
athn_key_alloc(ieee80211com_t *ic, const struct ieee80211_key *k,
    ieee80211_keyix *keyix, ieee80211_keyix *rxkeyix)
{
	*keyix = 0;
	*rxkeyix = IEEE80211_KEYIX_NONE;
	return (1);
}

static int
athn_key_delete(ieee80211com_t *ic, const struct ieee80211_key *k)
{
	athn_softc_t *sc = (athn_softc_t *)ic;
	uint_t kid = k->wk_keyix;
	athn_hwkey_t *hk;

	if (kid >= IEEE80211_KEY_MAX || !sc->sc_keymtx_init)
		return (1);
	mutex_enter(&sc->sc_keymtx);
	hk = &sc->sc_hwkey[kid];
	if (hk->hk_valid) {
		if (sc->sc_key_hwok)
			athn_key_clear(sc, hk->hk_entry);
		ATHN_DBG(sc->sc_dip, "key cache: entry %u cleared "
		    "(key id %u deleted)", hk->hk_entry, kid);
		bzero(hk, sizeof (*hk));
		sc->sc_key_dels++;
	}
	mutex_exit(&sc->sc_keymtx);
	return (1);
}

static int
athn_key_set(ieee80211com_t *ic, const struct ieee80211_key *k,
    const uint8_t mac[IEEE80211_ADDR_LEN])
{
	athn_softc_t *sc = (athn_softc_t *)ic;
	uint_t kid = k->wk_keyix, e;
	athn_hwkey_t *hk;
	boolean_t pw;
	char mb[18];

	if (kid >= IEEE80211_KEY_MAX || !sc->sc_keymtx_init)
		return (1);
	/*
	 * 6b-10b: wpad gives a group key the MAC 00:00:00:00:00:00, not the
	 * broadcast address (6b-10 took it for a pairwise key at entry 5,
	 * and the chip decrypted no group frame): pairwise only with a real
	 * unicast MAC and key id 0.
	 */
	pw = (kid == 0 && mac != NULL && !(mac[0] & 0x01) &&
	    (mac[0] | mac[1] | mac[2] | mac[3] | mac[4] | mac[5]) != 0);
	mutex_enter(&sc->sc_keymtx);
	hk = &sc->sc_hwkey[kid];
	if (!sc->sc_hwc || k->wk_cipher == NULL ||
	    k->wk_cipher->ic_cipher != IEEE80211_CIPHER_AES_CCM ||
	    (k->wk_flags & IEEE80211_KEY_SWCRYPT) || k->wk_keylen != 16) {
		/* software: net80211 does it; no entry for this key id */
		if (hk->hk_valid) {
			if (sc->sc_key_hwok)
				athn_key_clear(sc, hk->hk_entry);
			bzero(hk, sizeof (*hk));
		}
		sc->sc_key_soft++;
		ATHN_DBG(sc->sc_dip, "key id %u: %s key, %s in "
		    "software (net80211)", kid, pw ? "pairwise" : "group",
		    k->wk_cipher != NULL ? k->wk_cipher->ic_name : "?");
		mutex_exit(&sc->sc_keymtx);
		return (1);
	}
	e = pw ? ATHN_KEY_PAIRWISE + kid : kid;
	if (hk->hk_valid && hk->hk_entry != e && sc->sc_key_hwok)
		athn_key_clear(sc, hk->hk_entry);
	hk->hk_valid = B_TRUE;
	hk->hk_pairwise = pw;
	hk->hk_entry = (uint8_t)e;
	bcopy(k->wk_key, hk->hk_key, 16);
	if (pw) {
		bcopy(mac, hk->hk_mac, 6);
	} else if (ic->ic_bss != NULL) {
		/*
		 * 6b-10c: the chip searches multicast frames by sender
		 * (AR_STA_ID1_MCAST_KSRCH): 6b-10b's group key with no MAC
		 * was never found (key-miss on every group frame).  As
		 * FreeBSD's ath on this hardware: the AP's address with the
		 * multicast bit set.
		 */
		bcopy(ic->ic_bss->in_bssid, hk->hk_mac, 6);
		hk->hk_mac[0] |= 0x01;
	} else {
		bzero(hk->hk_mac, 6);
	}
	sc->sc_key_writes++;
	if (sc->sc_key_hwok) {
		athn_key_write(sc, e, hk->hk_key, ATHN_HK_MAC(hk));
		ATHN_DBG(sc->sc_dip, "key cache: entry %u <- key id %u, "
		    "CCMP %s key%s%s (read back: type 0x%x, MAC1 0x%08x)", e,
		    kid, pw ? "pairwise" : "group", ATHN_HK_MAC(hk) != NULL ?
		    ", MAC " : "", ATHN_HK_MAC(hk) != NULL ?
		    athn_macstr(hk->hk_mac, mb) : "",
		    athn_read(sc, ATHN_KEYTABLE(e) + 20),
		    athn_read(sc, ATHN_KEYTABLE(e) + 28));
	} else {
		ATHN_DBG(sc->sc_dip, "key cache: key id %u (CCMP %s) "
		    "kept for entry %u, written at the next reset (chip not "
		    "ready)", kid, pw ? "pairwise" : "group", e);
	}
	mutex_exit(&sc->sc_keymtx);
	return (1);
}

/* ath9k_hw_init_queues(): only the queue set up in attach is active */
static void
athn_init_queues(athn_softc_t *sc)
{
	int i;

	for (i = 0; i < AR_NUM_DCU; i++)
		athn_write(sc, AR_DQCUMASK_0 + (i << 2), 1U << i);
	/* stage 5a: ath9k_hw_resettxqueue() for all, so our queue's set up */
	if (sc->sc_ah9k != NULL) {
		athn_ath9k_txq_reset_all(sc->sc_ah9k);
		/* 6b-11: ath9k_hw_resettxqueue() just set AR_Q_DESC_CRCCHK_EN */
		sc->sc_crcchk_cur = athn_tx_crcchk != 0;
		athn_write(sc, AR_Q_DESC_CRCCHK,
		    sc->sc_crcchk_cur ? AR_Q_DESC_CRCCHK_EN : 0);
	}
}

/*
 * ath9k_hw_init_interrupt_masks(), AR9300 2.0+, station, RX interrupt
 * mitigation on, TX mitigation off, no MSI.  Host interrupts stay off:
 * AR_IER and the async enable are cleared (ath9k_hw_kill_interrupts)
 * and the sync mask is 0, so nothing reaches the PCI interrupt line.
 */
static void
athn_init_interrupt_masks(athn_softc_t *sc)
{
	uint32_t imr = AR_IMR_TXERR | AR_IMR_TXURN | AR_IMR_RXERR |
	    AR_IMR_RXORN | AR_IMR_BCNMISC | AR_IMR_RXOK_HP |
	    AR_IMR_RXINTM | AR_IMR_RXMINTR | AR_IMR_TXOK;

	athn_write(sc, AR_IER, 0);
	athn_write(sc, AR_INTR_ASYNC_ENABLE, 0);

	athn_write(sc, AR_IMR, imr);
	sc->sc_imrs2 |= AR_IMR_S2_GTT;
	athn_write(sc, AR_IMR_S2, sc->sc_imrs2);
	athn_write(sc, AR_INTR_SYNC_CAUSE, 0xffffffff);
	athn_write(sc, AR_INTR_SYNC_ENABLE, AR_INTR_SYNC_DEFAULT);
	athn_write(sc, AR_INTR_SYNC_MASK, 0);
	athn_write(sc, AR_INTR_PRIO_ASYNC_ENABLE, 0);
	athn_write(sc, AR_INTR_PRIO_ASYNC_MASK, 0);
	athn_write(sc, AR_INTR_PRIO_SYNC_ENABLE, 0);
	athn_write(sc, AR_INTR_PRIO_SYNC_MASK, 0);
}

/* ath9k_hw_init_qos() */
static void
athn_init_qos(athn_softc_t *sc)
{
	athn_write(sc, AR_MIC_QOS_CONTROL, 0x100aa);
	athn_write(sc, AR_MIC_QOS_SELECT, 0x3210);
	athn_write(sc, AR_QOS_NO_ACK,
	    ((2U << AR_QOS_NO_ACK_TWO_BIT_S) & AR_QOS_NO_ACK_TWO_BIT) |
	    ((5U << AR_QOS_NO_ACK_BIT_OFF_S) & AR_QOS_NO_ACK_BIT_OFF) |
	    ((0U << AR_QOS_NO_ACK_BYTE_OFF_S) & AR_QOS_NO_ACK_BYTE_OFF));
	athn_write(sc, AR_TXOP_X, AR_TXOP_X_VAL);
	athn_write(sc, AR_TXOP_0_3, 0xffffffff);
	athn_write(sc, AR_TXOP_4_7, 0xffffffff);
	athn_write(sc, AR_TXOP_8_11, 0xffffffff);
	athn_write(sc, AR_TXOP_12_15, 0xffffffff);
}

/*
 * ath9k_hw_init_global_settings(), 2 GHz full rate, slot time 9 us,
 * coverage class 0, no dynamic ACK, no global TX timeout.  misc_mode is
 * AR_PCU_MIC_NEW_LOC_ENA | AR_PCU_ALWAYS_PERFORM_KEYSEARCH (ath9k
 * fill_cap_info for AR9300 2.0+).
 */
static void
athn_init_global_settings(athn_softc_t *sc)
{
	uint_t clk = sc->sc_clockrate;
	uint32_t reg, eifs, rx_lat, tx_lat, v;
	boolean_t g5 = ATHN_IS_5G(sc->sc_chan);
	/* 6b-13: SIFS 16 us on 5 GHz (ath9k_hw_init_global_settings()) */
	int slottime = 9, sifstime = g5 ? 16 : 10, ack, cts;

	athn_set_bit(sc, AR_PCU_MISC, AR_PCU_MIC_NEW_LOC_ENA |
	    AR_PCU_ALWAYS_PERFORM_KEYSEARCH);

	eifs = athn_read(sc, AR_D_GBL_IFS_EIFS) / clk;
	reg = athn_read(sc, AR_USEC);
	rx_lat = (reg & AR_USEC_RX_LAT) >> AR_USEC_RX_LAT_S;
	tx_lat = (reg & AR_USEC_TX_LAT) >> AR_USEC_TX_LAT_S;

	ack = slottime + sifstime;
	cts = ack;
	if (!g5) {
		ack += 64 - sifstime - slottime;	/* 2 GHz early-ACK workaround */
		cts += 48 - sifstime - slottime;
	}

	v = (sifstime - 2) * clk;
	athn_write(sc, AR_D_GBL_IFS_SIFS, v > 0xffff ? 0xffff : v);
	v = slottime * clk;
	athn_write(sc, AR_D_GBL_IFS_SLOT, v > 0xffff ? 0xffff : v);
	ATHN_RMW_FIELD(sc, AR_TIME_OUT, AR_TIME_OUT_ACK, ack * clk);
	ATHN_RMW_FIELD(sc, AR_TIME_OUT, AR_TIME_OUT_CTS, cts * clk);
	athn_write(sc, AR_D_GBL_IFS_EIFS, eifs * clk);
	athn_rmw(sc, AR_USEC, (clk - 1) |
	    ((rx_lat << AR_USEC_RX_LAT_S) & AR_USEC_RX_LAT) |
	    ((tx_lat << AR_USEC_TX_LAT_S) & AR_USEC_TX_LAT),
	    AR_USEC_TX_LAT | AR_USEC_RX_LAT | AR_USEC_USEC);
	ATHN_NOTE(sc, "global: SIFS %d us, slot %d us, ACK timeout %d us, CTS "
	    "%d us, EIFS %u us, clock %u MHz, USEC 0x%08x", sifstime, slottime,
	    ack, cts, eifs, clk, athn_read(sc, AR_USEC));
}

/*
 * ath9k_hw_set_dma(), AR9300 2.0+, ending (stage 5a) with
 * ath9k_hw_reset_txstatus_ring(): ring cleared, start/end registers set.
 */
/* 6b-11: athn_tx_dmasz, 5 (128 bytes, ath9k) if out of range */
static int
athn_dmasz(void)
{
	return (athn_tx_dmasz >= 0 && athn_tx_dmasz <= 7 ? athn_tx_dmasz :
	    AR_TXCFG_DMASZ_128B);
}

static void
athn_set_dma(athn_softc_t *sc)
{
	sc->sc_dmasz_cur = athn_dmasz();		/* 6b-11 (ath9k: 128B) */
	athn_rmw(sc, AR_TXCFG, (uint32_t)sc->sc_dmasz_cur,
	    AR_TXCFG_DMASZ_MASK);
	athn_rmw(sc, AR_RXCFG, AR_RXCFG_DMASZ_128B, AR_RXCFG_DMASZ_MASK);
	athn_write(sc, AR_RXFIFO_CFG, 0x200);
	ATHN_RMW_FIELD(sc, AR_RXBP_THRESH, AR_RXBP_THRESH_HP, 0x1);
	ATHN_RMW_FIELD(sc, AR_RXBP_THRESH, AR_RXBP_THRESH_LP, 0x1);
	/* ath9k_hw_set_rx_bufsize() */
	athn_write(sc, AR_DATABUF_SIZE,
	    (ATHN_RXBUF_SIZE - ATHN_RXS_LEN) & AR_DATABUF_SIZE_MASK);
	athn_write(sc, AR_PCU_TXBUF_CTRL, AR_PCU_TXBUF_CTRL_USABLE_SIZE);
	if (sc->sc_ah9k != NULL && sc->sc_tx_ready) {
		/* 6b-11: which status ring, taken at a reset only */
		int big = athn_txsts_big != 0 && sc->sc_txsts2.db_kaddr != NULL;

		if (big != sc->sc_txsts_big_cur) {
			athn_dmabuf_t *r = big ? &sc->sc_txsts2 : &sc->sc_txsts;

			athn_ath9k_txsts_setup(sc->sc_ah9k, r->db_kaddr,
			    r->db_paddr, big ? ATHN_TXSTS2_N : ATHN_TXSTS_N);
			sc->sc_txsts_cur = r;
			sc->sc_txsts_big_cur = big;
			ATHN_DBG(sc->sc_dip, "TX status ring now %d "
			    "entries at 0x%08x (athn_txsts_big %d)",
			    big ? ATHN_TXSTS2_N : ATHN_TXSTS_N, r->db_paddr,
			    athn_txsts_big);
		}
		athn_ath9k_txsts_reset(sc->sc_ah9k);
	}
}

/*
 * Stage 4a: EDMA receive
 */

static ddi_dma_attr_t athn_rx_dma_attr = {
	DMA_ATTR_V0,		/* dma_attr_version */
	0,			/* dma_attr_addr_lo */
	0xffffffffULL,		/* dma_attr_addr_hi: RXDP is 32 bits */
	0xffffffffULL,		/* dma_attr_count_max */
	64,			/* dma_attr_align */
	0xfff,			/* dma_attr_burstsizes */
	1,			/* dma_attr_minxfer */
	0xffffffffULL,		/* dma_attr_maxxfer */
	0xffffffffULL,		/* dma_attr_seg */
	1,			/* dma_attr_sgllen */
	1,			/* dma_attr_granular */
	0			/* dma_attr_flags */
};

static ddi_device_acc_attr_t athn_rx_acc_attr = {
	DDI_DEVICE_ATTR_V0,
	DDI_STRUCTURE_LE_ACC,	/* RX status words are little-endian */
	DDI_STRICTORDER_ACC,
	DDI_DEFAULT_ACC
};

static void
athn_rx_free(athn_softc_t *sc)
{
	int q, i;

	for (q = 0; q < 2; q++) {
		for (i = 0; i < ATHN_RXQ_MAXBUF; i++) {
			athn_rxbuf_t *rb = &sc->sc_rxq[q].q_buf[i];

			if (rb->rb_paddr != 0)
				(void) ddi_dma_unbind_handle(rb->rb_dmah);
			if (rb->rb_acch != NULL)
				ddi_dma_mem_free(&rb->rb_acch);
			if (rb->rb_dmah != NULL)
				ddi_dma_free_handle(&rb->rb_dmah);
			bzero(rb, sizeof (*rb));
		}
		sc->sc_rxq[q].q_nbuf = 0;
	}
}

static boolean_t
athn_rx_alloc(athn_softc_t *sc)
{
	int nbuf[2] = { ATHN_RXQ_HP_NBUF, ATHN_RXQ_LP_NBUF };
	ddi_dma_cookie_t cookie;
	uint_t ccount;
	size_t len;
	int q, i;

	/* stage 6b-4: LP ring size from athn_rx_lp_nbuf */
	nbuf[1] = athn_rx_lp_nbuf < 16 ? 16 :
	    (athn_rx_lp_nbuf > ATHN_RXQ_LP_NBUF ? ATHN_RXQ_LP_NBUF :
	    athn_rx_lp_nbuf);
	for (q = 0; q < 2; q++) {
		for (i = 0; i < nbuf[q]; i++) {
			athn_rxbuf_t *rb = &sc->sc_rxq[q].q_buf[i];

			if (ddi_dma_alloc_handle(sc->sc_dip, &athn_rx_dma_attr,
			    DDI_DMA_SLEEP, NULL, &rb->rb_dmah) != DDI_SUCCESS) {
				rb->rb_dmah = NULL;
				goto fail;
			}
			if (ddi_dma_mem_alloc(rb->rb_dmah, ATHN_RXBUF_SIZE,
			    &athn_rx_acc_attr, DDI_DMA_CONSISTENT,
			    DDI_DMA_SLEEP, NULL, &rb->rb_kaddr, &len,
			    &rb->rb_acch) != DDI_SUCCESS) {
				rb->rb_acch = NULL;
				goto fail;
			}
			if (ddi_dma_addr_bind_handle(rb->rb_dmah, NULL,
			    rb->rb_kaddr, ATHN_RXBUF_SIZE,
			    DDI_DMA_READ | DDI_DMA_CONSISTENT, DDI_DMA_SLEEP,
			    NULL, &cookie, &ccount) != DDI_DMA_MAPPED ||
			    ccount != 1) {
				goto fail;
			}
			rb->rb_paddr = (uint32_t)cookie.dmac_laddress;
			bzero(rb->rb_kaddr, ATHN_RXBUF_SIZE);
			sc->sc_rxq[q].q_nbuf++;
		}
	}
	return (B_TRUE);

fail:
	dev_err(sc->sc_dip, CE_WARN, "RX DMA buffer allocation failed "
	    "(queue %d, buffer %d)", q, i);
	athn_rx_free(sc);
	return (B_FALSE);
}

/* Clear a buffer's status words and hand it (back) to the chip */
static void
athn_rx_push(athn_softc_t *sc, int q, athn_rxbuf_t *rb)
{
	bzero(rb->rb_kaddr, ATHN_RXS_LEN);
	(void) ddi_dma_sync(rb->rb_dmah, 0, ATHN_RXS_LEN, DDI_DMA_SYNC_FORDEV);
	athn_write(sc, q == ATHN_RXQ_HP ? AR_HP_RXDP : AR_LP_RXDP,
	    rb->rb_paddr);	/* ath9k_hw_addrxbuf_edma() */
}

/* ath9k_hw_setrxfilter() */
static void
athn_set_rxfilter(athn_softc_t *sc, uint32_t bits)
{
	athn_write(sc, AR_RX_FILTER, bits);
	athn_write(sc, AR_PHY_ERR, 0);
	athn_clr_bit(sc, AR_RXCFG, AR_RXCFG_ZLFDMA);
}

/*
 * ath_edma_start_recv(): rxena, fill HP then LP FIFO, ath_opmode_init()
 * (filter, BSSID mask and opmode are already set by the reset; the
 * multicast filter is opened), ath9k_hw_startpcureceive() (MIB counters
 * on; ANI is not ported, so ath9k_ani_reset() is skipped).
 */
static void
athn_rx_start(athn_softc_t *sc)
{
	int q, i;

	athn_write(sc, AR_CR, 0);			/* ar9003_hw_rx_enable */
	for (q = 0; q < 2; q++) {
		sc->sc_rxq[q].q_head = 0;
		for (i = 0; i < sc->sc_rxq[q].q_nbuf; i++)
			athn_rx_push(sc, q, &sc->sc_rxq[q].q_buf[i]);
	}
	athn_set_rxfilter(sc, ATH9K_RX_FILTER_UCAST | ATH9K_RX_FILTER_BCAST |
	    ATH9K_RX_FILTER_MCAST | ATH9K_RX_FILTER_BEACON |
	    ATH9K_RX_FILTER_CONTROL_WRAPPER |
	    (sc->sc_ampdu_on ? ATH9K_RX_FILTER_COMP_BAR : 0) |	/* 6b-4 */
	    (sc->sc_promisc ? ATH9K_RX_FILTER_PROM : 0));
	athn_write(sc, AR_MCAST_FIL0, 0xffffffff);
	athn_write(sc, AR_MCAST_FIL1, 0xffffffff);

	/* ath9k_enable_mib_counters() */
	athn_write(sc, AR_FILT_OFDM, 0);
	athn_write(sc, AR_FILT_CCK, 0);
	athn_write(sc, AR_MIBC, ~(AR_MIBC_COW | AR_MIBC_FMC | AR_MIBC_CMC |
	    AR_MIBC_MCS) & 0x0f);
	athn_write(sc, AR_PHY_ERR_MASK_1, AR_PHY_ERR_OFDM_TIMING);
	athn_write(sc, AR_PHY_ERR_MASK_2, AR_PHY_ERR_CCK_TIMING);

	athn_clr_bit(sc, AR_DIAG_SW, AR_DIAG_RX_DIS | AR_DIAG_RX_ABORT);
	sc->sc_rx_on = B_TRUE;
}

/*
 * ath_stoprecv(): ath9k_hw_abortpcurecv(), filter 0,
 * ath9k_hw_stopdmarecv().  Returns B_FALSE if RX DMA didn't stop.
 */
static boolean_t
athn_rx_stop(athn_softc_t *sc)
{
	int i;

	athn_set_bit(sc, AR_DIAG_SW, AR_DIAG_RX_ABORT | AR_DIAG_RX_DIS);
	athn_set_rxfilter(sc, 0);
	athn_write(sc, AR_MACMISC,
	    (AR_MACMISC_DMA_OBS_LINE_8 << AR_MACMISC_DMA_OBS_S) |
	    (AR_MACMISC_MISC_OBS_BUS_1 << AR_MACMISC_MISC_OBS_BUS_MSB_S));
	athn_write(sc, AR_CR, AR_CR_RXD);
	sc->sc_rx_on = B_FALSE;

	for (i = AH_RX_STOP_DMA_TIMEOUT / AH_TIME_QUANTUM; i != 0; i--) {
		if ((athn_read(sc, AR_CR) & AR_CR_RXE) == 0)
			return (B_TRUE);
		drv_usecwait(AH_TIME_QUANTUM);
	}
	dev_err(sc->sc_dip, CE_WARN, "RX DMA failed to stop: AR_CR 0x%08x, "
	    "AR_DIAG_SW 0x%08x, DMADBG_7 0x%08x", athn_read(sc, AR_CR),
	    athn_read(sc, AR_DIAG_SW), athn_read(sc, AR_DMADBG_7));
	return (B_FALSE);
}

static struct athn_bss *
athn_bss_find(athn_softc_t *sc, const uint8_t *bssid)
{
	int i;

	for (i = 0; i < sc->sc_nbss; i++)
		if (bcmp(sc->sc_bss[i].b_bssid, bssid, 6) == 0)
			return (&sc->sc_bss[i]);
	if (sc->sc_nbss >= ATHN_MAX_BSS)
		return (NULL);
	bzero(&sc->sc_bss[sc->sc_nbss], sizeof (struct athn_bss));
	bcopy(bssid, sc->sc_bss[sc->sc_nbss].b_bssid, 6);
	sc->sc_bss[sc->sc_nbss].b_rssi = -128;
	return (&sc->sc_bss[sc->sc_nbss++]);
}

/*
 * Beacon or probe response: BSSID (addr3), SSID and DS channel IEs; HT
 * capabilities / operation (6b-14), country (6b-17)
 */
static void
athn_rx_mgmt(athn_softc_t *sc, const uint8_t *f, uint_t len, int rssi,
    uint_t rxchan, boolean_t probe_resp, athn_rxstats_t *st)
{
	struct athn_bss *b;
	boolean_t isnew;
	uint_t off, ielen, i;

	if (len < 24 + 12)
		return;
	b = athn_bss_find(sc, f + 16);
	if (b == NULL)
		return;
	isnew = (b->b_count == 0);
	b->b_count++;
	b->b_probe_resp |= probe_resp;
	b->b_capinfo = f[34] | (f[35] << 8);
	if (rssi > b->b_rssi) {
		b->b_rssi = rssi;
		b->b_rx_chan = rxchan;
	}
	if (isnew)
		st->new_bss++;

	for (off = 36; off + 2 <= len; off += 2 + ielen) {
		ielen = f[off + 1];
		if (off + 2 + ielen > len)
			break;
		if (f[off] == 0 && ielen <= 32) {		/* SSID */
			b->b_ssid_len = ielen;
			for (i = 0; i < ielen; i++) {
				uint8_t c = f[off + 2 + i];
				b->b_ssid[i] = (c >= 0x20 && c < 0x7f) ? c : '?';
			}
			b->b_ssid[ielen] = '\0';
		} else if (f[off] == 3 && ielen == 1) {		/* DS params */
			b->b_ie_chan = f[off + 2];
		} else if (f[off] == 45 && ielen >= 26) {	/* 6b-14: HT cap */
			b->b_htcap = f[off + 2] | (f[off + 3] << 8);
			b->b_ht_seen = B_TRUE;
		} else if (f[off] == 61 && ielen >= 22) {	/* HT operation */
			b->b_htop_chan = f[off + 2];
			b->b_htop1 = f[off + 3];
		} else if (f[off] == 7 && ielen >= 3) {	/* 6b-17: country */
			uint_t nt = (ielen - 3) / 3;	/* a pad byte is dropped */

			b->b_cc_seen = B_TRUE;
			for (i = 0; i < 3; i++) {
				uint8_t c = f[off + 2 + i];
				b->b_cc[i] = (c >= 0x20 && c < 0x7f) ? c : '?';
			}
			if (nt > ATHN_CC_MAXT)
				nt = ATHN_CC_MAXT;
			b->b_cc_n = (uint8_t)nt;
			for (i = 0; i < nt; i++) {
				b->b_cc_t[i][0] = f[off + 5 + 3 * i];
				b->b_cc_t[i][1] = f[off + 6 + 3 * i];
				b->b_cc_t[i][2] = f[off + 7 + 3 * i];
			}
		}
	}
}

/*
 * Copy a received frame (FCS already removed) for net80211; delivered by
 * the soft interrupt.  Called with sc_mtx held (handler) or with
 * interrupts off.
 */
/* 6b-16: histogram slot for a time in us */
static int
athn_rxh(uint_t us)
{
	return (us < 20 ? 0 : us < 50 ? 1 : us < 100 ? 2 : us < 200 ? 3 :
	    us < 500 ? 4 : us < 1000 ? 5 : us < 2000 ? 6 : 7);
}

/* 6b-16: an up-queue full (or no memory), counted */
static void
athn_upq_drop(athn_softc_t *sc)
{
	sc->sc_up_dropped++;
	sc->sc_rxl[0].upq_drop++;
	sc->sc_rxl[1].upq_drop++;
}

/*
 * 6b-16: put a frame on the up-queue with the RX interrupt's time (or
 * now, when polled with interrupts off) and its ATHN_UPF_* flags.
 * sc_mtx held (or interrupts off); the caller checked for room.
 */
static void
athn_upq_put(athn_softc_t *sc, mblk_t *mp, int rssi, uint8_t fl)
{
	uint_t slot = (sc->sc_upq_head + sc->sc_upq_n) % ATHN_UPQ_LEN;
	int k;

	sc->sc_upq[slot] = mp;
	sc->sc_upq_rssi[slot] = rssi < 0 ? 0 : rssi;
	sc->sc_upq_t[slot] = sc->sc_rx_tin != 0 ? sc->sc_rx_tin : gethrtime();
	sc->sc_upq_fl[slot] = fl;
	sc->sc_upq_n++;
	sc->sc_upq_in++;
	for (k = 0; k < 2; k++)
		if (sc->sc_upq_n > sc->sc_rxl[k].upq_most)
			sc->sc_rxl[k].upq_most = sc->sc_upq_n;
}

static void
athn_rx_queue(athn_softc_t *sc, const uint8_t *f, uint_t len, int rssi)
{
	mblk_t *mp;

	if (sc->sc_upq_n >= ATHN_UPQ_LEN ||
	    (mp = allocb(len, BPRI_MED)) == NULL) {
		athn_upq_drop(sc);
		return;
	}
	bcopy(f, mp->b_wptr, len);
	mp->b_wptr += len;
	athn_upq_put(sc, mp, rssi, 0);
}

/*
 * Stage 6b-10: a protected data frame with CCMP keys in the chip
 * (athn_hwcrypt_rx 1).  The chip decrypted it when it found a key (no
 * AR_KeyMiss, no decrypt-busy; a decrypt-CRC error never gets here, the
 * frame isn't OK): the body is plain, the CCMP header and the MIC are
 * still there, and net80211 (no SWCRYPT on the key) only checks the PN
 * for replays and strips them -- after its A-MPDU reordering, which a
 * PN check here would not survive.  ath9k treats it the same way
 * (RX_FLAG_DECRYPTED).  Its plaintext must start as an MSDU does
 * (LLC/SNAP AA AA 03) unless it is an A-MSDU: otherwise it is dropped.
 * A frame the chip did not decrypt although its key id has a key in the
 * chip (or net80211 has a hardware key there that the chip doesn't have
 * yet) is dropped: net80211 would pass it on undecrypted.  Any other
 * one (a key in software, e.g. TKIP) goes to net80211 to decrypt.
 * B_FALSE: drop.  sc_mtx held.
 */
static boolean_t
athn_rx_hwcrypt(athn_softc_t *sc, const uint8_t *f, uint_t len, uint_t hdr,
    uint_t pad, uint32_t s11)
{
	ieee80211com_t *ic = &sc->sc_ic;
	const uint8_t *iv = f + hdr + pad;
	const struct ieee80211_key *k;
	const struct ieee80211_cipher *cip;
	uint_t kid, b = hdr + pad + ATHN_CCMP_HDR;
	boolean_t dec, hwk, amsdu;
	/*
	 * 6b-10d: only an MSDU's first fragment starts with LLC/SNAP: the
	 * 5 "bad plaintext" frames of 6b-10/6b-10c were fragments 1-4 of
	 * one SSH packet (fc 88 46, same sequence number)
	 */
	boolean_t frag0 = ((f[22] & 0x0f) == 0);

	if (len < b + ATHN_CCMP_MIC)
		return (B_TRUE);		/* net80211 drops it */
	kid = iv[3] >> 6;
	dec = !(s11 & (ATHN_RX_KEYMISS | ATHN_RX_DECRYPT_BUSY));
	if (!dec) {
		k = &ic->ic_nw_keys[kid];
		cip = k->wk_cipher;
		hwk = sc->sc_hwkey[kid].hk_valid || (cip != NULL &&
		    cip->ic_cipher == IEEE80211_CIPHER_AES_CCM &&
		    !(k->wk_flags & IEEE80211_KEY_SWCRYPT));
		if (!hwk) {
			sc->sc_hwc_rx_soft++;
			return (B_TRUE);
		}
		/*
		 * 6b-10c: a group frame can come with the key-miss bit (the
		 * search by sender missed) and still be decrypted with the
		 * default key at its key id: ath9k then trusts its keymap.
		 * Here only if the body is plainly an MSDU (AA AA 03; a
		 * frame left encrypted matches by chance 1 in 16 million).
		 */
		if (kid != 0 && frag0 && !(s11 & ATHN_RX_DECRYPT_BUSY) &&
		    sc->sc_hwkey[kid].hk_valid &&
		    len >= b + 3 + ATHN_CCMP_MIC && f[b] == 0xaa &&
		    f[b + 1] == 0xaa && f[b + 2] == 0x03) {
			sc->sc_hwc_rx_grpmiss++;
			if (!sc->sc_hwc_grpmiss_logged) {
				sc->sc_hwc_grpmiss_logged = B_TRUE;
				ATHN_DBG(sc->sc_dip, "hardware crypto: "
				    "group frame decrypted although the key-miss "
				    "bit is set: %u bytes, key id %u, status11 "
				    "0x%08x, body %02x %02x %02x %02x %02x %02x "
				    "%02x %02x (counted from here on)", len, kid,
				    s11, f[b], f[b + 1], f[b + 2], f[b + 3],
				    f[b + 4], f[b + 5], f[b + 6], f[b + 7]);
			}
			sc->sc_hwc_rx_dec++;
			return (B_TRUE);
		}
		sc->sc_hwc_rx_nodec++;
		if (s11 & ATHN_RX_DECRYPT_BUSY)
			sc->sc_hwc_rx_busy++;
		if (sc->sc_hwc_nodec_logged < 3) {
			sc->sc_hwc_nodec_logged++;
			ATHN_DBG(sc->sc_dip, "hardware crypto: frame "
			    "not decrypted by the chip, dropped: %u bytes, key "
			    "id %u, status11 0x%08x, key in the chip: %s, body "
			    "%02x %02x %02x %02x", len, kid, s11,
			    sc->sc_hwkey[kid].hk_valid ? "yes" : "not yet",
			    f[b], f[b + 1], f[b + 2], f[b + 3]);
		}
		return (B_FALSE);
	}
	/* QoS control, byte 0 bit 7: A-MSDU present */
	amsdu = (f[0] & 0x80) && hdr >= 26 &&
	    (f[hdr - ((f[1] & 0x80) ? 6 : 2)] & 0x80);
	if (!amsdu && frag0 && len >= b + 3 + ATHN_CCMP_MIC &&
	    (f[b] != 0xaa || f[b + 1] != 0xaa || f[b + 2] != 0x03)) {
		sc->sc_hwc_rx_badllc++;
		if (sc->sc_hwc_badllc_logged < 6) {
			char m2[18], m3[18];

			sc->sc_hwc_badllc_logged++;
			ATHN_DBG(sc->sc_dip, "hardware crypto: "
			    "decrypted frame does not start with LLC/SNAP, "
			    "dropped: %u bytes, key id %u, status11 0x%08x, "
			    "fc %02x %02x, header %u + pad %u, QoS %02x %02x, "
			    "seq %u, A2 %s, A3 %s, IV %02x %02x %02x %02x, "
			    "body %02x %02x %02x %02x %02x %02x %02x %02x",
			    len, kid, s11, f[0], f[1], hdr, pad,
			    hdr >= 26 ? f[24] : 0, hdr >= 26 ? f[25] : 0,
			    (uint_t)(f[22] | (f[23] << 8)) >> 4,
			    athn_macstr(f + 10, m2), athn_macstr(f + 16, m3),
			    iv[0], iv[1], iv[2], iv[3], f[b], f[b + 1],
			    f[b + 2], f[b + 3], f[b + 4], f[b + 5], f[b + 6],
			    f[b + 7]);
		}
		return (B_FALSE);
	}
	sc->sc_hwc_rx_dec++;
	if (s11 & ATHN_RX_KEYIDX_VALID)
		sc->sc_hwc_rx_kiv++;
	if (!sc->sc_hwc_rx_logged) {
		sc->sc_hwc_rx_logged = B_TRUE;
		ATHN_DBG(sc->sc_dip, "first frame decrypted by the "
		    "chip: %u bytes, key id %u, status11 0x%08x (key index "
		    "%s %u), body %02x %02x %02x %02x %02x %02x %02x %02x",
		    len, kid, s11, (s11 & ATHN_RX_KEYIDX_VALID) ? "valid," :
		    "not valid, field", ATHN_RX_KEYIDX(s11), f[b], f[b + 1],
		    f[b + 2], f[b + 3], f[b + 4], f[b + 5], f[b + 6],
		    f[b + 7]);
	}
	return (B_TRUE);
}

/*
 * A data frame for net80211.  The chip pads the 802.11 header to a
 * multiple of 4 bytes (QoS: 26 -> 28); remove the padding as ath9k's
 * ath9k_cmn_rx_skb_postprocess() does.  sc_mtx held.
 */
static void
athn_rx_data(athn_softc_t *sc, const uint8_t *f, uint_t len, int rssi,
    uint_t rxrate, boolean_t aggr, uint32_t s11)
{
	uint_t hdr = athn_hdrlen(f), pad;
	mblk_t *mp;

	pad = hdr & 3;
	if (pad != 0 && len < hdr + pad)
		pad = 0;
	/*
	 * Stage 6b-3: frames to us at an MCS, and repeats.  net80211 skips
	 * its duplicate check for an HT node (it expects A-MPDU reordering
	 * to do it), so while HT drop a retransmission (retry bit) that
	 * repeats the last sequence control seen for its TID.
	 */
	if (sc->sc_ht_on && bcmp(&f[4], sc->sc_macaddr, 6) == 0 &&
	    len >= hdr + pad) {
		uint_t tid = 16;
		uint16_t sq = (uint16_t)(f[22] | (f[23] << 8));

		if (rxrate & 0x80) {
			sc->sc_rx_ht++;
			if ((int)(rxrate & 0x7f) > sc->sc_rx_ht_max)
				sc->sc_rx_ht_max = rxrate & 0x7f;
		}
		if (aggr)
			sc->sc_rx_aggr++;
		if (f[0] & 0x80)			/* QoS: TID */
			tid = f[hdr - ((f[1] & 0x80) ? 6 : 2)] & 0x0f;
		if ((f[1] & 0x08) && (sc->sc_rx_seq_ok & (1U << tid)) &&
		    sc->sc_rx_seq[tid] == sq) {
			sc->sc_rx_dupdrop++;
			return;
		}
		sc->sc_rx_seq[tid] = sq;
		sc->sc_rx_seq_ok |= 1U << tid;
	}
	/* 6b-10: decrypted by the chip, or not */
	if ((f[1] & IEEE80211_FC1_WEP) && sc->sc_hwc &&
	    !athn_rx_hwcrypt(sc, f, len, hdr, pad, s11))
		return;
	if (sc->sc_upq_n >= ATHN_UPQ_LEN ||
	    (mp = allocb(len - pad, BPRI_MED)) == NULL) {
		athn_upq_drop(sc);
		return;
	}
	bcopy(f, mp->b_wptr, hdr);
	bcopy(f + hdr + pad, mp->b_wptr + hdr, len - hdr - pad);
	mp->b_wptr += len - pad;
	if (pad != 0)
		sc->sc_rx_padded++;
	sc->sc_rx_data++;
	if (f[1] & IEEE80211_FC1_WEP) {		/* stage 6a-3 */
		uint_t seq = ((uint_t)f[22] | ((uint_t)f[23] << 8)) >> 4;

		sc->sc_rx_prot_data++;
		if (f[1] & 0x08) {			/* retry bit */
			sc->sc_rx_prot_retry++;
			if (sc->sc_rx_last_pseq_ok && seq == sc->sc_rx_last_pseq)
				sc->sc_rx_prot_dup++;
		}
		sc->sc_rx_last_pseq = seq;
		sc->sc_rx_last_pseq_ok = B_TRUE;
	}
	if (!sc->sc_first_prot_rx && (f[1] & IEEE80211_FC1_WEP) &&
	    bcmp(&f[4], sc->sc_macaddr, 6) == 0) {
		sc->sc_first_prot_rx = B_TRUE;
		ATHN_DBG(sc->sc_dip, "first protected data frame to "
		    "us: %u bytes, fc %02x %02x, IV %02x %02x %02x %02x "
		    "(key id %u, %s)", len, f[0], f[1], f[hdr + pad],
		    f[hdr + pad + 1], f[hdr + pad + 2], f[hdr + pad + 3],
		    f[hdr + pad + 3] >> 6,
		    (f[hdr + pad + 3] & 0x20) ? "ExtIV: CCMP/TKIP" : "WEP");
	}
	if (!sc->sc_first_data_rx && bcmp(&f[4], sc->sc_macaddr, 6) == 0) {
		sc->sc_first_data_rx = B_TRUE;
		ATHN_DBG(sc->sc_dip, "first data frame to us: %u "
		    "bytes, fc %02x %02x, header %u + pad %u, rssi %d",
		    len, f[0], f[1], hdr, pad, rssi);
	}
	athn_upq_put(sc, mp, rssi, ATHN_UPF_DATA |		/* 6b-16 */
	    (athn_rx_small > 0 && len - pad <= (uint_t)athn_rx_small ?
	    ATHN_UPF_SMALL : 0));
}

/*
 * 6b-16: a data frame's delay from its RX timestamp (status3, TSF in us)
 * to the TSF read at the start of the interrupt: the time the chip held
 * the interrupt back (mitigation) plus the interrupt's own latency.  A
 * timestamp after the TSF read (e.g. a frame that arrived while the ring
 * was being polled) is only counted.
 */
static void
athn_rx_air(athn_softc_t *sc, uint32_t d)
{
	int k;

	for (k = 0; k < 2; k++) {
		athn_rxlat_t *l = &sc->sc_rxl[k];

		if (d > 0x7fffffffU) {
			l->air_odd++;
			continue;
		}
		l->air_n++;
		l->air_us += d;
		if (d > l->air_max)
			l->air_max = d;
		l->air_h[athn_rxh(d)]++;
	}
}

/*
 * Poll both RX queues: ath9k_hw_process_rxdesc_edma() on the oldest
 * buffer of each queue until one isn't done, then recycle it.
 */
static void
athn_rx_poll(athn_softc_t *sc, uint_t rxchan, athn_rxstats_t *st)
{
	int q;

	for (q = 0; q < 2; q++) {
		athn_rxq_t *rq = &sc->sc_rxq[q];
		int guard;

		for (guard = 0; guard < rq->q_nbuf; guard++) {
			athn_rxbuf_t *rb = &rq->q_buf[rq->q_head];
			uint32_t *w = (uint32_t *)(void *)rb->rb_kaddr;
			uint32_t info, s2, s5, s11, len;
			const uint8_t *f;
			int rssi;

			(void) ddi_dma_sync(rb->rb_dmah, 0, ATHN_RXBUF_SIZE,
			    DDI_DMA_SYNC_FORKERNEL);
			s11 = ddi_get32(rb->rb_acch, &w[11]);
			if ((s11 & AR_RxDone) == 0)
				break;

			info = ddi_get32(rb->rb_acch, &w[0]);
			s2 = ddi_get32(rb->rb_acch, &w[2]);
			s5 = ddi_get32(rb->rb_acch, &w[5]);
			len = s2 & AR_DataLen;
			rssi = (int8_t)((s5 & AR_RxRSSICombined) >>
			    AR_RxRSSICombined_S);
			f = (const uint8_t *)rb->rb_kaddr + ATHN_RXS_LEN;

			if (((info & AR_DescId) >> AR_DescId_S) != 0x168c ||
			    (info & (AR_TxRxDesc | AR_CtrlStat)) != 0) {
				st->bad_desc++;
			} else if ((s11 & AR_RxFrameOK) == 0) {
				if (s11 & AR_CRCErr)
					st->crc++;
				else if (s11 & ATHN_RX_DECRYPT_CRC)
					sc->sc_rx_decrypt_err++;
				else if (s11 & ATHN_RX_MICHAEL)
					sc->sc_rx_mic_err++;
				else if (s11 & AR_PHYErr)
					st->phy++;
				else
					st->other_err++;
			} else if (len > ATHN_RXBUF_SIZE - ATHN_RXS_LEN ||
			    (s2 & AR_RxMore)) {
				st->other_err++;
			} else {
				st->ok++;
				if (q == ATHN_RXQ_HP) {			/* 6b-16 */
					sc->sc_rxl[0].rx_hp++;
					sc->sc_rxl[1].rx_hp++;
				} else {
					sc->sc_rxl[0].rx_lp++;
					sc->sc_rxl[1].rx_lp++;
				}
				if (s11 & ATHN_RX_KEYMISS)
					sc->sc_rx_keymiss++;
				if (f[1] & IEEE80211_FC1_WEP)
					sc->sc_rx_prot++;
				switch ((f[0] >> 2) & 3) {		/* type */
				case 0:
					st->mgmt++;
					if (sc->sc_pass_up && len >= 24 + 4)
						athn_rx_queue(sc, f, len - 4,
						    rssi);
					if (f[0] == 0x80) {
						st->beacons++;
						athn_rx_mgmt(sc, f, len - 4,
						    rssi, rxchan, B_FALSE, st);
					} else if (f[0] == 0x50) {
						st->probe_resp++;
						if (bcmp(&f[4], sc->sc_macaddr,
						    6) == 0)
							st->probe_resp_us++;
						athn_rx_mgmt(sc, f, len - 4,
						    rssi, rxchan, B_TRUE, st);
					}
					break;
				case 1:
					st->ctl++;
					/* 6b-4: BAR to us, for net80211 */
					if (f[0] == 0x84 && sc->sc_pass_up &&
					    sc->sc_ampdu_on && sc->sc_ht_on &&
					    len >= 20 + 4 &&
					    bcmp(&f[4], sc->sc_macaddr, 6) ==
					    0) {
						sc->sc_rx_bar++;
						athn_rx_queue(sc, f, len - 4,
						    rssi);
					}
					break;
				case 2:
					/* 6b-16: end of reception to interrupt */
					if (sc->sc_rx_tsf_ok)
						athn_rx_air(sc, sc->sc_rx_tsf -
						    ddi_get32(rb->rb_acch, &w[3]));
					/* 6b-14: status4 AR_2040: on 40 MHz */
					if (ddi_get32(rb->rb_acch, &w[4]) &
					    0x00000002)
						sc->sc_rx_ht40++;
					if (sc->sc_pass_up && len >= 24 + 4)
						athn_rx_data(sc, f, len - 4,
						    rssi, ddi_get32(rb->rb_acch,
						    &w[1]) >> AR_RxRate_S,
						    (s11 & ATHN_RX_AGGR) != 0,
						    s11);
					st->data++;
					break;
				}
			}
			athn_rx_push(sc, q, rb);
			rq->q_head = (rq->q_head + 1) % rq->q_nbuf;
		}
	}
}

static void
athn_bss_report(athn_softc_t *sc)
{
	int i;

	ATHN_DBG(sc->sc_dip, "scan: %d network(s) heard", sc->sc_nbss);
	for (i = 0; i < sc->sc_nbss; i++) {
		struct athn_bss *b = &sc->sc_bss[i];
		const uint8_t *m = b->b_bssid;

		ATHN_DBG(sc->sc_dip, "  %02x:%02x:%02x:%02x:%02x:%02x "
		    "ch %2u (heard best on %2u) rssi %3d dB (~%d dBm) x%-3u "
		    "%s%s%s\"%s\"", m[0], m[1], m[2], m[3], m[4], m[5],
		    b->b_ie_chan, b->b_rx_chan, b->b_rssi, b->b_rssi - 95,
		    b->b_count, (b->b_capinfo & 0x10) ? "secured " : "open ",
		    b->b_probe_resp ? "+probe-resp " : "",
		    !b->b_ht_seen ? "" : (b->b_htop1 & 3) == 1 ? "HT40+ " :
		    (b->b_htop1 & 3) == 3 ? "HT40- " : "HT20 ",
		    b->b_ssid_len == 0 ? "<hidden>" : b->b_ssid);
	}
}

/*
 * Stage 4b-1: interrupts
 */

/*
 * Software interrupt mask for receive-only operation: ath9k_start()'s
 * mask without ATH9K_INT_TX, GTT and CST (all transmit-side; stage 5).
 */
#define	ATHN_IMASK_RX	(ATH9K_INT_RXEOL | ATH9K_INT_RXORN |		\
	ATH9K_INT_FATAL | ATH9K_INT_GLOBAL | ATH9K_INT_RXHP |		\
	ATH9K_INT_RXLP | ATH9K_INT_BB_WATCHDOG)
/* stage 5b: plus TX completions (ath9k_start()'s ATH9K_INT_TX) */
#define	ATHN_IMASK	(ATHN_IMASK_RX | ATH9K_INT_TX)

static void athn_kill_interrupts(athn_softc_t *);
static void athn_rx_queue(athn_softc_t *, const uint8_t *, uint_t, int);
static uint_t athn_upq_drain(athn_softc_t *, boolean_t);	/* 6b-16 */
static void athn_scan_task(void *);
static void athn_bbwd_dispatch(athn_softc_t *);

/*
 * ath9k_hw_set_interrupts(), AR9300 2.0+ with EDMA, RX interrupt
 * mitigation on, autosleep capable (so no GENTMR), no MSI.
 */
static void
athn_set_interrupts(athn_softc_t *sc)
{
	uint32_t ints = sc->sc_imask, mask, mask2 = 0;

	if ((ints & ATH9K_INT_GLOBAL) == 0)
		athn_kill_interrupts(sc);

	mask = ints & ATH9K_INT_COMMON;
	/* TX, no TX mitigation: the queue's TXOK bit (TXINT_ENABLE) */
	if (ints & ATH9K_INT_TX)
		mask |= AR_IMR_TXOK;
	if (ints & (ATH9K_INT_RXHP | ATH9K_INT_RXLP)) {
		mask |= AR_IMR_RXERR | AR_IMR_RXOK_HP;
		/* RX mitigation: the LP "RX OK" bit is replaced by the timers */
		mask &= ~AR_IMR_RXOK_LP;
		mask |= AR_IMR_RXMINTR | AR_IMR_RXINTM;
	}
	if (ints & (ATH9K_INT_GTT | ATH9K_INT_CST)) {
		mask |= AR_IMR_BCNMISC;
		if (ints & ATH9K_INT_GTT)
			mask2 |= AR_IMR_S2_GTT;
		if (ints & ATH9K_INT_CST)
			mask2 |= AR_IMR_S2_CST;
	}
	if (ints & ATH9K_INT_BB_WATCHDOG) {	/* HW_BB_WATCHDOG on AR9300 */
		mask |= AR_IMR_BCNMISC;
		mask2 |= AR_IMR_S2_BB_WATCHDOG;
	}
	athn_write(sc, AR_IMR, mask);
	sc->sc_imrs2 &= ~(AR_IMR_S2_TIM | AR_IMR_S2_DTIM | AR_IMR_S2_DTIMSYNC |
	    AR_IMR_S2_CABEND | AR_IMR_S2_CABTO | AR_IMR_S2_TSFOOR |
	    AR_IMR_S2_GTT | AR_IMR_S2_CST);
	if (ints & ATH9K_INT_BB_WATCHDOG)
		sc->sc_imrs2 &= ~AR_IMR_S2_BB_WATCHDOG;
	sc->sc_imrs2 |= mask2;
	athn_write(sc, AR_IMR_S2, sc->sc_imrs2);
}

/*
 * 6b-12: AR_PCIE_PM_CTRL_ENA per athn_pcie_pmctrl (1 = set, as ath9k's
 * ar9003_hw_configpcipowersave(); 0 = put back as the chip had it).
 * Chip awake.
 */
static void
athn_pmctrl_apply(athn_softc_t *sc)
{
	uint32_t r = athn_read(sc, 0x4014);

	if (sc->sc_pmctrl_cur < 0)
		sc->sc_pmctrl0 = r;
	sc->sc_pmctrl_cur = athn_pcie_pmctrl != 0;
	if (sc->sc_pmctrl_cur)
		r |= 0x00080000;
	else
		r = (r & ~0x00080000U) | (sc->sc_pmctrl0 & 0x00080000U);
	athn_write(sc, 0x4014, r);
	sc->sc_pmctrl_reg = r;
}

/* __ath9k_hw_enable_interrupts(), no MCI, no MSI */
static void
athn_enable_interrupts(athn_softc_t *sc)
{
	athn_write(sc, AR_IER, AR_IER_ENABLE);
	athn_write(sc, AR_INTR_ASYNC_ENABLE, AR_INTR_MAC_IRQ);
	athn_write(sc, AR_INTR_ASYNC_MASK, AR_INTR_MAC_IRQ);
	athn_write(sc, AR_INTR_SYNC_ENABLE, AR_INTR_SYNC_DEFAULT);
	sc->sc_perrmask_cur = athn_perr_mask != 0;	/* 6b-11 */
	athn_write(sc, AR_INTR_SYNC_MASK, sc->sc_perrmask_cur ?
	    AR_INTR_SYNC_DEFAULT :
	    (AR_INTR_SYNC_DEFAULT & ~AR_INTR_SYNC_HOST1_PERR));
	athn_pmctrl_apply(sc);				/* 6b-12 */
}

/* ath9k_hw_kill_interrupts() */
static void
athn_kill_interrupts(athn_softc_t *sc)
{
	athn_write(sc, AR_IER, 0);
	(void) athn_read(sc, AR_IER);
	athn_write(sc, AR_INTR_ASYNC_ENABLE, 0);
	(void) athn_read(sc, AR_INTR_ASYNC_ENABLE);
	athn_write(sc, AR_INTR_SYNC_ENABLE, 0);
	(void) athn_read(sc, AR_INTR_SYNC_ENABLE);
}

/* ath9k_hw_intrpend(): is the (possibly shared) line ours? */
static boolean_t
athn_intrpend(athn_softc_t *sc)
{
	uint32_t v;

	v = athn_read(sc, AR_INTR_ASYNC_CAUSE);
	if ((v & (AR_INTR_MAC_IRQ | AR_INTR_ASYNC_MASK_MCI)) != 0 &&
	    v != AR_INTR_SPURIOUS)
		return (B_TRUE);
	v = athn_read(sc, AR_INTR_SYNC_CAUSE);
	if ((v & AR_INTR_SYNC_DEFAULT) != 0 && v != AR_INTR_SPURIOUS)
		return (B_TRUE);
	return (B_FALSE);
}

/*
 * Stage 5a-2: describe a PCI "sync cause" event before it is cleared
 * (and, for a completion timeout, before the host interface is reset).
 * Called from the interrupt handler with sc_mtx held.
 */
static void
athn_sync_report(athn_softc_t *sc, uint32_t sync, uint32_t async,
    uint32_t isr)
{
	uint16_t pst = 0, dsta = 0;
	long ms = -1;
	boolean_t serious;
	/* 6b-15: what TX and RX were doing */
	uint_t age = sc->sc_push_t == 0 ? 0xffffffffU :
	    (uint_t)((gethrtime() - sc->sc_push_t) / 1000);
	boolean_t txi = (isr & (0x40 | 0x100 | 0x400)) != 0;
	boolean_t rxi = (isr & (AR_ISR_HP_RXOK | AR_ISR_LP_RXOK |
	    AR_ISR_RXERR | AR_ISR_RXMINTR | AR_ISR_RXINTM)) != 0;

	sc->sc_sync_total++;
	if (sync & AR_INTR_SYNC_HOST1_PERR) {
		sc->sc_perr_total++;
		ATHN_PC(sc, ATHN_PC_PERR);		/* 6b-11 */
	}
	ATHN_PC(sc, ATHN_PC_SYNC);			/* 6b-15 */
	if (sync & 0x600)
		ATHN_PC(sc, ATHN_PC_CPL);
	if (sc->sc_txf_n > 0)
		ATHN_PC(sc, ATHN_PC_SYFLY);
	if (sc->sc_aq_total > 0)
		ATHN_PC(sc, ATHN_PC_SYQ);
	if (txi)
		ATHN_PC(sc, ATHN_PC_SYTX);
	if (rxi)
		ATHN_PC(sc, ATHN_PC_SYRX);
	ATHN_PC(sc, age < 10 ? ATHN_PC_SA0 : age < 100 ? ATHN_PC_SA1 :
	    age < 1000 ? ATHN_PC_SA2 : age < 10000 ? ATHN_PC_SA3 :
	    ATHN_PC_SA4);
	if (sc->sc_sync_logged >= (uint_t)athn_sync_log_max) {
		if (sc->sc_sync_brief >= (uint_t)athn_sync_brief_max)
			return;
		sc->sc_sync_brief++;
		ATHN_DBG(sc->sc_dip, "sync event %u: 0x%08x, phase "
		    "%u, ISR 0x%08x (TX done %s, RX %s), last QTXDP push %u us "
		    "before, %u units in flight (%u queue entries, %u waiting "
		    "to chain), %u frames in the TID queues, %u TX statuses, "
		    "ch %u", sc->sc_sync_total, sync, sc->sc_phase, isr,
		    txi ? "yes" : "no", rxi ? "yes" : "no", age,
		    sc->sc_txf_n, sc->sc_tx_hwent, sc->sc_tx_pend_n,
		    sc->sc_aq_total, sc->sc_txst.done, sc->sc_rxchan);
		return;
	}
	sc->sc_sync_logged++;
	if (sc->sc_cfgh != NULL) {
		pst = pci_config_get16(sc->sc_cfgh, PCI_CONF_STAT);
		if (sc->sc_pcie_cap != 0)
			dsta = pci_config_get16(sc->sc_cfgh,
			    sc->sc_pcie_cap + 0x0a);
	}
	if (sc->sc_last_tx != 0)
		ms = (long)drv_hztousec(ddi_get_lbolt() - sc->sc_last_tx) /
		    1000;
	/*
	 * 6b-18: CPL aborts alone (a known limitation, counted at link
	 * stop) are detail; fatal, PERR and timeouts stay warnings.
	 */
	serious = (sync & (AR_INTR_SYNC_HOST1_FATAL | AR_INTR_SYNC_HOST1_PERR |
	    AR_INTR_SYNC_RADM_CPL_TIMEOUT | AR_INTR_SYNC_LOCAL_TIMEOUT)) != 0;
#define	ATHN_SYNC_FMT1	"sync cause #%u: 0x%08x (%s%s%s%s%s%s%s%s%s), " \
	"async cause 0x%08x, ISR 0x%08x, ch %u, %u probe(s) sent / %u done, " \
	"%ld ms after the last send"
#define	ATHN_SYNC_FMT2	"sync cause #%u: Q_TXE 0x%08x, QSTS(%d) 0x%08x, " \
	"QTXDP 0x%08x, CR 0x%08x, DMADBG 0-7 %08x %08x %08x %08x %08x %08x " \
	"%08x %08x; PCI status 0x%04x, PCIe device status 0x%04x"
	if (serious || athn_debug != 0) {
		dev_err(sc->sc_dip, serious ? CE_WARN : CE_NOTE,
		    serious ? ATHN_SYNC_FMT1 : "!" ATHN_SYNC_FMT1,
		    sc->sc_sync_logged, sync,
		    (sync & AR_INTR_SYNC_HOST1_FATAL) ? "HOST1_FATAL " : "",
		    (sync & AR_INTR_SYNC_HOST1_PERR) ? "HOST1_PERR " : "",
		    (sync & 0x100) ? "CPL_EP " : "",
		    (sync & 0x200) ? "CPL_DLLP_ABORT " : "",
		    (sync & 0x400) ? "CPL_TLP_ABORT " : "",
		    (sync & 0x800) ? "CPL_ECRC_ERR " : "",
		    (sync & AR_INTR_SYNC_RADM_CPL_TIMEOUT) ? "CPL_TIMEOUT " :
		    "",
		    (sync & AR_INTR_SYNC_LOCAL_TIMEOUT) ? "LOCAL_TIMEOUT " : "",
		    (sync & 0x20000) ? "MAC_SLEEP_ACCESS " : "",
		    async, isr, sc->sc_rxchan, sc->sc_txst.sent,
		    sc->sc_txst.done, ms);
		dev_err(sc->sc_dip, serious ? CE_WARN : CE_NOTE,
		    serious ? ATHN_SYNC_FMT2 : "!" ATHN_SYNC_FMT2,
		    sc->sc_sync_logged, athn_read(sc, AR_Q_TXE), sc->sc_txq,
		    sc->sc_txq >= 0 ? athn_read(sc, 0x0a00 + 4 * sc->sc_txq) :
		    0,
		    sc->sc_txq >= 0 ? athn_read(sc, 0x0800 + 4 * sc->sc_txq) :
		    0,
		    athn_read(sc, AR_CR), athn_read(sc, 0xe0),
		    athn_read(sc, 0xe4), athn_read(sc, 0xe8),
		    athn_read(sc, 0xec), athn_read(sc, 0xf0),
		    athn_read(sc, 0xf4), athn_read(sc, 0xf8),
		    athn_read(sc, 0xfc), pst, dsta);
	}
#undef	ATHN_SYNC_FMT1
#undef	ATHN_SYNC_FMT2
	/* clear the PCI/PCIe error bits (write 1 to clear) for next time */
	if (sc->sc_cfgh != NULL) {
		if (pst & 0xf900)
			pci_config_put16(sc->sc_cfgh, PCI_CONF_STAT,
			    pst & 0xf900);
		if (sc->sc_pcie_cap != 0 && (dsta & 0x0f))
			pci_config_put16(sc->sc_cfgh, sc->sc_pcie_cap + 0x0a,
			    dsta & 0x0f);
	}
}

/*
 * ar9003_hw_get_isr(), AR9462 (read-and-clear ISR supported, MCI off,
 * RX mitigation on, TX mitigation off).  Returns ATH9K_INT_* bits.
 */
static uint32_t
athn_get_isr(athn_softc_t *sc, uint32_t *sync_causep)
{
	uint32_t isr = 0, mask2 = 0, masked = 0, isr2, async, sync;

	*sync_causep = 0;	/* isr below ends up as the read-and-clear value */
	async = athn_read(sc, AR_INTR_ASYNC_CAUSE);
	if ((async & AR_INTR_MAC_IRQ) &&
	    (athn_read(sc, AR_RTC_STATUS) & AR_RTC_STATUS_M) ==
	    AR_RTC_STATUS_ON)
		isr = athn_read(sc, AR_ISR);
	sync = athn_read(sc, AR_INTR_SYNC_CAUSE) & AR_INTR_SYNC_DEFAULT;

	if (isr == 0 && sync == 0 && async == 0)
		return (0);

	if (isr != 0) {
		if (isr & AR_ISR_BCNMISC) {
			isr2 = athn_read(sc, AR_ISR_S2);
			/* MAP_ISR_S2_BB_WATCHDOG is 6 (ar9003_mac.h) */
			mask2 |= (isr2 & AR_ISR_S2_BB_WATCHDOG) >> 6;
		}
		isr = athn_read(sc, AR_ISR_RAC);	/* read and clear */
		if (isr == 0xffffffff)
			return (0);
		masked = isr & ATH9K_INT_COMMON;
		if (isr & (AR_ISR_RXMINTR | AR_ISR_RXINTM))
			masked |= ATH9K_INT_RXLP;
		if (isr & (AR_ISR_LP_RXOK | AR_ISR_RXERR))
			masked |= ATH9K_INT_RXLP;
		if (isr & AR_ISR_HP_RXOK)
			masked |= ATH9K_INT_RXHP;
		masked |= mask2;
		if (isr & (0x40 | 0x100 | 0x400))	/* TXOK, TXERR, TXEOL */
			masked |= ATH9K_INT_TX;
		if (masked & ATH9K_INT_BB_WATCHDOG) {
			/* ar9003_hw_bb_watchdog_read() */
			sc->sc_ist.bbwd_status =
			    athn_read(sc, AR_PHY_WATCHDOG_STATUS);
			athn_write(sc, AR_PHY_WATCHDOG_STATUS,
			    sc->sc_ist.bbwd_status &
			    ~AR_PHY_WATCHDOG_STATUS_CLR);
		}
	}

	if (sync != 0) {
		*sync_causep = sync;
		athn_sync_report(sc, sync, async, isr);
		if ((sync & AR_INTR_SYNC_HOST1_FATAL) ||
		    ((sync & AR_INTR_SYNC_HOST1_PERR) && athn_perr_fatal))
			masked |= ATH9K_INT_FATAL;
		if (sync & AR_INTR_SYNC_RADM_CPL_TIMEOUT) {
			athn_write(sc, AR_RC, AR_RC_HOSTIF);
			athn_write(sc, AR_RC, 0);
			masked |= ATH9K_INT_FATAL;
		}
		athn_write(sc, AR_INTR_SYNC_CAUSE_CLR, sync);
		(void) athn_read(sc, AR_INTR_SYNC_CAUSE_CLR);
	}
	return (masked);
}

/*
 * Stage 6b-11: HOST1_PERR experiments.
 */
static void athn_rreq_dispatch(athn_softc_t *);

/* a / b with two decimals, as a * 100 / b */
static uint_t
athn_x100(uint_t a, uint_t b)
{
	return (b == 0 ? 0 : (uint_t)(((uint64_t)a * 100) / b));
}

/*
 * The registers ath9k's debugfs "regdump" also shows that bear on TX DMA
 * and the host interface, 8 to a line.  Left out: read-and-clear
 * registers (ISR_RAC and its shadows 0x00c0-0x00dc, ASYNC_CAUSE_CLR
 * 0x4038) and the RX FIFO pushes (HP/LP_RXDP 0x0074/0x0078).
 */
static void
athn_regdump(athn_softc_t *sc)
{
	static const uint16_t rg[][2] = {
		{ 0x0000, 29 }, { 0x007c, 17 }, { 0x00e0, 8 },
		{ 0x0800, 17 }, { 0x0880, 1 }, { 0x0a40, 4 },
		{ 0x4000, 14 }, { 0x403c, 49 }
	};
	uint32_t v[8];
	uint_t r, i, k, n;

	for (r = 0; r < sizeof (rg) / sizeof (rg[0]); r++) {
		for (i = 0; i < rg[r][1]; i += 8) {
			n = rg[r][1] - i < 8 ? rg[r][1] - i : 8;
			bzero(v, sizeof (v));
			for (k = 0; k < n; k++)
				v[k] = athn_read(sc, rg[r][0] + 4 * (i + k));
			dev_err(sc->sc_dip, CE_NOTE, "!registers 0x%04x (%u): %08x "
			    "%08x %08x %08x %08x %08x %08x %08x",
			    rg[r][0] + 4 * i, n, v[0], v[1], v[2], v[3], v[4],
			    v[5], v[6], v[7]);
		}
	}
}

/* slots whose last descriptor was written in sc_txd */
static uint_t
athn_dsep_count(athn_softc_t *sc)
{
	uint_t i, n = 0;

	for (i = 0; i < ATHN_TXBUF_N; i++)
		if (sc->sc_txdsep[i])
			n++;
	return (n);
}

/*
 * Stage 6b-15: the send-path counters a test phase reports (as the
 * difference from its start): A-MPDUs, subframes, ends on an empty queue
 * (and with the MAC layer waiting), at the window (start in flight, being
 * sent again), head waits (being sent again) and their ms, MAC layer
 * told (by the hardware interrupt), held, without room, refusals (queue,
 * buffers, in flight), subframes acked and not.
 */
#define	ATHN_PHC_N	20
static void
athn_ph_ctr(athn_softc_t *sc, uint_t *v)
{
	v[0] = sc->sc_ag_n;
	v[1] = sc->sc_ag_sub;
	v[2] = sc->sc_ag_stop_empty;
	v[3] = sc->sc_ag_empty_macw;
	v[4] = sc->sc_ag_stop_win;
	v[5] = sc->sc_ag_win_fly;
	v[6] = sc->sc_ag_win_rq;
	v[7] = sc->sc_wh_n;
	v[8] = sc->sc_wh_rq;
	v[9] = (uint_t)(sc->sc_wh_us_sum / 1000);
	v[10] = sc->sc_kick_n;
	v[11] = sc->sc_kick_intr;
	v[12] = sc->sc_kick_held;
	v[13] = sc->sc_kick_noroom;
	v[14] = sc->sc_full_q;
	v[15] = sc->sc_full_buf;
	v[16] = sc->sc_full_fly;
	v[17] = sc->sc_ag_okfrm;
	v[18] = sc->sc_ag_badfrm;
	v[19] = sc->sc_ag_stop_len;
}

static void athn_rx_sw(athn_softc_t *, int *);		/* 6b-16 */
static void athn_recv_lines(athn_softc_t *, const char *, uint_t,
    const athn_rxlat_t *, uint_t, const int *);

/* the switches as a test phase starts */
static void
athn_phase_snap(athn_softc_t *sc)
{
	sc->sc_ph_sw[0] = athn_tx_txe;
	sc->sc_ph_sw[1] = athn_tx_crcchk;
	sc->sc_ph_sw[2] = athn_tx_dmasz;
	sc->sc_ph_sw[3] = athn_tx_dsep;
	sc->sc_ph_sw[4] = athn_txsts_big;
	sc->sc_ph_sw[5] = athn_perr_mask;
	sc->sc_ph_t0 = gethrtime();
	bzero(sc->sc_ph, sizeof (sc->sc_ph));
	athn_ph_ctr(sc, sc->sc_ph_c0);			/* 6b-15 */
	sc->sc_ph_refill = athn_tx_refill * 10 + athn_tx_kick_intr;
	bzero(&sc->sc_rxl[0], sizeof (sc->sc_rxl[0]));	/* 6b-16 */
	athn_rx_sw(sc, sc->sc_ph_rxsw);
}

/* 6b-16: the receive switches as now in effect */
static void
athn_rx_sw(athn_softc_t *sc, int *sw)
{
	sw[0] = athn_rx_direct;
	sw[1] = athn_rx_small;
	sw[2] = (int)sc->sc_rimt_last;
	sw[3] = (int)sc->sc_rimt_first;
}

/* 6b-16: average of a sum of ns over n, in us */
static uint_t
athn_avg_us(uint64_t ns, uint_t n)
{
	return (n == 0 ? 0 : (uint_t)(ns / n / 1000));
}

/*
 * Stage 6b-16: the receive-path lines of a test phase ("recv phase") or
 * a session ("recv session"), all starting with what and the number.
 */
static void
athn_recv_lines(athn_softc_t *sc, const char *what, uint_t ph,
    const athn_rxlat_t *l, uint_t ms, const int *sw)
{
	char t[24];
	const uint_t *h;

	if (ms != 0)
		(void) snprintf(t, sizeof (t), ", %u ms", ms);
	else
		t[0] = '\0';
	h = l->up_h;
	dev_err(sc->sc_dip, CE_NOTE, "!%s %u (direct %d, small %d, mitigation "
	    "%d/%d us)%s: %u frames to net80211 (%u by the hardware "
	    "interrupt), interrupt to input avg %u us, longest %u us; under "
	    "20 us %u, 20-49 %u, 50-99 %u, 100-199 %u, 200-499 %u, 0.5-1 ms "
	    "%u, 1-2 ms %u, longer %u", what, ph, sw[0], sw[1], sw[2], sw[3],
	    t, l->up_n, l->up_direct, athn_avg_us(l->up_ns, l->up_n),
	    l->up_max, h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7]);
	h = l->sm_h;
	dev_err(sc->sc_dip, CE_NOTE, "!%s %u small: %u data frames of %d "
	    "bytes or less, interrupt to input avg %u us, longest %u us; "
	    "under 20 us %u, 20-49 %u, 50-99 %u, 100-199 %u, 200-499 %u, "
	    "0.5-1 ms %u, 1-2 ms %u, longer %u", what, ph, l->sm_n, sw[1],
	    athn_avg_us(l->sm_ns, l->sm_n), l->sm_max, h[0], h[1], h[2], h[3],
	    h[4], h[5], h[6], h[7]);
	h = l->air_h;
	dev_err(sc->sc_dip, CE_NOTE, "!%s %u air: %u data frames, end of "
	    "reception to interrupt avg %u us, longest %u us; under 20 us %u, "
	    "20-49 %u, 50-99 %u, 100-199 %u, 200-499 %u, 0.5-1 ms %u, 1-2 ms "
	    "%u, longer %u; %u stamped after the interrupt began", what, ph,
	    l->air_n, l->air_n == 0 ? 0 : (uint_t)(l->air_us / l->air_n),
	    l->air_max, h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7],
	    l->air_odd);
	dev_err(sc->sc_dip, CE_NOTE, "!%s %u runs: %u RX interrupts (good "
	    "frames: HP ring %u, LP ring %u); soft interrupt %u runs with "
	    "frames (%u frames, most %u in one), %u without; hardware "
	    "interrupt %u runs (%u frames, most %u), %u found the soft "
	    "interrupt delivering; up queue most %u, full %u", what, ph,
	    l->intr_rx, l->rx_hp, l->rx_lp, l->s_runs, l->s_frames, l->s_most,
	    l->s_empty, l->d_runs, l->d_frames, l->d_most, l->d_busy,
	    l->upq_most, l->upq_drop);
	dev_err(sc->sc_dip, CE_NOTE, "!%s %u reorder: %u frames held, wait avg "
	    "%u us (queue length x time / frames held); %u holds ended, "
	    "longest %u us; most held at once %u; %u flushes on timeout "
	    "(athn_ampdu_flush_ms %d) released %u frames; %u BARs from the AP",
	    what, ph, l->ba_held, athn_avg_us(l->ba_ns, l->ba_held),
	    l->ba_holds, l->ba_hold_max, l->ba_most, l->ba_flushes,
	    athn_ampdu_flush_ms, l->ba_flushed, l->ba_bar);
}

/* Stage 6b-15: the PCI sync events of a phase or the session */
static void
athn_sync_line(athn_softc_t *sc, const char *what, uint_t ph,
    const uint_t *c, uint_t ms)
{
	char t[24];

	if (ms != 0)
		(void) snprintf(t, sizeof (t), ", %u ms", ms);
	else
		t[0] = '\0';
	dev_err(sc->sc_dip, CE_NOTE, "!%s %u%s: %u PCI sync events (%u CPL "
	    "aborts, %u PERR); %u with TX units in flight, %u with frames "
	    "in the TID queues, %u in an interrupt with TX done, %u with RX; "
	    "last QTXDP push before it: under 10 us %u, 10-99 us %u, "
	    "0.1-1 ms %u, 1-10 ms %u, longer %u", what, ph, t,
	    c[ATHN_PC_SYNC], c[ATHN_PC_CPL], c[ATHN_PC_PERR],
	    c[ATHN_PC_SYFLY], c[ATHN_PC_SYQ], c[ATHN_PC_SYTX],
	    c[ATHN_PC_SYRX], c[ATHN_PC_SA0], c[ATHN_PC_SA1], c[ATHN_PC_SA2],
	    c[ATHN_PC_SA3], c[ATHN_PC_SA4]);
}

/*
 * Log a test phase's counters.  regs: the chip is up, so the registers
 * the switches change can be read.  sc_mtx held (or the link stopped).
 */
static void
athn_phase_end(athn_softc_t *sc, boolean_t regs)
{
	uint_t ms = (uint_t)((gethrtime() - sc->sc_ph_t0) / 1000000);
	uint_t *c = sc->sc_ph;
	uint_t pp = athn_x100(c[ATHN_PC_PERR], c[ATHN_PC_PUSH]);
	uint_t pt = athn_x100(c[ATHN_PC_PERR], c[ATHN_PC_TXINT]);

	/* 6b-18: a test phase (athn_phase set) or athn_debug */
	if (athn_debug == 0 && sc->sc_phase == 0)
		return;
	dev_err(sc->sc_dip, CE_NOTE, "!PERR phase %u (txe %d crcchk %d dmasz %d "
	    "dsep %d ring %d perr_mask %d), %u ms: %u PERR in %u interrupts, "
	    "%u with TX completions, %u PERR with TX completions, %u PERR "
	    "alone; %u QTXDP pushes, %u TXE writes, %u TX statuses; PERR per "
	    "push %u.%02u, per TX interrupt %u.%02u", sc->sc_phase,
	    sc->sc_ph_sw[0], sc->sc_ph_sw[1], sc->sc_ph_sw[2], sc->sc_ph_sw[3],
	    sc->sc_ph_sw[4], sc->sc_ph_sw[5], ms, c[ATHN_PC_PERR],
	    c[ATHN_PC_INTR], c[ATHN_PC_TXINT], c[ATHN_PC_PERRTX],
	    c[ATHN_PC_PERR1], c[ATHN_PC_PUSH], c[ATHN_PC_TXE], c[ATHN_PC_STS],
	    pp / 100, pp % 100, pt / 100, pt % 100);
	athn_sync_line(sc, "sync phase", sc->sc_phase, c, ms);	/* 6b-15 */
	athn_recv_lines(sc, "recv phase", sc->sc_phase, &sc->sc_rxl[0], ms,
	    sc->sc_ph_rxsw);					/* 6b-16 */
	{
		uint_t v[ATHN_PHC_N], i;

		athn_ph_ctr(sc, v);
		for (i = 0; i < ATHN_PHC_N; i++)
			v[i] -= sc->sc_ph_c0[i];
		dev_err(sc->sc_dip, CE_NOTE, "!send phase %u (refill %d, "
		    "kick from the interrupt %d, lowat %d, max %d, queue %d), "
		    "%u ms: %u A-MPDUs, %u subframes (%u acked, %u not); "
		    "ended on an empty queue %u (MAC layer waiting %u), at "
		    "the window %u (start in flight %u, being sent again %u), "
		    "at the length limit %u; head waited %u times (%u for a "
		    "frame being sent again), %u ms in all; MAC layer told %u "
		    "times (%u from the hardware interrupt), held for room "
		    "%u, no room when it sent %u; refused: queue full %u, "
		    "buffers %u, in flight %u", sc->sc_phase,
		    sc->sc_ph_refill / 10, sc->sc_ph_refill % 10,
		    athn_tx_lowat, athn_ampdu_max, athn_ampdu_qmax, ms, v[0],
		    v[1], v[17], v[18], v[2], v[3], v[4], v[5], v[6], v[19],
		    v[7], v[8], v[9], v[10], v[11], v[12], v[13], v[14], v[15],
		    v[16]);
	}
	if (regs)
		dev_err(sc->sc_dip, CE_NOTE, "!PERR phase %u ends: TXCFG 0x%08x, "
		    "Q_DESC_CRCCHK 0x%08x, SYNC_MASK 0x%08x, status ring %d "
		    "entries at 0x%08x, slots with the descriptor in the "
		    "separate block %u of %d", sc->sc_phase,
		    athn_read(sc, AR_TXCFG), athn_read(sc, AR_Q_DESC_CRCCHK),
		    athn_read(sc, AR_INTR_SYNC_MASK),
		    sc->sc_txsts_big_cur ? ATHN_TXSTS2_N : ATHN_TXSTS_N,
		    sc->sc_txsts_cur != NULL ? sc->sc_txsts_cur->db_paddr : 0,
		    athn_dsep_count(sc), ATHN_TXBUF_N);
}

/*
 * Stage 6b-16: RX interrupt mitigation timers wanted now (us), 0 in a
 * switch = ath9k's AR9300 2.0+ values (6b-15).
 */
static void
athn_rimt_want(uint_t *last, uint_t *first)
{
	*last = athn_rx_rimt_last <= 0 ? 500 :
	    (athn_rx_rimt_last > 0xffff ? 0xffff : (uint_t)athn_rx_rimt_last);
	*first = athn_rx_rimt_first <= 0 ? 2000 :
	    (athn_rx_rimt_first > 0xffff ? 0xffff :
	    (uint_t)athn_rx_rimt_first);
}

/* ... written to AR_RIMT (a reset, or the interrupt); chip awake */
static void
athn_rimt_write(athn_softc_t *sc)
{
	uint_t l, f;

	athn_rimt_want(&l, &f);
	ATHN_RMW_FIELD(sc, AR_RIMT, AR_RIMT_LAST, l);
	ATHN_RMW_FIELD(sc, AR_RIMT, AR_RIMT_FIRST, f);
	sc->sc_rimt_last = l;
	sc->sc_rimt_first = f;
}

/*
 * Stage 6b-16, sc_mtx held, after the RX poll: with athn_rx_direct 1 or
 * 2, how far the interrupt thread hands the up-queue up itself: through
 * the last small data frame (1) or the last data frame (2) before the
 * first frame that is not data.  B_TRUE: sc_upq_tgt is set, and the
 * caller calls athn_upq_drain(sc, B_TRUE) after dropping sc_mtx.
 */
static boolean_t
athn_upq_direct(athn_softc_t *sc)
{
	int mode = athn_rx_direct;
	uint_t i, n = 0;

	if ((mode != 1 && mode != 2) || sc->sc_upq_n == 0 ||
	    !sc->sc_inmtx_init)
		return (B_FALSE);
	for (i = 0; i < sc->sc_upq_n; i++) {
		uint8_t fl = sc->sc_upq_fl[(sc->sc_upq_head + i) %
		    ATHN_UPQ_LEN];

		if ((fl & ATHN_UPF_DATA) == 0)
			break;
		if (mode == 2 || (fl & ATHN_UPF_SMALL))
			n = i + 1;
	}
	if (n == 0)
		return (B_FALSE);
	sc->sc_upq_tgt = sc->sc_upq_out + n;
	return (B_TRUE);
}

/*
 * From the interrupt handler, sc_mtx held, chip awake: a new athn_phase
 * ends the phase; switches that need a register write are applied
 * (CRCCHK and TXCFG only while no frame is with the chip); returns
 * B_TRUE when athn_reset_req asks for a quiet reset.
 */
static boolean_t
athn_tx_live(athn_softc_t *sc)
{
	int v;

	{							/* 6b-16 */
		uint_t l, f;

		athn_rimt_want(&l, &f);
		if (l != sc->sc_rimt_last || f != sc->sc_rimt_first) {
			athn_rimt_write(sc);
			ATHN_DBG(sc->sc_dip, "RX interrupt mitigation "
			    "now %u us after the last frame, %u us after the "
			    "first (AR_RIMT 0x%08x; athn_rx_rimt_last %d, "
			    "athn_rx_rimt_first %d)", l, f,
			    athn_read(sc, AR_RIMT), athn_rx_rimt_last,
			    athn_rx_rimt_first);
		}
	}
	if ((uint_t)athn_phase != sc->sc_phase) {
		athn_phase_end(sc, B_TRUE);
		sc->sc_phase = (uint_t)athn_phase;
		athn_phase_snap(sc);
		if (athn_debug != 0 || sc->sc_phase != 0)
			dev_err(sc->sc_dip, CE_NOTE, "!PERR phase %u starts",
			    sc->sc_phase);
	}
	v = athn_perr_mask != 0;
	if (v != sc->sc_perrmask_cur) {
		sc->sc_perrmask_cur = v;
		athn_write(sc, AR_INTR_SYNC_MASK, v ? AR_INTR_SYNC_DEFAULT :
		    (AR_INTR_SYNC_DEFAULT & ~AR_INTR_SYNC_HOST1_PERR));
	}
	if ((athn_pcie_pmctrl != 0) != sc->sc_pmctrl_cur)	/* 6b-12 */
		athn_pmctrl_apply(sc);
	if (sc->sc_tx_hwent == 0 && sc->sc_txf_n == 0 &&
	    sc->sc_tx_pend_n == 0) {
		v = athn_tx_crcchk != 0;
		if (v != sc->sc_crcchk_cur) {
			sc->sc_crcchk_cur = v;
			athn_write(sc, AR_Q_DESC_CRCCHK,
			    v ? AR_Q_DESC_CRCCHK_EN : 0);
		}
		v = athn_dmasz();
		if (v != sc->sc_dmasz_cur) {
			sc->sc_dmasz_cur = v;
			athn_rmw(sc, AR_TXCFG, (uint32_t)v,
			    AR_TXCFG_DMASZ_MASK);
		}
	}
	if (sc->sc_phase == 1 && !sc->sc_regdumped) {
		sc->sc_regdumped = B_TRUE;
		athn_regdump(sc);
	}
	if (athn_reset_req != 0 && !sc->sc_rreq_queued) {
		athn_reset_req = 0;
		sc->sc_rreq_queued = B_TRUE;
		return (B_TRUE);
	}
	/*
	 * 6b-17: athn_country changed while associated: the reset task
	 * applies it (sc_cc_sw is written under sc_oplock before the task
	 * clears sc_rreq_queued under sc_mtx, so this asks once)
	 */
	if (athn_country != sc->sc_cc_sw && !sc->sc_rreq_queued &&
	    sc->sc_ic.ic_state == IEEE80211_S_RUN) {
		sc->sc_rreq_queued = B_TRUE;
		return (B_TRUE);
	}
	return (B_FALSE);
}

/*
 * Interrupt handler: ath_isr() and the receive part of ath9k_tasklet()
 * in one, since nothing here needs to sleep.  On a fatal PCI error
 * interrupts are left off (ath9k would reset the chip).
 */
static uint_t
athn_intr(caddr_t arg1, caddr_t arg2)
{
	athn_softc_t *sc = (athn_softc_t *)(void *)arg1;
	uint32_t status, sync;
	boolean_t bbwd_kick = B_FALSE, rreq, kicknow, direct = B_FALSE;

	mutex_enter(&sc->sc_mtx);
	if (!sc->sc_intr_on || !athn_intrpend(sc)) {
		sc->sc_ist.unclaimed++;
		mutex_exit(&sc->sc_mtx);
		return (DDI_INTR_UNCLAIMED);
	}

	status = athn_get_isr(sc, &sync) & sc->sc_imask;
	if (sync != 0) {
		sc->sc_ist.sync++;
		sc->sc_ist.sync_cause = sync;
	}
	if (status == 0) {
		/* a non-fatal sync cause (5a-3): ours, already cleared */
		if (sync != 0) {
			sc->sc_ist.claimed++;
			ATHN_PC(sc, ATHN_PC_INTR);		/* 6b-11 */
			if (sync & AR_INTR_SYNC_HOST1_PERR)
				ATHN_PC(sc, ATHN_PC_PERR1);
			mutex_exit(&sc->sc_mtx);
			return (DDI_INTR_CLAIMED);
		}
		sc->sc_ist.nostatus++;
		mutex_exit(&sc->sc_mtx);
		return (DDI_INTR_UNCLAIMED);
	}
	sc->sc_ist.claimed++;
	ATHN_PC(sc, ATHN_PC_INTR);			/* 6b-11 */
	if (status & ATH9K_INT_TX) {
		ATHN_PC(sc, ATHN_PC_TXINT);
		if (sync & AR_INTR_SYNC_HOST1_PERR)
			ATHN_PC(sc, ATHN_PC_PERRTX);
	}

	if (status & ATH9K_INT_FATAL) {
		sc->sc_ist.fatal++;
		sc->sc_dead = B_TRUE;
		sc->sc_intr_on = B_FALSE;
		athn_kill_interrupts(sc);
		mutex_exit(&sc->sc_mtx);
		return (DDI_INTR_CLAIMED);
	}
	if (status & ATH9K_INT_BB_WATCHDOG) {
		sc->sc_ist.bbwd++;
		/* stage 6a-3: the reset happens on the task thread, never here */
		if (sc->sc_bbwd_pend < ATHN_BBWD_RING) {
			sc->sc_bbwd_st[sc->sc_bbwd_pend] =
			    sc->sc_ist.bbwd_status;
			sc->sc_bbwd_when[sc->sc_bbwd_pend] = ddi_get_lbolt();
			sc->sc_bbwd_pend++;
		} else {
			sc->sc_bbwd_lost++;
		}
		if (!sc->sc_bbwd_queued) {
			sc->sc_bbwd_queued = B_TRUE;
			bbwd_kick = B_TRUE;
		}
	}
	if (status & ATH9K_INT_RXEOL) {
		sc->sc_ist.rxeol++;
		sc->sc_imask &= ~(ATH9K_INT_RXEOL | ATH9K_INT_RXORN);
		athn_set_interrupts(sc);
	}
	if (status & ATH9K_INT_RXORN)
		sc->sc_ist.rxorn++;
	if (status & ATH9K_INT_RXHP)
		sc->sc_ist.rxhp++;
	if (status & ATH9K_INT_TX) {
		sc->sc_tx_intr++;
		athn_tx_reap(sc);
	}
	if (status & ATH9K_INT_RXLP)
		sc->sc_ist.rxlp++;

	if (status & (ATH9K_INT_RXHP | ATH9K_INT_RXLP | ATH9K_INT_RXEOL |
	    ATH9K_INT_RXORN)) {
		/* 6b-16: when this interrupt started, for the RX timing */
		sc->sc_rx_tin = gethrtime();
		sc->sc_rx_tsf = athn_read(sc, ATHN_TSF_L32);
		sc->sc_rx_tsf_ok = B_TRUE;
		sc->sc_rxl[0].intr_rx++;
		sc->sc_rxl[1].intr_rx++;
		athn_rx_poll(sc, sc->sc_rxchan, &sc->sc_rxst);
		sc->sc_rx_tin = 0;
		sc->sc_rx_tsf_ok = B_FALSE;
		direct = athn_upq_direct(sc);
		if (sc->sc_upq_n != 0 && sc->sc_softint_ok && !direct)
			(void) ddi_intr_trigger_softint(sc->sc_softint, NULL);
		/* ath_rx_tasklet(): buffers are back, RXEOL/RXORN on again */
		if ((sc->sc_imask & ATH9K_INT_RXEOL) == 0) {
			sc->sc_imask |= ATH9K_INT_RXEOL | ATH9K_INT_RXORN;
			athn_set_interrupts(sc);
		}
	}
	rreq = athn_tx_live(sc);			/* 6b-11 */
	kicknow = sc->sc_kick_now && athn_tx_refill && athn_tx_kick_intr;
	sc->sc_kick_now = B_FALSE;
	mutex_exit(&sc->sc_mtx);
	if (kicknow)					/* 6b-15 */
		(void) athn_tx_kick(sc, B_TRUE);
	if (direct) {					/* 6b-16 */
		(void) athn_upq_drain(sc, B_TRUE);
		/* the rest, and the A-MPDU tick, BARs and TX kick as before */
		if (sc->sc_softint_ok)
			(void) ddi_intr_trigger_softint(sc->sc_softint, NULL);
	}
	if (bbwd_kick)
		athn_bbwd_dispatch(sc);
	if (rreq)
		athn_rreq_dispatch(sc);
	return (DDI_INTR_CLAIMED);
}

/* Program the RX interrupt mask and let the chip interrupt the host */
static void
athn_intr_on(athn_softc_t *sc)
{
	mutex_enter(&sc->sc_mtx);
	sc->sc_imask = ATHN_IMASK;
	athn_set_interrupts(sc);
	sc->sc_intr_on = B_TRUE;
	/* stage 5a: the reset just cleared the status ring; TX may go */
	sc->sc_tx_on = sc->sc_tx_ready;
	athn_enable_interrupts(sc);
	athn_aggr_sched(sc);		/* 6b-7b: what waited in TID queues */
	mutex_exit(&sc->sc_mtx);
}

/*
 * Stop host interrupts.  Once this returns the handler is not running
 * and won't touch the chip, so a reset or teardown can go ahead.
 */
static void
athn_intr_off(athn_softc_t *sc)
{
	if (!sc->sc_mtx_init)
		return;
	mutex_enter(&sc->sc_mtx);
	sc->sc_intr_on = B_FALSE;
	if (sc->sc_awake && sc->sc_regh != NULL) {
		athn_kill_interrupts(sc);
		athn_tx_stop(sc);	/* stage 5a: before any reset */
	} else {
		sc->sc_tx_on = B_FALSE;
	}
	mutex_exit(&sc->sc_mtx);
}

static const char *
athn_intr_type_name(int t)
{
	switch (t) {
	case DDI_INTR_TYPE_FIXED:
		return ("fixed (INTx)");
	case DDI_INTR_TYPE_MSI:
		return ("MSI");
	case DDI_INTR_TYPE_MSIX:
		return ("MSI-X");
	}
	return ("?");
}

/*
 * Register one fixed interrupt.  The mutex is always initialised (at the
 * interrupt's priority when there is one) so the rest of the driver can
 * use it either way.  Returns B_FALSE if receive has to fall back to
 * polling.
 */
static boolean_t
athn_intr_setup(athn_softc_t *sc)
{
	dev_info_t *dip = sc->sc_dip;
	int types = 0, n = 0, rv;

	if (ddi_intr_get_supported_types(dip, &types) != DDI_SUCCESS)
		types = 0;
	ATHN_DBG(dip, "interrupt types supported: 0x%x%s%s%s", types,
	    (types & DDI_INTR_TYPE_FIXED) ? " fixed" : "",
	    (types & DDI_INTR_TYPE_MSI) ? " MSI" : "",
	    (types & DDI_INTR_TYPE_MSIX) ? " MSI-X" : "");

	if (athn_use_intr == 0) {
		ATHN_DBG(dip, "athn_use_intr is 0: polling");
		goto nointr;
	}
	if ((types & DDI_INTR_TYPE_FIXED) == 0) {
		dev_err(dip, CE_WARN, "no fixed interrupt available");
		goto nointr;
	}
	rv = ddi_intr_alloc(dip, &sc->sc_ih, DDI_INTR_TYPE_FIXED, 0, 1, &n,
	    DDI_INTR_ALLOC_STRICT);
	if (rv != DDI_SUCCESS || n != 1) {
		dev_err(dip, CE_WARN, "ddi_intr_alloc failed (%d, count %d)",
		    rv, n);
		goto nointr;
	}
	sc->sc_ih_alloc = B_TRUE;
	if (ddi_intr_get_pri(sc->sc_ih, &sc->sc_intr_pri) != DDI_SUCCESS) {
		dev_err(dip, CE_WARN, "ddi_intr_get_pri failed");
		goto nointr;
	}
	if (sc->sc_intr_pri >= ddi_intr_get_hilevel_pri()) {
		dev_err(dip, CE_WARN, "interrupt priority %u is high-level, "
		    "not supported", sc->sc_intr_pri);
		goto nointr;
	}
	mutex_init(&sc->sc_mtx, NULL, MUTEX_DRIVER,
	    DDI_INTR_PRI(sc->sc_intr_pri));
	sc->sc_mtx_init = B_TRUE;
	/* 6b-16: taken by the hardware interrupt too (athn_rx_direct) */
	mutex_init(&sc->sc_inmtx, NULL, MUTEX_DRIVER,
	    DDI_INTR_PRI(sc->sc_intr_pri));
	sc->sc_inmtx_init = B_TRUE;

	if (ddi_intr_add_handler(sc->sc_ih, athn_intr, (caddr_t)sc, NULL) !=
	    DDI_SUCCESS) {
		dev_err(dip, CE_WARN, "ddi_intr_add_handler failed");
		goto nointr;
	}
	sc->sc_ih_added = B_TRUE;
	(void) ddi_intr_get_cap(sc->sc_ih, &sc->sc_intr_cap);
	if (sc->sc_intr_cap & DDI_INTR_FLAG_BLOCK)
		rv = ddi_intr_block_enable(&sc->sc_ih, 1);
	else
		rv = ddi_intr_enable(sc->sc_ih);
	if (rv != DDI_SUCCESS) {
		dev_err(dip, CE_WARN, "enabling the interrupt failed (%d)", rv);
		goto nointr;
	}
	sc->sc_ih_enabled = B_TRUE;
	ATHN_DBG(dip, "interrupt: %s, priority %u, capabilities 0x%x",
	    athn_intr_type_name(DDI_INTR_TYPE_FIXED), sc->sc_intr_pri,
	    sc->sc_intr_cap);
	return (B_TRUE);

nointr:
	if (sc->sc_ih_added) {
		(void) ddi_intr_remove_handler(sc->sc_ih);
		sc->sc_ih_added = B_FALSE;
	}
	if (sc->sc_ih_alloc) {
		(void) ddi_intr_free(sc->sc_ih);
		sc->sc_ih_alloc = B_FALSE;
	}
	if (!sc->sc_mtx_init) {
		mutex_init(&sc->sc_mtx, NULL, MUTEX_DRIVER, NULL);
		sc->sc_mtx_init = B_TRUE;
	}
	if (!sc->sc_inmtx_init) {				/* 6b-16 */
		mutex_init(&sc->sc_inmtx, NULL, MUTEX_DRIVER, NULL);
		sc->sc_inmtx_init = B_TRUE;
	}
	return (B_FALSE);
}

/* Undo athn_intr_setup(); host interrupts must already be off */
static void
athn_intr_teardown(athn_softc_t *sc)
{
	if (sc->sc_ih_enabled) {
		if (sc->sc_intr_cap & DDI_INTR_FLAG_BLOCK)
			(void) ddi_intr_block_disable(&sc->sc_ih, 1);
		else
			(void) ddi_intr_disable(sc->sc_ih);
		sc->sc_ih_enabled = B_FALSE;
	}
	if (sc->sc_ih_added) {
		(void) ddi_intr_remove_handler(sc->sc_ih);
		sc->sc_ih_added = B_FALSE;
	}
	if (sc->sc_ih_alloc) {
		(void) ddi_intr_free(sc->sc_ih);
		sc->sc_ih_alloc = B_FALSE;
	}
	if (sc->sc_mtx_init) {
		mutex_destroy(&sc->sc_mtx);
		sc->sc_mtx_init = B_FALSE;
	}
	if (sc->sc_inmtx_init) {				/* 6b-16 */
		mutex_destroy(&sc->sc_inmtx);
		sc->sc_inmtx_init = B_FALSE;
	}
}

/*
 * Stage 3c-2
 */

/* ath9k_hw_wait() without the timeout warning, for polls that may fail */
static boolean_t
athn_poll(athn_softc_t *sc, uint32_t reg, uint32_t mask, uint32_t val,
    uint32_t timeout_us)
{
	uint32_t i;

	for (i = 0; i < timeout_us / AH_TIME_QUANTUM; i++) {
		if ((athn_read(sc, reg) & mask) == val)
			return (B_TRUE);
		drv_usecwait(AH_TIME_QUANTUM);
	}
	return (B_FALSE);
}

/* ar9003_hw_set_chain_masks() */
#define	athn_chain_masks(sc, rx, tx)	athn_set_chain_masks(sc, rx, tx)

/* ar9003_hw_rtt_load_hist_entry() */
static boolean_t
athn_rtt_load_entry(athn_softc_t *sc, int chain, uint32_t index,
    uint32_t data28)
{
	uint32_t intf = chain ? AR_PHY_RTT_TABLE_SW_INTF_B_1 :
	    AR_PHY_RTT_TABLE_SW_INTF_B_0;
	uint32_t intf1 = chain ? AR_PHY_RTT_TABLE_SW_INTF_1_B_1 :
	    AR_PHY_RTT_TABLE_SW_INTF_1_B_0;
	uint32_t val;

	athn_write(sc, intf1, (data28 << AR_PHY_RTT_SW_RTT_TABLE_DATA_S) &
	    AR_PHY_RTT_SW_RTT_TABLE_DATA);

	val = ((1U << AR_PHY_RTT_SW_RTT_TABLE_WRITE_S) &
	    AR_PHY_RTT_SW_RTT_TABLE_WRITE) |
	    ((index << AR_PHY_RTT_SW_RTT_TABLE_ADDR_S) &
	    AR_PHY_RTT_SW_RTT_TABLE_ADDR);
	athn_write(sc, intf, val);
	drv_usecwait(1);

	val |= (1U << AR_PHY_RTT_SW_RTT_TABLE_ACCESS_S) &
	    AR_PHY_RTT_SW_RTT_TABLE_ACCESS;
	athn_write(sc, intf, val);
	drv_usecwait(1);

	if (!athn_poll(sc, intf, AR_PHY_RTT_SW_RTT_TABLE_ACCESS, 0,
	    RTT_ACCESS_TIMEOUT))
		return (B_FALSE);

	val &= ~((1U << AR_PHY_RTT_SW_RTT_TABLE_WRITE_S) &
	    AR_PHY_RTT_SW_RTT_TABLE_WRITE);
	athn_write(sc, intf, val);
	drv_usecwait(1);

	return (athn_poll(sc, intf, AR_PHY_RTT_SW_RTT_TABLE_ACCESS, 0,
	    RTT_ACCESS_TIMEOUT));
}

/* ar9003_hw_rtt_clear_hist(), chains 0 and 1; returns entries that timed out */
static int
athn_rtt_clear_hist(athn_softc_t *sc)
{
	int chain, i, bad = 0;

	for (chain = 0; chain < 2; chain++)
		for (i = 0; i < MAX_RTT_TABLE_ENTRY; i++)
			if (!athn_rtt_load_entry(sc, chain, i, 0))
				bad++;
	return (bad);
}

/*
 * ar9003_hw_manual_peak_cal(), AR9462 (threshold 0); 6b-13: is_2g from
 * the channel (the LNA5G / AGC5G fields on 5 GHz)
 */
static void
athn_manual_peak_cal(athn_softc_t *sc, int chain)
{
	boolean_t g5 = ATHN_IS_5G(sc->sc_chan);
	uint32_t gs = chain ? AR_PHY_65NM_RXRF_GAINSTAGES_1 :
	    AR_PHY_65NM_RXRF_GAINSTAGES_0;
	uint32_t rxtx2 = chain ? AR_PHY_65NM_RXTX2_1 : AR_PHY_65NM_RXTX2_0;
	uint32_t agc = chain ? AR_PHY_65NM_RXRF_AGC_1 : AR_PHY_65NM_RXRF_AGC_0;
	int offset[8] = { 0 }, total = 0, test, agc_out, i;

	/* LNA/switch off */
	ATHN_RMW_FIELD(sc, gs, AR_PHY_65NM_RXRF_GAINSTAGES_RX_OVERRIDE, 1);
	ATHN_RMW_FIELD(sc, gs, AR_PHY_65NM_RXRF_GAINSTAGES_LNAON_CALDC, 0);
	if (g5)
		ATHN_RMW_FIELD(sc, gs,
		    AR_PHY_65NM_RXRF_GAINSTAGES_LNA5G_GAIN_OVR, 0);
	else
		ATHN_RMW_FIELD(sc, gs,
		    AR_PHY_65NM_RXRF_GAINSTAGES_LNA2G_GAIN_OVR, 0);
	/* RXON off */
	ATHN_RMW_FIELD(sc, rxtx2, AR_PHY_65NM_RXTX2_RXON_OVR, 1);
	ATHN_RMW_FIELD(sc, rxtx2, AR_PHY_65NM_RXTX2_RXON, 0);
	/* AGC on for cal */
	ATHN_RMW_FIELD(sc, agc, AR_PHY_65NM_RXRF_AGC_AGC_OVERRIDE, 1);
	ATHN_RMW_FIELD(sc, agc, AR_PHY_65NM_RXRF_AGC_AGC_ON_OVR, 1);
	ATHN_RMW_FIELD(sc, agc, AR_PHY_65NM_RXRF_AGC_AGC_CAL_OVR, 1);
	if (g5)
		ATHN_RMW_FIELD(sc, agc, AR_PHY_65NM_RXRF_AGC_AGC5G_DBDAC_OVR, 0);
	else
		ATHN_RMW_FIELD(sc, agc, AR_PHY_65NM_RXRF_AGC_AGC2G_DBDAC_OVR, 0);

	for (i = 6; i > 0; i--) {
		offset[i] = 1 << (i - 1);
		test = total + offset[i];
		if (g5)
			ATHN_RMW_FIELD(sc, agc,
			    AR_PHY_65NM_RXRF_AGC_AGC5G_CALDAC_OVR, test);
		else
			ATHN_RMW_FIELD(sc, agc,
			    AR_PHY_65NM_RXRF_AGC_AGC2G_CALDAC_OVR, test);
		drv_usecwait(100);
		agc_out = ATHN_READ_FIELD(sc, agc, AR_PHY_65NM_RXRF_AGC_AGC_OUT);
		offset[i] = agc_out ? 0 : 1;
		total += offset[i] << (i - 1);
	}
	if (g5)
		ATHN_RMW_FIELD(sc, agc, AR_PHY_65NM_RXRF_AGC_AGC5G_CALDAC_OVR,
		    total);
	else
		ATHN_RMW_FIELD(sc, agc, AR_PHY_65NM_RXRF_AGC_AGC2G_CALDAC_OVR,
		    total);

	/* LNA back on, RXON override off, peak-detect cal off */
	ATHN_RMW_FIELD(sc, gs, AR_PHY_65NM_RXRF_GAINSTAGES_RX_OVERRIDE, 0);
	ATHN_RMW_FIELD(sc, rxtx2, AR_PHY_65NM_RXTX2_RXON_OVR, 0);
	ATHN_RMW_FIELD(sc, agc, AR_PHY_65NM_RXRF_AGC_AGC_CAL_OVR, 0);
}

/*
 * Stage 6b-1: TX IQ post-processing through ath9k's own code.  The result
 * of the latest reset is kept in sc_txiq_last; athn_txiq_report() logs it
 * (at attach, and when the link reaches RUN, since resets on the working
 * link run with sc_verbose off): per chain, each calibrated gain's 14-bit
 * coefficient as magnitude/phase correction (signed 7 bits each), and the
 * correction enables read back from the chip.
 */
static void athn_txiq_report(athn_softc_t *);

static void
athn_txiq_apply(athn_softc_t *sc, uint8_t txmask)
{
	athn_txiq_result_t *r = &sc->sc_txiq_last;

	athn_ath9k_txiq_post_proc(sc->sc_ah9k, txmask, r);
	sc->sc_txiq_valid = B_TRUE;
	sc->sc_txiq_mask = txmask;
	sc->sc_txiq_chan = sc->sc_chan;
	if (r->done)
		sc->sc_txiq_ok++;
	else
		sc->sc_txiq_fail++;
	if (sc->sc_verbose)
		athn_txiq_report(sc);
}

static void
athn_txiq_report(athn_softc_t *sc)
{
	athn_txiq_result_t *r = &sc->sc_txiq_last;
	char buf[160];
	size_t n;
	uint_t i, im, c;
	int mag, phs;

	if (!athn_txiq) {
		ATHN_DBG(sc->sc_dip, "TX IQ: coefficients not applied "
		    "(athn_txiq 0)");
		return;
	}
	if (!sc->sc_txiq_valid) {
		ATHN_DBG(sc->sc_dip, "TX IQ: no post-processing run yet");
		return;
	}
	if (!r->done) {
		dev_err(sc->sc_dip, CE_WARN, "TX IQ: post-processing at %u MHz "
		    "gave up (a chain FAILED or a measurement was rejected); "
		    "coefficients NOT applied, initvals kept; applied %u times, "
		    "given up %u times", sc->sc_txiq_chan, sc->sc_txiq_ok,
		    sc->sc_txiq_fail);
		return;
	}
	for (i = 0; i < 2; i++) {
		if (!((sc->sc_txiq_mask >> i) & 1))
			continue;
		buf[0] = '\0';
		n = 0;
		for (im = 0; im < r->nmeas[i] && im < ATHN_TXIQ_MAXMEAS &&
		    n < sizeof (buf); im++) {
			c = r->coeff[im][i];
			mag = (c >> 7) & 0x7f;
			phs = c & 0x7f;
			if (mag > 63)
				mag -= 128;
			if (phs > 63)
				phs -= 128;
			n += snprintf(buf + n, sizeof (buf) - n, " %d/%d",
			    mag, phs);
		}
		ATHN_DBG(sc->sc_dip, "TX IQ: chain%u applied at %u MHz, "
		    "%u gains, mag/phase:%s", i, sc->sc_txiq_chan, r->nmeas[i],
		    buf);
	}
	ATHN_DBG(sc->sc_dip, "TX IQ: correction on (IQCORR_EN %u, "
	    "loopback IQCORR_EN %u, COEFF_B0[0] 0x%08x B1[0] 0x%08x, %u "
	    "writes); applied %u times, given up %u times",
	    (athn_read(sc, AR_PHY_TX_IQCAL_CONTROL_3) >> 31) & 1,
	    (athn_read(sc, AR_PHY_RX_IQCAL_CORR_B0) >> 29) & 1,
	    athn_read(sc, AR_PHY_TX_IQCAL_CORR_COEFF_B0_0),
	    athn_read(sc, AR_PHY_TX_IQCAL_CORR_COEFF_B1_0), r->nwrites,
	    sc->sc_txiq_ok, sc->sc_txiq_fail);
}

/*
 * ar9003_hw_init_cal_pcoem() for a first reset on this channel: the
 * calibration record is empty, so RTT runs (history cleared first),
 * CL cal and TX IQ cal are enabled and the AGC cal runs, followed by
 * the manual peak-detector cal and (stage 6b-1) the TX IQ
 * post-processing.  Not yet ported: saving the RTT history for later
 * fast resets.
 */
static const char *
athn_init_cal(athn_softc_t *sc, uint8_t rxmask, uint8_t txmask)
{
	boolean_t cl, txiq, ok;
	uint32_t rx_delay = 0, st0, st1, agc0, agc1, agcctl;
	int bad, i, j;

	athn_set_chain_masks(sc, rxmask, txmask);

	/* RTT: no saved history yet, so run it from a clean table */
	athn_write(sc, AR_PHY_RTT_CTRL, 1);
	ATHN_RMW_FIELD(sc, AR_PHY_RTT_CTRL, AR_PHY_RTT_CTRL_RESTORE_MASK, 0);
	bad = athn_rtt_clear_hist(sc);
	ATHN_NOTE(sc, "cal: RTT enabled, history cleared (%d of %d "
	    "entries timed out)", bad, 2 * MAX_RTT_TABLE_ENTRY);

	/* enabled_cals comes from the initvals (ar9003_hw_override_ini) */
	cl = (athn_read(sc, AR_PHY_CL_CAL_CTL) & AR_PHY_CL_CAL_ENABLE) != 0;
	txiq = (athn_read(sc, AR_PHY_TX_IQCAL_CONTROL_0) &
	    AR_PHY_TX_IQCAL_CONTROL_0_ENABLE_TXIQ_CAL) != 0;

	if (cl)
		athn_set_bit(sc, AR_PHY_CL_CAL_CTL, AR_PHY_CL_CAL_ENABLE);
	if (txiq) {
		ATHN_RMW_FIELD(sc, AR_PHY_TX_IQCAL_CONTROL_1,
		    AR_PHY_TX_IQCAL_CONTROL_1_IQCORR_I_Q_COFF_DELPT, DELPT);
		athn_set_bit(sc, AR_PHY_TX_IQCAL_CONTROL_0,
		    AR_PHY_TX_IQCAL_CONTROL_0_ENABLE_TXIQ_CAL);
	}

	if (athn_read(sc, AR_PHY_CL_CAL_CTL) & AR_PHY_CL_CAL_ENABLE) {
		rx_delay = athn_read(sc, AR_PHY_RX_DELAY);
		athn_write(sc, AR_PHY_ACTIVE, AR_PHY_ACTIVE_DIS);
		drv_usecwait(5);
		athn_write(sc, AR_PHY_RX_DELAY, AR_PHY_RX_DELAY_DELAY);
		athn_write(sc, AR_PHY_ACTIVE, AR_PHY_ACTIVE_EN);
	}

	/* AGC calibration (offset, filter, peak detect; TX IQ and CL too) */
	athn_write(sc, AR_PHY_AGC_CONTROL,
	    athn_read(sc, AR_PHY_AGC_CONTROL) | AR_PHY_AGC_CONTROL_CAL);
	ok = athn_poll(sc, AR_PHY_AGC_CONTROL, AR_PHY_AGC_CONTROL_CAL, 0,
	    AH_WAIT_TIMEOUT);
	agcctl = athn_read(sc, AR_PHY_AGC_CONTROL);
	ATHN_NOTE(sc, "cal: AGC calibration %s (AGC_CONTROL 0x%08x), "
	    "CL cal %s, TX IQ cal %s", ok ? "completed" : "TIMED OUT",
	    agcctl, cl ? "on" : "off", txiq ? "on" : "off");

	/* ar9003_hw_do_pcoem_manual_peak_cal(): RTT chip, RTT ran */
	for (i = 0; i < 2; i++)
		if ((rxmask >> i) & 1)
			athn_manual_peak_cal(sc, i);
	sc->sc_cal_pkdet_done = B_TRUE;
	agc0 = athn_read(sc, AR_PHY_65NM_RXRF_AGC_0);
	agc1 = athn_read(sc, AR_PHY_65NM_RXRF_AGC_1);
	if (ATHN_IS_5G(sc->sc_chan)) {		/* 6b-13 */
		sc->sc_cal_caldac[0] = (agc0 &
		    AR_PHY_65NM_RXRF_AGC_AGC5G_CALDAC_OVR) >>
		    AR_PHY_65NM_RXRF_AGC_AGC5G_CALDAC_OVR_S;
		sc->sc_cal_caldac[1] = (agc1 &
		    AR_PHY_65NM_RXRF_AGC_AGC5G_CALDAC_OVR) >>
		    AR_PHY_65NM_RXRF_AGC_AGC5G_CALDAC_OVR_S;
	} else {
		sc->sc_cal_caldac[0] = (agc0 &
		    AR_PHY_65NM_RXRF_AGC_AGC2G_CALDAC_OVR) >>
		    AR_PHY_65NM_RXRF_AGC_AGC2G_CALDAC_OVR_S;
		sc->sc_cal_caldac[1] = (agc1 &
		    AR_PHY_65NM_RXRF_AGC_AGC2G_CALDAC_OVR) >>
		    AR_PHY_65NM_RXRF_AGC_AGC2G_CALDAC_OVR_S;
	}
	ATHN_NOTE(sc, "cal: manual peak-detect cal done, caldac "
	    "chain0 %u chain1 %u (RXRF_AGC 0x%08x 0x%08x)",
	    sc->sc_cal_caldac[0], sc->sc_cal_caldac[1], agc0, agc1);

	if (athn_read(sc, AR_PHY_CL_CAL_CTL) & AR_PHY_CL_CAL_ENABLE) {
		athn_write(sc, AR_PHY_RX_DELAY, rx_delay);
		drv_usecwait(5);
	}

	if (!ok) {
		athn_write(sc, AR_PHY_RTT_CTRL, 0);
		return ("AGC calibration did not complete");
	}

	/*
	 * Stage 6b-1: ar9003_hw_tx_iq_cal_post_proc(), in athn_ath9k.c,
	 * turns the TX IQ measurements into correction coefficients and
	 * writes them (TX_IQCAL_CORR_COEFF_B0/B1, IQCORR_EN).  If it gives up
	 * the registers stay as the initvals left them, as in ath9k.
	 */
	if (txiq) {
		st0 = athn_read(sc, AR_PHY_TX_IQCAL_STATUS_B0);
		st1 = athn_read(sc, AR_PHY_TX_IQCAL_STATUS_B1);
		ATHN_NOTE(sc, "cal: TX IQ status chain0 0x%08x (%s, %u "
		    "gains) chain1 0x%08x (%s)",
		    st0, (st0 & AR_PHY_TX_IQCAL_STATUS_FAILED) ? "FAILED" : "ok",
		    (st0 & AR_PHY_CALIBRATED_GAINS_0) >>
		    AR_PHY_CALIBRATED_GAINS_0_S, st1,
		    (st1 & AR_PHY_TX_IQCAL_STATUS_FAILED) ? "FAILED" : "ok");
		if (athn_txiq && sc->sc_ah9k != NULL)
			athn_txiq_apply(sc, txmask);
		else if (sc->sc_verbose)
			athn_txiq_report(sc);
	}

	/* ar9003_hw_cl_cal_post_proc(): keep the CL table if it succeeded */
	if (cl) {
		sc->sc_cal_clc_done = (agcctl &
		    AR_PHY_AGC_CONTROL_CLC_SUCCESS) != 0;
		if (sc->sc_cal_clc_done) {
			for (i = 0; i < 2; i++) {
				uint32_t base = i ? AR_PHY_CL_TAB_1 :
				    AR_PHY_CL_TAB_0;

				if (!((txmask >> i) & 1))
					continue;
				for (j = 0; j < MAX_CL_TAB_ENTRY; j++)
					sc->sc_cal_clcal[i][j] =
					    athn_read(sc, base + 4 * j);
			}
		}
		if (sc->sc_cal_clc_done)
			ATHN_NOTE(sc, "cal: carrier-leak cal succeeded "
			    "(CL_TAB_0[0] 0x%08x, CL_TAB_1[0] 0x%08x)",
			    sc->sc_cal_clcal[0][0], sc->sc_cal_clcal[1][0]);
		else
			ATHN_NOTE(sc, "cal: carrier-leak cal did NOT "
			    "succeed (AGC_CONTROL 0x%08x)", agcctl);
	}

	athn_write(sc, AR_PHY_RTT_CTRL, 0);	/* rtt_disable */
	athn_set_chain_masks(sc, rxmask, txmask);
	return (NULL);
}

/*
 * ath9k_hw_loadnf() with an empty NF history: every chain starts from
 * the AR9462 2 GHz nominal value (this card has no per-chain NF cal).
 */
static boolean_t
athn_loadnf(athn_softc_t *sc, uint8_t rxmask)
{
	/* 6b-14: plus the extension-channel registers on 40 MHz */
	static const uint32_t nf_reg[4] = { AR_PHY_CCA_0, AR_PHY_CCA_1,
	    AR_PHY_EXT_CCA_0, AR_PHY_EXT_CCA_1 };
	uint32_t agcctl = athn_read(sc, AR_PHY_AGC_CONTROL);
	/* 6b-13: ath9k_hw_get_default_nf(): the band's nominal value */
	int16_t nf = ATHN_IS_5G(sc->sc_chan) ? AR_PHY_CCA_NOM_VAL_9462_5GHZ :
	    AR_PHY_CCA_NOM_VAL_9462_2GHZ;
	int i, j, nreg = (sc->sc_ext != 0) ? 4 : 2;

	for (i = 0; i < nreg; i++)
		if ((rxmask >> (i & 1)) & 1)
			athn_rmw(sc, nf_reg[i], ((uint32_t)nf << 1) & 0x1ff,
			    0x1ff);

	if (agcctl & AR_PHY_AGC_CONTROL_NF)
		athn_clr_bit(sc, AR_PHY_AGC_CONTROL, AR_PHY_AGC_CONTROL_NF);
	athn_clr_bit(sc, AR_PHY_AGC_CONTROL, AR_PHY_AGC_CONTROL_ENABLE_NF);
	athn_clr_bit(sc, AR_PHY_AGC_CONTROL, AR_PHY_AGC_CONTROL_NO_UPDATE_NF);
	athn_set_bit(sc, AR_PHY_AGC_CONTROL, AR_PHY_AGC_CONTROL_NF);

	for (j = 0; j < 22200; j++) {
		if ((athn_read(sc, AR_PHY_AGC_CONTROL) &
		    AR_PHY_AGC_CONTROL_NF) == 0)
			break;
		drv_usecwait(10);
	}

	if (agcctl & AR_PHY_AGC_CONTROL_NF) {
		if (agcctl & AR_PHY_AGC_CONTROL_ENABLE_NF)
			athn_set_bit(sc, AR_PHY_AGC_CONTROL,
			    AR_PHY_AGC_CONTROL_ENABLE_NF);
		if (agcctl & AR_PHY_AGC_CONTROL_NO_UPDATE_NF)
			athn_set_bit(sc, AR_PHY_AGC_CONTROL,
			    AR_PHY_AGC_CONTROL_NO_UPDATE_NF);
		athn_set_bit(sc, AR_PHY_AGC_CONTROL, AR_PHY_AGC_CONTROL_NF);
	}

	if (j == 22200) {
		dev_err(sc->sc_dip, CE_WARN, "NF load timed out, AGC_CONTROL "
		    "0x%08x", athn_read(sc, AR_PHY_AGC_CONTROL));
		return (B_FALSE);
	}

	/* raise maxCCApower back to -50 so the next NF cal isn't capped */
	for (i = 0; i < nreg; i++)
		if ((rxmask >> (i & 1)) & 1)
			athn_rmw(sc, nf_reg[i], ((uint32_t)(-50) << 1) & 0x1ff,
			    0x1ff);
	return (B_TRUE);
}

/* ath9k_hw_start_nfcal(ah, true) */
static void
athn_start_nfcal(athn_softc_t *sc)
{
	athn_set_bit(sc, AR_PHY_AGC_CONTROL, AR_PHY_AGC_CONTROL_ENABLE_NF);
	athn_clr_bit(sc, AR_PHY_AGC_CONTROL, AR_PHY_AGC_CONTROL_NO_UPDATE_NF);
	athn_set_bit(sc, AR_PHY_AGC_CONTROL, AR_PHY_AGC_CONTROL_NF);
}

/*
 * Wait for the NF calibration to finish, then ar9003_hw_do_getnf() and
 * ath9k_hw_nf_sanitize() for 2 GHz HT20.  Returns B_FALSE if the NF
 * cal didn't finish within about a second.
 */
static boolean_t
athn_getnf(athn_softc_t *sc, uint8_t rxmask, int reading)
{
	static const uint32_t nf_reg[2] = { AR_PHY_CCA_0, AR_PHY_CCA_1 };
	int16_t raw[2] = { 0, 0 }, nf[2] = { 0, 0 }, e;
	int i, ms;
	uint32_t v;
	/* 6b-13: ath9k_hw_get_nf_limits(): nf_5g on 5 GHz */
	boolean_t g5 = ATHN_IS_5G(sc->sc_chan);
	int16_t nfmax = g5 ? AR_PHY_CCA_MAX_GOOD_VAL_9300_5GHZ :
	    AR_PHY_CCA_MAX_GOOD_VAL_9300_2GHZ;
	int16_t nfmin = g5 ? AR_PHY_CCA_MIN_GOOD_VAL_9462_5GHZ :
	    AR_PHY_CCA_MIN_GOOD_VAL_9462_2GHZ;
	int16_t nfnom = g5 ? AR_PHY_CCA_NOM_VAL_9462_5GHZ :
	    AR_PHY_CCA_NOM_VAL_9462_2GHZ;

	for (ms = 0; ms < 1000; ms += 10) {
		if ((athn_read(sc, AR_PHY_AGC_CONTROL) &
		    AR_PHY_AGC_CONTROL_NF) == 0)
			break;
		delay(drv_usectohz(10000));
	}
	if (ms >= 1000) {
		dev_err(sc->sc_dip, CE_WARN, "NF reading %d: calibration did "
		    "not finish in 1 s (AGC_CONTROL 0x%08x)", reading,
		    athn_read(sc, AR_PHY_AGC_CONTROL));
		return (B_FALSE);
	}

	for (i = 0; i < 2; i++) {
		if (!((rxmask >> i) & 1))
			continue;
		v = (athn_read(sc, nf_reg[i]) >> 20) & 0x1ff;	/* MINCCA_PWR */
		raw[i] = (v & 0x100) ? (int16_t)(v | 0xfe00) : (int16_t)v;
		nf[i] = raw[i];
		if (nf[i] == 0)		/* ath9k_hw_nf_sanitize() skips 0 */
			;
		else if (nf[i] > nfmax)
			nf[i] = nfmax;
		else if (nf[i] < nfmin)
			nf[i] = nfnom;
		sc->sc_nf[i] = nf[i];
		/* 6b-14: ar9003_hw_do_getnf() on HT40: EXT_MINCCA_PWR too */
		sc->sc_nf_ext[i] = 0;
		if (sc->sc_ext != 0) {
			v = (athn_read(sc, i == 0 ? AR_PHY_EXT_CCA_0 :
			    AR_PHY_EXT_CCA_1) >> 16) & 0x1ff;
			e = (v & 0x100) ? (int16_t)(v | 0xfe00) : (int16_t)v;
			if (e != 0 && e > nfmax)
				e = nfmax;
			else if (e != 0 && e < nfmin)
				e = nfnom;
			sc->sc_nf_ext[i] = e;
		}
	}
	ATHN_NOTE(sc, "NF reading %d (after ~%d ms): chain0 %d "
	    "dBm, chain1 %d dBm (raw %d, %d; CCA_0 0x%08x, CCA_1 0x%08x)",
	    reading, ms, nf[0], nf[1], raw[0], raw[1],
	    athn_read(sc, AR_PHY_CCA_0), athn_read(sc, AR_PHY_CCA_1));
	if (sc->sc_ext != 0)
		ATHN_NOTE(sc, "NF reading %d, extension channel: chain0 %d "
		    "dBm, chain1 %d dBm (EXT_CCA 0x%08x, 0x%08x)", reading,
		    sc->sc_nf_ext[0], sc->sc_nf_ext[1],
		    athn_read(sc, AR_PHY_EXT_CCA_0),
		    athn_read(sc, AR_PHY_EXT_CCA_1));
	return (B_TRUE);
}

static const char *
athn_reset_3c2(athn_softc_t *sc)
{
	uint8_t txrx = sc->sc_eep[EEP_OFF_TXRXMASK];
	uint8_t txmask = (txrx >> 4) & 0xf, rxmask = txrx & 0xf;
	uint8_t rfs = sc->sc_eep[EEP_OFF_RFSILENT];
	uint32_t gpio, synth_delay, idle;
	const char *failed;
	int n, good = 0;

	ATHN_NOTE(sc, "PHY on, calibration and noise "
	    "floor at %u MHz", sc->sc_chan);

	/* stage 4a: MAC-side steps, in ath9k_hw_reset() order */
	athn_init_queues(sc);
	athn_keycache_reset(sc);	/* stage 6a */
	athn_init_interrupt_masks(sc);
	athn_init_qos(sc);

	/* ath9k_hw_gpio_request_in(rfkill GPIO) */
	if (rfs & EEP_RFSILENT_ENABLED) {
		gpio = (rfs & EEP_RFSILENT_GPIO_SEL) >> EEP_RFSILENT_GPIO_SEL_S;
		athn_rmw(sc, AR_GPIO_OE_OUT, AR_GPIO_OE_OUT_DRV_NO << (2 * gpio),
		    AR_GPIO_OE_OUT_DRV_MASK << (2 * gpio));
	}

	athn_init_global_settings(sc);
	athn_set_bit(sc, AR_STA_ID1, AR_STA_ID1_PRESERVE_SEQNUM);
	athn_set_dma(sc);
	athn_write(sc, AR_OBS, 8);		/* MCI off */
	/*
	 * RX interrupt mitigation (ath9k config.rx_intr_mitigation: 500 /
	 * 2000 on AR9300 2.0+); 6b-16: athn_rx_rimt_last / _first
	 */
	athn_rimt_write(sc);

	/* ar9003_hw_init_bb(): PHY on, wait for the synthesizer */
	synth_delay = athn_read(sc, AR_PHY_RX_DELAY) & AR_PHY_RX_DELAY_DELAY;
	athn_write(sc, AR_PHY_ACTIVE, AR_PHY_ACTIVE_EN);
	drv_usecwait(synth_delay / 10 + BASE_ACTIVATE_DELAY);
	ATHN_NOTE(sc, "PHY active (synth delay %u x 100 ns), "
	    "AR_PHY_ACTIVE 0x%08x", synth_delay, athn_read(sc, AR_PHY_ACTIVE));

	if ((failed = athn_init_cal(sc, rxmask, txmask)) != NULL)
		return (failed);

	/* ar9003 has no restore_chainmask; LED and 32 kHz sleep clock */
	athn_write(sc, AR_CFG_LED, sc->sc_led_save | AR_CFG_SCLK_32KHZ);

	if (!athn_loadnf(sc, rxmask))
		return ("noise-floor load");
	athn_start_nfcal(sc);

	/* ar9003_hw_bb_watchdog_config(), 25 ms; host interrupts stay off */
	athn_write(sc, AR_PHY_WATCHDOG_CTL_2,
	    ((athn_read(sc, AR_PHY_WATCHDOG_CTL_2) &
	    AR_PHY_WATCHDOG_CNTL2_MASK) | AR_PHY_WATCHDOG_IRQ_ENABLE) &
	    ~AR_PHY_WATCHDOG_RST_ENABLE);
	idle = (100 * ATHN_BB_WATCHDOG_MS) / 74;
	athn_write(sc, AR_PHY_WATCHDOG_CTL_1, AR_PHY_WATCHDOG_NON_IDLE_ENABLE |
	    AR_PHY_WATCHDOG_IDLE_MASK |
	    (AR_PHY_WATCHDOG_NON_IDLE_MASK & (idle << 2)));

	athn_log_rtc(sc, "after reset");

	/* Noise-floor readings (3 when verbose), a new NF cal between them */
	for (n = 1; n <= (sc->sc_verbose ? 3 : 1); n++) {
		if (n > 1)
			athn_start_nfcal(sc);
		if (athn_getnf(sc, rxmask, n))
			good++;
	}
	if (good == 0)
		return ("no noise-floor reading completed");

	if ((athn_read(sc, AR_SREV) & AR_SREV_ID) != 0xff)
		return ("AR_SREV unreadable after calibration");
	return (NULL);
}

/* ath9k_hw_reset() as ported in stages 3b-3c-2; 6b-13: 2.4 or 5 GHz */
static const char *
athn_full_reset(athn_softc_t *sc, uint32_t freq)
{
	const char *failed;

	athn_key_hwoff(sc);		/* 6b-10: until 3c-2 rewrites them */
	sc->sc_chan_req = freq;
	/* 6b-14: 40 MHz only on the channel chosen for it (the BSS's) */
	sc->sc_ext_req = (freq == sc->sc_ht40_freq) ? sc->sc_ht40_want : 0;
	if ((failed = athn_reset_3b(sc)) != NULL)
		return (failed);
	if ((failed = athn_reset_3c1(sc)) != NULL)
		return (failed);
	return (athn_reset_3c2(sc));
}

/*
 * 6b-18: athn_scan()'s result when the chip worked but heard nothing (no
 * network on that channel nearby): not a hardware failure at attach.
 */
static const char athn_no_frames[] = "no frames received on any channel";

/*
 * Scan: the n channels in chans[], a full reset per channel (ath9k
 * without fast channel change), receive for ATHN_DWELL_MS.  With
 * interrupts (4b-1) the handler drains the RX FIFOs; otherwise poll
 * every 10 ms (4a).  The first channel was reset (verbosely) by the
 * caller already.  6b-13: a list (5 GHz channels are not contiguous).
 */
static const char *
athn_scan(athn_softc_t *sc, const uint8_t *chans, int n)
{
	dev_info_t *dip = sc->sc_dip;
	boolean_t use_intr = sc->sc_ih_enabled;
	athn_rxstats_t st;
	athn_intrstats_t ist;
	uint32_t mib_bcn0, mib_fcs0;
	const char *failed;
	int ch, ci, ms, total_ok = 0;
	uint_t total_intr = 0, before, late, total_late = 0;

	sc->sc_nbss = 0;

	for (ci = 0; ci < n; ci++) {
		uint32_t freq;

		ch = chans[ci];
		freq = ATHN_CH2FREQ(ch);
		if (ci > 0) {
			if (!athn_rx_stop(sc))
				return ("RX DMA stop before channel change");
			sc->sc_verbose = B_FALSE;
			if ((failed = athn_full_reset(sc, freq)) != NULL) {
				sc->sc_verbose = B_TRUE;
				dev_err(dip, CE_WARN, "reset to channel %d "
				    "failed at: %s", ch, failed);
				return ("channel change");
			}
		}

		/* the handler is off here, so no lock is needed */
		bzero(&sc->sc_rxst, sizeof (sc->sc_rxst));
		bzero(&sc->sc_ist, sizeof (sc->sc_ist));
		sc->sc_rxchan = ch;
		mib_bcn0 = athn_read(sc, AR_BEACON_CNT);
		mib_fcs0 = athn_read(sc, AR_FCS_FAIL);
		athn_rx_start(sc);
		if (use_intr)
			athn_intr_on(sc);
		if (ci == 0) {
			ATHN_DBG(dip, "RX on: filter 0x%08x, CR 0x%08x, "
			    "DIAG_SW 0x%08x, HP/LP buffers %d/%d",
			    athn_read(sc, AR_RX_FILTER), athn_read(sc, AR_CR),
			    athn_read(sc, AR_DIAG_SW), sc->sc_rxq[0].q_nbuf,
			    sc->sc_rxq[1].q_nbuf);
			ATHN_DBG(dip, "interrupts %s: IER 0x%08x, "
			    "IMR 0x%08x, IMR_S2 0x%08x, async enable/mask "
			    "0x%08x/0x%08x, sync enable/mask 0x%08x/0x%08x, "
			    "RIMT 0x%08x", use_intr ? "on" : "off (polling)",
			    athn_read(sc, AR_IER), athn_read(sc, AR_IMR),
			    athn_read(sc, AR_IMR_S2),
			    athn_read(sc, AR_INTR_ASYNC_ENABLE),
			    athn_read(sc, AR_INTR_ASYNC_MASK),
			    athn_read(sc, AR_INTR_SYNC_ENABLE),
			    athn_read(sc, AR_INTR_SYNC_MASK),
			    athn_read(sc, AR_RIMT));
		}

		for (ms = 0; ms < ATHN_DWELL_MS && !sc->sc_dead; ms += 10) {
			delay(drv_usectohz(10000));
			if (!use_intr)
				athn_rx_poll(sc, ch, &sc->sc_rxst);
		}
		if (use_intr)
			athn_intr_off(sc);

		/* frames still waiting when the dwell ended */
		st = sc->sc_rxst;
		before = st.ok + st.crc + st.phy + st.other_err + st.bad_desc;
		athn_rx_poll(sc, ch, &sc->sc_rxst);
		st = sc->sc_rxst;
		ist = sc->sc_ist;
		late = st.ok + st.crc + st.phy + st.other_err + st.bad_desc -
		    before;
		total_ok += st.ok;
		total_intr += ist.claimed;
		total_late += late;

		ATHN_DBG(dip, "ch %2d (%u MHz) NF %d/%d: %u ok "
		    "(%u beacon, %u probe-resp, %u other mgmt, %u ctl, %u data),"
		    " %u CRC, %u PHY, %u other err, %u bad desc; %u new BSS; "
		    "MIB beacons %u, FCS errors %u", ch, freq, sc->sc_nf[0],
		    sc->sc_nf[1], st.ok, st.beacons, st.probe_resp,
		    st.mgmt - st.beacons - st.probe_resp, st.ctl, st.data,
		    st.crc, st.phy, st.other_err, st.bad_desc, st.new_bss,
		    athn_read(sc, AR_BEACON_CNT) - mib_bcn0,
		    athn_read(sc, AR_FCS_FAIL) - mib_fcs0);
		if (use_intr)
			ATHN_DBG(dip, "ch %2d interrupts: %u claimed "
			    "(RX HP %u, RX LP %u, RX EOL %u, RX ORN %u, BB "
			    "watchdog %u, fatal %u, sync %u), %u not ours, %u "
			    "empty; %u frame(s) left after the dwell",
			    ch, ist.claimed, ist.rxhp, ist.rxlp, ist.rxeol,
			    ist.rxorn, ist.bbwd, ist.fatal, ist.sync,
			    ist.unclaimed, ist.nostatus, late);
		/* 6b-18: CPL aborts alone and watchdog events are detail */
		if (ist.bbwd != 0)
			ATHN_DBG(dip, "ch %2d baseband watchdog: "
			    "status 0x%08x", ch, ist.bbwd_status);
		if (ist.sync != 0 && (ist.sync_cause &
		    (AR_INTR_SYNC_HOST1_FATAL | AR_INTR_SYNC_HOST1_PERR |
		    AR_INTR_SYNC_RADM_CPL_TIMEOUT |
		    AR_INTR_SYNC_LOCAL_TIMEOUT)) != 0)
			dev_err(dip, CE_WARN, "ch %2d PCI sync cause 0x%08x",
			    ch, ist.sync_cause);
		else if (ist.sync != 0)
			ATHN_DBG(dip, "ch %2d PCI sync cause 0x%08x",
			    ch, ist.sync_cause);
		if (sc->sc_dead) {
			sc->sc_verbose = B_TRUE;
			return ("fatal interrupt (PCI error), interrupts left "
			    "off");
		}
	}

	if (!athn_rx_stop(sc))
		return ("RX DMA stop at end of scan");
	sc->sc_verbose = B_TRUE;
	athn_bss_report(sc);
	if (use_intr)
		ATHN_DBG(dip, "scan: %u interrupts, %d good frames, %u "
		    "frame(s) collected after a dwell instead of by interrupt",
		    total_intr, total_ok, total_late);
	if (total_ok == 0)
		return (athn_no_frames);
	if (use_intr && total_intr == 0)
		return ("frames arrived but no interrupt was taken");
	return (NULL);
}

/*
 * Wireless switch: ath9k treats the radio as blocked when
 * GPIO[rfkill_gpio] == rfkill_polarity (ath_is_rfkill_set()).
 */
static boolean_t
athn_rfkill_report(athn_softc_t *sc)
{
	uint8_t rfs = sc->sc_eep[EEP_OFF_RFSILENT];
	uint32_t gpio, pol, in, oe, pin;

	if ((rfs & EEP_RFSILENT_ENABLED) == 0) {
		ATHN_DBG(sc->sc_dip, "no rfkill GPIO in calibration "
		    "data (rfSilent 0x%02x)", rfs);
		return (B_TRUE);
	}
	gpio = (rfs & EEP_RFSILENT_GPIO_SEL) >> EEP_RFSILENT_GPIO_SEL_S;
	pol = (rfs & EEP_RFSILENT_POLARITY) >> EEP_RFSILENT_POLARITY_S;
	in = athn_read(sc, AR_GPIO_IN);
	oe = athn_read(sc, AR_GPIO_OE_OUT);
	pin = (gpio < 32) ? ((in >> gpio) & 1) : 0;

	ATHN_DBG(sc->sc_dip, "rfkill: GPIO %u, polarity %u, "
	    "AR_GPIO_IN 0x%08x, AR_GPIO_OE_OUT 0x%08x (pin %s)", gpio, pol,
	    in, oe, ((oe >> (2 * gpio)) & AR_GPIO_OE_OUT_DRV) == 0 ?
	    "is input" : "is DRIVEN as output");
	ATHN_DBG(sc->sc_dip, "rfkill: pin reads %u, so the radio "
	    "is %s", pin, pin == pol ? "BLOCKED (switch off)" :
	    "allowed (switch on)");
	return (pin != pol);
}

/*
 * Find the PCI power-management capability, report the power state,
 * and move the device to D0 if it is in a low-power state.
 */
static void
athn_pci_power_check(athn_softc_t *sc)
{
	ddi_acc_handle_t h = sc->sc_cfgh;
	uint16_t status, pmcsr;
	uint8_t ptr;
	uint_t d;
	int guard;
	boolean_t pm = B_FALSE;

	status = pci_config_get16(h, PCI_CONF_STAT);
	if ((status & PCI_STAT_CAP) == 0) {
		ATHN_DBG(sc->sc_dip, "no PCI capability list");
		return;
	}

	ptr = pci_config_get8(h, PCI_CONF_CAP_PTR);
	for (guard = 0; ptr != 0 && guard < 48; guard++) {
		ptr &= 0xfc;
		if (pci_config_get8(h, ptr) == 0x10) {	/* PCI Express */
			sc->sc_pcie_cap = ptr;
			sc->sc_aspm_l1_fix = pci_config_get32(h, 0x70c);
			ATHN_DBG(sc->sc_dip, "PCIe capability at "
			    "0x%02x: device control 0x%04x, device status "
			    "0x%04x, link control 0x%04x, link status 0x%04x; "
			    "config 0x70c 0x%08x", ptr,
			    pci_config_get16(h, ptr + 0x08),
			    pci_config_get16(h, ptr + 0x0a),
			    pci_config_get16(h, ptr + 0x10),
			    pci_config_get16(h, ptr + 0x12),
			    sc->sc_aspm_l1_fix);
		}
		if (pci_config_get8(h, ptr) == ATHN_PCI_CAP_PM) {
			pmcsr = pci_config_get16(h, ptr + ATHN_PCI_PMCSR);
			d = pmcsr & ATHN_PCI_PMCSR_STATE;
			ATHN_DBG(sc->sc_dip,
			    "PCI power state D%u (PM cap at 0x%02x)", d, ptr);
			if (d != 0) {
				pci_config_put16(h, ptr + ATHN_PCI_PMCSR,
				    pmcsr & ~ATHN_PCI_PMCSR_STATE);
				delay(drv_usectohz(10000));
				d = pci_config_get16(h, ptr + ATHN_PCI_PMCSR) &
				    ATHN_PCI_PMCSR_STATE;
				ATHN_DBG(sc->sc_dip,
				    "requested D0, device now in D%u", d);
			}
			pm = B_TRUE;
		}
		ptr = pci_config_get8(h, ptr + 1);
	}
	if (!pm)
		ATHN_DBG(sc->sc_dip,
		    "no PCI power-management capability");
}


/*
 * Stage 4b-2: hardware start/stop for the MAC layer
 */

/*
 * Interrupts off, RX stopped, ath9k_hw_phy_disable() (warm reset and
 * PLL), then full sleep.  Safe to call more than once.
 */
static void
athn_hw_stop(athn_softc_t *sc)
{
	athn_key_hwoff(sc);				/* 6b-10 */
	athn_intr_off(sc);
	if (sc->sc_rx_on && sc->sc_regh != NULL)
		(void) athn_rx_stop(sc);
	if (sc->sc_awake && sc->sc_regh != NULL) {
		if (athn_reset_reg(sc, B_FALSE))
			athn_init_pll(sc);
		else
			dev_err(sc->sc_dip, CE_WARN, "warm reset failed");
		athn_power_sleep(sc);
		sc->sc_awake = B_FALSE;
	}
}

/* Find a capability in a config space; 0 if absent */
static uint8_t
athn_find_cap(ddi_acc_handle_t h, uint8_t id)
{
	uint8_t ptr;
	int guard;

	if ((pci_config_get16(h, PCI_CONF_STAT) & PCI_STAT_CAP) == 0)
		return (0);
	ptr = pci_config_get8(h, PCI_CONF_CAP_PTR);
	for (guard = 0; ptr != 0 && guard < 48; guard++) {
		ptr &= 0xfc;
		if (pci_config_get8(h, ptr) == id)
			return (ptr);
		ptr = pci_config_get8(h, ptr + 1);
	}
	return (0);
}

/*
 * Stage 5a-4: with athn_pcie_aspm 0, turn ASPM (L0s, L1) off at both
 * ends of the card's link: the root port first, then the card.
 */
static void
athn_pcie_aspm_set(athn_softc_t *sc)
{
	dev_info_t *pdip = ddi_get_parent(sc->sc_dip);
	ddi_acc_handle_t ph;
	uint16_t pl0 = 0, pl1 = 0, l0, l1;
	uint8_t pcap = 0;
	boolean_t have_parent = B_FALSE;

	if (sc->sc_cfgh == NULL || sc->sc_pcie_cap == 0)
		return;
	if (pdip != NULL && pci_config_setup(pdip, &ph) == DDI_SUCCESS) {
		have_parent = B_TRUE;
		pcap = athn_find_cap(ph, 0x10);
		if (pcap != 0) {
			pl0 = pci_config_get16(ph, pcap + 0x10);
			if (!athn_pcie_aspm && (pl0 & 3))
				pci_config_put16(ph, pcap + 0x10, pl0 & ~3);
			pl1 = pci_config_get16(ph, pcap + 0x10);
		}
	}
	l0 = pci_config_get16(sc->sc_cfgh, sc->sc_pcie_cap + 0x10);
	if (!athn_pcie_aspm && (l0 & 3))
		pci_config_put16(sc->sc_cfgh, sc->sc_pcie_cap + 0x10, l0 & ~3);
	l1 = pci_config_get16(sc->sc_cfgh, sc->sc_pcie_cap + 0x10);
	ATHN_DBG(sc->sc_dip, "ASPM %s: card link control 0x%04x -> "
	    "0x%04x, root port %s link control 0x%04x -> 0x%04x",
	    athn_pcie_aspm ? "left alone" : "turned off", l0, l1,
	    !have_parent ? "(not reachable)" : pcap == 0 ? "(no PCIe cap)" :
	    "", pl0, pl1);
	if (have_parent)
		pci_config_teardown(&ph);
}

/*
 * Stage 5a-3: PCIe experiments, applied when the link starts (after
 * the reset, as ath9k_start() does with its SERDES step).
 */
static void
athn_pcie_tweaks(athn_softc_t *sc)
{
	static const uint32_t serdes[3][2] = {	/* ar9462 2.0 pciephy */
		{ 0x00018c00, 0x18213ede },	/* clkreq_disable_L1 */
		{ 0x00018c04, 0x000801d8 },
		{ 0x00018c08, 0x0003780c }
	};
	uint16_t dctl, dctl2;
	uint32_t v;
	int i;

	if (sc->sc_cfgh != NULL) {
		/* ath_pci_probe(): cache line size if 0, latency timer 0xa8 */
		uint8_t cls0 = pci_config_get8(sc->sc_cfgh, PCI_CONF_CACHE_LINESZ);
		uint8_t lat0 = pci_config_get8(sc->sc_cfgh, PCI_CONF_LATENCY_TIMER);

		if (athn_pci_cls) {
			if (cls0 == 0)
				pci_config_put8(sc->sc_cfgh, PCI_CONF_CACHE_LINESZ,
				    64 / 4);
			pci_config_put8(sc->sc_cfgh, PCI_CONF_LATENCY_TIMER, 0xa8);
		}
		ATHN_DBG(sc->sc_dip, "PCI cache line size %u -> %u "
		    "bytes, latency timer 0x%02x -> 0x%02x (%s)", cls0 * 4,
		    pci_config_get8(sc->sc_cfgh, PCI_CONF_CACHE_LINESZ) * 4,
		    lat0, pci_config_get8(sc->sc_cfgh, PCI_CONF_LATENCY_TIMER),
		    athn_pci_cls ? "set as ath_pci_probe" : "left alone");
	}
	if (sc->sc_cfgh != NULL && sc->sc_pcie_cap != 0) {
		dctl = pci_config_get16(sc->sc_cfgh, sc->sc_pcie_cap + 0x08);
		dctl2 = athn_pcie_ro ? dctl : (dctl & ~0x0810);
		if (dctl2 != dctl)
			pci_config_put16(sc->sc_cfgh, sc->sc_pcie_cap + 0x08,
			    dctl2);
		ATHN_DBG(sc->sc_dip, "PCIe device control 0x%04x -> "
		    "0x%04x (relaxed ordering %s), link control 0x%04x",
		    dctl, pci_config_get16(sc->sc_cfgh, sc->sc_pcie_cap + 0x08),
		    athn_pcie_ro ? "left alone" : "and no-snoop off",
		    pci_config_get16(sc->sc_cfgh, sc->sc_pcie_cap + 0x10));
	}
	athn_pcie_aspm_set(sc);
	if (!athn_pcie_serdes)
		return;
	/* ar9003_hw_configpcipowersave(ah, false) for AR9462 */
	v = sc->sc_aspm_l1_fix;
	if ((v & 0xff000000) == 0x17000000) {
		v = (v & 0x00ffffff) | 0x27000000;
		athn_write(sc, 0x570c, v);
	}
	athn_set_bit(sc, 0x4014, 0x00080000);	/* AR_PCIE_PM_CTRL_ENA */
	athn_write(sc, AR_WA, sc->sc_wa);
	for (i = 0; i < 3; i++)
		athn_write(sc, serdes[i][0], serdes[i][1]);
	ATHN_DBG(sc->sc_dip, "PCIe SERDES set as ath9k with ASPM: "
	    "config 0x70c 0x%08x%s, PCIE_PM_CTRL 0x%08x, AR_WA 0x%08x",
	    sc->sc_aspm_l1_fix, v != sc->sc_aspm_l1_fix ?
	    " (L1 latency raised, 0x570c written)" : "",
	    athn_read(sc, 0x4014), athn_read(sc, AR_WA));
}

/* Wake, full reset on freq, receive and interrupts on.  sc_oplock held. */
static int
athn_hw_start(athn_softc_t *sc, uint32_t freq)
{
	const char *failed;
	uint_t ch = ATHN_FREQ2CH(freq);

	sc->sc_verbose = B_FALSE;
	sc->sc_awake = B_TRUE;		/* the reset wakes it up */
	failed = athn_full_reset(sc, freq);
	sc->sc_verbose = B_TRUE;
	if (failed != NULL) {
		dev_err(sc->sc_dip, CE_WARN, "start: reset on channel %u "
		    "failed at: %s", ch, failed);
		athn_hw_stop(sc);
		return (EIO);
	}
	athn_pcie_tweaks(sc);
	bzero(&sc->sc_rxst, sizeof (sc->sc_rxst));
	bzero(&sc->sc_ist, sizeof (sc->sc_ist));
	sc->sc_rxchan = ch;
	athn_rx_start(sc);
	athn_intr_on(sc);
	return (0);
}

/*
 * net80211 hooks
 */


/*
 * Stage 4b-3: hardware up/down shared by the MAC start/stop entry points
 * and scanning.  All with sc_oplock held.
 */

static uint32_t
athn_chan_freq(ieee80211com_t *ic)
{
	struct ieee80211_channel *c = ic->ic_curchan;

	/* 6b-13: or a 5 GHz channel athn gave net80211 (athn_5ghz) */
	if (c != NULL && c != IEEE80211_CHAN_ANYC && ((c->ich_freq >= 2412 &&
	    c->ich_freq <= 2462) || (athn_5ghz_on && c->ich_freq >= 5180 &&
	    c->ich_freq <= 5825)))
		return (c->ich_freq);
	return (2412);
}

static int
athn_hw_up(athn_softc_t *sc, uint32_t freq)
{
	int err;

	ASSERT(MUTEX_HELD(&sc->sc_oplock));
	if (sc->sc_hw_on)
		return (0);
	if ((err = athn_hw_start(sc, freq)) == 0)
		sc->sc_hw_on = B_TRUE;
	return (err);
}

static void
athn_hw_down(athn_softc_t *sc)
{
	ASSERT(MUTEX_HELD(&sc->sc_oplock));
	if (!sc->sc_hw_on)
		return;
	athn_hw_stop(sc);
	sc->sc_hw_on = B_FALSE;
}

/* Retune a running chip: interrupts off, RX stop, quiet reset, RX on */
static int
athn_set_chan(athn_softc_t *sc, uint32_t freq)
{
	uint_t ch = ATHN_FREQ2CH(freq);
	const char *failed;

	ASSERT(MUTEX_HELD(&sc->sc_oplock));
	/* 6b-14: same channel, but 20 vs 40 MHz changes: reset too */
	if (!sc->sc_hw_on || (ch == sc->sc_rxchan && sc->sc_ext ==
	    ((ATHN_IS_5G(freq) && freq == sc->sc_ht40_freq) ?
	    sc->sc_ht40_want : 0)))
		return (0);
	athn_intr_off(sc);
	(void) athn_rx_stop(sc);
	sc->sc_verbose = B_FALSE;
	failed = athn_full_reset(sc, freq);
	sc->sc_verbose = B_TRUE;
	if (failed != NULL) {
		dev_err(sc->sc_dip, CE_WARN, "reset to channel %u failed at: "
		    "%s", ch, failed);
		athn_hw_down(sc);
		return (EIO);
	}
	sc->sc_rxchan = ch;
	athn_rx_start(sc);
	athn_intr_on(sc);
	return (0);
}

/*
 * Stage 6a-3: quiet full reset on a given channel even if it is the one
 * we are on (athn_set_chan() returns early then).  sc_oplock held.
 */
static int
athn_chan_reset(athn_softc_t *sc, uint32_t freq)
{
	uint_t ch = ATHN_FREQ2CH(freq);
	const char *failed;

	ASSERT(MUTEX_HELD(&sc->sc_oplock));
	athn_intr_off(sc);
	(void) athn_rx_stop(sc);
	sc->sc_verbose = B_FALSE;
	failed = athn_full_reset(sc, freq);
	sc->sc_verbose = B_TRUE;
	if (failed != NULL) {
		dev_err(sc->sc_dip, CE_WARN, "reset on channel %u failed at: %s",
			ch, failed);
		athn_hw_down(sc);
		return (EIO);
	}
	sc->sc_rxchan = ch;
	athn_rx_start(sc);
	athn_intr_on(sc);
	return (0);
}

/*
 * ath9k_hw_write_associd() again: every reset clears AR_BSS_ID0/1
 * (athn_reset_opmode), so a reset while associated has to put the BSSID
 * and association ID back.  sc_oplock held.
 */
static void
athn_assoc_regs(athn_softc_t *sc)
{
	ieee80211com_t *ic = &sc->sc_ic;
	const uint8_t *b;
	uint16_t aid;

	if (ic->ic_state != IEEE80211_S_RUN || ic->ic_bss == NULL)
		return;
	b = ic->ic_bss->in_bssid;
	aid = ic->ic_bss->in_associd & 0x3fff;
	athn_write(sc, AR_BSS_ID0, (uint32_t)b[0] | ((uint32_t)b[1] << 8) |
	    ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24));
	athn_write(sc, AR_BSS_ID1, (uint32_t)b[4] | ((uint32_t)b[5] << 8) |
	    ((uint32_t)aid << AR_BSS_ID1_AID_S));
}

/*
 * Stage 6a-3: baseband watchdog.  ath9k resets the chip on this interrupt
 * (RESET_TYPE_BB_WATCHDOG: ath9k_hw_reset() on the current channel).  Here
 * the interrupt handler only queues the event; this task thread (the same
 * single thread as the scan, beacon-miss and watchdog tasks) logs it and
 * does the reset under sc_oplock, never with sc_mtx held.
 */
static void
athn_bbwd_task(void *arg)
{
	athn_softc_t *sc = arg;
	ieee80211com_t *ic = &sc->sc_ic;
	uint32_t st[ATHN_BBWD_RING];
	clock_t when[ATHN_BBWD_RING], t0;
	uint_t n, lost, i, ch, seq0;
	long ap_ms, ms;
	boolean_t on, assoc;
	int err;

	mutex_enter(&sc->sc_mtx);
	n = sc->sc_bbwd_pend;
	lost = sc->sc_bbwd_lost;
	bcopy(sc->sc_bbwd_st, st, sizeof (st));
	bcopy(sc->sc_bbwd_when, when, sizeof (when));
	sc->sc_bbwd_pend = 0;
	sc->sc_bbwd_lost = 0;
	sc->sc_bbwd_queued = B_FALSE;
	mutex_exit(&sc->sc_mtx);
	if (n == 0)
		return;

	mutex_enter(&sc->sc_oplock);
	on = sc->sc_hw_on && !sc->sc_dead;
	ch = sc->sc_rxchan;
	assoc = (ic->ic_state == IEEE80211_S_RUN);
	seq0 = sc->sc_bbwd_seq;
	sc->sc_bbwd_seq += n + lost;
	for (i = 0; i < n; i++) {
		clock_t d = when[i] - sc->sc_ap_last;

		ap_ms = -1;
		if (assoc)
			ap_ms = (d < 0) ? 0 : (long)drv_hztousec(d) / 1000;
		ATHN_DBG(sc->sc_dip, "baseband watchdog #%u: status 0x%08x "
			"(info %u, radar %u, RX OFDM %u, RX CCK %u, TX OFDM %u, TX CCK "
			"%u, AGC %u, search %u) on ch %u in state %s, %ld ms since the "
			"last frame from the AP (-1: not associated)", seq0 + i + 1,
			st[i], st[i] & AR_PHY_WATCHDOG_INFO, (st[i] >> 4) & 0xf,
			(st[i] & AR_PHY_WATCHDOG_RX_OFDM_SM) >> 8,
			(st[i] & AR_PHY_WATCHDOG_RX_CCK_SM) >> 12,
			(st[i] & AR_PHY_WATCHDOG_TX_OFDM_SM) >> 16,
			(st[i] & AR_PHY_WATCHDOG_TX_CCK_SM) >> 20,
			(st[i] & AR_PHY_WATCHDOG_AGC_SM) >> 24,
			(st[i] & AR_PHY_WATCHDOG_SRCH_SM) >> 28, ch,
			ieee80211_state_name[ic->ic_state], ap_ms);
	}
	if (lost != 0)
		ATHN_DBG(sc->sc_dip, "baseband watchdog: %u more event(s) "
			"not recorded (queue of %d full)", lost, ATHN_BBWD_RING);

	if (!on || !athn_bbwd_reset) {
		sc->sc_bbwd_ignored += n + lost;
		mutex_exit(&sc->sc_oplock);
		ATHN_DBG(sc->sc_dip, "baseband watchdog: %s, no reset",
			on ? "athn_bbwd_reset is 0" : "link is down");
		return;
	}

	t0 = ddi_get_lbolt();
	err = athn_chan_reset(sc, ATHN_CH2FREQ(ch));
	if (err == 0) {
		athn_assoc_regs(sc);
		sc->sc_bbwd_resets++;
	} else {
		sc->sc_bbwd_failed++;
	}
	ms = (long)drv_hztousec(ddi_get_lbolt() - t0) / 1000;
	mutex_exit(&sc->sc_oplock);
	/* 6b-18: a reset that worked is detail (counted at link stop) */
	if (err == 0)
		ATHN_DBG(sc->sc_dip, "baseband watchdog: quiet reset on ch %u "
		    "done in %ld ms; resets so far %u (%u failed)", ch, ms,
		    sc->sc_bbwd_resets, sc->sc_bbwd_failed);
	else
		dev_err(sc->sc_dip, CE_WARN, "baseband watchdog: quiet reset "
		    "on ch %u FAILED in %ld ms; resets so far %u (%u failed)",
		    ch, ms, sc->sc_bbwd_resets, sc->sc_bbwd_failed);
	/* the chip is down after a failed reset: go through a scan to wake it */
	if (err != 0)
		(void) ieee80211_new_state(ic, ic->ic_des_esslen != 0 ?
			IEEE80211_S_SCAN : IEEE80211_S_INIT, -1);
}

/* Interrupt context, sc_mtx not held: queue the reset for the task thread */
static void
athn_bbwd_dispatch(athn_softc_t *sc)
{
	if (sc->sc_scan_tq != NULL && ddi_taskq_dispatch(sc->sc_scan_tq,
		athn_bbwd_task, sc, DDI_NOSLEEP) == DDI_SUCCESS)
		return;
	mutex_enter(&sc->sc_mtx);
	sc->sc_bbwd_queued = B_FALSE;
	sc->sc_bbwd_nodispatch++;
	mutex_exit(&sc->sc_mtx);
}

/*
 * Stage 6b-11: a quiet reset asked for with athn_reset_req (so that
 * athn_txsts_big can be tried without a new join): as the baseband
 * watchdog's, on the task thread under sc_oplock.
 */
static void
athn_rreq_task(void *arg)
{
	athn_softc_t *sc = arg;
	ieee80211com_t *ic = &sc->sc_ic;
	clock_t t0;
	long ms;
	uint_t ch;
	boolean_t on;
	int err = EIO;

	mutex_enter(&sc->sc_oplock);
	on = sc->sc_hw_on && !sc->sc_dead;
	ch = sc->sc_rxchan;
	t0 = ddi_get_lbolt();
	/* 6b-17: athn_country as it is now (associated: this AP's country) */
	if (athn_country != sc->sc_cc_sw)
		(void) athn_country_set(sc, ic->ic_state == IEEE80211_S_RUN,
		    "athn_country changed");
	if (on) {
		err = athn_chan_reset(sc, ATHN_CH2FREQ(ch));
		if (err == 0) {
			athn_assoc_regs(sc);
			sc->sc_rreq_done++;
		} else {
			sc->sc_rreq_failed++;
		}
	}
	ms = (long)drv_hztousec(ddi_get_lbolt() - t0) / 1000;
	mutex_exit(&sc->sc_oplock);
	mutex_enter(&sc->sc_mtx);
	sc->sc_rreq_queued = B_FALSE;
	mutex_exit(&sc->sc_mtx);
	/* 6b-18: detail, unless it failed (then a warning) */
	if (on && err != 0)
		dev_err(sc->sc_dip, CE_WARN, "requested quiet reset "
		    "(athn_reset_req or athn_country) on ch %u FAILED in %ld "
		    "ms", ch, ms);
	else
		ATHN_DBG(sc->sc_dip, "requested quiet reset (athn_reset_req "
		    "or athn_country) on ch %u %s in %ld ms; TX status ring %d "
		    "entries at 0x%08x", ch, !on ? "skipped (link down)" :
		    "done", ms,
		    sc->sc_txsts_big_cur ? ATHN_TXSTS2_N : ATHN_TXSTS_N,
		    sc->sc_txsts_cur != NULL ? sc->sc_txsts_cur->db_paddr : 0);
	if (on && err != 0)
		(void) ieee80211_new_state(ic, ic->ic_des_esslen != 0 ?
		    IEEE80211_S_SCAN : IEEE80211_S_INIT, -1);
}

/* Interrupt context, sc_mtx not held */
static void
athn_rreq_dispatch(athn_softc_t *sc)
{
	if (sc->sc_scan_tq != NULL && ddi_taskq_dispatch(sc->sc_scan_tq,
	    athn_rreq_task, sc, DDI_NOSLEEP) == DDI_SUCCESS)
		return;
	mutex_enter(&sc->sc_mtx);
	sc->sc_rreq_queued = B_FALSE;
	mutex_exit(&sc->sc_mtx);
	athn_reset_req = 1;		/* try again at the next interrupt */
}

/*
 * Scan timer: runs in callout context, where the reset can't sleep, so
 * it only queues the channel step for the scan task thread.
 */
static void
athn_scan_timeout(void *arg)
{
	athn_softc_t *sc = arg;

	if (ddi_taskq_dispatch(sc->sc_scan_tq, athn_scan_task, sc,
	    DDI_NOSLEEP) != DDI_SUCCESS) {
		/* try again on the next tick */
		mutex_enter(&sc->sc_oplock);
		sc->sc_scan_tid = timeout(athn_scan_timeout, sc, 1);
		mutex_exit(&sc->sc_oplock);
	}
}

/* Task thread: next channel (or the end of the scan) via net80211 */
static void
athn_scan_task(void *arg)
{
	athn_softc_t *sc = arg;
	ieee80211com_t *ic = &sc->sc_ic;

	mutex_enter(&sc->sc_oplock);
	sc->sc_scan_tid = 0;
	mutex_exit(&sc->sc_oplock);
	if (ic->ic_state == IEEE80211_S_SCAN)
		ieee80211_next_scan(ic);
}

static void
athn_scan_timer_stop(athn_softc_t *sc)
{
	timeout_id_t tid;

	mutex_enter(&sc->sc_oplock);
	tid = sc->sc_scan_tid;
	sc->sc_scan_tid = 0;
	mutex_exit(&sc->sc_oplock);
	if (tid != 0)
		(void) untimeout(tid);
}

/*
 * State changes.  SCAN: wake the chip if the link isn't open, retune to
 * the channel net80211 has put in ic_curchan, and arm the dwell timer.
 * Leaving SCAN: log a summary and, if the chip was woken only for the
 * scan, put it back to sleep.  The hardware work is done before calling
 * net80211's handler, never while holding sc_oplock across it, because
 * that handler calls back in here (INIT -> SCAN starts the scan, which
 * re-enters with SCAN -> SCAN for the first channel).  AUTH/ASSOC/RUN
 * need transmit (stage 5); net80211 will time them out.
 */
/*
 * Stage 6a: beacon-miss detection.  A one-second timer, armed only in
 * RUN, queues a check on the task thread.  After athn_bmiss_ms without
 * any frame from the AP it calls ieee80211_beacon_miss(): the first
 * call sends a directed probe request, the second (no answer) makes
 * net80211 leave RUN and rescan (arn does the same with a TSF check).
 */
static void athn_bmiss_task(void *);

static void
athn_bmiss_timeout(void *arg)
{
	athn_softc_t *sc = arg;

	/* no locks here: athn_bmiss_stop() calls untimeout() holding one */
	if (sc->sc_scan_tq != NULL)
		(void) ddi_taskq_dispatch(sc->sc_scan_tq, athn_bmiss_task, sc,
		    DDI_NOSLEEP);
}

/* sc_oplock held */
static void
athn_bmiss_arm(athn_softc_t *sc)
{
	if (sc->sc_bmiss_on && sc->sc_bmiss_tid == 0)
		sc->sc_bmiss_tid = timeout(athn_bmiss_timeout, sc,
		    drv_usectohz(1000000));
}

/* sc_oplock held */
static void
athn_bmiss_stop(athn_softc_t *sc)
{
	timeout_id_t tid = sc->sc_bmiss_tid;

	sc->sc_bmiss_on = B_FALSE;
	sc->sc_bmiss_tid = 0;
	if (tid != 0)
		(void) untimeout(tid);
}

static void
athn_bmiss_task(void *arg)
{
	athn_softc_t *sc = arg;
	ieee80211com_t *ic = &sc->sc_ic;
	clock_t now = ddi_get_lbolt();
	long ms;
	boolean_t miss = B_FALSE;

	mutex_enter(&sc->sc_oplock);
	sc->sc_bmiss_tid = 0;
	if (!sc->sc_bmiss_on || ic->ic_state != IEEE80211_S_RUN) {
		mutex_exit(&sc->sc_oplock);
		return;
	}
	ms = (long)drv_hztousec(now - sc->sc_bss_lbolt) / 1000;
	if (ms >= athn_bmiss_ms) {
		miss = B_TRUE;
		sc->sc_bmiss_events++;
		sc->sc_bss_lbolt = now;	/* next miss one period later */
	}
	athn_bmiss_arm(sc);
	mutex_exit(&sc->sc_oplock);
	if (miss) {
		ATHN_DBG(sc->sc_dip, "beacon miss #%u: nothing from "
		    "the AP for %ld ms", sc->sc_bmiss_events, ms);
		ieee80211_beacon_miss(ic);
	}
}

/* "aa:bb:cc:dd:ee:ff" (net80211's helper drops leading zeros) */
static const char *
athn_macstr(const uint8_t *a, char *buf)
{
	(void) snprintf(buf, 18, "%02x:%02x:%02x:%02x:%02x:%02x",
	    a[0], a[1], a[2], a[3], a[4], a[5]);
	return (buf);
}

/*
 * Stage 6b-14: 20 or 40 MHz for the BSS being joined, as mac80211 decides
 * it from the AP's beacon (ieee80211_determine_chan_mode(), in short):
 * 5 GHz, athn_ht40 and HT on, the EEPROM allows 5 GHz HT40, the AP's
 * latest beacon here has an HT operation element for this primary
 * channel with a secondary channel above or below and "any width" for
 * stations, its HT capabilities include 40 MHz, and the pair is one of
 * athn's (36/40, 44/48, 149/153, 157/161).  Returns the extension (0,
 * +1 above, -1 below); *why says why.  sc_oplock held.
 */
static int
athn_ht40_pick(athn_softc_t *sc, struct ieee80211_node *in, uint32_t freq,
    uint8_t *op1p, uint16_t *capp, const char **why)
{
	uint_t ch = ATHN_FREQ2CH(freq);
	boolean_t found = B_FALSE, seen = B_FALSE;
	uint8_t op1 = 0, opch = 0;
	uint16_t cap = 0;
	int i, ext;

	*op1p = 0;
	*capp = 0;
	if (!athn_ht40) {
		*why = "athn_ht40 0";
		return (0);
	}
	if (!ATHN_IS_5G(freq)) {
		*why = "2.4 GHz stays 20 MHz";
		return (0);
	}
	if (!sc->sc_ht_caps) {
		*why = "HT off (athn_ht 0)";
		return (0);
	}
	if (sc->sc_eep[EEP_OFF_OPFLAGS] & 0x04) {	/* OPFLAGS_N_5G_HT40 */
		*why = "the EEPROM disables 5 GHz HT40";
		return (0);
	}
	if (in == NULL || !sc->sc_mtx_init) {
		*why = "no BSS";
		return (0);
	}
	mutex_enter(&sc->sc_mtx);
	for (i = 0; i < sc->sc_nbss; i++) {
		struct athn_bss *b = &sc->sc_bss[i];

		if (bcmp(b->b_bssid, in->in_bssid, 6) == 0) {
			found = B_TRUE;
			seen = b->b_ht_seen;
			op1 = b->b_htop1;
			opch = b->b_htop_chan;
			cap = b->b_htcap;
			break;
		}
	}
	mutex_exit(&sc->sc_mtx);
	*op1p = op1;
	*capp = cap;
	if (!found || !seen) {
		*why = "no beacon with HT elements from this AP";
		return (0);
	}
	if (opch != ch) {
		*why = "HT operation is for another primary channel";
		return (0);
	}
	if ((op1 & 0x04) == 0) {	/* IEEE80211_HTINFO_TXWIDTH_2040 */
		*why = "the AP allows only 20 MHz to stations";
		return (0);
	}
	if ((cap & IEEE80211_HTCAP_CHWIDTH40) == 0) {
		*why = "the AP's HT capabilities lack 40 MHz";
		return (0);
	}
	switch (op1 & 0x03) {		/* IEEE80211_HTINFO_2NDCHAN */
	case 1:
		ext = 1;
		break;
	case 3:
		ext = -1;
		break;
	default:
		*why = "the AP's BSS is 20 MHz (no secondary channel)";
		return (0);
	}
	if ((ext > 0 && ch != 36 && ch != 44 && ch != 149 && ch != 157) ||
	    (ext < 0 && ch != 40 && ch != 48 && ch != 153 && ch != 161)) {
		*why = "the extension channel is not one of athn's";
		return (0);
	}
	*why = "the AP's BSS is 40 MHz";
	return (ext);
}

/*
 * 6b-14: what the association request says (ieee80211_add_htcap() in
 * station mode): 40 MHz and short GI on 40 MHz only when athn tuned the
 * chip to 40 MHz for this BSS.
 */
static void
athn_ht40_flags(ieee80211com_t *ic, boolean_t on)
{
	ic->ic_flags_ext &= ~(IEEE80211_FEXT_USEHT40 |
	    IEEE80211_FEXT_SHORTGI40);
	if (on) {
		ic->ic_flags_ext |= IEEE80211_FEXT_USEHT40;
		if (ic->ic_htcaps & IEEE80211_HTCAP_SHORTGI40)
			ic->ic_flags_ext |= IEEE80211_FEXT_SHORTGI40;
	}
}

static int
athn_newstate(ieee80211com_t *ic, enum ieee80211_state nstate, int arg)
{
	athn_softc_t *sc = (athn_softc_t *)ic;
	enum ieee80211_state ostate = ic->ic_state;
	uint32_t freq = athn_chan_freq(ic);
	int err = 0, rv;
	boolean_t cc_reset = B_FALSE;	/* 6b-17 */

	if (nstate != IEEE80211_S_SCAN)
		athn_scan_timer_stop(sc);

	mutex_enter(&sc->sc_oplock);
	if (nstate != IEEE80211_S_RUN)
		athn_bmiss_stop(sc);
	if (nstate == IEEE80211_S_SCAN && ostate == IEEE80211_S_RUN &&
	    sc->sc_hw_on) {
		athn_write(sc, AR_BSS_ID0, 0);	/* stage 6a: rescan */
		athn_write(sc, AR_BSS_ID1, 0);
	}
	/* 6b-14: scanning and INIT are 20 MHz; joining decides again */
	if (nstate == IEEE80211_S_SCAN || nstate == IEEE80211_S_INIT) {
		sc->sc_ht40_freq = 0;
		sc->sc_ht40_want = 0;
		athn_ht40_flags(ic, B_FALSE);
		/* 6b-17: and the world settings, as cfg80211 restores them */
		(void) athn_country_set(sc, B_FALSE,
		    nstate == IEEE80211_S_SCAN ? "scan" : "INIT");
	}
	if (nstate == IEEE80211_S_SCAN) {
		if (ostate != IEEE80211_S_SCAN) {
			sc->sc_scans++;
			sc->sc_scan_chans = 0;
			sc->sc_scan_up0 = sc->sc_up_passed;
			if (!sc->sc_hw_on) {
				err = athn_hw_up(sc, freq);
				if (err == 0)
					sc->sc_scan_hw = B_TRUE;
			}
			sc->sc_scan_ok0 = sc->sc_rxst.ok;
			mutex_enter(&sc->sc_mtx);
			sc->sc_scan_tx0 = sc->sc_txst.sent;
			sc->sc_scan_txdone0 = sc->sc_txst.done;
			sc->sc_scan_acked0 = sc->sc_txst.noack_done;
			sc->sc_scan_pr0 = sc->sc_rxst.probe_resp;
			sc->sc_scan_prus0 = sc->sc_rxst.probe_resp_us;
			sc->sc_scan_sync0 = sc->sc_sync_total;
			sc->sc_scan_perr0 = sc->sc_perr_total;
			sc->sc_sync_logged = 0;
			mutex_exit(&sc->sc_mtx);
			ATHN_DBG(sc->sc_dip, "scan #%u started (from %s"
			    "%s)", sc->sc_scans, ieee80211_state_name[ostate],
			    sc->sc_scan_hw ? ", chip woken for the scan" : "");
		} else {
			err = athn_set_chan(sc, freq);
			sc->sc_scan_chans++;
		}
		if (err != 0) {
			mutex_exit(&sc->sc_oplock);
			dev_err(sc->sc_dip, CE_WARN, "scan aborted (error %d)",
			    err);
			return (err);
		}
	} else {
		if (ostate == IEEE80211_S_SCAN) {
			athn_txstats_t t;
			uint_t pr, prus;

			mutex_enter(&sc->sc_mtx);
			if (sc->sc_tx_on)
				athn_tx_reap(sc);
			t = sc->sc_txst;
			pr = sc->sc_rxst.probe_resp - sc->sc_scan_pr0;
			prus = sc->sc_rxst.probe_resp_us - sc->sc_scan_prus0;
			mutex_exit(&sc->sc_mtx);
			ATHN_DBG(sc->sc_dip, "scan #%u finished (now "
			    "%s): %u channel(s), %u good frames received, %u "
			    "passed to net80211, %u dropped (queue full); "
			    "fatal interrupts so far %u",
			    sc->sc_scans, ieee80211_state_name[nstate],
			    sc->sc_scan_chans, sc->sc_rxst.ok - sc->sc_scan_ok0,
			    sc->sc_up_passed - sc->sc_scan_up0,
			    sc->sc_up_dropped, sc->sc_ist.fatal);
			ATHN_DBG(sc->sc_dip, "scan #%u transmit: %u "
			    "probe request(s) sent, %u completed OK (no ACK "
			    "expected); %u probe response(s) heard, %u of them "
			    "to us; %u PCI sync event(s) (%u PERR) during the "
			    "scan; settings: tx_enable %d perr_fatal %d "
			    "pcie_ro %d pcie_serdes %d pcie_aspm %d pci_cls %d",
			    sc->sc_scans,
			    t.sent - sc->sc_scan_tx0,
			    t.noack_done - sc->sc_scan_acked0, pr, prus,
			    sc->sc_sync_total - sc->sc_scan_sync0,
			    sc->sc_perr_total - sc->sc_scan_perr0,
			    athn_tx_enable, athn_perr_fatal, athn_pcie_ro,
			    athn_pcie_serdes, athn_pcie_aspm, athn_pci_cls);
			ATHN_DBG(sc->sc_dip, "TX totals: sent %u, done "
			    "%u (no-ACK OK %u, ACKed %u, retries exceeded %u, "
			    "filtered %u, FIFO underrun %u, other error %u), "
			    "bad status %u, dropped %u (+%u not probe requests),"
			    " lost at reset %u, power read-back errors %u; "
			    "transmit %s (%u not sent while off); %u PCI "
			    "sync event(s) so far",
			    t.sent, t.done, t.noack_done, t.acked, t.xretry,
			    t.filtered, t.fifo, t.other_err, t.bad_status,
			    t.dropped, sc->sc_tx_dropped, t.lost_at_reset,
			    sc->sc_txpwr_chk, athn_tx_enable ? "on" : "OFF",
			    sc->sc_tx_off_drops, sc->sc_sync_logged);
		} else if (nstate != ostate)
			ATHN_DBG(sc->sc_dip, "state %s -> %s",
			    ieee80211_state_name[ostate],
			    ieee80211_state_name[nstate]);
		if (nstate == IEEE80211_S_AUTH) {	/* 6b-14 */
			const char *why;
			uint8_t op1;
			uint16_t cap;
			int ext = athn_ht40_pick(sc, ic->ic_bss, freq, &op1, &cap,
			    &why);

			sc->sc_ht40_freq = (ext != 0) ? freq : 0;
			sc->sc_ht40_want = ext;
			athn_ht40_flags(ic, ext != 0);
			if (ext != 0)
				sc->sc_ht40_joins++;
			ATHN_DBG(sc->sc_dip, "joining on ch "
			    "%u at %s: %s (AP HT operation byte 0x%02x, HT caps "
			    "0x%04x; athn_ht40 %d)", ATHN_FREQ2CH(freq),
			    ext > 0 ? "40 MHz, extension above" : ext < 0 ?
			    "40 MHz, extension below" : "20 MHz", why, op1, cap,
			    athn_ht40);
			/* 6b-17: the AP's country; a change needs a reset */
			cc_reset = athn_country_set(sc, B_TRUE, "join");
		}
		if (nstate == IEEE80211_S_INIT && sc->sc_scan_hw) {
			sc->sc_scan_hw = B_FALSE;
			if (!sc->sc_running)
				athn_hw_down(sc);
		} else if (nstate != IEEE80211_S_INIT) {
			/* 6b-18: joining: the TX power line (athn_debug 0) */
			sc->sc_txpwr_join = (nstate == IEEE80211_S_AUTH);
			if (cc_reset && sc->sc_hw_on)	/* 6b-17 */
				(void) athn_chan_reset(sc, freq);
			else
				(void) athn_set_chan(sc, freq);
			/* no reset (same channel and settings): log it now */
			if (sc->sc_txpwr_join && sc->sc_hw_on &&
			    sc->sc_chan_req == freq)
				athn_txpower_log(sc);
			sc->sc_txpwr_join = B_FALSE;
		}
		/* stage 6b-2: rate control runs only while associated */
		if (nstate != IEEE80211_S_RUN && sc->sc_mtx_init) {
			mutex_enter(&sc->sc_mtx);
			sc->sc_rc_on = B_FALSE;
			sc->sc_ht_on = B_FALSE;		/* 6b-3 */
			athn_aq_flush_all(sc, B_FALSE);	/* 6b-7b */
			mutex_exit(&sc->sc_mtx);
		}
		/*
		 * Stage 6b-3: the association request's HT capabilities take
		 * their A-MPDU parameters from the BSS node (the AP's own, in
		 * station mode); state ours instead, as ath9k does: up to
		 * 64 KB, 8 us minimum spacing.  The AP's reply overwrites them.
		 */
		if (nstate == IEEE80211_S_ASSOC && sc->sc_ht_caps &&
		    ic->ic_bss != NULL)
			ic->ic_bss->in_htparam =
			    ((athn_ht_ampdu_len & 3) <<	/* 6b-4, 3 = 64K */
			    IEEE80211_HTCAP_MAXRXAMPDU_S) |
			    (IEEE80211_HTCAP_MPDUDENSITY_8 <<
			    IEEE80211_HTCAP_MPDUDENSITY_S);
		/* stage 5b: ath9k_hw_write_associd() on joining / leaving */
		if (sc->sc_hw_on && nstate == IEEE80211_S_RUN &&
		    ic->ic_bss != NULL) {
			const uint8_t *b = ic->ic_bss->in_bssid;
			uint16_t aid = ic->ic_bss->in_associd & 0x3fff;
			char mbuf[18];

			athn_write(sc, AR_BSS_ID0, (uint32_t)b[0] |
			    ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) |
			    ((uint32_t)b[3] << 24));
			athn_write(sc, AR_BSS_ID1, (uint32_t)b[4] |
			    ((uint32_t)b[5] << 8) |
			    ((uint32_t)aid << AR_BSS_ID1_AID_S));
			dev_err(sc->sc_dip, CE_NOTE, "!associated with %s "
			    "(\"%.*s\") on ch %u at %s, AID %u",
			    athn_macstr(b, mbuf), (int)ic->ic_bss->in_esslen,
			    ic->ic_bss->in_essid, sc->sc_rxchan,
			    sc->sc_ext > 0 ? "40 MHz, extension above" :
			    sc->sc_ext < 0 ? "40 MHz, extension below" :
			    "20 MHz", aid);
			ATHN_DBG(sc->sc_dip, "associated: BSS_ID0 0x%08x "
			    "BSS_ID1 0x%08x", athn_read(sc, AR_BSS_ID0),
			    athn_read(sc, AR_BSS_ID1));
			athn_txiq_report(sc);		/* stage 6b-1 */
			athn_rc_start(sc, ic->ic_bss);	/* 6b-2, 6b-3 */
			sc->sc_bss_lbolt = ddi_get_lbolt();
			sc->sc_bmiss_on = B_TRUE;
			athn_bmiss_arm(sc);
		} else if (sc->sc_hw_on && ostate == IEEE80211_S_RUN) {
			athn_write(sc, AR_BSS_ID0, 0);
			athn_write(sc, AR_BSS_ID1, 0);
		}
	}
	mutex_exit(&sc->sc_oplock);

	rv = sc->sc_newstate(ic, nstate, arg);

	/* one dwell timer per channel; the INIT -> SCAN call armed it */
	if (nstate == IEEE80211_S_SCAN && ic->ic_state == IEEE80211_S_SCAN) {
		mutex_enter(&sc->sc_oplock);
		if (sc->sc_scan_tid == 0 && sc->sc_hw_on)
			sc->sc_scan_tid = timeout(athn_scan_timeout, sc,
			    drv_usectohz(ATHN_SCAN_DWELL_MS * 1000));
		mutex_exit(&sc->sc_oplock);
	}
	return (rv);
}

/*
 * net80211 management timeouts (AUTH/ASSOC retries, node inactivity).
 * ieee80211_watchdog() may change state, which retunes the chip and can
 * sleep, so the timer only queues it for the task thread (as iwn's
 * watchdog, minus its transmit checks).  Joining a network needs
 * transmit (stage 5): after a few timeouts give up and go back to INIT.
 */
static void
athn_watchdog_task(void *arg)
{
	athn_softc_t *sc = arg;
	ieee80211com_t *ic = &sc->sc_ic;

	ieee80211_stop_watchdog(ic);
	if ((ic->ic_state == IEEE80211_S_AUTH ||
	    ic->ic_state == IEEE80211_S_ASSOC) && ic->ic_bss != NULL &&
	    ic->ic_bss->in_fails > 3) {
		/* stage 6a: rescan when a network is wanted (AP restarted) */
		boolean_t rescan = ic->ic_des_esslen != 0;

		dev_err(sc->sc_dip, CE_NOTE, "!join attempt given up after "
		    "%u timeouts (%s)%s", ic->ic_bss->in_fails,
		    ieee80211_state_name[ic->ic_state],
		    rescan ? ", rescanning" : "");
		ic->ic_bss->in_fails = 0;
		(void) ieee80211_new_state(ic, rescan ? IEEE80211_S_SCAN :
		    IEEE80211_S_INIT, -1);
		return;
	}
	if ((ic->ic_state == IEEE80211_S_AUTH ||
	    ic->ic_state == IEEE80211_S_ASSOC) && ic->ic_bss != NULL)
		ic->ic_bss->in_fails++;
	ieee80211_watchdog(ic);
}

static void
athn_watchdog(void *arg)
{
	athn_softc_t *sc = arg;

	if (sc->sc_scan_tq == NULL || ddi_taskq_dispatch(sc->sc_scan_tq,
	    athn_watchdog_task, sc, DDI_NOSLEEP) != DDI_SUCCESS) {
		/* run it next time round */
		ieee80211_stop_watchdog(&sc->sc_ic);
		ieee80211_start_watchdog(&sc->sc_ic, 1);
	}
}

static void athn_ba_note(athn_softc_t *, struct ieee80211_node *, int,
    athn_baacc_t *);					/* 6b-16 */

/*
 * Stage 6b-4: A-MPDU receive housekeeping, from the soft interrupt with
 * sc_inmtx held (6b-16: the lock every ieee80211_input() caller holds, so
 * nothing else touches the reorder queues meanwhile).  Notes sessions opening and closing; flushes a
 * queue stuck behind a gap for athn_ampdu_flush_ms with a made-up BAR
 * (ieee80211_recv_bar() passes up every held frame before its sequence
 * number); frees held frames once the link has left RUN (net80211 frees
 * them only when the node is set up again).
 */
static void
athn_ampdu_tick(athn_softc_t *sc, athn_baacc_t *a)
{
	ieee80211com_t *ic = &sc->sc_ic;
	struct ieee80211_node *in;
	boolean_t run;
	clock_t now = ddi_get_lbolt();
	int tid, i, last;

	if (!sc->sc_ampdu_on || ic->ic_bss == NULL)
		return;
	in = ieee80211_ref_node(ic->ic_bss);
	run = (ic->ic_state == IEEE80211_S_RUN);
	for (tid = 0; tid < WME_NUM_TID; tid++) {
		struct ieee80211_rx_ampdu *rap = &in->in_rx_ampdu[tid];
		uint32_t bit = 1U << tid;

		if ((rap->rxa_flags & IEEE80211_AGGR_XCHGPEND) == 0 ||
		    (in->in_flags & IEEE80211_NODE_HT) == 0) {
			if (sc->sc_ba_open & bit) {
				sc->sc_ba_open &= ~bit;
				sc->sc_ba_ended++;
			}
			/* closed: only free leftovers once off RUN */
			if (rap->rxa_qframes == 0 || run)
				continue;
		} else if ((sc->sc_ba_open & bit) == 0 && run) {
			sc->sc_ba_open |= bit;
			sc->sc_ba_sessions++;
			if (sc->sc_ba_logged < 8) {
				sc->sc_ba_logged++;
				ATHN_DBG(sc->sc_dip, "A-MPDU receive "
				    "session open: TID %d, window %u frames, "
				    "first sequence number %u%s", tid,
				    rap->rxa_wnd, rap->rxa_start,
				    sc->sc_ba_logged == 8 ? "; further "
				    "sessions not logged" : "");
			}
		}
		if (rap->rxa_qframes <= 0)
			continue;
		if ((uint_t)rap->rxa_qframes > sc->sc_ba_maxq)
			sc->sc_ba_maxq = rap->rxa_qframes;
		if (!run) {			/* free what is left */
			for (i = 0; i < IEEE80211_AGGR_BAWMAX; i++) {
				if (rap->rxa_m[i] != NULL) {
					freemsg(rap->rxa_m[i]);
					rap->rxa_m[i] = NULL;
					sc->sc_ba_purged++;
				}
			}
			rap->rxa_qframes = 0;
			rap->rxa_qbytes = 0;
			continue;
		}
		if (athn_ampdu_flush_ms <= 0 || now - rap->rxa_age <
		    drv_usectohz((clock_t)athn_ampdu_flush_ms * 1000))
			continue;
		last = -1;
		for (i = 0; i < rap->rxa_wnd && i < IEEE80211_AGGR_BAWMAX; i++)
			if (rap->rxa_m[i] != NULL)
				last = i;
		if (last >= 0) {
			struct ieee80211_frame_bar *bar;
			mblk_t *mp = allocb(sizeof (*bar), BPRI_MED);
			int q = rap->rxa_qframes;

			if (mp == NULL)
				continue;
			bzero(mp->b_rptr, sizeof (*bar));
			bar = (struct ieee80211_frame_bar *)(void *)mp->b_rptr;
			bar->i_fc[0] = 0x84;
			IEEE80211_ADDR_COPY(bar->i_ra, sc->sc_macaddr);
			IEEE80211_ADDR_COPY(bar->i_ta, in->in_bssid);
			bar->i_ctl = LE_16((uint16_t)(tid <<
			    IEEE80211_BAR_TID_S) | 0x0004);
			bar->i_seq = LE_16((uint16_t)(IEEE80211_SEQ_ADD(
			    rap->rxa_start, last + 1) <<
			    IEEE80211_SEQ_SEQ_SHIFT));
			mp->b_wptr += sizeof (*bar);
			ieee80211_recv_bar(in, mp);
			freemsg(mp);
			sc->sc_ba_flushes++;
			sc->sc_ba_flushed += q - rap->rxa_qframes;
			a->flushes++;				/* 6b-16 */
			a->flushed += q - rap->rxa_qframes;
		}
	}
	if (in == ic->ic_bss)				/* 6b-16 */
		for (tid = 0; tid < WME_NUM_TID; tid++)
			athn_ba_note(sc, in, tid, a);
	ieee80211_free_node(in);
}

/*
 * Stage 6b-16: follow a reorder queue's length after net80211 had a
 * frame, a BAR or a flush for its TID (sc_inmtx held): frames held, and
 * queue length x time, so the average wait is that over the frames held
 * (Little's law); a hold runs from the queue filling until it is empty.
 */
static void
athn_ba_note(athn_softc_t *sc, struct ieee80211_node *in, int tid,
    athn_baacc_t *a)
{
	int q = in->in_rx_ampdu[tid].rxa_qframes, p = sc->sc_ba_q[tid];
	hrtime_t now;

	if (q < 0)
		q = 0;
	if (q == p)
		return;
	now = gethrtime();
	if (p > 0)
		a->ns += (uint64_t)p * (uint64_t)(now - sc->sc_ba_tl[tid]);
	if (q > p)
		a->held += (uint_t)(q - p);
	if (p == 0) {
		sc->sc_ba_t0[tid] = now;
	} else if (q == 0) {
		uint_t us = (uint_t)((now - sc->sc_ba_t0[tid]) / 1000);

		a->holds++;
		if (us > a->hold_max)
			a->hold_max = us;
	}
	if ((uint_t)q > a->most)
		a->most = (uint_t)q;
	sc->sc_ba_tl[tid] = now;
	sc->sc_ba_q[tid] = q;
}

/* ... added to the phase and session counters; sc_mtx held */
static void
athn_ba_apply(athn_softc_t *sc, athn_baacc_t *a)
{
	int k;

	for (k = 0; k < 2; k++) {
		athn_rxlat_t *l = &sc->sc_rxl[k];

		l->ba_held += a->held;
		l->ba_ns += a->ns;
		l->ba_holds += a->holds;
		if (a->hold_max > l->ba_hold_max)
			l->ba_hold_max = a->hold_max;
		l->ba_flushes += a->flushes;
		l->ba_flushed += a->flushed;
		l->ba_bar += a->bar;
		if (a->most > l->ba_most)
			l->ba_most = a->most;
	}
	bzero(a, sizeof (*a));
}

/*
 * Hand queued frames to net80211 (as arn_rx_handler), oldest first, with
 * sc_inmtx held so one thread at a time does (6b-16).  From the soft
 * interrupt (direct B_FALSE): all of them.  From the hardware interrupt
 * after sc_mtx is dropped (direct B_TRUE, athn_rx_direct): only data
 * frames up to sc_upq_tgt, and only if sc_inmtx is free (otherwise the
 * soft interrupt is delivering and gets these too).  Returns the frames
 * handed up.
 */
static uint_t
athn_upq_drain(athn_softc_t *sc, boolean_t direct)
{
	ieee80211com_t *ic = &sc->sc_ic;
	struct ieee80211_node *in;
	athn_baacc_t ba;
	mblk_t *mp;
	int rssi, k, tid;
	uint_t n = 0, us;
	uint8_t fl;
	hrtime_t t;

	if (direct) {
		if (!mutex_tryenter(&sc->sc_inmtx)) {
			mutex_enter(&sc->sc_mtx);
			sc->sc_rxl[0].d_busy++;
			sc->sc_rxl[1].d_busy++;
			mutex_exit(&sc->sc_mtx);
			return (0);
		}
	} else {
		mutex_enter(&sc->sc_inmtx);
	}
	bzero(&ba, sizeof (ba));
	for (;;) {
		mutex_enter(&sc->sc_mtx);
		athn_ba_apply(sc, &ba);
		if (sc->sc_upq_n == 0 || (direct &&
		    ((int)(sc->sc_upq_tgt - sc->sc_upq_out) <= 0 ||
		    (sc->sc_upq_fl[sc->sc_upq_head] & ATHN_UPF_DATA) == 0))) {
			for (k = 0; k < 2; k++) {
				athn_rxlat_t *l = &sc->sc_rxl[k];

				if (direct) {
					l->d_runs++;
					l->d_frames += n;
					if (n > l->d_most)
						l->d_most = n;
				} else if (n == 0) {
					l->s_empty++;
				} else {
					l->s_runs++;
					l->s_frames += n;
					if (n > l->s_most)
						l->s_most = n;
				}
			}
			mutex_exit(&sc->sc_mtx);
			break;
		}
		mp = sc->sc_upq[sc->sc_upq_head];
		rssi = sc->sc_upq_rssi[sc->sc_upq_head];
		t = sc->sc_upq_t[sc->sc_upq_head];
		fl = sc->sc_upq_fl[sc->sc_upq_head];
		sc->sc_upq[sc->sc_upq_head] = NULL;
		sc->sc_upq_head = (sc->sc_upq_head + 1) % ATHN_UPQ_LEN;
		sc->sc_upq_n--;
		sc->sc_upq_out++;
		sc->sc_up_passed++;
		t = gethrtime() - t;			/* 6b-16 */
		us = (uint_t)(t / 1000);
		for (k = 0; k < 2; k++) {
			athn_rxlat_t *l = &sc->sc_rxl[k];

			l->up_n++;
			l->up_ns += (uint64_t)t;
			if (us > l->up_max)
				l->up_max = us;
			l->up_h[athn_rxh(us)]++;
			if (direct)
				l->up_direct++;
			if (fl & ATHN_UPF_SMALL) {
				l->sm_n++;
				l->sm_ns += (uint64_t)t;
				if (us > l->sm_max)
					l->sm_max = us;
				l->sm_h[athn_rxh(us)]++;
			}
		}
		mutex_exit(&sc->sc_mtx);
		n++;

		if (ic->ic_state == IEEE80211_S_RUN && ic->ic_bss != NULL &&
		    MBLKL(mp) >= 16 && IEEE80211_ADDR_EQ(((struct
		    ieee80211_frame *)(void *)mp->b_rptr)->i_addr2,
		    ic->ic_bss->in_bssid))
			sc->sc_ap_last = sc->sc_bss_lbolt = ddi_get_lbolt();	/* stage 6a */
		in = ieee80211_find_rxnode(ic,
		    (struct ieee80211_frame *)(void *)mp->b_rptr);
		/*
		 * Stage 6b-4: a BAR goes to ieee80211_recv_bar() (net80211's
		 * input does that only in AP mode).  A group-addressed QoS
		 * data frame on a TID with a block ack session goes round the
		 * reorder queue (M_AMPDU: already processed), after the
		 * checks that skips (from our AP, not our own echo).
		 */
		if (sc->sc_ampdu_on && MBLKL(mp) >= 20 &&
		    mp->b_rptr[0] == 0x84) {
			if (ic->ic_state == IEEE80211_S_RUN &&
			    (in->in_flags & IEEE80211_NODE_HT) &&
			    IEEE80211_ADDR_EQ(mp->b_rptr + 10, in->in_bssid) &&
			    (mp->b_rptr[16] & 0x02) == 0) {	/* not multi-TID */
				tid = mp->b_rptr[17] >> 4;

				if (in->in_rx_ampdu[tid].rxa_flags &
				    IEEE80211_AGGR_XCHGPEND) {
					sc->sc_rx_bar_used++;
					ba.bar++;		/* 6b-16 */
				}
				ieee80211_recv_bar(in, mp);
				if (in == ic->ic_bss)
					athn_ba_note(sc, in, tid, &ba);
			}
			freemsg(mp);
			ieee80211_free_node(in);
			continue;
		}
		/* 6b-16: a QoS data frame's TID, for the reorder queue */
		tid = (MBLKL(mp) >= 26 && (mp->b_rptr[0] & 0x8c) == 0x88) ?
		    (mp->b_rptr[24] & 0x0f) : -1;
		if (sc->sc_ampdu_on && MBLKL(mp) >= 26 &&
		    mp->b_rptr[0] == 0x88 && (mp->b_rptr[1] & 0x03) == 0x02 &&
		    (mp->b_rptr[4] & 0x01) &&
		    ic->ic_state == IEEE80211_S_RUN &&
		    (in->in_flags & IEEE80211_NODE_HT) &&
		    (in->in_rx_ampdu[mp->b_rptr[24] & 0x0f].rxa_flags &
		    IEEE80211_AGGR_XCHGPEND)) {
			if (!IEEE80211_ADDR_EQ(mp->b_rptr + 10, in->in_bssid) ||
			    IEEE80211_ADDR_EQ(mp->b_rptr + 16,
			    sc->sc_macaddr)) {
				freemsg(mp);
				ieee80211_free_node(in);
				continue;
			}
			mp->b_flag |= M_AMPDU;
			sc->sc_rx_grpqos++;
		}
		(void) ieee80211_input(ic, mp, in, rssi, 0);
		if (tid >= 0 && tid < WME_NUM_TID && in == ic->ic_bss)
			athn_ba_note(sc, in, tid, &ba);
		ieee80211_free_node(in);
	}
	mutex_exit(&sc->sc_inmtx);
	return (n);
}

/*
 * Soft interrupt: hand queued frames to net80211, then the A-MPDU receive
 * tick, BARs to send and the TX kick (6b-16: the drain is shared with the
 * hardware interrupt's athn_rx_direct path).
 */
static uint_t
athn_rx_softint(caddr_t arg1, caddr_t arg2)
{
	athn_softc_t *sc = (athn_softc_t *)(void *)arg1;
	athn_baacc_t ba;

	if (athn_tx_refill)		/* 6b-15: before the frames go up */
		(void) athn_tx_kick(sc, B_FALSE);
	(void) athn_upq_drain(sc, B_FALSE);
	bzero(&ba, sizeof (ba));
	mutex_enter(&sc->sc_inmtx);
	athn_ampdu_tick(sc, &ba);	/* stage 6b-4 */
	mutex_exit(&sc->sc_inmtx);
	mutex_enter(&sc->sc_mtx);
	athn_ba_apply(sc, &ba);		/* 6b-16 */
	mutex_exit(&sc->sc_mtx);
	athn_bar_send(sc);		/* stage 6b-7a */
	(void) athn_tx_kick(sc, B_FALSE);	/* 5b: room in the TX queue */
	return (DDI_INTR_CLAIMED);
}

/* Free frames still queued for net80211 */
static void
athn_upq_flush(athn_softc_t *sc)
{
	if (!sc->sc_mtx_init)
		return;
	mutex_enter(&sc->sc_mtx);
	while (sc->sc_upq_n != 0) {
		freemsg(sc->sc_upq[sc->sc_upq_head]);
		sc->sc_upq[sc->sc_upq_head] = NULL;
		sc->sc_upq_head = (sc->sc_upq_head + 1) % ATHN_UPQ_LEN;
		sc->sc_upq_n--;
		sc->sc_upq_out++;			/* 6b-16 */
	}
	mutex_exit(&sc->sc_mtx);
}

/*
 * MAC (GLDv3) entry points, after iwn's
 */

static int
athn_m_start(void *arg)
{
	athn_softc_t *sc = arg;
	ieee80211com_t *ic = &sc->sc_ic;
	int err = 0;

	mutex_enter(&sc->sc_oplock);
	if (sc->sc_running) {
		mutex_exit(&sc->sc_oplock);
		return (0);
	}
	err = athn_hw_up(sc, athn_chan_freq(ic));
	if (err == 0) {
		sc->sc_running = B_TRUE;
		sc->sc_starts++;
		sc->sc_tx_dropped = 0;
		mutex_enter(&sc->sc_mtx);			/* 6b-11 */
		bzero(sc->sc_pt, sizeof (sc->sc_pt));
		bzero(&sc->sc_rxl[1], sizeof (sc->sc_rxl[1]));	/* 6b-16 */
		sc->sc_phase = (uint_t)athn_phase;
		athn_phase_snap(sc);
		mutex_exit(&sc->sc_mtx);
		ATHN_DBG(sc->sc_dip, "link started (#%u): channel %u, "
		    "NF %d/%d, receive and interrupts on, IMR 0x%08x",
		    sc->sc_starts, sc->sc_rxchan, sc->sc_nf[0], sc->sc_nf[1],
		    athn_read(sc, AR_IMR));
	}
	mutex_exit(&sc->sc_oplock);
	if (err == 0)
		(void) ieee80211_new_state(ic, IEEE80211_S_INIT, -1);
	return (err);
}

static void
athn_m_stop(void *arg)
{
	athn_softc_t *sc = arg;
	ieee80211com_t *ic = &sc->sc_ic;
	athn_rxstats_t st;
	athn_intrstats_t ist;

	ieee80211_stop_watchdog(ic);
	(void) ieee80211_new_state(ic, IEEE80211_S_INIT, -1);
	mutex_enter(&sc->sc_oplock);
	if (!sc->sc_running) {
		mutex_exit(&sc->sc_oplock);
		return;
	}
	athn_intr_off(sc);
	st = sc->sc_rxst;
	ist = sc->sc_ist;
	athn_hw_down(sc);
	sc->sc_running = B_FALSE;
	sc->sc_scan_hw = B_FALSE;
	/* 6b-18: the one line athn_debug 0 keeps */
	dev_err(sc->sc_dip, CE_NOTE, "!link stopped (#%u): data frames sent "
	    "%u (%u failed), received %u; management frames sent %u (%u "
	    "failed); beacon misses %u, baseband watchdog resets %u (%u "
	    "failed) since attach; this session %u good frames, %u CRC "
	    "errors, %u PCI sync events (%u CPL aborts, %u PERR)",
	    sc->sc_starts, sc->sc_tx_data, sc->sc_tx_data_fail,
	    sc->sc_rx_data, sc->sc_tx_mgt, sc->sc_tx_mgt_fail,
	    sc->sc_bmiss_events, sc->sc_bbwd_resets, sc->sc_bbwd_failed,
	    st.ok, st.crc, sc->sc_pt[ATHN_PC_SYNC], sc->sc_pt[ATHN_PC_CPL],
	    sc->sc_pt[ATHN_PC_PERR]);
	ATHN_DBG(sc->sc_dip, "link stopped: while running %u good "
	    "frames (%u beacons), %u CRC, %u PHY, %u bad desc; %u interrupts "
	    "(RX EOL %u, RX ORN %u, BB watchdog %u, fatal %u), %u not ours; "
	    "%u passed to net80211 in all, %u frame(s) to send dropped",
	    st.ok, st.beacons, st.crc, st.phy, st.bad_desc, ist.claimed,
	    ist.rxeol, ist.rxorn, ist.bbwd, ist.fatal, ist.unclaimed,
	    sc->sc_up_passed, sc->sc_tx_dropped);
	ATHN_DBG(sc->sc_dip, "link stopped: TX data %u sent, %u OK, "
	    "%u failed; management %u sent, %u OK, %u failed; %u long "
	    "retries; queue full %u times; %u TX interrupts; RX data %u "
	    "(%u had header padding), %u dropped (up queue full); %u PCI "
	    "sync events (%u PERR) in all", sc->sc_tx_data, sc->sc_tx_data_ok,
	    sc->sc_tx_data_fail, sc->sc_tx_mgt, sc->sc_tx_mgt_ok,
	    sc->sc_tx_mgt_fail, sc->sc_tx_retries, sc->sc_tx_full,
	    sc->sc_tx_intr, sc->sc_rx_data, sc->sc_rx_padded,
	    sc->sc_up_dropped, sc->sc_sync_total, sc->sc_perr_total);
	{							/* 6b-11 */
		uint_t *c = sc->sc_pt;
		uint_t pp = athn_x100(c[ATHN_PC_PERR], c[ATHN_PC_PUSH]);
		uint_t pt = athn_x100(c[ATHN_PC_PERR], c[ATHN_PC_TXINT]);

		if (sc->sc_phase != 0)
			athn_phase_end(sc, B_FALSE);
		if (athn_debug != 0) {				/* 6b-18 */
			int sw[4];

			athn_sync_line(sc, "link stopped: session",
			    sc->sc_starts, c, 0);		/* 6b-15 */
			athn_rx_sw(sc, sw);			/* 6b-16 */
			athn_recv_lines(sc, "recv session", sc->sc_starts,
			    &sc->sc_rxl[1], 0, sw);
		}
		ATHN_DBG(sc->sc_dip, "link stopped: HOST1_PERR: "
		    "%u PERR in %u interrupts, %u with TX completions (PERR per "
		    "TX interrupt %u.%02u), %u PERR with TX completions, %u "
		    "PERR alone; %u QTXDP pushes (PERR per push %u.%02u), %u "
		    "TXE writes, %u TX statuses; switches now txe %d crcchk %d "
		    "dmasz %d dsep %d ring %d perr_mask %d pmctrl %d (PCIE_PM_CTRL "
		    "0x%08x, before 0x%08x); requested resets %u "
		    "(%u failed)", c[ATHN_PC_PERR], c[ATHN_PC_INTR],
		    c[ATHN_PC_TXINT], pt / 100, pt % 100, c[ATHN_PC_PERRTX],
		    c[ATHN_PC_PERR1], c[ATHN_PC_PUSH], pp / 100, pp % 100,
		    c[ATHN_PC_TXE], c[ATHN_PC_STS], athn_tx_txe, athn_tx_crcchk,
		    athn_tx_dmasz, athn_tx_dsep, athn_txsts_big, athn_perr_mask,
		    athn_pcie_pmctrl, sc->sc_pmctrl_reg, sc->sc_pmctrl0,
		    sc->sc_rreq_done, sc->sc_rreq_failed);
	}
	ATHN_DBG(sc->sc_dip, "link stopped: TX path (athn_tx_chain %d, "
	    "max %d): most frames in flight %u, most queue entries %u; %u "
	    "chains (%u frames, longest %u); driver to status avg %u us, "
	    "longest %u us; best second %u frames; queue full to MAC restart "
	    "avg %u us, longest %u us (%u times)", athn_tx_chain, athn_tx_max,
	    sc->sc_tx_hiwat, sc->sc_tx_hwent_max, sc->sc_tx_chains,
	    sc->sc_tx_chained, sc->sc_tx_chain_max, sc->sc_tx_lat_n ?
	    (uint_t)(sc->sc_tx_lat_sum / sc->sc_tx_lat_n) : 0,
	    sc->sc_tx_lat_max, sc->sc_tx_sec_best > sc->sc_tx_sec_n ?
	    sc->sc_tx_sec_best : sc->sc_tx_sec_n, sc->sc_tx_wait_n ?
	    (uint_t)(sc->sc_tx_wait_sum / sc->sc_tx_wait_n) : 0,
	    sc->sc_tx_wait_max, sc->sc_tx_wait_n);
	ATHN_DBG(sc->sc_dip, "link stopped: crypto: %u protected "
	    "frames sent, %u received (%u key-cache misses, %u hardware "
	    "decrypt-CRC errors, %u Michael errors); net80211 decrypt "
	    "failures %u; beacon misses %u", sc->sc_tx_prot,
	    sc->sc_rx_prot, sc->sc_rx_keymiss, sc->sc_rx_decrypt_err,
	    sc->sc_rx_mic_err, (uint_t)ic->ic_stats.is_wep_errors,
	    sc->sc_bmiss_events);
	ATHN_DBG(sc->sc_dip, "link stopped: hardware crypto "
	    "(athn_hwcrypt_rx %d, athn_hwcrypt_tx %d): keys written %u, "
	    "written again after %u resets, deleted %u, left in software %u; "
	    "RX decrypted by the chip %u (key index valid in status %u, group "
	    "frames with the key-miss bit but plain %u), not "
	    "decrypted with a key in the chip %u dropped (decrypt busy %u), "
	    "bad plaintext %u dropped, to net80211 to decrypt %u; TX "
	    "encrypted by the chip %u, in software %u; net80211 decap "
	    "failures %u (replays when the chip decrypts)", sc->sc_hwc ? 1 : 0,
	    athn_hwcrypt_tx, sc->sc_key_writes, sc->sc_key_reloads,
	    sc->sc_key_dels, sc->sc_key_soft, sc->sc_hwc_rx_dec,
	    sc->sc_hwc_rx_kiv, sc->sc_hwc_rx_grpmiss, sc->sc_hwc_rx_nodec,
	    sc->sc_hwc_rx_busy,
	    sc->sc_hwc_rx_badllc, sc->sc_hwc_rx_soft, sc->sc_hwc_tx_hw,
	    sc->sc_hwc_tx_sw, (uint_t)ic->ic_stats.is_wep_errors);
	ATHN_DBG(sc->sc_dip, "link stopped: baseband watchdog: %u "
	    "interrupts this session; quiet resets in all: %u done, %u failed, "
	    "%u events without a reset, %u not queued; beacon misses in all %u",
	    ist.bbwd, sc->sc_bbwd_resets, sc->sc_bbwd_failed,
	    sc->sc_bbwd_ignored, sc->sc_bbwd_nodispatch, sc->sc_bmiss_events);
	ATHN_DBG(sc->sc_dip, "link stopped: retry bit: %u protected data "
	    "frames received, %u with the retry bit (%u of them repeat the "
	    "previous protected frame's sequence number); net80211 decrypt "
	    "failures %u", sc->sc_rx_prot_data, sc->sc_rx_prot_retry,
	    sc->sc_rx_prot_dup, (uint_t)ic->ic_stats.is_wep_errors);
	athn_rc_report(sc);				/* stage 6b-2 */
	ATHN_DBG(sc->sc_dip, "link stopped: TX IQ coefficients "
	    "applied %u times, given up %u times since attach (athn_txiq %d)",
	    sc->sc_txiq_ok, sc->sc_txiq_fail, athn_txiq);
	mutex_exit(&sc->sc_oplock);
	athn_upq_flush(sc);
}

static int
athn_m_stat(void *arg, uint_t stat, uint64_t *val)
{
	athn_softc_t *sc = arg;
	ieee80211com_t *ic = &sc->sc_ic;

	switch (stat) {
	case MAC_STAT_IFSPEED:
		*val = (ic->ic_state == IEEE80211_S_RUN) ?
		    (uint64_t)sc->sc_tx_kbps * 1000 : 0;
		return (0);
	case MAC_STAT_NOXMTBUF:
	case MAC_STAT_OERRORS:
	case WIFI_STAT_TX_FAILED:
		*val = sc->sc_tx_dropped;
		return (0);
	case MAC_STAT_IERRORS:
		/*
		 * Driver-side losses only (as iwn): CRC/PHY errors are other
		 * stations' frames garbled on the air (WIFI_STAT_FCS_ERRORS),
		 * and counting them here made in.routed call the link broken.
		 */
		*val = sc->sc_rxst.bad_desc + sc->sc_rxst.other_err +
		    sc->sc_up_dropped;
		return (0);
	case WIFI_STAT_FCS_ERRORS:
		*val = sc->sc_rxst.crc;
		return (0);
	case MAC_STAT_RBYTES:
		*val = ic->ic_stats.is_rx_bytes;
		return (0);
	case MAC_STAT_IPACKETS:
		*val = ic->ic_stats.is_rx_frags;
		return (0);
	case MAC_STAT_OBYTES:
		*val = ic->ic_stats.is_tx_bytes;
		return (0);
	case MAC_STAT_OPACKETS:
		*val = ic->ic_stats.is_tx_frags;
		return (0);
	case WIFI_STAT_TX_RETRANS:
		*val = 0;
		return (0);
	case WIFI_STAT_WEP_ERRORS:
	case WIFI_STAT_TX_FRAGS:
	case WIFI_STAT_MCAST_TX:
	case WIFI_STAT_RTS_SUCCESS:
	case WIFI_STAT_RTS_FAILURE:
	case WIFI_STAT_ACK_FAILURE:
	case WIFI_STAT_RX_FRAGS:
	case WIFI_STAT_MCAST_RX:
	case WIFI_STAT_RX_DUPS:
		return (ieee80211_stat(ic, stat, val));
	default:
		return (ENOTSUP);
	}
}

static int
athn_m_promisc(void *arg, boolean_t on)
{
	athn_softc_t *sc = arg;

	mutex_enter(&sc->sc_oplock);
	sc->sc_promisc = on;
	if (sc->sc_running) {
		mutex_enter(&sc->sc_mtx);
		if (on)
			athn_set_bit(sc, AR_RX_FILTER, ATH9K_RX_FILTER_PROM);
		else
			athn_clr_bit(sc, AR_RX_FILTER, ATH9K_RX_FILTER_PROM);
		mutex_exit(&sc->sc_mtx);
	}
	mutex_exit(&sc->sc_oplock);
	return (0);
}

/* The multicast filter is left fully open (AR_MCAST_FIL0/1 all ones) */
static int
athn_m_multicst(void *arg, boolean_t add, const uint8_t *mca)
{
	return (0);
}

/* A new address takes effect at the next reset (ath9k reset_opmode) */
static int
athn_m_unicst(void *arg, const uint8_t *macaddr)
{
	athn_softc_t *sc = arg;

	mutex_enter(&sc->sc_oplock);
	IEEE80211_ADDR_COPY(sc->sc_ic.ic_macaddr, macaddr);
	bcopy(macaddr, sc->sc_macaddr, IEEE80211_ADDR_LEN);
	mutex_exit(&sc->sc_oplock);
	return (0);
}

/*
 * Data frames from the MAC layer (as iwn_m_tx): only when associated;
 * a frame that doesn't fit stays with the MAC layer, which is told
 * (mac_tx_update) when there is room again.
 */
static mblk_t *
athn_m_tx(void *arg, mblk_t *mp)
{
	athn_softc_t *sc = arg;
	ieee80211com_t *ic = &sc->sc_ic;
	mblk_t *next;

	while (mp != NULL) {
		next = mp->b_next;
		mp->b_next = NULL;
		if (ic->ic_state != IEEE80211_S_RUN) {
			sc->sc_tx_dropped++;
			freemsg(mp);
		} else if (athn_send(ic, mp, IEEE80211_FC0_TYPE_DATA) ==
		    EAGAIN) {
			mp->b_next = next;
			break;
		}
		mp = next;
	}
	return (mp);
}

/* ieee80211_ioctl(); a reset request restarts the link, as in iwn */
static void
athn_m_ioctl(void *arg, queue_t *wq, mblk_t *mp)
{
	athn_softc_t *sc = arg;
	ieee80211com_t *ic = &sc->sc_ic;

	if (ieee80211_ioctl(ic, wq, mp) == ENETRESET && ic->ic_des_esslen &&
	    sc->sc_running) {
		athn_m_stop(sc);
		(void) athn_m_start(sc);
		(void) ieee80211_new_state(ic, IEEE80211_S_SCAN, -1);
	}
}

static int
athn_m_setprop(void *arg, const char *pr_name, mac_prop_id_t wldp_pr_num,
    uint_t wldp_length, const void *wldp_buf)
{
	athn_softc_t *sc = arg;
	ieee80211com_t *ic = &sc->sc_ic;
	int err;

	err = ieee80211_setprop(ic, pr_name, wldp_pr_num, wldp_length,
	    wldp_buf);
	if (err == ENETRESET) {
		if (ic->ic_des_esslen && sc->sc_running) {
			athn_m_stop(sc);
			(void) athn_m_start(sc);
			(void) ieee80211_new_state(ic, IEEE80211_S_SCAN, -1);
		}
		err = 0;
	}
	return (err);
}

static int
athn_m_getprop(void *arg, const char *pr_name, mac_prop_id_t wldp_pr_num,
    uint_t wldp_length, void *wldp_buf)
{
	athn_softc_t *sc = arg;

	return (ieee80211_getprop(&sc->sc_ic, pr_name, wldp_pr_num,
	    wldp_length, wldp_buf));
}

static void
athn_m_propinfo(void *arg, const char *pr_name, mac_prop_id_t wldp_pr_num,
    mac_prop_info_handle_t prh)
{
	athn_softc_t *sc = arg;

	ieee80211_propinfo(&sc->sc_ic, pr_name, wldp_pr_num, prh);
}

static mac_callbacks_t athn_m_callbacks = {
	.mc_callbacks	= MC_IOCTL | MC_SETPROP | MC_GETPROP | MC_PROPINFO,
	.mc_getstat	= athn_m_stat,
	.mc_start	= athn_m_start,
	.mc_stop	= athn_m_stop,
	.mc_setpromisc	= athn_m_promisc,
	.mc_multicst	= athn_m_multicst,
	.mc_unicst	= athn_m_unicst,
	.mc_tx		= athn_m_tx,
	.mc_reserved	= NULL,
	.mc_ioctl	= athn_m_ioctl,
	.mc_getcapab	= NULL,
	.mc_open	= NULL,
	.mc_close	= NULL,
	.mc_setprop	= athn_m_setprop,
	.mc_getprop	= athn_m_getprop,
	.mc_propinfo	= athn_m_propinfo
};

/* Legacy rates in 500 kb/s units (as iwn) */
static const struct ieee80211_rateset athn_rateset_11b =
	{ 4, { 2, 4, 11, 22 } };
static const struct ieee80211_rateset athn_rateset_11g =
	{ 12, { 2, 4, 11, 22, 12, 18, 24, 36, 48, 72, 96, 108 } };
/* 6b-13: 11a, OFDM only */
static const struct ieee80211_rateset athn_rateset_11a =
	{ 8, { 12, 18, 24, 36, 48, 72, 96, 108 } };
/* 6b-13: UNII-1 and UNII-3, no DFS channels (claude/ar9462-5ghz-plan.md) */
static const uint8_t athn_chans_5g[] = {
	36, 40, 44, 48, 149, 153, 157, 161, 165
};

/*
 * Register with net80211 and the MAC layer as a Wi-Fi link.  2.4 GHz
 * channels 1-11 (active scan); 6b-13: with athn_5ghz, 5 GHz 36-48 and
 * 149-165 too, passive (no probe requests: the world regdomain is no-IR
 * there).  Returns B_FALSE (and undoes everything) on failure.
 */
static boolean_t
athn_net80211_attach(athn_softc_t *sc)
{
	dev_info_t *dip = sc->sc_dip;
	ieee80211com_t *ic = &sc->sc_ic;
	wifi_data_t wd = { 0 };
	mac_register_t *macp;
	char name[32], mb[18];
	int ch, err, k;

	if (ddi_intr_add_softint(dip, &sc->sc_softint, DDI_INTR_SOFTPRI_DEFAULT,
	    athn_rx_softint, (caddr_t)sc) != DDI_SUCCESS) {
		dev_err(dip, CE_WARN, "ddi_intr_add_softint failed");
		return (B_FALSE);
	}
	sc->sc_softint_ok = B_TRUE;
	(void) snprintf(name, sizeof (name), "athn%d_scan", sc->sc_instance);
	if ((sc->sc_scan_tq = ddi_taskq_create(dip, name, 1, TASKQ_DEFAULTPRI,
	    0)) == NULL) {
		dev_err(dip, CE_WARN, "ddi_taskq_create failed");
		return (B_FALSE);
	}

	IEEE80211_ADDR_COPY(ic->ic_macaddr, sc->sc_macaddr);
	ic->ic_phytype = IEEE80211_T_OFDM;
	ic->ic_opmode = IEEE80211_M_STA;
	ic->ic_state = IEEE80211_S_INIT;
	ic->ic_maxrssi = ATHN_MAX_RSSI;	/* RSSI is dB above the noise floor */
	ic->ic_caps = IEEE80211_C_SHSLOT | IEEE80211_C_SHPREAMBLE |
	    IEEE80211_C_WPA;
	if (sc->sc_hwc)			/* 6b-10: CCMP keys go into the chip */
		ic->ic_caps |= IEEE80211_C_AES_CCM;
	ic->ic_sup_rates[IEEE80211_MODE_11B] = athn_rateset_11b;
	ic->ic_sup_rates[IEEE80211_MODE_11G] = athn_rateset_11g;
	for (ch = 1; ch <= 11; ch++) {
		ic->ic_sup_channels[ch].ich_freq =
		    ieee80211_ieee2mhz(ch, IEEE80211_CHAN_2GHZ);
		/* passive: no probe requests until transmit works (stage 5) */
		ic->ic_sup_channels[ch].ich_flags = IEEE80211_CHAN_CCK |
		    IEEE80211_CHAN_OFDM | IEEE80211_CHAN_DYN |
		    IEEE80211_CHAN_2GHZ;	/* active scan (5a) */
	}
	if (athn_5ghz_on) {			/* 6b-13 */
		ic->ic_sup_rates[IEEE80211_MODE_11A] = athn_rateset_11a;
		for (k = 0; k < (int)sizeof (athn_chans_5g); k++) {
			ch = athn_chans_5g[k];
			ic->ic_sup_channels[ch].ich_freq =
			    ieee80211_ieee2mhz(ch, IEEE80211_CHAN_5GHZ);
			/* net80211_impl.h IEEE80211_CHAN_A = 5GHZ | OFDM */
			ic->ic_sup_channels[ch].ich_flags = IEEE80211_CHAN_5GHZ |
			    IEEE80211_CHAN_OFDM | IEEE80211_CHAN_PASSIVE;
		}
	}
	ic->ic_ibss_chan = &ic->ic_sup_channels[0];
	ic->ic_xmit = athn_send;
	/*
	 * Stage 6b-3: HT20.  0x000c = SM power save disabled (field value
	 * 3; illumos's IEEE80211_HTCAP_SMPS_OFF is 0, which means static).
	 * No 40 MHz, short GI, STBC, LDPC, greenfield or A-MPDU transmit;
	 * A-MSDU receive up to 3839 bytes (fits a 4 KB RX buffer).
	 */
	sc->sc_rx_ht_max = -1;
	if (athn_ht) {
		ic->ic_htcaps = IEEE80211_HTC_HT | 0x000c;
		if (athn_ht_sgi)			/* 6b-4 */
			ic->ic_htcaps |= IEEE80211_HTCAP_SHORTGI20;
		/*
		 * 6b-14: short GI on 40 MHz too.  40 MHz itself
		 * (CHWIDTH40) is not in ic_htcaps: athn_ht40_flags() turns
		 * it on per association, only for a 40 MHz 5 GHz BSS, and
		 * net80211 drops SHORTGI40 from the request without it.
		 */
		if (athn_ht_sgi && athn_ht40)
			ic->ic_htcaps |= IEEE80211_HTCAP_SHORTGI40;
		sc->sc_ht_caps = B_TRUE;
		sc->sc_ampdu_on = (athn_ht_ampdu_rx != 0);	/* 6b-4 */
	}

	ieee80211_attach(ic);
	sc->sc_net80211 = B_TRUE;
	/* stage 6b-10: keys for the chip (net80211's defaults do nothing) */
	ic->ic_crypto.cs_key_alloc = athn_key_alloc;
	ic->ic_crypto.cs_key_set = athn_key_set;
	ic->ic_crypto.cs_key_delete = athn_key_delete;
	ATHN_DBG(sc->sc_dip, "crypto: CCMP %s (athn_hwcrypt_rx %d, "
	    "athn_hwcrypt_tx %d); TKIP and WEP in software", sc->sc_hwc ?
	    "keys in the chip: it decrypts, encrypts when athn_hwcrypt_tx is 1"
	    : "in software (net80211)", athn_hwcrypt_rx,
	    athn_hwcrypt_tx);
	/*
	 * Stage 6b-7a: see the AP's answers to our ADDBA requests and the
	 * end of each session (net80211's defaults still do the work).
	 */
	if (athn_ht && athn_ht_ampdu_tx && ic->ic_addba_response != NULL &&
	    ic->ic_addba_stop != NULL && ic->ic_addba_request != NULL &&
	    ic->ic_send_action != NULL) {
		sc->sc_addba_response0 = ic->ic_addba_response;
		sc->sc_addba_stop0 = ic->ic_addba_stop;
		ic->ic_addba_response = athn_addba_response;
		ic->ic_addba_stop = athn_addba_stop;
		sc->sc_batx_hooked = B_TRUE;
	}
	ieee80211_register_door(ic, ddi_driver_name(dip),
	    ddi_get_instance(dip));
	sc->sc_newstate = ic->ic_newstate;
	ic->ic_newstate = athn_newstate;
	ic->ic_watchdog = athn_watchdog;
	ieee80211_media_init(ic);
	ic->ic_def_txkey = 0;

	wd.wd_secalloc = WIFI_SEC_NONE;
	wd.wd_opmode = ic->ic_opmode;
	IEEE80211_ADDR_COPY(wd.wd_bssid, ic->ic_macaddr);

	if ((macp = mac_alloc(MAC_VERSION)) == NULL) {
		dev_err(dip, CE_WARN, "mac_alloc failed");
		goto fail;
	}
	macp->m_type_ident = MAC_PLUGIN_IDENT_WIFI;
	macp->m_driver = sc;
	macp->m_dip = dip;
	macp->m_src_addr = ic->ic_macaddr;
	macp->m_callbacks = &athn_m_callbacks;
	macp->m_min_sdu = 0;
	macp->m_max_sdu = IEEE80211_MTU;
	macp->m_pdata = &wd;
	macp->m_pdata_size = sizeof (wd);
	err = mac_register(macp, &ic->ic_mach);
	mac_free(macp);
	if (err != 0) {
		dev_err(dip, CE_WARN, "mac_register failed (%d)", err);
		goto fail;
	}
	sc->sc_mac_reg = B_TRUE;
	sc->sc_pass_up = B_TRUE;

	(void) snprintf(name, sizeof (name), "athn%d", sc->sc_instance);
	if (ddi_create_minor_node(dip, name, S_IFCHR, sc->sc_instance + 1,
	    DDI_NT_NET_WIFI, 0) != DDI_SUCCESS)
		dev_err(dip, CE_WARN, "ddi_create_minor_node failed");

	mac_link_update(ic->ic_mach, LINK_STATE_DOWN);
	ATHN_DBG(dip, "registered with net80211 and the MAC layer: "
	    "Wi-Fi link athn%d, address %s, 2.4 GHz channels 1-11%s, current "
	    "channel %u (athn_5ghz %d)", sc->sc_instance,
	    athn_macstr(ic->ic_macaddr, mb), athn_5ghz_on ? " (active), "
	    "5 GHz 36-48 and 149-165 (passive)" : "",
	    ieee80211_chan2ieee(ic, ic->ic_curchan), athn_5ghz);
	return (B_TRUE);

fail:
	ieee80211_detach(ic);
	sc->sc_net80211 = B_FALSE;
	return (B_FALSE);
}

static void
athn_teardown(athn_softc_t *sc)
{
	/*
	 * Host interrupts off, RX DMA stopped and the chip asleep before
	 * the handler is removed and the buffers freed.
	 */
	athn_key_hwoff(sc);				/* 6b-10 */
	athn_intr_off(sc);
	if (sc->sc_rx_on && sc->sc_regh != NULL)
		(void) athn_rx_stop(sc);
	if (sc->sc_awake && sc->sc_regh != NULL) {
		athn_power_sleep(sc);
		sc->sc_awake = B_FALSE;
	}
	if (sc->sc_scan_tq != NULL) {
		ddi_taskq_destroy(sc->sc_scan_tq);
		sc->sc_scan_tq = NULL;
	}
	if (sc->sc_softint_ok) {
		(void) ddi_intr_remove_softint(sc->sc_softint);
		sc->sc_softint_ok = B_FALSE;
	}
	athn_upq_flush(sc);
	athn_intr_teardown(sc);
	athn_rx_free(sc);
	athn_tx_free(sc);
	if (sc->sc_oplock_init)
		mutex_destroy(&sc->sc_oplock);
	if (sc->sc_keymtx_init) {			/* 6b-10 */
		mutex_destroy(&sc->sc_keymtx);
		sc->sc_keymtx_init = B_FALSE;
	}
	if (sc->sc_bss != NULL)
		kmem_free(sc->sc_bss, ATHN_MAX_BSS * sizeof (struct athn_bss));
	if (sc->sc_eep != NULL)
		kmem_free(sc->sc_eep, AR9300_EEP_SIZE);
	if (sc->sc_eep_set != NULL)
		kmem_free(sc->sc_eep_set, AR9300_EEP_SIZE);
	if (sc->sc_regh != NULL)
		ddi_regs_map_free(&sc->sc_regh);
	if (sc->sc_cfgh != NULL)
		pci_config_teardown(&sc->sc_cfgh);
	ddi_soft_state_free(athn_state, sc->sc_instance);
}

/*
 * Bring-up: wake, self-test, calibration data, rfkill, then the stage 3b
 * reset.  Returns the name of the step that failed, or NULL.
 */
static const char *
athn_bringup(athn_softc_t *sc)
{
	dev_info_t *dip = sc->sc_dip;
	uint32_t ent, phy;
	int rv, n;
	uint8_t chans[11];
	const char *failed;

	/* __ath9k_hw_init(): permanent copy of AR_WA with bits 14, 17 */
	sc->sc_wa = athn_read(sc, AR_WA);
	ATHN_DBG(dip, "AR_WA read 0x%08x", sc->sc_wa);
	sc->sc_wa |= AR_WA_D3_L1_DISABLE | AR_WA_ASPM_TIMER_BASED_DISABLE;

	athn_log_rtc(sc, "before power-on reset");
	sc->sc_awake = B_TRUE;	/* from here on, sleep it again on teardown */
	if (!athn_reset_power_on(sc))
		return ("power-on reset");
	athn_log_rtc(sc, "after power-on reset");

	if (!athn_power_awake(sc))
		return ("wake up");
	athn_log_rtc(sc, "after wake up");

	phy = athn_read(sc, AR_PHY_CHIP_ID);
	ent = athn_read(sc, AR_ENT_OTP);
	ATHN_DBG(dip, "AR_PHY_CHIP_ID 0x%08x, AR_ENT_OTP 0x%08x "
	    "(chain 2 %s, 4.9 GHz %s)", phy, ent,
	    (ent & AR_ENT_OTP_CHAIN2_DISABLE) ? "disabled" : "enabled",
	    (ent & AR_ENT_OTP_49GHZ_DISABLE) ? "disabled" : "enabled");

	if (!athn_chip_test(sc))
		return ("register self-test");
	ATHN_DBG(dip, "register self-test on AR_STA_ID0 passed "
	    "(260 patterns)");

	sc->sc_eep = kmem_zalloc(AR9300_EEP_SIZE, KM_SLEEP);
	sc->sc_eep_set = kmem_zalloc(AR9300_EEP_SIZE, KM_SLEEP);
	rv = athn_eeprom_restore(sc);
	if (rv < 0)
		return ("find calibration data (no EEPROM or OTP header)");
	ATHN_DBG(dip, "%d calibration block(s) applied", rv);
	if (rv == 0)
		return ("calibration data (no good blocks)");
	athn_eeprom_report(sc);
	if (!athn_rfkill_report(sc))
		return ("radio switched off (rfkill); turn Wi-Fi on and retry");

	if (!athn_rx_alloc(sc))
		return ("RX buffer allocation");
	if ((failed = athn_tx_attach(sc)) != NULL)
		return (failed);
	sc->sc_bss = kmem_zalloc(ATHN_MAX_BSS * sizeof (struct athn_bss),
	    KM_SLEEP);

	/* Hardware check: listen on channel 6 (or scan 1-11), then sleep */
	if (athn_attach_scan) {
		for (n = 0; n < 11; n++)
			chans[n] = n + 1;
	} else {
		chans[0] = 6;
		n = 1;
	}
	if ((failed = athn_full_reset(sc, ATHN_CH2FREQ(chans[0]))) != NULL)
		return (failed);
	/*
	 * 6b-18: hearing nothing on ch 6 (no 2.4 GHz network there) is not
	 * a failure: the chip worked; the link scans every channel later.
	 */
	failed = athn_scan(sc, chans, n);
	if (failed == athn_no_frames)
		ATHN_DBG(dip, "2.4 GHz check: %s (not fatal)", failed);
	else if (failed != NULL)
		return (failed);
	/*
	 * 6b-13: with athn_5ghz, a verbose reset and a listen on ch 36 and
	 * on ch 48 (synth, board, TX power, NF in the log).  Not fatal: a
	 * failure is logged and attach goes on (2.4 GHz still works).
	 * 6b-18: hearing nothing on a channel is detail; a warning only if
	 * neither channel heard anything and the chip's 5 GHz bring-up
	 * (reset or listen) itself failed.
	 */
	athn_5ghz_on = (athn_5ghz != 0);
	if (athn_5ghz_on) {
		static const uint8_t c5[2] = { 36, 48 };
		const char *bad5 = NULL;
		int heard5 = 0;

		for (n = 0; n < 2; n++) {
			failed = athn_full_reset(sc, ATHN_CH2FREQ(c5[n]));
			if (failed == NULL)
				failed = athn_scan(sc, &c5[n], 1);
			if (failed == NULL)
				heard5++;
			else if (failed != athn_no_frames && bad5 == NULL)
				bad5 = failed;
			if (failed != NULL)
				ATHN_DBG(dip, "5 GHz check on ch %u: %s "
				    "(not fatal)", c5[n], failed);
			else
				ATHN_DBG(dip, "5 GHz check on ch %u "
				    "passed", c5[n]);
		}
		if (heard5 == 0 && bad5 != NULL)
			dev_err(dip, CE_WARN, "5 GHz check on ch 36 and 48 "
			    "failed: %s (not fatal; 2.4 GHz still works)",
			    bad5);
		/*
		 * 6b-14: and once on ch 48 at 40 MHz (extension below, as
		 * Home-5G): synth 5230 MHz, initvals column 2, 88 MHz clock,
		 * HT40 TX power, both NF halves.  Not fatal either.
		 */
		if (athn_ht40) {
			sc->sc_ht40_freq = ATHN_CH2FREQ(c5[1]);
			sc->sc_ht40_want = -1;
			failed = athn_full_reset(sc, sc->sc_ht40_freq);
			if (failed == NULL)
				failed = athn_scan(sc, &c5[1], 1);
			if (failed != NULL && failed != athn_no_frames)
				dev_err(dip, CE_WARN, "HT40 check on ch %u: %s "
				    "(not fatal)", c5[1], failed);
			else if (failed != NULL)
				ATHN_DBG(dip, "HT40 check on ch %u: %s "
				    "(not fatal)", c5[1], failed);
			else
				ATHN_DBG(dip, "HT40 check on ch %u "
				    "(40 MHz, extension below) passed; NF "
				    "extension %d/%d", c5[1], sc->sc_nf_ext[0],
				    sc->sc_nf_ext[1]);
			sc->sc_ht40_freq = 0;
			sc->sc_ht40_want = 0;
		}
	}
	athn_hw_stop(sc);
	athn_log_rtc(sc, "chip asleep until the link is started");
	return (NULL);
}

static int
athn_attach(dev_info_t *dip, ddi_attach_cmd_t cmd)
{
	athn_softc_t *sc;
	int inst;
	uint16_t vid, did, svid, ssid, comm;
	uint8_t prev;
	off_t regsize;
	uint32_t srev;
	const char *failed;
	boolean_t intr_ok;

	if (cmd != DDI_ATTACH)
		return (DDI_FAILURE);

	inst = ddi_get_instance(dip);
	if (ddi_soft_state_zalloc(athn_state, inst) != DDI_SUCCESS)
		return (DDI_FAILURE);
	sc = ddi_get_soft_state(athn_state, inst);
	sc->sc_dip = dip;
	sc->sc_pmctrl_cur = -1;		/* 6b-12: 0x4014 not read yet */
	sc->sc_instance = inst;
	sc->sc_verbose = B_TRUE;

	if (pci_config_setup(dip, &sc->sc_cfgh) != DDI_SUCCESS) {
		dev_err(dip, CE_WARN, "pci_config_setup failed");
		sc->sc_cfgh = NULL;
		goto fail;
	}

	vid = pci_config_get16(sc->sc_cfgh, PCI_CONF_VENID);
	did = pci_config_get16(sc->sc_cfgh, PCI_CONF_DEVID);
	prev = pci_config_get8(sc->sc_cfgh, PCI_CONF_REVID);
	svid = pci_config_get16(sc->sc_cfgh, PCI_CONF_SUBVENID);
	ssid = pci_config_get16(sc->sc_cfgh, PCI_CONF_SUBSYSID);
	comm = pci_config_get16(sc->sc_cfgh, PCI_CONF_COMM);

	ATHN_DBG(dip, "PCI %04x:%04x rev 0x%02x, "
	    "subsystem %04x:%04x, command 0x%04x",
	    vid, did, prev, svid, ssid, comm);

	if (vid != ATHN_PCI_VENDOR || did != ATHN_PCI_AR9462) {
		dev_err(dip, CE_WARN, "not an AR9462, refusing to attach");
		goto fail;
	}

	athn_pci_power_check(sc);

	if ((comm & (PCI_COMM_MAE | PCI_COMM_ME)) !=
	    (PCI_COMM_MAE | PCI_COMM_ME)) {
		pci_config_put16(sc->sc_cfgh, PCI_CONF_COMM,
		    comm | PCI_COMM_MAE | PCI_COMM_ME);
		ATHN_DBG(dip, "enabled PCI memory decoding and bus "
		    "mastering");
	}
	/* ath_pci_probe(): RETRY_TIMEOUT (0x41) = 0 */
	pci_config_put8(sc->sc_cfgh, 0x41, 0);

	if (ddi_dev_regsize(dip, 1, &regsize) != DDI_SUCCESS) {
		dev_err(dip, CE_WARN, "cannot get BAR0 size");
		goto fail;
	}

	if (ddi_regs_map_setup(dip, 1, &sc->sc_regs, 0, 0, &athn_reg_attr,
	    &sc->sc_regh) != DDI_SUCCESS) {
		dev_err(dip, CE_WARN, "ddi_regs_map_setup failed");
		sc->sc_regh = NULL;
		goto fail;
	}

	srev = athn_read(sc, AR_SREV);
	if (srev == 0xffffffff || srev == 0xdeadbeef ||
	    (srev & AR_SREV_ID) != 0xff) {
		dev_err(dip, CE_WARN, "unexpected AR_SREV 0x%08x, stopping",
		    srev);
		goto fail;
	}
	sc->sc_mac_version = (srev & AR_SREV_VERSION2) >> AR_SREV_TYPE2_S;
	sc->sc_mac_rev = (srev & AR_SREV_REVISION2) >> AR_SREV_REVISION2_S;
	if (sc->sc_mac_version != AR_SREV_VERSION_9462) {
		dev_err(dip, CE_WARN, "MAC version 0x%x is not AR9462, "
		    "stopping", sc->sc_mac_version);
		goto fail;
	}
	ATHN_DBG(dip, "AR9462 v%s (AR_SREV 0x%08x, BAR0 0x%lx bytes)",
	    sc->sc_mac_rev == AR_SREV_REVISION_9462_20 ? "2.0" :
	    sc->sc_mac_rev == AR_SREV_REVISION_9462_21 ? "2.1" : "?",
	    srev, (long)regsize);

	mutex_init(&sc->sc_oplock, NULL, MUTEX_DRIVER, NULL);
	sc->sc_oplock_init = B_TRUE;
	mutex_init(&sc->sc_keymtx, NULL, MUTEX_DRIVER, NULL);	/* 6b-10 */
	sc->sc_keymtx_init = B_TRUE;
	sc->sc_hwc = (athn_hwcrypt_rx != 0);
	intr_ok = athn_intr_setup(sc);
	failed = athn_bringup(sc);
	if (failed == NULL && !intr_ok)
		failed = "interrupt setup (the link needs interrupts)";
	if (failed == NULL) {
		sc->sc_hw_ok = B_TRUE;
		if (!athn_net80211_attach(sc))
			failed = "net80211/MAC registration";
	} else {
		athn_hw_stop(sc);
	}
	if (failed != NULL) {
		dev_err(dip, CE_WARN, "athn " ATHN_VERSION " (stage "
		    ATHN_STAGE ") attach FAILED at: %s", failed);
	} else {
		const uint8_t *m = sc->sc_macaddr;

		/* 6b-18: the one attach line athn_debug 0 keeps */
		dev_err(dip, CE_NOTE, "!athn " ATHN_VERSION " (stage "
		    ATHN_STAGE ") attach complete: AR9462 v%s, PCI subsystem %04x:%04x, MAC "
		    "%02x:%02x:%02x:%02x:%02x:%02x, EEPROM regdomain 0x%04x "
		    "(%s), 5 GHz %s, HT40 %s, athn_country %d",
		    sc->sc_mac_rev == AR_SREV_REVISION_9462_20 ? "2.0" :
		    sc->sc_mac_rev == AR_SREV_REVISION_9462_21 ? "2.1" : "?",
		    svid, ssid, m[0], m[1], m[2], m[3], m[4], m[5],
		    sc->sc_regd.current_rd,
		    sc->sc_regd.world ? "world SKU" : "not a world SKU",
		    athn_5ghz_on ? "on" : "off",
		    athn_5ghz_on && athn_ht40 ? "on" : "off", athn_country);
		ATHN_DBG(dip, "attach complete (athn_5ghz %d, athn_ht40 %d, "
		    "athn_ampdu_max %d, qmax %d, athn_tx_refill %d, "
		    "athn_rx_direct %d, athn_rx_rimt_last %d, "
		    "athn_rx_rimt_first %d, athn_country %d)", athn_5ghz_on,
		    athn_ht40, athn_ampdu_max, athn_ampdu_qmax, athn_tx_refill,
		    athn_rx_direct, athn_rx_rimt_last, athn_rx_rimt_first,
		    athn_country);
	}

	/*
	 * Stay attached either way, so the log can be read and
	 * rem_drv/detach puts the chip back to sleep.
	 */
	ddi_report_dev(dip);
	return (DDI_SUCCESS);

fail:
	athn_teardown(sc);
	return (DDI_FAILURE);
}

static int
athn_detach(dev_info_t *dip, ddi_detach_cmd_t cmd)
{
	athn_softc_t *sc;

	if (cmd != DDI_DETACH)
		return (DDI_FAILURE);

	sc = ddi_get_soft_state(athn_state, ddi_get_instance(dip));
	if (sc == NULL)
		return (DDI_FAILURE);

	/* Refuse (touching nothing) while the link is in use */
	if (sc->sc_mac_reg && mac_disable(sc->sc_ic.ic_mach) != 0) {
		ATHN_DBG(dip, "detach refused: link athn%d is in use",
		    sc->sc_instance);
		return (DDI_FAILURE);
	}

	/* End any scan (puts a scan-only chip back to sleep), then stop */
	if (sc->sc_net80211) {
		ieee80211_stop_watchdog(&sc->sc_ic);
		(void) ieee80211_new_state(&sc->sc_ic, IEEE80211_S_INIT, -1);
		athn_scan_timer_stop(sc);
		if (sc->sc_scan_tq != NULL)
			ddi_taskq_wait(sc->sc_scan_tq);
		ieee80211_stop_watchdog(&sc->sc_ic);
	}
	if (sc->sc_running)
		athn_m_stop(sc);
	mutex_enter(&sc->sc_oplock);
	athn_hw_down(sc);
	mutex_exit(&sc->sc_oplock);
	if (sc->sc_awake && sc->sc_regh != NULL)
		athn_hw_stop(sc);
	athn_intr_off(sc);
	athn_log_rtc(sc, "after sleep");
	sc->sc_pass_up = B_FALSE;
	if (sc->sc_mac_reg) {
		(void) mac_unregister(sc->sc_ic.ic_mach);
		sc->sc_mac_reg = B_FALSE;
	}
	if (sc->sc_net80211) {
		ieee80211_detach(&sc->sc_ic);
		sc->sc_net80211 = B_FALSE;
	}
	ddi_remove_minor_node(dip, NULL);
	athn_teardown(sc);
	ATHN_DBG(dip, "detached");
	return (DDI_SUCCESS);
}

/* Fast reboot: make sure the chip does no DMA and raises no interrupt */
static int
athn_quiesce(dev_info_t *dip)
{
	athn_softc_t *sc = ddi_get_soft_state(athn_state,
	    ddi_get_instance(dip));

	if (sc == NULL || sc->sc_regh == NULL)
		return (DDI_SUCCESS);
	if (!sc->sc_awake)
		return (DDI_SUCCESS);
	athn_kill_interrupts(sc);
	athn_set_bit(sc, AR_DIAG_SW, AR_DIAG_RX_ABORT | AR_DIAG_RX_DIS);
	athn_write(sc, AR_CR, AR_CR_RXD);
	athn_write(sc, AR_Q_TXD, AR_Q_TXD_M);	/* stage 5a: stop all TX */
	return (DDI_SUCCESS);
}

/* STREAMS-style dev_ops; mac_init_ops() fills in the MAC layer's entry points */
DDI_DEFINE_STREAM_OPS(athn_dev_ops, nulldev, nulldev, athn_attach,
    athn_detach, nodev, NULL, D_MP, NULL, athn_quiesce);

static struct modldrv athn_modldrv = {
	&mod_driverops,
	"athn AR9462 802.11n " ATHN_VERSION,
	&athn_dev_ops
};

static struct modlinkage athn_modlinkage = {
	MODREV_1,
	{ &athn_modldrv, NULL }
};

int
_init(void)
{
	int rv;

	rv = ddi_soft_state_init(&athn_state, sizeof (athn_softc_t), 1);
	if (rv != 0)
		return (rv);
	mac_init_ops(&athn_dev_ops, "athn");
	rv = mod_install(&athn_modlinkage);
	if (rv != 0) {
		mac_fini_ops(&athn_dev_ops);
		ddi_soft_state_fini(&athn_state);
	}
	return (rv);
}

int
_fini(void)
{
	int rv;

	rv = mod_remove(&athn_modlinkage);
	if (rv == 0) {
		mac_fini_ops(&athn_dev_ops);
		ddi_soft_state_fini(&athn_state);
	}
	return (rv);
}

int
_info(struct modinfo *mi)
{
	return (mod_info(&athn_modlinkage, mi));
}
