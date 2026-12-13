/*
 * athn_reg.h - AR9462 v2.0 register addresses and field masks used by
 * stages 3c to 4b.
 *
 * GENERATED: each value was evaluated by compiling the macro of the same
 * name from Linux ath9k (reg.h, ar9003_phy.h, phy.h, ../reg.h at commit
 * 9437ee8b6cf6) with CONFIG_ATH9K_PCOEM defined (needed for the AR9462
 * branches) and the chip set to AR9462 v2.0 (macVersion 0x280, macRev 2).
 * Macros that take (ah) in ath9k are plain constants here.
 * Do not edit by hand.
 *
 * The values come from ath9k, under its licence:
 *
 * Copyright (c) 2008-2011 Atheros Communications Inc.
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
 */

#ifndef	_ATHN_REG_H
#define	_ATHN_REG_H

#define	AR_PHY_TIMING3                                   0x00009808
#define	AR_PHY_TIMING3_DSC_MAN                           0xfffe0000
#define	AR_PHY_TIMING3_DSC_MAN_S                         0x00000011
#define	AR_PHY_TIMING3_DSC_EXP                           0x0001e000
#define	AR_PHY_TIMING3_DSC_EXP_S                         0x0000000d
#define	AR_PHY_SGI_DELTA                                 0x00009c14
#define	AR_PHY_SGI_DSC_MAN                               0x0007fff0
#define	AR_PHY_SGI_DSC_MAN_S                             0x00000004
#define	AR_PHY_SGI_DSC_EXP                               0x0000000f
#define	AR_PHY_SGI_DSC_EXP_S                             0x00000000
#define	AR_AES_MUTE_MASK1                                0x00008060
#define	AR_AES_MUTE_MASK1_FC_MGMT                        0xffff0000
#define	AR_AES_MUTE_MASK1_FC_MGMT_S                      0x00000010
#define	AR_PHY_AGC_CONTROL                               0x0000a2c4
#define	AR_PHY_AGC_CONTROL_YCOK_MAX                      0x000003c0
#define	AR_PHY_AGC_CONTROL_YCOK_MAX_S                    0x00000006
#define	AR_PHY_CCK_SPUR_MIT                              0x00009fcc
#define	AR_PHY_CCK_SPUR_MIT_SPUR_RSSI_THR                0x000001fe
#define	AR_PHY_CCK_SPUR_MIT_SPUR_RSSI_THR_S              0x00000001
#define	AR_PHY_CCK_SPUR_MIT_SPUR_FILTER_TYPE             0x60000000
#define	AR_PHY_CCK_SPUR_MIT_SPUR_FILTER_TYPE_S           0x0000001d
#define	AR_PHY_CCK_SPUR_MIT_USE_CCK_SPUR_MIT             0x00000001
#define	AR_PHY_CCK_SPUR_MIT_USE_CCK_SPUR_MIT_S           0x00000000
#define	AR_PHY_CCK_SPUR_MIT_CCK_SPUR_FREQ                0x1ffffe00
#define	AR_PHY_CCK_SPUR_MIT_CCK_SPUR_FREQ_S              0x00000009
#define	AR_PHY_TIMING4                                   0x0000980c
#define	AR_PHY_TIMING4_ENABLE_SPUR_FILTER                0x40000000
#define	AR_PHY_TIMING4_ENABLE_SPUR_FILTER_S              0x0000001e
#define	AR_PHY_TIMING4_ENABLE_SPUR_RSSI                  0x80000000
#define	AR_PHY_TIMING4_ENABLE_SPUR_RSSI_S                0x0000001f
#define	AR_PHY_TIMING4_ENABLE_PILOT_MASK                 0x10000000
#define	AR_PHY_TIMING4_ENABLE_PILOT_MASK_S               0x0000001c
#define	AR_PHY_TIMING4_ENABLE_CHAN_MASK                  0x20000000
#define	AR_PHY_TIMING4_ENABLE_CHAN_MASK_S                0x0000001d
#define	AR_PHY_TIMING11                                  0x00009818
#define	AR_PHY_TIMING11_SPUR_FREQ_SD                     0x3ff00000
#define	AR_PHY_TIMING11_SPUR_FREQ_SD_S                   0x00000014
#define	AR_PHY_TIMING11_SPUR_DELTA_PHASE                 0x000fffff
#define	AR_PHY_TIMING11_SPUR_DELTA_PHASE_S               0x00000000
#define	AR_PHY_TIMING11_USE_SPUR_FILTER_IN_AGC           0x40000000
#define	AR_PHY_TIMING11_USE_SPUR_FILTER_IN_AGC_S         0x0000001e
#define	AR_PHY_TIMING11_USE_SPUR_FILTER_IN_SELFCOR       0x80000000
#define	AR_PHY_TIMING11_USE_SPUR_FILTER_IN_SELFCOR_S     0x0000001f
#define	AR_PHY_SFCORR_EXT                                0x0000982c
#define	AR_PHY_SFCORR_EXT_SPUR_SUBCHANNEL_SD             0x10000000
#define	AR_PHY_SFCORR_EXT_SPUR_SUBCHANNEL_SD_S           0x0000001c
#define	AR_PHY_SPUR_REG                                  0x0000981c
#define	AR_PHY_SPUR_REG_EN_VIT_SPUR_RSSI                 0x00000100
#define	AR_PHY_SPUR_REG_EN_VIT_SPUR_RSSI_S               0x00000008
#define	AR_PHY_SPUR_REG_ENABLE_NF_RSSI_SPUR_MIT          0x04000000
#define	AR_PHY_SPUR_REG_ENABLE_NF_RSSI_SPUR_MIT_S        0x0000001a
#define	AR_PHY_SPUR_REG_ENABLE_MASK_PPM                  0x00020000
#define	AR_PHY_SPUR_REG_ENABLE_MASK_PPM_S                0x00000011
#define	AR_PHY_SPUR_REG_MASK_RATE_CNTL                   0x03fc0000
#define	AR_PHY_SPUR_REG_MASK_RATE_CNTL_S                 0x00000012
#define	AR_PHY_SPUR_REG_SPUR_RSSI_THRESH                 0x000000ff
#define	AR_PHY_SPUR_REG_SPUR_RSSI_THRESH_S               0x00000000
#define	AR_PHY_PILOT_SPUR_MASK                           0x00009c0c
#define	AR_PHY_PILOT_SPUR_MASK_CF_PILOT_MASK_IDX_A       0x00000fe0
#define	AR_PHY_PILOT_SPUR_MASK_CF_PILOT_MASK_IDX_A_S     0x00000005
#define	AR_PHY_PILOT_SPUR_MASK_CF_PILOT_MASK_A           0x0000001f
#define	AR_PHY_PILOT_SPUR_MASK_CF_PILOT_MASK_A_S         0x00000000
#define	AR_PHY_SPUR_MASK_A                               0x0000a220
#define	AR_PHY_SPUR_MASK_A_CF_PUNC_MASK_IDX_A            0x0001fc00
#define	AR_PHY_SPUR_MASK_A_CF_PUNC_MASK_IDX_A_S          0x0000000a
#define	AR_PHY_SPUR_MASK_A_CF_PUNC_MASK_A                0x000003ff
#define	AR_PHY_SPUR_MASK_A_CF_PUNC_MASK_A_S              0x00000000
#define	AR_PHY_CHAN_SPUR_MASK                            0x00009c10
#define	AR_PHY_CHAN_SPUR_MASK_CF_CHAN_MASK_IDX_A         0x00000fe0
#define	AR_PHY_CHAN_SPUR_MASK_CF_CHAN_MASK_IDX_A_S       0x00000005
#define	AR_PHY_CHAN_SPUR_MASK_CF_CHAN_MASK_A             0x0000001f
#define	AR_PHY_CHAN_SPUR_MASK_CF_CHAN_MASK_A_S           0x00000000
#define	AR_PHY_MODE_DYNAMIC_S                            0x00000002
#define	AR_CH0_TOP                                       0x0001628c
#define	AR_CH0_TOP_XPABIASLVL                            0x00000300
#define	AR_CH0_TOP_XPABIASLVL_S                          0x00000008
#define	AR_PHY_SWITCH_COM                                0x0000a288
#define	AR_SWITCH_TABLE_COM_AR9462_ALL                   0x00ffffff
#define	AR_SWITCH_TABLE_COM_AR9462_ALL_S                 0x00000000
#define	AR_PHY_GLB_CONTROL                               0x00020044
#define	AR_SWITCH_TABLE_COM_SPDT_ALL                     0x0000fff0
#define	AR_SWITCH_TABLE_COM_SPDT_ALL_S                   0x00000004
#define	AR_BTCOEX_CTRL_SPDT_ENABLE                       0x00000001
#define	AR_PHY_SWITCH_COM_2                              0x0000a28c
#define	AR_SWITCH_TABLE_COM2_ALL                         0x00ffffff
#define	AR_SWITCH_TABLE_COM2_ALL_S                       0x00000000
#define	AR_PHY_SWITCH_CHAIN_0                            0x0000a284
#define	AR_PHY_SWITCH_CHAIN_1                            0x0000b284
#define	AR_PHY_SWITCH_CHAIN_2                            0x0000c284
#define	AR_SWITCH_TABLE_ALL                              0x00000fff
#define	AR_SWITCH_TABLE_ALL_S                            0x00000000
#define	AR_PHY_EXT_ATTEN_CTL_0                           0x00009e18
#define	AR_PHY_EXT_ATTEN_CTL_1                           0x0000ae18
#define	AR_PHY_EXT_ATTEN_CTL_2                           0x0000be18
#define	AR_PHY_EXT_ATTEN_CTL_XATTEN1_DB                  0x0000003f
#define	AR_PHY_EXT_ATTEN_CTL_XATTEN1_DB_S                0x00000000
#define	AR_PHY_EXT_ATTEN_CTL_XATTEN1_MARGIN              0x0001f000
#define	AR_PHY_EXT_ATTEN_CTL_XATTEN1_MARGIN_S            0x0000000c
#define	AR_PHY_PMU1                                      0x00016340
#define	AR_PHY_PMU1_PWD                                  0x00000001
#define	AR_PHY_PMU1_PWD_S                                0x00000000
#define	AR_CH0_XTAL                                      0x00016298
#define	AR_CH0_XTAL_CAPINDAC                             0x7f000000
#define	AR_CH0_XTAL_CAPINDAC_S                           0x00000018
#define	AR_CH0_XTAL_CAPOUTDAC                            0x00fe0000
#define	AR_CH0_XTAL_CAPOUTDAC_S                          0x00000011
#define	AR_PHY_CCA_CTRL_0                                0x00009e20
#define	AR_PHY_CCA_CTRL_1                                0x0000ae20
#define	AR_PHY_EXT_CCA0_THRESH62_1                       0x000001ff
#define	AR_PHY_EXT_CCA0_THRESH62_1_S                     0x00000000
#define	AR_PHY_XPA_TIMING_CTL                            0x0000a264
#define	AR_PHY_XPA_TIMING_CTL_TX_END_XPAB_OFF            0xff000000
#define	AR_PHY_XPA_TIMING_CTL_TX_END_XPAB_OFF_S          0x00000018
#define	AR_PHY_XPA_TIMING_CTL_TX_END_XPAA_OFF            0x00ff0000
#define	AR_PHY_XPA_TIMING_CTL_TX_END_XPAA_OFF_S          0x00000010
#define	AR_PHY_65NM_CH0_RXTX4                            0x0001610c
#define	AR_PHY_65NM_CH1_RXTX4                            0x0001650c
#define	AR_PHY_65NM_CH0_RXTX4_THERM_ON_OVR               0x20000000
#define	AR_PHY_65NM_CH0_RXTX4_THERM_ON_OVR_S             0x0000001d
#define	AR_PHY_65NM_CH0_RXTX4_THERM_ON                   0x10000000
#define	AR_PHY_65NM_CH0_RXTX4_THERM_ON_S                 0x0000001c
#define	AR_PHY_BB_THERM_ADC_3                            0x0000a450
#define	AR_PHY_BB_THERM_ADC_3_THERM_ADC_OFFSET           0x000000ff
#define	AR_PHY_BB_THERM_ADC_3_THERM_ADC_OFFSET_S         0x00000000
#define	AR_PHY_BB_THERM_ADC_3_THERM_ADC_SCALE_GAIN       0x0001ff00
#define	AR_PHY_BB_THERM_ADC_3_THERM_ADC_SCALE_GAIN_S     0x00000008
#define	AR_STA_ID1_RTS_USE_DEF                           0x00800000
#define	AR_STA_ID1_SADH_MASK                             0x0000ffff
#define	AR_STA_ID1_BASE_RATE_11B                         0x02000000
#define	AR_STA_ID1_KSRCH_MODE                            0x10000000
#define	AR_STA_ID1_STA_AP                                0x00010000
#define	AR_STA_ID1_ADHOC                                 0x00020000
#define	AR_STA_ID1_CRPT_MIC_ENABLE                       0x08000000
#define	AR_STA_ID1_MCAST_KSRCH                           0x80000000
#define	AR_CFG                                           0x00000014
#define	AR_CFG_AP_ADHOC_INDICATION                       0x00000020
#define	AR_BSSMSKL                                       0x000080e0
#define	AR_BSSMSKU                                       0x000080e4
#define	AR_DEF_ANTENNA                                   0x00008058
#define	AR_BSS_ID0                                       0x00008008
#define	AR_BSS_ID1                                       0x0000800c
#define	AR_BSS_ID1_AID_S                                 0x00000010
#define	AR_ISR                                           0x00000080
#define	AR_RSSI_THR                                      0x00008018
#define	AR_PHY_SYNTH_CONTROL                             0x0000a340
#define	AR_PHY_65NM_CH0_SYNTH4                           0x0001608c
#define	AR_PHY_SYNTH4_LONG_SHIFT_SELECT                  0x00000001
#define	AR_PHY_SYNTH4_LONG_SHIFT_SELECT_S                0x00000000
#define	AR_PHY_65NM_CH0_SYNTH7                           0x00016098
#define	CHANSEL_DIV                                      0x0000000f

/* Stage 3c-2 (same generation method, CONFIG_ATH9K_PCOEM defined) */
#define	AR_PHY_RX_DELAY                                  0x0000a254
#define	AR_PHY_RX_DELAY_DELAY                            0x00003fff
#define	AR_PHY_ACTIVE_EN                                 0x00000001
#define	AR_PHY_AGC_CONTROL_CAL                           0x00000001
#define	AR_PHY_AGC_CONTROL_NF                            0x00000002
#define	AR_PHY_AGC_CONTROL_ENABLE_NF                     0x00008000
#define	AR_PHY_AGC_CONTROL_NO_UPDATE_NF                  0x00020000
#define	AR_PHY_AGC_CONTROL_CLC_SUCCESS                   0x00080000
#define	AR_PHY_TX_IQCAL_CONTROL_1                        0x0000a648
#define	AR_PHY_TX_IQCAL_CONTROL_1_IQCORR_I_Q_COFF_DELPT  0x01fc0000
#define	AR_PHY_TX_IQCAL_CONTROL_1_IQCORR_I_Q_COFF_DELPT_S 0x00000012
#define	AR_PHY_TX_IQCAL_STATUS_B0                        0x0000a68c
#define	AR_PHY_TX_IQCAL_STATUS_B1                        0x0000b68c
#define	AR_PHY_TX_IQCAL_STATUS_FAILED                    0x00000001
#define	AR_PHY_CALIBRATED_GAINS_0                        0x0000003e
#define	AR_PHY_CALIBRATED_GAINS_0_S                      0x00000001
#define	AR_PHY_RTT_CTRL                                  0x0000a580
#define	AR_PHY_RTT_CTRL_RESTORE_MASK                     0x0000007e
#define	AR_PHY_RTT_CTRL_RESTORE_MASK_S                   0x00000001
#define	AR_PHY_RTT_TABLE_SW_INTF_B_0                     0x0000a584
#define	AR_PHY_RTT_TABLE_SW_INTF_B_1                     0x0000b584
#define	AR_PHY_RTT_TABLE_SW_INTF_1_B_0                   0x0000a588
#define	AR_PHY_RTT_TABLE_SW_INTF_1_B_1                   0x0000b588
#define	AR_PHY_RTT_SW_RTT_TABLE_ACCESS                   0x00000001
#define	AR_PHY_RTT_SW_RTT_TABLE_ACCESS_S                 0x00000000
#define	AR_PHY_RTT_SW_RTT_TABLE_WRITE                    0x00000002
#define	AR_PHY_RTT_SW_RTT_TABLE_WRITE_S                  0x00000001
#define	AR_PHY_RTT_SW_RTT_TABLE_ADDR                     0x0000001c
#define	AR_PHY_RTT_SW_RTT_TABLE_ADDR_S                   0x00000002
#define	AR_PHY_RTT_SW_RTT_TABLE_DATA                     0xfffffff0
#define	AR_PHY_RTT_SW_RTT_TABLE_DATA_S                   0x00000004
#define	AR_PHY_65NM_RXRF_GAINSTAGES_0                    0x00016008
#define	AR_PHY_65NM_RXRF_GAINSTAGES_1                    0x00016408
#define	AR_PHY_65NM_RXRF_GAINSTAGES_RX_OVERRIDE          0x80000000
#define	AR_PHY_65NM_RXRF_GAINSTAGES_RX_OVERRIDE_S        0x0000001f
#define	AR_PHY_65NM_RXRF_GAINSTAGES_LNAON_CALDC          0x00000002
#define	AR_PHY_65NM_RXRF_GAINSTAGES_LNAON_CALDC_S        0x00000001
#define	AR_PHY_65NM_RXRF_GAINSTAGES_LNA2G_GAIN_OVR       0x70000000
#define	AR_PHY_65NM_RXRF_GAINSTAGES_LNA2G_GAIN_OVR_S     0x0000001c
#define	AR_PHY_65NM_RXTX2_0                              0x00016104
#define	AR_PHY_65NM_RXTX2_1                              0x00016504
#define	AR_PHY_65NM_RXTX2_RXON_OVR                       0x00001000
#define	AR_PHY_65NM_RXTX2_RXON_OVR_S                     0x0000000c
#define	AR_PHY_65NM_RXTX2_RXON                           0x00000800
#define	AR_PHY_65NM_RXTX2_RXON_S                         0x0000000b
#define	AR_PHY_65NM_RXRF_AGC_0                           0x0001600c
#define	AR_PHY_65NM_RXRF_AGC_1                           0x0001640c
#define	AR_PHY_65NM_RXRF_AGC_AGC_OVERRIDE                0x80000000
#define	AR_PHY_65NM_RXRF_AGC_AGC_OVERRIDE_S              0x0000001f
#define	AR_PHY_65NM_RXRF_AGC_AGC_ON_OVR                  0x40000000
#define	AR_PHY_65NM_RXRF_AGC_AGC_ON_OVR_S                0x0000001e
#define	AR_PHY_65NM_RXRF_AGC_AGC_CAL_OVR                 0x20000000
#define	AR_PHY_65NM_RXRF_AGC_AGC_CAL_OVR_S               0x0000001d
#define	AR_PHY_65NM_RXRF_AGC_AGC2G_DBDAC_OVR             0x1e000000
#define	AR_PHY_65NM_RXRF_AGC_AGC2G_DBDAC_OVR_S           0x00000019
#define	AR_PHY_65NM_RXRF_AGC_AGC2G_CALDAC_OVR            0x01f80000
#define	AR_PHY_65NM_RXRF_AGC_AGC2G_CALDAC_OVR_S          0x00000013
/* 6b-13: the 5 GHz fields of the peak-detect cal (ar9003_phy.h) */
#define	AR_PHY_65NM_RXRF_GAINSTAGES_LNA5G_GAIN_OVR       0x03800000
#define	AR_PHY_65NM_RXRF_GAINSTAGES_LNA5G_GAIN_OVR_S     23
#define	AR_PHY_65NM_RXRF_AGC_AGC5G_DBDAC_OVR             0x00078000
#define	AR_PHY_65NM_RXRF_AGC_AGC5G_DBDAC_OVR_S           15
#define	AR_PHY_65NM_RXRF_AGC_AGC5G_CALDAC_OVR            0x00007e00
#define	AR_PHY_65NM_RXRF_AGC_AGC5G_CALDAC_OVR_S          9
#define	AR_PHY_65NM_RXRF_AGC_AGC_OUT                     0x00000004
#define	AR_PHY_65NM_RXRF_AGC_AGC_OUT_S                   0x00000002
#define	AR_PHY_CCA_0                                     0x00009e1c
#define	AR_PHY_CCA_1                                     0x0000ae1c
#define	AR_PHY_WATCHDOG_CTL_1                            0x0000a7c4
#define	AR_PHY_WATCHDOG_CTL_2                            0x0000a7c8
#define	AR_PHY_WATCHDOG_CNTL2_MASK                       0xfffffff9
#define	AR_PHY_WATCHDOG_IRQ_ENABLE                       0x00000004
#define	AR_PHY_WATCHDOG_RST_ENABLE                       0x00000002
#define	AR_PHY_WATCHDOG_NON_IDLE_ENABLE                  0x00000001
#define	AR_PHY_WATCHDOG_IDLE_MASK                        0xffff0000
#define	AR_PHY_WATCHDOG_NON_IDLE_MASK                    0x0000fffc
#define	AR_CFG_LED                                       0x00001f04
#define	AR_CFG_LED_ASSOC_CTL                             0x00000c00
#define	AR_CFG_LED_MODE_SEL                              0x00000380
#define	AR_CFG_LED_BLINK_THRESH_SEL                      0x00000070
#define	AR_CFG_LED_BLINK_SLOW                            0x00000008
#define	AR_CFG_SCLK_32KHZ                                0x00000003
#define	AR_OBS                                           0x00004088
#define	AR_PHY_CL_TAB_0                                  0x0000a300
#define	AR_PHY_CL_TAB_1                                  0x0000b300
#define	AR_GPIO_OE_OUT_DRV_NO                            0x00000000
#define	AR_STA_ID1_PRESERVE_SEQNUM                       0x20000000
#define	AR_PHY_CCA_NOM_VAL_9462_2GHZ                     (-127)
#define	AR_PHY_CCA_MIN_GOOD_VAL_9462_2GHZ                (-127)
#define	AR_PHY_CCA_MAX_GOOD_VAL_9300_2GHZ                (-60)
/* 6b-13: ar9003_hw_set_nf_limits() 5 GHz for AR9462 */
#define	AR_PHY_CCA_NOM_VAL_9462_5GHZ                     (-127)
#define	AR_PHY_CCA_MIN_GOOD_VAL_9462_5GHZ                (-127)
#define	AR_PHY_CCA_MAX_GOOD_VAL_9300_5GHZ                (-60)

/* Stage 4a: RX status bits, RX/DMA, MAC-side reset (same method; mac.h and ar9003_mac.h defines) */
#define	AR_RxRSSIAnt00                                   0x000000ff
#define	AR_RxRSSIAnt00_S                                 0x00000000
#define	AR_RxRSSIAnt01                                   0x0000ff00
#define	AR_RxRSSIAnt01_S                                 0x00000008
#define	AR_RxRate                                        0xff000000
#define	AR_RxRate_S                                      0x00000018
#define	AR_DataLen                                       0x00000fff
#define	AR_RxMore                                        0x00001000
#define	AR_RxRSSICombined                                0xff000000
#define	AR_RxRSSICombined_S                              0x00000018
#define	AR_RxDone                                        0x00000001
#define	AR_RxFrameOK                                     0x00000002
#define	AR_CRCErr                                        0x00000004
#define	AR_PHYErr                                        0x00000010
#define	AR_PHYErrCode                                    0x0000ff00
#define	AR_PHYErrCode_S                                  0x00000008
#define	AR_DescId                                        0xffff0000
#define	AR_DescId_S                                      0x00000010
#define	AR_CtrlStat                                      0x00004000
#define	AR_TxRxDesc                                      0x00008000
#define	AR_HP_RXDP                                       0x00000074
#define	AR_LP_RXDP                                       0x00000078
#define	AR_DATABUF_SIZE                                  0x00000060
#define	AR_DATABUF_SIZE_MASK                             0x00000fff
#define	AR_RX_FILTER                                     0x0000803c
#define	AR_PHY_ERR                                       0x0000810c
#define	AR_RXCFG                                         0x00000034
#define	AR_RXCFG_ZLFDMA                                  0x00000010
#define	AR_RXCFG_DMASZ_128B                              0x00000005
#define	AR_RXCFG_DMASZ_MASK                              0x00000007
#define	AR_TXCFG                                         0x00000030
#define	AR_TXCFG_DMASZ_128B                              0x00000005
#define	AR_TXCFG_DMASZ_MASK                              0x00000007
#define	AR_RXFIFO_CFG                                    0x00008114
#define	AR_RXBP_THRESH                                   0x00000018
#define	AR_RXBP_THRESH_HP                                0x0000000f
#define	AR_RXBP_THRESH_HP_S                              0x00000000
#define	AR_RXBP_THRESH_LP                                0x00003f00
#define	AR_RXBP_THRESH_LP_S                              0x00000008
#define	AR_PCU_TXBUF_CTRL                                0x00008340
#define	AR_PCU_TXBUF_CTRL_USABLE_SIZE                    0x00000700
#define	AR_MCAST_FIL0                                    0x00008040
#define	AR_MCAST_FIL1                                    0x00008044
#define	AR_CR_RXD                                        0x00000020
#define	AR_MACMISC                                       0x00000058
#define	AR_MACMISC_DMA_OBS_LINE_8                        0x00000008
#define	AR_MACMISC_DMA_OBS_S                             0x00000005
#define	AR_MACMISC_MISC_OBS_BUS_1                        0x00000001
#define	AR_MACMISC_MISC_OBS_BUS_MSB_S                    0x0000000f
#define	AR_DMADBG_7                                      0x000000fc
#define	AR_FILT_OFDM                                     0x00008124
#define	AR_FILT_CCK                                      0x00008128
#define	AR_MIBC                                          0x00000040
#define	AR_MIBC_COW                                      0x00000001
#define	AR_MIBC_FMC                                      0x00000002
#define	AR_MIBC_CMC                                      0x00000004
#define	AR_MIBC_MCS                                      0x00000008
#define	AR_PHY_ERR_MASK_1                                0x00008130
#define	AR_PHY_ERR_MASK_2                                0x00008138
#define	AR_PHY_ERR_OFDM_TIMING                           0x00020000
#define	AR_PHY_ERR_CCK_TIMING                            0x02000000
#define	AR_RTS_OK                                        0x00008088
#define	AR_RTS_FAIL                                      0x0000808c
#define	AR_ACK_FAIL                                      0x00008090
#define	AR_FCS_FAIL                                      0x00008094
#define	AR_BEACON_CNT                                    0x00008098
#define	AR_DQCUMASK_0                                    0x00001000
#define	AR_NUM_DCU                                       0x0000000a
#define	AR_IMR                                           0x000000a0
#define	AR_IMR_S2                                        0x000000ac
#define	AR_IMR_S2_GTT                                    0x00800000
#define	AR_IMR_TXERR                                     0x00000100
#define	AR_IMR_TXURN                                     0x00000800
#define	AR_IMR_RXERR                                     0x00000004
#define	AR_IMR_RXORN                                     0x00000020
#define	AR_IMR_BCNMISC                                   0x00800000
#define	AR_IMR_RXOK_HP                                   0x00000001
#define	AR_IMR_RXINTM                                    0x80000000
#define	AR_IMR_RXMINTR                                   0x01000000
#define	AR_IMR_TXOK                                      0x00000040
#define	AR_IER                                           0x00000024
#define	AR_INTR_SYNC_DEFAULT                             0x00023f60
#define	AR_INTR_SYNC_MASK                                0x00004034
#define	AR_INTR_ASYNC_ENABLE                             0x0000403c
#define	AR_INTR_PRIO_ASYNC_ENABLE                        0x000040d4
#define	AR_INTR_PRIO_ASYNC_MASK                          0x000040c8
#define	AR_INTR_PRIO_SYNC_ENABLE                         0x000040c4
#define	AR_INTR_PRIO_SYNC_MASK                           0x000040cc
#define	AR_MIC_QOS_CONTROL                               0x00008118
#define	AR_MIC_QOS_SELECT                                0x0000811c
#define	AR_QOS_NO_ACK                                    0x00008108
#define	AR_QOS_NO_ACK_TWO_BIT                            0x0000000f
#define	AR_QOS_NO_ACK_TWO_BIT_S                          0x00000000
#define	AR_QOS_NO_ACK_BIT_OFF                            0x00000070
#define	AR_QOS_NO_ACK_BIT_OFF_S                          0x00000004
#define	AR_QOS_NO_ACK_BYTE_OFF                           0x00000180
#define	AR_QOS_NO_ACK_BYTE_OFF_S                         0x00000007
#define	AR_TXOP_X                                        0x000081ec
#define	AR_TXOP_X_VAL                                    0x000000ff
#define	AR_TXOP_0_3                                      0x000081f0
#define	AR_TXOP_4_7                                      0x000081f4
#define	AR_TXOP_8_11                                     0x000081f8
#define	AR_TXOP_12_15                                    0x000081fc
#define	AR_PCU_MISC                                      0x00008120
#define	AR_PCU_MIC_NEW_LOC_ENA                           0x00000004
#define	AR_PCU_ALWAYS_PERFORM_KEYSEARCH                  0x10000000
#define	AR_D_GBL_IFS_EIFS                                0x000010b0
#define	AR_D_GBL_IFS_SIFS                                0x00001030
#define	AR_D_GBL_IFS_SLOT                                0x00001070
#define	AR_USEC                                          0x0000801c
#define	AR_USEC_USEC                                     0x0000007f
#define	AR_USEC_TX_LAT                                   0x007fc000
#define	AR_USEC_TX_LAT_S                                 0x0000000e
#define	AR_USEC_RX_LAT                                   0x1f800000
#define	AR_USEC_RX_LAT_S                                 0x00000017
#define	AR_TIME_OUT                                      0x00008014
#define	AR_TIME_OUT_ACK                                  0x00003fff
#define	AR_TIME_OUT_ACK_S                                0x00000000
#define	AR_TIME_OUT_CTS                                  0x3fff0000
#define	AR_TIME_OUT_CTS_S                                0x00000010
#define	AR_RIMT                                          0x0000002c
#define	AR_RIMT_LAST                                     0x0000ffff
#define	AR_RIMT_LAST_S                                   0x00000000
#define	AR_RIMT_FIRST                                    0xffff0000
#define	AR_RIMT_FIRST_S                                  0x00000010

/*
 * Offsets into the 1088-byte struct ar9300_eeprom image and into one
 * struct ar9300_modal_eep_header (GENERATED with offsetof() from ath9k
 * ar9003_eeprom.h).
 */
#define	EEP_BASE                           28	/* baseEepHeader */
#define	EEP_FEATURE_ENABLE                 42	/* baseEepHeader.featureEnable */
#define	EEP_MISC_CONFIG                    43	/* baseEepHeader.miscConfiguration */
#define	EEP_TUNING_CAPS                    40	/* baseEepHeader.params_for_tuning_caps */
#define	EEP_SWREG                          49	/* baseEepHeader.swreg */
#define	EEP_MODAL_2G                       53	/* modalHeader2G */
#define	EEP_MODAL_5G                      418	/* modalHeader5G */
#define	EEP_BASE_EXT1_MISC_ENABLE         127	/* base_ext1.misc_enable */
/* 6b-13: base_ext2 at 489 (0x1e9, ar9003_eeprom.h struct order) */
#define	EEP_BASE_EXT2_XATTEN1_DB_LOW      491	/* base_ext2.xatten1DBLow */
#define	EEP_BASE_EXT2_XATTEN1_MARGIN_LOW  494	/* base_ext2.xatten1MarginLow */
#define	EEP_BASE_EXT2_XATTEN1_DB_HIGH     497	/* base_ext2.xatten1DBHigh */
#define	EEP_BASE_EXT2_XATTEN1_MARGIN_HIGH 500	/* base_ext2.xatten1MarginHigh */
#define	MOD_ANT_CTRL_COMMON                 0	/* modal.antCtrlCommon */
#define	MOD_ANT_CTRL_COMMON2                4	/* modal.antCtrlCommon2 */
#define	MOD_ANT_CTRL_CHAIN                  8	/* modal.antCtrlChain */
#define	MOD_XATTEN1_DB                     14	/* modal.xatten1DB */
#define	MOD_XATTEN1_MARGIN                 17	/* modal.xatten1Margin */
#define	MOD_SPUR_CHANS                     22	/* modal.spurChans */
#define	MOD_NF_THRESH_CH                   27	/* modal.noiseFloorThreshCh */
#define	MOD_XPA_BIAS_LVL                   42	/* modal.xpaBiasLvl */
#define	MOD_TX_END_TO_XPA_OFF              49	/* modal.txEndToXpaOff */
#define	MOD_SWITCHCOMSPDT                  61	/* modal.switchcomspdt */
#define	MOD_SIZE                           71

/* stage 4b-1: interrupts (reg.h, ar9003_phy.h; (ah) variants for AR9462 2.0) */
#define	AR_INTR_ASYNC_CAUSE                             0x00004038
#define	AR_INTR_ASYNC_MASK                              0x00004030
#define	AR_INTR_SYNC_CAUSE_CLR                          0x00004028
#define	AR_INTR_MAC_IRQ                                  0x00000002
#define	AR_INTR_SPURIOUS                                 0xffffffff
#define	AR_INTR_ASYNC_MASK_MCI                           0x00000080
#define	AR_INTR_SYNC_HOST1_FATAL                         0x00000020
#define	AR_INTR_SYNC_HOST1_PERR                          0x00000040
#define	AR_ISR_RAC                                       0x000000c0
#define	AR_ISR_S2                                        0x0000008c
#define	AR_ISR_HP_RXOK                                   0x00000001
#define	AR_ISR_LP_RXOK                                   0x00000002
#define	AR_ISR_RXERR                                     0x00000004
#define	AR_ISR_RXEOL                                     0x00000010
#define	AR_ISR_RXORN                                     0x00000020
#define	AR_ISR_RXMINTR                                   0x01000000
#define	AR_ISR_RXINTM                                    0x80000000
#define	AR_ISR_BCNMISC                                   0x00800000
#define	AR_ISR_S2_BB_WATCHDOG                            0x00010000
#define	AR_IMR_RXEOL                                     0x00000010
#define	AR_IMR_S2_BB_WATCHDOG                            0x00010000
#define	AR_IMR_S2_TIM                                    0x01000000
#define	AR_IMR_S2_DTIM                                   0x20000000
#define	AR_IMR_S2_DTIMSYNC                               0x04000000
#define	AR_IMR_S2_CABEND                                 0x02000000
#define	AR_IMR_S2_CABTO                                  0x10000000
#define	AR_IMR_S2_TSFOOR                                 0x40000000
#define	AR_IMR_S2_CST                                    0x00400000
#define	AR_IMR_RXOK_LP                                   0x00000002
#define	AR_IER_ENABLE                                    0x00000001
#define	AR_PHY_WATCHDOG_STATUS                           0x0000a7c0
#define	AR_PHY_WATCHDOG_STATUS_CLR                       0x00000008
#define	AR_PHY_WATCHDOG_INFO                             0x00000007
#define	AR_PHY_WATCHDOG_RX_OFDM_SM                       0x00000f00
#define	AR_PHY_WATCHDOG_RX_CCK_SM                        0x0000f000
#define	AR_PHY_WATCHDOG_TX_OFDM_SM                       0x000f0000
#define	AR_PHY_WATCHDOG_TX_CCK_SM                        0x00f00000
#define	AR_PHY_WATCHDOG_AGC_SM                           0x0f000000
#define	AR_PHY_WATCHDOG_SRCH_SM                          0xf0000000

/* stage 4b-1: ath9k enum ath9k_int (hw.h), the software interrupt mask */
#define	ATH9K_INT_RXHP                                   0x00000001
#define	ATH9K_INT_RXLP                                   0x00000002
#define	ATH9K_INT_RXEOL                                  0x00000010
#define	ATH9K_INT_RXORN                                  0x00000020
#define	ATH9K_INT_TX                                     0x00000040
#define	ATH9K_INT_MCI                                    0x00000200
#define	ATH9K_INT_BB_WATCHDOG                            0x00000400
#define	ATH9K_INT_GENTIMER                               0x08000000
#define	ATH9K_INT_CST                                    0x10000000
#define	ATH9K_INT_GTT                                    0x20000000
#define	ATH9K_INT_FATAL                                  0x40000000
#define	ATH9K_INT_GLOBAL                                 0x80000000
#define	ATH9K_INT_COMMON                                 0x0105d8ba

#endif	/* _ATHN_REG_H */

/* Stage 5a: per-rate TX power registers (ar9003_phy.h) */
#define	AR_PHY_POWER_TX_RATE1	0xa3c0	/* ... RATE12 0xa3ec */
#define	AR_Q_TXD		0x0880	/* TX disable, one bit per queue */
#define	AR_Q_TXD_M		0x000003ff
