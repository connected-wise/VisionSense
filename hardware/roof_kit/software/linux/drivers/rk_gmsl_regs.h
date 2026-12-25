/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Registers of the MAX96724 and of the serializers in the cameras.
 *
 * Sources:
 *  [M] mainline Linux v7.4, drivers/media/i2c/maxim-serdes/max96724.c and
 *      max96717.c (GPL-2.0): addresses and bit fields
 *  [N] linux-nv-oot, drivers/media/i2c/hawk_owl_mode_tbls.h (GPL-2.0): frame
 *      sync from an outside pin, written there for the MAX96712
 *  [X] linux-nv-oot, drivers/media/i2c/max9295.c (GPL-2.0)
 *
 * None of these values ran on RK-CAM4. The maker's user guide was not at hand.
 */
#ifndef RK_GMSL_REGS_H
#define RK_GMSL_REGS_H

/* MAX96724 */
#define DES_REG0		0x0000	/* [M] not zero when awake */
#define DES_CC_PORT		0x0003	/* [M] 2 bits per link: control channel */
#define   DES_CC_PORT0		0x2	/*     link listens to our I2C port */
#define   DES_CC_NONE		0x3	/*     link is cut off */
#define DES_LINK_EN		0x0006	/* [M] [3:0] */
#define DES_RATE(l)		(0x0010 + (l) / 2)	/* [M] 4 bits per link */
#define   DES_RATE_3G		0x1
#define   DES_RATE_6G		0x2
#define DES_PWR1		0x0013	/* [M] */
#define   DES_RESET_ALL		0x40
#define DES_ONESHOT		0x0018	/* [M] [3:0] restart one link */
#define DES_LOCK(l)		((l) ? 0x000a + (l) - 1 : 0x001a) /* [M] */
#define   DES_LOCKED		0x08
#define DES_PIPE_SEL(p)		(0x00f0 + (p) / 2)	/* [M] link << 2 | stream */
#define DES_PIPE_EN		0x00f4	/* [M] [3:0] pipes */
#define   DES_PIPE_ANY_STREAM	0x10
#define DES_VIDEO(p)		(0x01dc + (p) * 0x20)	/* [M] */
#define   DES_VIDEO_LOCK	0x01
#define DES_MFP2_A		0x0306	/* [N] pin MFP2 forwards to link A */
#define DES_MFP2_B		0x033d	/* [N] same pin, links B, C, D */
#define DES_MFP2_C		0x0374
#define DES_MFP2_D		0x03aa
#define DES_CSI_OUT		0x040b	/* [M] */
#define   DES_CSI_OUT_EN	0x02
#define DES_DPLL(x)		(0x0415 + (x) * 3)	/* [M] 100 Mbit/s steps */
#define   DES_DPLL_EN		0x20
#define DES_FSYNC_MODE		0x04a0	/* [N] */
#define   DES_FSYNC_EXTERNAL	0x08
#define DES_FSYNC_LINKS		0x04af	/* [N] */
#define DES_PHY0		0x08a0	/* [M] [4:0] */
#define   DES_PHY_2X4		0x04
#define DES_PHY2		0x08a2	/* [M] [7:4] PHY on */
#define   DES_PHY_ON(x)		((x) == 1 ? 0x30 : 0xc0)
#define DES_LANE_MAP(x)		(0x08a3 + (x) / 2)	/* [M] */
#define DES_LANE_POL(x)		(0x08a5 + (x) / 2)	/* [M] */
#define DES_CTRL_SEL		0x08ca	/* [M] 2 bits per pipe: controller */
#define DES_CSI_COUNT(x)	(0x08d0 + (x) / 2)	/* [M] 4 bits each */
#define DES_DESKEW_INIT(x)	(0x0903 + (x) * 0x40)	/* [M] */
#define DES_DESKEW_PER(x)	(0x0904 + (x) * 0x40)	/* [M] */
#define DES_LANES(x)		(0x090a + (x) * 0x40)	/* [M] [7:6] count - 1 */
#define   DES_CPHY		0x20
#define DES_MAP_EN(p)		(0x090b + (p) * 0x40)	/* [M] */
#define DES_MAP_SRC(p, i)	(0x090d + (p) * 0x40 + (i) * 2)	/* [M] vc << 6 | dt */
#define DES_MAP_DST(p, i)	(0x090e + (p) * 0x40 + (i) * 2)	/* [M] */
#define DES_MAP_PHY(p)		(0x092d + (p) * 0x40)	/* [M] 2 bits per map */
#define DES_TUNNEL(p)		(0x0936 + (p) * 0x40)	/* [M] bit 0 */
#define DES_TUNNEL_AUTO(p)	(0x0939 + (p) * 0x40)	/* [M] bit 6: no detection */
#define DES_DPLL_RUN(x)		(0x1c00 + (x) * 0x100)	/* [M] bit 0 */

/* Serializers. Same addresses in the MAX96717F [M] and the MAX9295 [X]. */
#define SER_DEV_ADDR		0x0000	/* [X] 7 bit address << 1 */
#define SER_VIDEO_EN		0x0002	/* [M] bit 4 + pipe */
#define SER_ALIAS_SRC(i)	(0x0042 + (i) * 2)	/* [M] address << 1 */
#define SER_ALIAS_DST(i)	(0x0043 + (i) * 2)	/* [M] */
#define SER_GPIO_A(n)		(0x02be + (n) * 3)	/* [M] */
#define   SER_GPIO_OUT_DIS	0x01
#define   SER_GPIO_TX_EN	0x02
#define   SER_GPIO_RX_EN	0x04
#define SER_GPIO_C(n)		(0x02c0 + (n) * 3)	/* [M] [4:0] receive ID */
#define SER_FRONT0		0x0308	/* [M] */
#define SER_START_PIPE		0x0311	/* [M] bit pipe + 4: port B */
#define SER_DATA_TYPE(p)	(0x0314 + (p) * 2)	/* [M] bit 6: filter on */
#define SER_TUNNEL		0x0383	/* [M] MAX96717F, bit 7 */

/* The MAX96717F has pipe 2 on input port 1 only [M]. */
#define SER_PIPE		2
#define SER_PORT		1

#define CSI_DT_FS		0x00
#define CSI_DT_FE		0x01

/*
 * Not set, because the value is only in the maker's document:
 *  - delay compensation of the trigger: serializer 0x0031 and bit 5 of
 *    DES_MFP2_A must match. Without it the delay to the camera is not fixed.
 *  - error counters of the GMSL2 links in the MAX96724.
 */
#endif
