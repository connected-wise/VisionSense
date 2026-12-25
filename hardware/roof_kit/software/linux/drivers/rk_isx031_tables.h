/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Register sequences of the ISX031 camera module.
 *
 * EMPTY ON PURPOSE. The sequences are in the register document of the camera
 * maker, which was not at hand. No value here was guessed.
 *
 * What the document must give:
 *   rk_isx031_trigger   external trigger on, 30 Hz, edge and pulse width
 *   rk_isx031_start     frames on
 *   rk_isx031_stop      frames off
 * and the width of registers and values. The driver assumes 16 bit addresses
 * and 8 bit values.
 *
 * End every table with { RK_ISX031_END, 0 }. { RK_ISX031_WAIT_MS, n } waits.
 * Then set RK_ISX031_TABLES_FILLED to 1.
 *
 * With empty tables the driver uses the camera as it is after power-up. If the
 * module sends frames by itself, they arrive, but free running and not on the
 * trigger of RK-NAV.
 */
#ifndef RK_ISX031_TABLES_H
#define RK_ISX031_TABLES_H

#define RK_ISX031_TABLES_FILLED	0

#define RK_ISX031_END		0xffff
#define RK_ISX031_WAIT_MS	0xfffe

struct rk_isx031_reg {
	u16 addr;
	u8 val;
};

static const struct rk_isx031_reg rk_isx031_trigger[] = {
	{ RK_ISX031_END, 0 }
};

static const struct rk_isx031_reg rk_isx031_start[] = {
	{ RK_ISX031_END, 0 }
};

static const struct rk_isx031_reg rk_isx031_stop[] = {
	{ RK_ISX031_END, 0 }
};

#endif
