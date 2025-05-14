/*
 * rsg28-i2c-priv.h
 *
 * RSG28 Mutlifunction Interface Driver - Internals
 *
 * Copyright (C) 2025, RealSimGear Inc
 *
 * Author: Christopher Collins <chris@realsimgear.com>
 */

#ifndef RSG28_I2C_PRIV_H
#define RSG28_I2C_PRIV_H

#include <linux/types.h>

/* this is our slave address on I2c (in 7-bit form) */
#define RSG28_SLAVE_ADDR      (0x28u)

/* our public I2C definitions */
enum rsg28_twireg_cmds {
	/* CMD_STATUS (0):  Read.   Get status word from MCU
	 *
	 *  BIT(0)      - MIPI Operation in progress
	 *  BIT(1)      - Event Update Pending
	 */
	RSG28_CMD_STATUS = 0,

	/* enable the external interrupt line to indicate various things.  This one enables bits in the interrupt mask */
	RSG28_CMD_SET_INTERRUPT_MASK = 1,

	/* acknowledge the signalled interrupt (clear the flag).  same payload format as setting the mask. */
	RSG28_CMD_ACK_INTERRUPT = 2,

	/* set or unset the LCD reset line */
	RSG28_CMD_SET_LCD_RESET = 3,

	/* CMD_MIPI_WRITE (4): Write.
	 * <CMDLEN> <DATLEN> [ <cmd byte> ... ] [ <data0> ... ] up to 32 bytes total length.
	 *
	 * Once this I2C completes successfully, the MCU will immediately initiate a
	 * SPI transaction to the display controller with the given payload.
	 *
	 * Whilst the SPI transaction is taking place, the MCU can disengage from the
	 * TWI bus until the operation is complete.  If the MCU stays on bus,
	 * the status word must indicate MIPI_BUSY until the operation completes.
	 *
	 * If the MIPI interface is busy, the MCU can NAK the packet after the command
	 * byte.
	 *
	 * This lets the CM4 have full control over the display controller rather than
	 * having to replace the firmware later.
	*/
	RSG28_CMD_MIPI_WRITE = 4,

	/* CMD_READ_EVENT (5): Get the next input event from the device */
	RSG28_CMD_READ_EVENT = 5,

	/* CMD_CLEAR_EVENT (6): Clear the event queue (and report the current immediate state) */
	RSG28_CMD_CLEAR_EVENT = 6,

	/* not a valid command - placeholder for the last valid command. */
	RSG28_CMD_END
};

#define RSG28_STATUS_MIPI_COMPLETED    (0x01u)
#define RSG28_STATUS_EVENT_UPDATE      (0x02u)


#define RSG28_INTERRUPT_MASK_MIPI_INT	(0x01u)
#define RSG28_INTERRUPT_MASK_BUTTON_INT (0x02u)

#endif //RSG28_I2C_PRIV_H
