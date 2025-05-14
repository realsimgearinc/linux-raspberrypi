/*
 * rsg28-i2c.h
 *
 * RSG28 Mutlifunction Interface Driver
 *
 * Copyright (C) 2025, RealSimGear Inc
 *
 * Author: Christopher Collins <chris@realsimgear.com>
 */

#ifndef RSG28_I2C_H
#define RSG28_I2C_H

#include <linux/kernel.h>
#include <linux/device.h>
#include <linux/types.h>

/* structure of the messages exposed via the char device */

#pragma pack(push,1)
struct rsg28_event {
	u8 event_flags;
	s8 event_value;
};
#pragma pack(pop)

#define RSG28_EV_FL_VALID		(0x80u)
#define RSG28_EV_FL_SRC_MASK		(0x7Fu)

enum RSG28_EV_SRC {
	RSG28_EV_BUTTON = 1,
	RSG28_EV_OUTER_ENC = 2,
	RSG28_EV_INNER_ENC = 3,
};

/* opaque in this context. */
struct rsg28_i2c_data;

/** given a device, get the corresponding rsg28_i2c_data (for calls into the rsg28 functions).  Increments the
 * device reference count if successful.
 *
 * @return a valid rsg28_i2c_data pointer if device points to a rsg28-i2c device, NULL otherwise.
 */
extern struct rsg28_i2c_data *get_rsg28_i2c_device(struct device *dev);

/** Perform a (blocking) DCS Transaction to the attached display panel
 *
 * @param rsg28 rsg28_i2c_data for the device to communicate with.
 * @param buf_start pointer to the start of the transaction buffer.
 * @param buf_len size of the transaction buffer.
 * @return number of bytes sent, or -errno on error.
 */
extern int rsg28_i2c_dcs_tx(struct rsg28_i2c_data *rsg28, const void *buf_start, unsigned buf_len);


/** set the reset line to the panel
 *
 * @param rsg28 rsg28_i2c_data for the device to communicate with
 * @param assert_reset true to assert /RST (pull low), false to deassert (pull high)
 * @return 0 if successful, -errno on error.
 */
extern int rsg28_i2c_set_panel_rst(struct rsg28_i2c_data *rsg28, bool assert_reset);

#endif //RSG28_I2C_H
