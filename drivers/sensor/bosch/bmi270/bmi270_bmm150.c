/*
 * Copyright (c) 2026 David Schoegler
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "bmi270.h"

#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>

#define BMM150_REG_CHIP_ID    0x40
#define BMM150_CHIP_ID        0x32
#define BMM150_REG_DATA       0x42
#define BMM150_REG_POWER      0x4B
#define BMM150_REG_OPMODE_ODR 0x4C
#define BMM150_REG_REP_XY     0x51
#define BMM150_REG_REP_Z      0x52
#define BMM150_REG_TRIM_START 0x5D
#define BMM150_TRIM_LENGTH    21
#define BMM150_XY_OVERFLOW    (-4096)
#define BMM150_Z_OVERFLOW     (-16384)

static int bmm150_odr_register(uint8_t odr, uint8_t *reg)
{
	switch (odr) {
	case 2:
		*reg = 1;
		break;
	case 6:
		*reg = 2;
		break;
	case 8:
		*reg = 3;
		break;
	case 10:
		*reg = 0;
		break;
	case 15:
		*reg = 4;
		break;
	case 20:
		*reg = 5;
		break;
	case 25:
		*reg = 6;
		break;
	case 30:
		*reg = 7;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int aux_wait_ready(const struct device *dev)
{
	for (int attempt = 0; attempt < 20; ++attempt) {
		uint8_t status;
		int ret = bmi270_reg_read(dev, BMI270_REG_STATUS, &status, 1);

		if (ret < 0) {
			return ret;
		}
		if ((status & BMI270_STATUS_AUX_BUSY) == 0U) {
			return 0;
		}
		k_usleep(200);
	}

	return -ETIMEDOUT;
}

static int aux_read_byte(const struct device *dev, uint8_t reg, uint8_t *value)
{
	int ret = aux_wait_ready(dev);

	if (ret < 0) {
		return ret;
	}
	ret = bmi270_reg_write(dev, BMI270_REG_AUX_RD_ADDR, &reg, 1);
	if (ret < 0) {
		return ret;
	}
	k_usleep(1000);
	ret = aux_wait_ready(dev);
	if (ret < 0) {
		return ret;
	}
	return bmi270_reg_read(dev, BMI270_REG_AUX_X_LSB, value, 1);
}

static int aux_write_byte(const struct device *dev, uint8_t reg, uint8_t value)
{
	int ret = aux_wait_ready(dev);

	if (ret < 0) {
		return ret;
	}
	ret = bmi270_reg_write(dev, BMI270_REG_AUX_WR_ADDR, &reg, 1);
	if (ret < 0) {
		return ret;
	}
	ret = bmi270_reg_write(dev, BMI270_REG_AUX_WR_DATA, &value, 1);
	if (ret == 0) {
		k_usleep(1000);
	}
	return ret;
}

static int32_t compensate_xy(const struct bmi270_bmm150_trim *trim, int16_t xy, uint16_t rhall,
			     bool is_x)
{
	int8_t trim1;
	int8_t trim2;
	int16_t value;
	uint16_t prevalue;
	int32_t temp1;
	int32_t temp2;
	int32_t temp3;

	if (xy == BMM150_XY_OVERFLOW) {
		return INT32_MIN;
	}
	if (rhall == 0U) {
		rhall = trim->xyz1;
	}
	if (rhall == 0U) {
		return INT32_MIN;
	}

	trim1 = is_x ? trim->x1 : trim->y1;
	trim2 = is_x ? trim->x2 : trim->y2;
	prevalue = (uint16_t)(((int32_t)trim->xyz1 << 14) / rhall);
	value = (int16_t)(prevalue - UINT16_C(0x4000));
	temp1 = (int32_t)trim->xy2 * (((int32_t)value * value) >> 7);
	temp2 = (int32_t)value * ((int16_t)trim->xy1 << 7);
	temp3 = (((temp1 + temp2) >> 9) + INT32_C(0x100000)) * ((int16_t)trim2 + INT16_C(0xA0));
	temp3 >>= 12;

	return (int16_t)(((int32_t)xy * temp3) >> 13) + ((int16_t)trim1 * 8);
}

static int32_t compensate_z(const struct bmi270_bmm150_trim *trim, int16_t z, uint16_t rhall)
{
	int32_t temp1;
	int32_t temp2;
	int16_t temp3;
	int32_t denominator;

	if (z == BMM150_Z_OVERFLOW) {
		return INT32_MIN;
	}
	temp1 = (int32_t)(z - trim->z4) * 32768;
	temp2 = ((int32_t)trim->z3 * ((int16_t)rhall - (int16_t)trim->xyz1)) >> 2;
	temp3 = (int16_t)(((int32_t)trim->z1 * ((int16_t)rhall << 1) + BIT(15)) >> 16);
	denominator = trim->z2 + temp3;

	return denominator == 0 ? INT32_MIN : (temp1 - temp2) / denominator;
}

int bmi270_bmm150_decode(const struct bmi270_bmm150_trim *trim, const uint8_t raw[8],
			 int32_t sample[3])
{
	int16_t x = (int16_t)sys_get_le16(&raw[0]) >> 3;
	int16_t y = (int16_t)sys_get_le16(&raw[2]) >> 3;
	int16_t z = (int16_t)sys_get_le16(&raw[4]) >> 1;
	uint16_t rhall = sys_get_le16(&raw[6]) >> 2;

	sample[0] = compensate_xy(trim, x, rhall, true);
	sample[1] = compensate_xy(trim, y, rhall, false);
	sample[2] = compensate_z(trim, z, rhall);

	if (sample[0] == INT32_MIN || sample[1] == INT32_MIN || sample[2] == INT32_MIN) {
		return -ERANGE;
	}
	return 0;
}

int bmi270_bmm150_init(const struct device *dev)
{
	const struct bmi270_config *config = dev->config;
	struct bmi270_data *data = dev->data;
	uint8_t value;
	uint8_t trim[BMM150_TRIM_LENGTH];
	static const uint8_t preset_rep_xy[] = {1, 4, 7, 23};
	static const uint8_t preset_rep_z[] = {2, 14, 26, 82};
	int ret;

	if (!config->has_bmm150) {
		return 0;
	}

	ret = bmi270_reg_read(dev, BMI270_REG_IF_CONF, &value, 1);
	if (ret < 0) {
		return ret;
	}
	value |= BMI270_IF_CONF_AUX_EN;
	ret = bmi270_reg_write(dev, BMI270_REG_IF_CONF, &value, 1);
	if (ret < 0) {
		return ret;
	}

	ret = bmi270_reg_read(dev, BMI270_REG_PWR_CTRL, &value, 1);
	if (ret < 0) {
		return ret;
	}
	value |= BMI270_PWR_CTRL_AUX_EN;
	ret = bmi270_reg_write_with_delay(dev, BMI270_REG_PWR_CTRL, &value, 1,
					  BMI270_INTER_WRITE_DELAY_US);
	if (ret < 0) {
		return ret;
	}

	value = (uint8_t)(config->bmm150_address << 1);
	ret = bmi270_reg_write(dev, BMI270_REG_AUX_DEV_ID, &value, 1);
	if (ret < 0) {
		return ret;
	}
	value = BMI270_AUX_IF_MANUAL_EN | BMI270_AUX_IF_MANUAL_BURST_1 | BMI270_AUX_IF_AUTO_BURST_8;
	ret = bmi270_reg_write(dev, BMI270_REG_AUX_IF_CONF, &value, 1);
	if (ret < 0) {
		return ret;
	}

	ret = aux_write_byte(dev, BMM150_REG_POWER, 0x01);
	if (ret < 0) {
		return ret;
	}
	k_msleep(3);
	ret = aux_write_byte(dev, BMM150_REG_POWER, 0x83);
	if (ret < 0) {
		return ret;
	}
	k_msleep(3);
	ret = aux_read_byte(dev, BMM150_REG_CHIP_ID, &value);
	if (ret < 0 || value != BMM150_CHIP_ID) {
		return ret < 0 ? ret : -ENODEV;
	}

	for (size_t i = 0; i < sizeof(trim); ++i) {
		ret = aux_read_byte(dev, BMM150_REG_TRIM_START + (uint8_t)i, &trim[i]);
		if (ret < 0) {
			return ret;
		}
	}
	memcpy(&data->bmm150_trim, trim, sizeof(data->bmm150_trim));
	data->bmm150_trim.z4 = (int16_t)sys_le16_to_cpu((uint16_t)data->bmm150_trim.z4);
	data->bmm150_trim.z2 = (int16_t)sys_le16_to_cpu((uint16_t)data->bmm150_trim.z2);
	data->bmm150_trim.z1 = sys_le16_to_cpu(data->bmm150_trim.z1);
	data->bmm150_trim.xyz1 = sys_le16_to_cpu(data->bmm150_trim.xyz1);
	data->bmm150_trim.z3 = (int16_t)sys_le16_to_cpu((uint16_t)data->bmm150_trim.z3);
	if (data->bmm150_trim.xyz1 == 0U || data->bmm150_trim.z1 == 0U) {
		return -EINVAL;
	}

	ret = aux_write_byte(dev, BMM150_REG_REP_XY, preset_rep_xy[config->bmm150_preset]);
	if (ret < 0) {
		return ret;
	}
	ret = aux_write_byte(dev, BMM150_REG_REP_Z, preset_rep_z[config->bmm150_preset]);
	if (ret < 0) {
		return ret;
	}
	ret = bmm150_odr_register(config->bmm150_odr, &value);
	if (ret < 0) {
		return ret;
	}
	value <<= 3;
	ret = aux_write_byte(dev, BMM150_REG_OPMODE_ODR, value);
	if (ret < 0) {
		return ret;
	}

	value = BMM150_REG_DATA;
	ret = bmi270_reg_write(dev, BMI270_REG_AUX_RD_ADDR, &value, 1);
	if (ret < 0) {
		return ret;
	}
	value = BMI270_AUX_IF_AUTO_BURST_8;
	ret = bmi270_reg_write(dev, BMI270_REG_AUX_IF_CONF, &value, 1);
	if (ret < 0) {
		return ret;
	}
	value = BMI270_AUX_ODR_25_HZ;
	ret = bmi270_reg_write(dev, BMI270_REG_AUX_CONF, &value, 1);
	if (ret == 0) {
		data->bmm150_ready = true;
	}

	return ret;
}
