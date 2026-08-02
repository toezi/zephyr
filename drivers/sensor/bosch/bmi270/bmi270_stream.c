/*
 * Copyright (c) 2026 David Schoegler
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "bmi270.h"

#include <errno.h>
#include <string.h>
#include <zephyr/drivers/sensor_clock.h>
#include <zephyr/sys/byteorder.h>

enum bmi270_stream_state {
	BMI270_STREAM_OFF,
	BMI270_STREAM_ON,
	BMI270_STREAM_BUSY,
};

static void stream_complete(const struct device *dev, int result)
{
	struct bmi270_data *data = dev->data;
	struct rtio_iodev_sqe *iodev_sqe = data->stream_sqe;

	data->stream_sqe = NULL;
	if (iodev_sqe != NULL &&
	    (iodev_sqe->sqe.flags & RTIO_SQE_CANCELED) != 0U && result >= 0) {
		result = -ECANCELED;
	}
	atomic_set(&data->stream_state, result < 0 ? BMI270_STREAM_OFF : BMI270_STREAM_ON);
	if (result < 0) {
		const struct bmi270_config *config = dev->config;

		/* Terminal stop/error only; normal watermark completions keep EXTI armed. */
		(void)gpio_pin_interrupt_configure_dt(&config->int2, GPIO_INT_DISABLE);
	}
	if (iodev_sqe == NULL) {
		return;
	}
	if (result < 0) {
		rtio_iodev_sqe_err(iodev_sqe, result);
	} else {
		rtio_iodev_sqe_ok(iodev_sqe, 0);
	}
}

static uint64_t stream_base_timestamp(struct bmi270_data *data, uint32_t sensor_time,
				      bool has_sensor_time, uint16_t imu_count)
{
	uint64_t newest_ns = data->stream_timestamp_ns;

	if (has_sensor_time) {
		newest_ns = bmi270_sensor_time_correlate(&data->stream_time, sensor_time,
							 data->stream_timestamp_ns);
	}

	if (imu_count > 1U) {
		newest_ns -= (uint64_t)(imu_count - 1U) * BMI270_FIFO_IMU_PERIOD_NS;
	}
	return newest_ns;
}

static void stream_work_handler(struct k_work *work)
{
	struct bmi270_data *data = CONTAINER_OF(work, struct bmi270_data, stream_work);
	const struct device *dev = data->stream_dev;
	struct rtio_iodev_sqe *iodev_sqe = data->stream_sqe;
	struct bmi270_stream_data *encoded;
	uint8_t status[2];
	uint8_t fifo_len_raw[2];
	uint16_t fifo_len;
	uint16_t imu_count;
	uint16_t magn_count;
	uint32_t sensor_time = UINT32_MAX;
	uint32_t buf_len;
	int ret;

	if (iodev_sqe == NULL) {
		return;
	}
	if ((iodev_sqe->sqe.flags & RTIO_SQE_CANCELED) != 0U) {
		stream_complete(dev, -ECANCELED);
		return;
	}
	ret = bmi270_reg_read(dev, BMI270_REG_INT_STATUS_0, status, sizeof(status));
	if (ret < 0) {
		stream_complete(dev, ret);
		return;
	}
	if ((status[1] & BIT(0)) != 0U) {
		stream_complete(dev, -EOVERFLOW);
		return;
	}
	ret = bmi270_reg_read(dev, BMI270_REG_FIFO_LENGTH_0, fifo_len_raw, sizeof(fifo_len_raw));
	if (ret < 0) {
		stream_complete(dev, ret);
		return;
	}
	fifo_len = sys_get_le16(fifo_len_raw) & 0x3FFFU;
	if (fifo_len == 0U || fifo_len > CONFIG_BMI270_STREAM_FIFO_MAX_BYTES) {
		stream_complete(dev, fifo_len == 0U ? -ENODATA : -EOVERFLOW);
		return;
	}

	ret = rtio_sqe_rx_buf(iodev_sqe, sizeof(*encoded) + fifo_len, sizeof(*encoded) + fifo_len,
			      (uint8_t **)&encoded, &buf_len);
	if (ret < 0 || buf_len < sizeof(*encoded) + fifo_len) {
		stream_complete(dev, ret < 0 ? ret : -ENOMEM);
		return;
	}
	memset(&encoded->header, 0, sizeof(encoded->header));
	ret = bmi270_reg_read(dev, BMI270_REG_FIFO_DATA, encoded->fifo, fifo_len);
	if (ret < 0) {
		stream_complete(dev, ret);
		return;
	}
	ret = bmi270_fifo_validate(encoded->fifo, fifo_len, &imu_count, &magn_count, &sensor_time);
	if (ret < 0 || imu_count == 0U) {
		stream_complete(dev, ret < 0 ? ret : -EBADMSG);
		return;
	}

	encoded->header.fifo_byte_count = fifo_len;
	encoded->header.acc_range = data->acc_range;
	encoded->header.gyr_range = data->gyr_range;
	encoded->header.acc_odr = data->acc_odr;
	encoded->header.gyr_odr = data->gyr_odr;
	encoded->header.flags = BMI270_STREAM_FLAG_FIFO_WATERMARK;
	if (data->bmm150_ready && magn_count > 0U) {
		encoded->header.flags |= BMI270_STREAM_FLAG_HAS_BMM150;
		encoded->header.bmm150_trim = data->bmm150_trim;
	}
	encoded->header.base_timestamp_ns =
		stream_base_timestamp(data, sensor_time, sensor_time != UINT32_MAX, imu_count);
	stream_complete(dev, 0);
}

static void stream_gpio_callback(const struct device *port, struct gpio_callback *cb, uint32_t pins)
{
	struct bmi270_data *data = CONTAINER_OF(cb, struct bmi270_data, stream_gpio_cb);
	uint64_t cycles;

	ARG_UNUSED(port);
	ARG_UNUSED(pins);
	if (sensor_clock_get_cycles(&cycles) == 0) {
		data->stream_timestamp_ns = sensor_clock_cycles_to_ns(cycles);
	} else {
		data->stream_timestamp_ns = k_ticks_to_ns_floor64(k_uptime_ticks());
	}
	(void)k_work_submit(&data->stream_work);
}

static int stream_configure(const struct device *dev)
{
	uint16_t watermark = CONFIG_BMI270_STREAM_WATERMARK_FRAMES * 13U;
	uint8_t value[2] = {watermark & 0xFFU, watermark >> 8};
	int ret;

	/* Keep INT2 low while the FIFO is being reset and configured. */
	value[0] = 0U;
	ret = bmi270_reg_write(dev, BMI270_REG_INT_MAP_DATA, value, 1);
	if (ret < 0) {
		return ret;
	}

	value[0] = watermark & 0xFFU;
	value[1] = watermark >> 8;
	ret = bmi270_reg_write(dev, BMI270_REG_FIFO_WTM_0, value, sizeof(value));

	if (ret < 0) {
		return ret;
	}
	value[0] = BMI270_FIFO_CONFIG_TIME_EN;
	ret = bmi270_reg_write(dev, BMI270_REG_FIFO_CONFIG_0, value, 1);
	if (ret < 0) {
		return ret;
	}
	value[0] = BMI270_FIFO_CONFIG_HEADER_EN | BMI270_FIFO_CONFIG_ACC_EN |
		   BMI270_FIFO_CONFIG_GYR_EN;
	if (((const struct bmi270_config *)dev->config)->has_bmm150) {
		value[0] |= BMI270_FIFO_CONFIG_AUX_EN;
	}
	ret = bmi270_reg_write(dev, BMI270_REG_FIFO_CONFIG_1, value, 1);
	if (ret < 0) {
		return ret;
	}
	/* Use pulsed/non-latched FIFO interrupts so every watermark can create an edge. */
	value[0] = 0U;
	ret = bmi270_reg_write(dev, BMI270_REG_INT_LATCH, value, 1);
	if (ret < 0) {
		return ret;
	}
	value[0] = BMI270_INT_IO_CTRL_LVL | BMI270_INT_IO_CTRL_OUTPUT_EN;
	ret = bmi270_reg_write(dev, BMI270_REG_INT2_IO_CTRL, value, 1);
	if (ret < 0) {
		return ret;
	}

	/* Discard partial/stale frames before the first watermark interrupt. */
	value[0] = BMI270_CMD_FIFO_FLUSH;
	return bmi270_reg_write_with_delay(dev, BMI270_REG_CMD, value, 1,
					  BMI270_INTER_WRITE_DELAY_US);
}

void bmi270_submit(const struct device *dev, struct rtio_iodev_sqe *iodev_sqe)
{
	const struct sensor_read_config *read_config = iodev_sqe->sqe.iodev->data;
	const struct bmi270_config *config = dev->config;
	struct bmi270_data *data = dev->data;
	bool fifo_watermark = false;
	bool fifo_full = false;
	bool starting;
	int ret;

	if ((iodev_sqe->sqe.flags & RTIO_SQE_CANCELED) != 0U) {
		rtio_iodev_sqe_err(iodev_sqe, -ECANCELED);
		return;
	}

	if (!read_config->is_streaming || read_config->count == 0U || read_config->count > 2U) {
		rtio_iodev_sqe_err(iodev_sqe, -EINVAL);
		return;
	}
	for (size_t i = 0U; i < read_config->count; ++i) {
		const struct sensor_stream_trigger *trigger = &read_config->triggers[i];

		if (trigger->trigger == SENSOR_TRIG_FIFO_WATERMARK &&
		    trigger->opt == SENSOR_STREAM_DATA_INCLUDE && !fifo_watermark) {
			fifo_watermark = true;
		} else if (trigger->trigger == SENSOR_TRIG_FIFO_FULL &&
			   (trigger->opt == SENSOR_STREAM_DATA_NOP ||
			    trigger->opt == SENSOR_STREAM_DATA_INCLUDE) &&
			   !fifo_full) {
			fifo_full = true;
		} else {
			rtio_iodev_sqe_err(iodev_sqe, -EINVAL);
			return;
		}
	}
	if (!fifo_watermark && !fifo_full) {
		rtio_iodev_sqe_err(iodev_sqe, -EINVAL);
		return;
	}
	if (data->stream_sqe != NULL) {
		rtio_iodev_sqe_err(iodev_sqe, -EBUSY);
		return;
	}
	data->stream_sqe = iodev_sqe;
	starting = atomic_cas(&data->stream_state, BMI270_STREAM_OFF, BMI270_STREAM_ON);
	if (starting) {
		ret = stream_configure(dev);
		if (ret < 0) {
			stream_complete(dev, ret);
			return;
		}
		/* Arm EXTI once for the lifetime of this stream. */
		ret = gpio_pin_interrupt_configure_dt(&config->int2, GPIO_INT_EDGE_TO_ACTIVE);
		if (ret < 0) {
			stream_complete(dev, ret);
			return;
		}

		/* Map FIFO events only after INT2 is armed, so the first assertion is an edge. */
		uint8_t int_map = BMI270_INT_MAP_DATA_FWM_INT2 | BMI270_INT_MAP_DATA_FFULL_INT2;
		ret = bmi270_reg_write(dev, BMI270_REG_INT_MAP_DATA, &int_map, 1);
		if (ret < 0) {
			(void)gpio_pin_interrupt_configure_dt(&config->int2, GPIO_INT_DISABLE);
			stream_complete(dev, ret);
			return;
		}
	}
}

int bmi270_stream_stop(const struct device *dev)
{
	struct bmi270_data *data = dev->data;
	const struct bmi270_config *config = dev->config;
	struct k_work_sync sync;
	struct rtio_iodev_sqe *iodev_sqe;

	/* Prevent new GPIO callbacks and wait for an in-flight SPI/FIFO transfer. */
	(void)gpio_pin_interrupt_configure_dt(&config->int2, GPIO_INT_DISABLE);
	(void)k_work_cancel_sync(&data->stream_work, &sync);

	/* rtio_sqe_cancel() only sets a flag. Complete the active multishot SQE here
	 * so its consumer is woken and the SQE is released before the next start. */
	iodev_sqe = data->stream_sqe;
	if (iodev_sqe != NULL) {
		iodev_sqe->sqe.flags |= RTIO_SQE_CANCELED;
		stream_complete(dev, -ECANCELED);
	} else {
		atomic_set(&data->stream_state, BMI270_STREAM_OFF);
	}

	return 0;
}

int bmi270_stream_init(const struct device *dev)
{
	const struct bmi270_config *config = dev->config;
	struct bmi270_data *data = dev->data;
	int ret;

	if (!gpio_is_ready_dt(&config->int2)) {
		return -ENODEV;
	}
	ret = gpio_pin_configure_dt(&config->int2, GPIO_INPUT);
	if (ret < 0) {
		return ret;
	}
	ret = gpio_pin_interrupt_configure_dt(&config->int2, GPIO_INT_DISABLE);
	if (ret < 0) {
		return ret;
	}
	data->stream_dev = dev;
	atomic_set(&data->stream_state, BMI270_STREAM_OFF);
	k_work_init(&data->stream_work, stream_work_handler);
	gpio_init_callback(&data->stream_gpio_cb, stream_gpio_callback, BIT(config->int2.pin));
	return gpio_add_callback(config->int2.port, &data->stream_gpio_cb);
}
