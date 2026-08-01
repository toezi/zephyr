/*
 * Copyright (c) 2026 David Schoegler
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT bosch_bmi270

#include "bmi270.h"

#include <errno.h>
#include <string.h>
#include <zephyr/drivers/sensor_data_types.h>
#include <zephyr/sys/byteorder.h>

struct bmi270_fifo_frame {
	uint8_t length;
	uint8_t accel_offset;
	uint8_t gyro_offset;
	uint8_t aux_offset;
};

uint64_t bmi270_sensor_time_correlate(struct bmi270_time_correlation *correlation,
				      uint32_t sensor_time, uint64_t system_time_ns)
{
	if (correlation->valid && sensor_time < correlation->last_sensor_time &&
	    correlation->last_sensor_time - sensor_time > BIT(23)) {
		correlation->epoch += BIT64(24);
	}
	correlation->last_sensor_time = sensor_time;
	uint64_t extended = correlation->epoch + sensor_time;

	if (!correlation->valid) {
		correlation->sensor_anchor = extended;
		correlation->system_anchor_ns = system_time_ns;
		correlation->valid = true;
	}
	return correlation->system_anchor_ns +
	       ((extended - correlation->sensor_anchor) * UINT64_C(78125)) / 2U;
}

static int frame_info(uint8_t raw_header, struct bmi270_fifo_frame *frame)
{
	uint8_t header = raw_header & BMI270_FIFO_HEADER_MASK;

	memset(frame, 0, sizeof(*frame));
	switch (header) {
	case BMI270_FIFO_HEADER_ACC:
		*frame = (struct bmi270_fifo_frame){7U, 1U, 0U, 0U};
		break;
	case BMI270_FIFO_HEADER_GYR:
		*frame = (struct bmi270_fifo_frame){7U, 0U, 1U, 0U};
		break;
	case BMI270_FIFO_HEADER_GYR_ACC:
		*frame = (struct bmi270_fifo_frame){13U, 7U, 1U, 0U};
		break;
	case BMI270_FIFO_HEADER_AUX:
		*frame = (struct bmi270_fifo_frame){9U, 0U, 0U, 1U};
		break;
	case BMI270_FIFO_HEADER_AUX_ACC:
		*frame = (struct bmi270_fifo_frame){15U, 9U, 0U, 1U};
		break;
	case BMI270_FIFO_HEADER_AUX_GYR:
		*frame = (struct bmi270_fifo_frame){15U, 0U, 9U, 1U};
		break;
	case BMI270_FIFO_HEADER_ALL:
		*frame = (struct bmi270_fifo_frame){21U, 15U, 9U, 1U};
		break;
	case BMI270_FIFO_HEADER_SENSOR_TIME:
		frame->length = 4U;
		break;
	case BMI270_FIFO_HEADER_INPUT_CONFIG:
		frame->length = 2U;
		break;
	case BMI270_FIFO_HEADER_SKIP:
	case BMI270_FIFO_HEADER_SAMPLE_DROP:
		return -EOVERFLOW;
	case BMI270_FIFO_HEADER_EMPTY:
		frame->length = 1U;
		break;
	default:
		return -EBADMSG;
	}
	return 0;
}

int bmi270_fifo_validate(const uint8_t *fifo, size_t length, uint16_t *imu_count,
			 uint16_t *magn_count, uint32_t *sensor_time)
{
	size_t offset = 0U;

	if (fifo == NULL || imu_count == NULL || magn_count == NULL || sensor_time == NULL) {
		return -EINVAL;
	}
	*imu_count = 0U;
	*magn_count = 0U;
	*sensor_time = UINT32_MAX;
	while (offset < length) {
		struct bmi270_fifo_frame frame;
		int ret = frame_info(fifo[offset], &frame);

		if (ret < 0) {
			return ret;
		}
		if (offset + frame.length > length) {
			return -EMSGSIZE;
		}
		if ((fifo[offset] & BMI270_FIFO_HEADER_MASK) == BMI270_FIFO_HEADER_EMPTY) {
			break;
		}
		if (frame.accel_offset != 0U || frame.gyro_offset != 0U) {
			(*imu_count)++;
		}
		if (frame.aux_offset != 0U) {
			(*magn_count)++;
		}
		if ((fifo[offset] & BMI270_FIFO_HEADER_MASK) == BMI270_FIFO_HEADER_SENSOR_TIME) {
			*sensor_time = sys_get_le24(&fifo[offset + 1U]);
		}
		offset += frame.length;
	}
	return 0;
}

static bool channel_supported(enum sensor_channel channel)
{
	return channel == SENSOR_CHAN_ACCEL_XYZ || channel == SENSOR_CHAN_GYRO_XYZ ||
	       channel == SENSOR_CHAN_MAGN_XYZ;
}

static bool frame_has_channel(const struct bmi270_fifo_frame *frame, enum sensor_channel channel)
{
	switch (channel) {
	case SENSOR_CHAN_ACCEL_XYZ:
		return frame->accel_offset != 0U;
	case SENSOR_CHAN_GYRO_XYZ:
		return frame->gyro_offset != 0U;
	case SENSOR_CHAN_MAGN_XYZ:
		return frame->aux_offset != 0U;
	default:
		return false;
	}
}

static int bmi270_decoder_get_frame_count(const uint8_t *buffer, struct sensor_chan_spec chan_spec,
					  uint16_t *frame_count)
{
	const struct bmi270_stream_data *encoded = (const void *)buffer;
	size_t offset = 0U;

	if (chan_spec.chan_idx != 0U || !channel_supported(chan_spec.chan_type)) {
		return -EINVAL;
	}
	*frame_count = 0U;
	while (offset < encoded->header.fifo_byte_count) {
		struct bmi270_fifo_frame frame;
		int ret = frame_info(encoded->fifo[offset], &frame);

		if (ret < 0 || offset + frame.length > encoded->header.fifo_byte_count) {
			return ret < 0 ? ret : -EMSGSIZE;
		}
		if ((encoded->fifo[offset] & BMI270_FIFO_HEADER_MASK) == BMI270_FIFO_HEADER_EMPTY) {
			break;
		}
		if (frame_has_channel(&frame, chan_spec.chan_type)) {
			(*frame_count)++;
		}
		offset += frame.length;
	}
	return *frame_count == 0U ? -ENODATA : 0;
}

static int bmi270_decoder_get_size_info(struct sensor_chan_spec chan_spec, size_t *base_size,
					size_t *frame_size)
{
	if (chan_spec.chan_idx != 0U || !channel_supported(chan_spec.chan_type)) {
		return -ENOTSUP;
	}
	*base_size = sizeof(struct sensor_three_axis_data);
	*frame_size = sizeof(struct sensor_three_axis_sample_data);
	return 0;
}

static void decode_accel(const struct bmi270_stream_header *header, const uint8_t *raw,
			 q31_t values[3], int8_t shift)
{
	for (size_t axis = 0U; axis < 3U; ++axis) {
		int64_t sample = (int16_t)sys_get_le16(&raw[axis * 2U]);

		sample = sample * header->acc_range * (1LL << (31 - shift - 15));
		values[axis] = (q31_t)((sample * SENSOR_G) / 1000000LL);
	}
}

static void decode_gyro(const struct bmi270_stream_header *header, const uint8_t *raw,
			q31_t values[3], int8_t shift)
{
	for (size_t axis = 0U; axis < 3U; ++axis) {
		int64_t sample = (int16_t)sys_get_le16(&raw[axis * 2U]);

		sample = sample * header->gyr_range * (1LL << (31 - shift - 15));
		values[axis] = (q31_t)((sample * 3141593LL) / 180000000LL);
	}
}

static int decode_magn(const struct bmi270_stream_header *header, const uint8_t *raw,
		       q31_t values[3], int8_t shift)
{
	int32_t compensated[3];
	int ret = bmi270_bmm150_decode(&header->bmm150_trim, raw, compensated);

	if (ret < 0) {
		return ret;
	}
	for (size_t axis = 0U; axis < 3U; ++axis) {
		values[axis] =
			(q31_t)(((int64_t)compensated[axis] * 625LL * (1LL << (31 - shift))) /
				1000000LL);
	}
	return 0;
}

static int bmi270_decoder_decode(const uint8_t *buffer, struct sensor_chan_spec chan_spec,
				 uint32_t *fit, uint16_t max_count, void *data_out)
{
	const struct bmi270_stream_data *encoded = (const void *)buffer;
	struct sensor_three_axis_data *output = data_out;
	uint32_t offset = *fit;
	uint32_t motion_index = 0U;
	uint16_t count = 0U;
	int8_t shift;

	if (chan_spec.chan_idx != 0U || !channel_supported(chan_spec.chan_type) ||
	    max_count == 0U || offset > encoded->header.fifo_byte_count) {
		return -EINVAL;
	}
	/* Reconstruct the IMU sample index at the byte iterator. */
	for (uint32_t scan = 0U; scan < offset;) {
		struct bmi270_fifo_frame frame;
		int ret = frame_info(encoded->fifo[scan], &frame);

		if (ret < 0 || scan + frame.length > offset) {
			return ret < 0 ? ret : -EBADMSG;
		}
		if (frame.accel_offset != 0U || frame.gyro_offset != 0U) {
			motion_index++;
		}
		scan += frame.length;
	}
	shift = chan_spec.chan_type == SENSOR_CHAN_ACCEL_XYZ
			? 8
			: (chan_spec.chan_type == SENSOR_CHAN_GYRO_XYZ ? 6 : 5);
	output->header.base_timestamp_ns = encoded->header.base_timestamp_ns;
	output->header.reading_count = 0U;
	output->shift = shift;

	while (offset < encoded->header.fifo_byte_count && count < max_count) {
		struct bmi270_fifo_frame frame;
		uint8_t header_byte = encoded->fifo[offset] & BMI270_FIFO_HEADER_MASK;
		int ret = frame_info(encoded->fifo[offset], &frame);

		if (ret < 0 || offset + frame.length > encoded->header.fifo_byte_count) {
			return ret < 0 ? ret : -EMSGSIZE;
		}
		if (header_byte == BMI270_FIFO_HEADER_EMPTY) {
			offset = encoded->header.fifo_byte_count;
			break;
		}
		if (frame_has_channel(&frame, chan_spec.chan_type)) {
			const uint8_t *raw;

			switch (chan_spec.chan_type) {
			case SENSOR_CHAN_ACCEL_XYZ:
				raw = &encoded->fifo[offset + frame.accel_offset];
				decode_accel(&encoded->header, raw, output->readings[count].values,
					     shift);
				break;
			case SENSOR_CHAN_GYRO_XYZ:
				raw = &encoded->fifo[offset + frame.gyro_offset];
				decode_gyro(&encoded->header, raw, output->readings[count].values,
					    shift);
				break;
			case SENSOR_CHAN_MAGN_XYZ:
				raw = &encoded->fifo[offset + frame.aux_offset];
				ret = decode_magn(&encoded->header, raw,
						  output->readings[count].values, shift);
				if (ret < 0) {
					return ret;
				}
				break;
			default:
				return -EINVAL;
			}
			output->readings[count].timestamp_delta =
				motion_index * BMI270_FIFO_IMU_PERIOD_NS;
			count++;
		}
		if (frame.accel_offset != 0U || frame.gyro_offset != 0U) {
			motion_index++;
		}
		offset += frame.length;
	}
	*fit = offset;
	output->header.reading_count = count;
	return count == 0U ? -ENODATA : count;
}

static bool bmi270_decoder_has_trigger(const uint8_t *buffer, enum sensor_trigger_type trigger)
{
	const struct bmi270_stream_data *encoded = (const void *)buffer;

	return (trigger == SENSOR_TRIG_FIFO_WATERMARK &&
		(encoded->header.flags & BMI270_STREAM_FLAG_FIFO_WATERMARK) != 0U) ||
	       (trigger == SENSOR_TRIG_FIFO_FULL &&
		(encoded->header.flags & BMI270_STREAM_FLAG_FIFO_FULL) != 0U);
}

SENSOR_DECODER_API_DT_DEFINE() = {
	.get_frame_count = bmi270_decoder_get_frame_count,
	.get_size_info = bmi270_decoder_get_size_info,
	.decode = bmi270_decoder_decode,
	.has_trigger = bmi270_decoder_has_trigger,
};

int bmi270_get_decoder(const struct device *dev, const struct sensor_decoder_api **decoder)
{
	ARG_UNUSED(dev);
	*decoder = &SENSOR_DECODER_NAME();
	return 0;
}
