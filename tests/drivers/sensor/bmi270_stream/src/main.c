#include <errno.h>
#include <string.h>

#include <zephyr/drivers/sensor_data_types.h>
#include <zephyr/ztest.h>

#include "bmi270.h"

int bmi270_get_decoder(const struct device *dev, const struct sensor_decoder_api **decoder);

int bmi270_reg_read(const struct device *dev, uint8_t reg, uint8_t *data, uint16_t length)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(reg);
	ARG_UNUSED(data);
	ARG_UNUSED(length);
	return -ENOSYS;
}

int bmi270_reg_write(const struct device *dev, uint8_t reg, const uint8_t *data, uint16_t length)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(reg);
	ARG_UNUSED(data);
	ARG_UNUSED(length);
	return -ENOSYS;
}

int bmi270_reg_write_with_delay(const struct device *dev, uint8_t reg, const uint8_t *data,
				uint16_t length, uint32_t delay_us)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(reg);
	ARG_UNUSED(data);
	ARG_UNUSED(length);
	ARG_UNUSED(delay_us);
	return -ENOSYS;
}

static size_t append_motion_frame(uint8_t *fifo, size_t offset, uint8_t header)
{
	const size_t length = header == BMI270_FIFO_HEADER_ALL ? 21U : 13U;

	fifo[offset] = header;
	memset(&fifo[offset + 1U], 0, length - 1U);
	return offset + length;
}

ZTEST(bmi270_stream, test_combined_frames_counts_and_timestamps)
{
	uint8_t storage[sizeof(struct bmi270_stream_header) + 64U] = {0};
	struct bmi270_stream_data *encoded = (void *)storage;
	const struct sensor_decoder_api *decoder;
	uint8_t decoded_storage[sizeof(struct sensor_three_axis_data) +
				sizeof(struct sensor_three_axis_sample_data)] = {0};
	struct sensor_three_axis_data *decoded = (void *)decoded_storage;
	uint16_t frame_count;
	uint32_t fit = 0U;
	size_t length = append_motion_frame(encoded->fifo, 0U, BMI270_FIFO_HEADER_GYR_ACC);

	length = append_motion_frame(encoded->fifo, length, BMI270_FIFO_HEADER_ALL);
	encoded->fifo[length++] = BMI270_FIFO_HEADER_SENSOR_TIME;
	encoded->fifo[length++] = 0x56;
	encoded->fifo[length++] = 0x34;
	encoded->fifo[length++] = 0x12;
	encoded->header.fifo_byte_count = length;
	encoded->header.base_timestamp_ns = 1000000000ULL;
	encoded->header.acc_range = 16U;
	encoded->header.gyr_range = 2000U;
	encoded->header.flags =
		BMI270_STREAM_FLAG_FIFO_WATERMARK | BMI270_STREAM_FLAG_FIFO_FULL;
	zassert_ok(bmi270_get_decoder(NULL, &decoder));
	zassert_true(decoder->has_trigger(storage, SENSOR_TRIG_FIFO_WATERMARK));
	zassert_true(decoder->has_trigger(storage, SENSOR_TRIG_FIFO_FULL));
	zassert_ok(decoder->get_frame_count(
		storage, (struct sensor_chan_spec){SENSOR_CHAN_ACCEL_XYZ, 0}, &frame_count));
	zassert_equal(frame_count, 2U);
	zassert_ok(decoder->get_frame_count(
		storage, (struct sensor_chan_spec){SENSOR_CHAN_GYRO_XYZ, 0}, &frame_count));
	zassert_equal(frame_count, 2U);
	zassert_ok(decoder->get_frame_count(
		storage, (struct sensor_chan_spec){SENSOR_CHAN_MAGN_XYZ, 0}, &frame_count));
	zassert_equal(frame_count, 1U);
	zassert_equal(decoder->decode(storage, (struct sensor_chan_spec){SENSOR_CHAN_ACCEL_XYZ, 0},
				      &fit, 2U, decoded),
		      2);
	zassert_equal(decoded->header.reading_count, 2U);
	zassert_equal(decoded->readings[0].timestamp_delta, 0U);
	zassert_equal(decoded->readings[1].timestamp_delta, BMI270_FIFO_IMU_PERIOD_NS);
}

ZTEST(bmi270_stream, test_validation_rejects_incomplete_skipped_and_unknown_frames)
{
	uint16_t imu_count;
	uint16_t magn_count;
	uint32_t sensor_time;
	const uint8_t incomplete[] = {BMI270_FIFO_HEADER_GYR_ACC, 0U};
	const uint8_t skipped[] = {BMI270_FIFO_HEADER_SKIP, 1U};
	const uint8_t unknown[] = {0xFCU};

	zassert_equal(bmi270_fifo_validate(incomplete, sizeof(incomplete), &imu_count, &magn_count,
					   &sensor_time),
		      -EMSGSIZE);
	zassert_equal(bmi270_fifo_validate(skipped, sizeof(skipped), &imu_count, &magn_count,
					   &sensor_time),
		      -EOVERFLOW);
	zassert_equal(bmi270_fifo_validate(unknown, sizeof(unknown), &imu_count, &magn_count,
					   &sensor_time),
		      -EBADMSG);
}

ZTEST(bmi270_stream, test_sensor_time_zero_and_rollover)
{
	struct bmi270_time_correlation correlation = {0};
	uint16_t imu_count;
	uint16_t magn_count;
	uint32_t sensor_time;
	const uint8_t zero_time[] = {BMI270_FIFO_HEADER_SENSOR_TIME, 0U, 0U, 0U};

	zassert_ok(bmi270_fifo_validate(zero_time, sizeof(zero_time), &imu_count, &magn_count,
					&sensor_time));
	zassert_equal(sensor_time, 0U);
	zassert_equal(bmi270_sensor_time_correlate(&correlation, 0xFFFFF0U, 1000000000ULL),
		      1000000000ULL);
	zassert_equal(bmi270_sensor_time_correlate(&correlation, 0x000010U, 2000000000ULL),
		      1001250000ULL);
}

ZTEST(bmi270_stream, test_bmm150_compensation_vector_and_overflow)
{
	const struct bmi270_bmm150_trim trim = {
		.x1 = 2,
		.y1 = -3,
		.z4 = -100,
		.x2 = 5,
		.y2 = -6,
		.z2 = -50,
		.z1 = 30000,
		.xyz1 = 15000,
		.z3 = 20,
		.xy2 = -7,
		.xy1 = 40,
	};
	const uint8_t vector[8] = {0x40, 0x1F, 0x00, 0xE7, 0x60, 0x09, 0x80, 0xBB};
	const uint8_t overflow[8] = {0x00, 0x80, 0U, 0U, 0U, 0U, 0U, 0U};
	int32_t sample[3];

	zassert_ok(bmi270_bmm150_decode(&trim, vector, sample));
	zassert_equal(sample[0], 5364, "x=%d y=%d z=%d", sample[0], sample[1], sample[2]);
	zassert_equal(sample[1], -4018, "x=%d y=%d z=%d", sample[0], sample[1], sample[2]);
	zassert_equal(sample[2], 3896, "x=%d y=%d z=%d", sample[0], sample[1], sample[2]);
	zassert_equal(bmi270_bmm150_decode(&trim, overflow, sample), -ERANGE);
}

ZTEST_SUITE(bmi270_stream, NULL, NULL, NULL, NULL, NULL);
