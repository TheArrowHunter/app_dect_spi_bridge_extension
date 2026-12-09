/* VDD (I/O supply) check.
 *
 * On nRF91 the SAADC's VDD input is VDD_GPIO, the supply of the SPI/RDY/REQ
 * pins. The DK's board controller must set it to 3.3 V for the Teensy; if the
 * DK was back-powered by the Teensy during power-up it may not be. Only a
 * power cycle of the DK fixes a wrong VDD; a reset of the nRF9161 does not
 * reach the board controller.
 */
#include <zephyr/kernel.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/logging/log.h>

#include "bridge.h"

LOG_MODULE_REGISTER(vdd, LOG_LEVEL_INF);

static const struct adc_dt_spec vdd_adc = ADC_DT_SPEC_GET_BY_IDX(DT_PATH(zephyr_user), 0);
static bool vdd_ready;

static int vdd_init(void)
{
	int err;

	if (!adc_is_ready_dt(&vdd_adc))
	{
		return -ENODEV;
	}

	err = adc_channel_setup_dt(&vdd_adc);
	if (err)
	{
		return err;
	}

	vdd_ready = true;
	return 0;
}

static int vdd_read_mv(int32_t *mv)
{
	int16_t raw;
	struct adc_sequence seq = {
		.buffer = &raw,
		.buffer_size = sizeof(raw),
	};
	int err;

	if (!vdd_ready)
	{
		return -ENODEV;
	}

	err = adc_sequence_init_dt(&vdd_adc, &seq);
	if (err)
	{
		return err;
	}

	err = adc_read_dt(&vdd_adc, &seq);
	if (err)
	{
		return err;
	}

	*mv = raw;
	return adc_raw_to_millivolts_dt(&vdd_adc, mv);
}

/* Startup check, called by main() before spi_bridge_init(). If VDD is too
 * low it holds the bridge: the RDY pin is not driven yet and the Teensy's
 * pull-down keeps it low, so the Teensy waits for RDY instead of exchanging
 * corrupted frames. The value is re-checked silently every 5 s; once it is
 * back above the limit the bridge starts.
 */
void vdd_check(void)
{
	int32_t vdd_mv;
	int err;

	err = vdd_init();
	if (!err)
	{
		err = vdd_read_mv(&vdd_mv);
	}
	if (err)
	{
		LOG_WRN("VDD check skipped: measurement failed, err %d", err);
		return;
	}

	if (vdd_mv >= CONFIG_BRIDGE_VDD_MIN_MV)
	{
		LOG_INF("VDD %d mV", vdd_mv);
		return;
	}

	LOG_ERR("VDD CHECK FAILED: %d mV < %d mV -- I/O supply not at 3.3 V (back-powered "
			"by the Teensy during power-up?). Power-cycle the DK with the Teensy off; "
			"a reset does not fix this. Holding the bridge (RDY stays low).",
			vdd_mv, CONFIG_BRIDGE_VDD_MIN_MV);

	do
	{
		k_sleep(K_SECONDS(5));
		if (vdd_read_mv(&vdd_mv) != 0)
		{
			return;
		}
	} while (vdd_mv < CONFIG_BRIDGE_VDD_MIN_MV);

	LOG_INF("VDD %d mV, starting the bridge", vdd_mv);
}
