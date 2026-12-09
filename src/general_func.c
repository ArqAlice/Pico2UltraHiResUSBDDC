/*
 * Copyright (c) 2025 ArqAlice
 *
 * Released under the MIT license
 * https://opensource.org/licenses/mit-license.php
 */

#include <math.h>
#include "common.h"
#include "hardware/vreg.h"
#include "hardware/clocks.h"
#include "hardware/i2c.h"
#include "hardware/adc.h"
#include "transmit_to_dac.h"
#include "nonblocking_i2c.h"

#define ADC_RESOLUTION (1.0f / 4096.0f)
#define EXPONENT_A (0.365)

void renew_cpu_clock(bool is_high_power)
{
	// CPUクロックを再設定
	switch (audio_state.freq)
	{
	case 192000:
	case 96000:
	case 48000:
		if (is_high_power)
		{
			vreg_set_voltage(V_CORE_HI);
			busy_wait_us(100);
			set_sys_clock_khz(SYS_CLOCK_KHZ_48K, true);
			busy_wait_us(50);
		}
		else
		{
			set_sys_clock_khz(SYS_CLOCK_KHZ_LP_48K, true);
			busy_wait_us(100);
			vreg_set_voltage(V_CORE_LO);
			busy_wait_us(50);
		}
		break;
	case 176400:
	case 88200:
	case 44100:
	default:
		if (is_high_power)
		{
			vreg_set_voltage(V_CORE_HI);
			busy_wait_us(100);
			set_sys_clock_khz(SYS_CLOCK_KHZ_44K, true);
			busy_wait_us(50);
		}
		else
		{
			set_sys_clock_khz(SYS_CLOCK_KHZ_LP_44K, true);
			busy_wait_us(100);
			vreg_set_voltage(V_CORE_LO);
			busy_wait_us(50);
		}
		break;
	}
}

void renew_clock(bool is_high_power)
{
	// Core0の割り込みタイマを停止
	cancel_timer0();

	// CPUクロックを再設定
	renew_cpu_clock(is_high_power);

	// Core0の割り込みタイマを再開
	restart_timer0();

	// DMAをクリア
	dma_stop_and_clear();

	// PIO分周率を再設定
	reset_i2s_freq();

	// I2C周波数を再設定
	// i2c_set_baudrate(I2C_PORT, 104 * 100000);
}

// Idle clock-down (HIGH_POWER mode only):
//   enter=true  -> switch to LOW_POWER settings (208MHz / V_CORE_LO 1.05V)
//   enter=false -> restore the real HIGH_POWER settings for the current family
// The logical power-mode flag (is_high_power_mode) is intentionally NOT
// touched here, so upsampling ratios are unchanged; this function must only
// be called when no audio processing is about to run (idle) or synchronously
// before processing resumes. Same teardown sequence as renew_clock(): timer +
// DMA + PIO divider recompute (clk_sys dependent). USB keeps running at all
// times (clk_usb is independent of sys clock / vreg changes).
void renew_clock_idle_down(bool enter)
{
	// Core0の割り込みタイマを停止
	cancel_timer0();

	if (enter)
	{
		// Downclock: LP settings regardless of the logical mode.
		switch (audio_state.freq)
		{
		case 192000:
		case 96000:
		case 48000:
			set_sys_clock_khz(SYS_CLOCK_KHZ_LP_48K, true);
			busy_wait_us(100);
			vreg_set_voltage(V_CORE_LO);
			busy_wait_us(50);
			break;
		case 176400:
		case 88200:
		case 44100:
		default:
			set_sys_clock_khz(SYS_CLOCK_KHZ_LP_44K, true);
			busy_wait_us(100);
			vreg_set_voltage(V_CORE_LO);
			busy_wait_us(50);
			break;
		}
	}
	else
	{
		// Restore: use the real power mode (HP path: vreg first, then clock).
		renew_cpu_clock(is_high_power_mode);
	}

	// Core0の割り込みタイマを再開
	restart_timer0();

	// DMAをクリア（状態のリコンサイルも兼ねる）
	dma_stop_and_clear();

	// PIO分周率を再設定（clk_sys 変更に必須）
	reset_i2s_freq();
}

// DACを設定するためのI2C
void setup_I2C(void)
{
	// run at 100kHz.
	i2c_init(I2C_PORT, 104 * 1000);
	gpio_set_function(I2C_SDA, GPIO_FUNC_I2C);
	gpio_set_function(I2C_SCL, GPIO_FUNC_I2C);
	gpio_pull_up(I2C_SDA);
	gpio_pull_up(I2C_SCL);

	i2c_dma_initialize(I2C_PORT);
}

void volume_control(void)
{
	static float value_adc_read_filter = 0.0f;

	if (!audio_state.mute)
	{
		if (ENABLE_ESS_DAC_VOLUME)
		{
			audio_state.vol_float = 1.0;
			float vol_ctrl = (float)audio_state.acq_volume;
			if(USE_ADC_VOLUME){
				value_adc_read_filter = value_adc_read_filter * (1.0f - COEF_FILTER) + COEF_FILTER * (float)adc_read();
				uint16_t adc_read_filt_cutoff = ((uint16_t)value_adc_read_filter) & 0x0FF0; // 下位4bit分を捨てる。256段階の分解能で十分、値のブレ防止。

				float compensated_vol_val;
				if (IS_VOL_VR_TYPE_A)
				{
					if(ADC_VOL_REVERSE_RESCUE) compensated_vol_val = powf((float)adc_read_filt_cutoff * ADC_RESOLUTION, EXPONENT_A);
					else                       compensated_vol_val = powf(1.0f - ((float)adc_read_filt_cutoff * ADC_RESOLUTION), EXPONENT_A);
				}
				else
				{
					if(ADC_VOL_REVERSE_RESCUE) compensated_vol_val = (float)adc_read_filt_cutoff * ADC_RESOLUTION;
					else                       compensated_vol_val = (1.0f - (float)adc_read_filt_cutoff) * ADC_RESOLUTION;
				}
				vol_ctrl -= compensated_vol_val * 128.0f * 128.0;
			}
			ess_dac_volume((int16_t)vol_ctrl);
		}
		else
		{
			audio_state.vol_float = saturation_f32(powf(10.0f, (float)audio_state.acq_volume / (float)VOLUME_RESOLUTION / 20.0f), 1.0f, 0.0f);
		}
	}
	else
	{
		audio_state.vol_float = 0.;
	}
}
