/*------------------------------------------------------/
/ Copyright (c) 2023, Elehobica
/ Copyright (c) 2026, zyxwvu Shi
/ Released under the BSD-2-Clause
/ refer to https://opensource.org/licenses/BSD-2-Clause
/------------------------------------------------------*/

#include <stdio.h>
#include <string.h>

#include "tusb.h"
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "spdif_rx.h"
#include "pico/bootrom.h"

static constexpr uint8_t PIN_DCDC_PSM_CTRL = 23;
static constexpr uint8_t PIN_PICO_SPDIF_RX_DATA = 15;

/*------------- MAIN -------------*/
spdif_rx_samp_freq_t samp_freq = SAMP_FREQ_NONE;
static uint32_t *subframe;

void on_stable_func(spdif_rx_samp_freq_t freq) { samp_freq = freq; }
void on_lost_stable_func() { samp_freq = SAMP_FREQ_NONE; }

void core1_main()
{
  tusb_init();
  while (true)
    tud_task();
}

int main(void)
{
  // DCDC PSM control
  // 0: PFM mode (best efficiency)
  // 1: PWM mode (improved ripple)
  gpio_init(PIN_DCDC_PSM_CTRL);
  gpio_set_dir(PIN_DCDC_PSM_CTRL, GPIO_OUT);
  gpio_put(PIN_DCDC_PSM_CTRL, 1); // PWM mode for less Audio noise

  multicore_launch_core1(core1_main);
  while (!tud_inited()) sleep_ms(1);
  stdio_init_all();

  spdif_rx_config_t config = {
    .data_pin = PIN_PICO_SPDIF_RX_DATA,
    .pio_sm = 0,
    .dma_channel0 = 2,
    .dma_channel1 = 3,
    .alarm_pool = alarm_pool_get_default(),
    .flags = SPDIF_RX_FLAGS_ALL
  };
  spdif_rx_set_max_samp_freq(SAMP_FREQ_48000);
  spdif_rx_start(&config);
  spdif_rx_set_callback_on_stable(on_stable_func);
  spdif_rx_set_callback_on_lost_stable(on_lost_stable_func);

  int count = 0;
  while (1)
  {
    tight_loop_contents(); 
    sleep_ms(5);
    if (count++ % 80 == 0)
      printf("{\"samp_rate\":%5d, \"fifo_use\":%5d}\r",
             samp_freq, spdif_rx_get_fifo_count());
  }

  return 0;
}

//--------------------------------------------------------------------+
// Device callbacks
//--------------------------------------------------------------------+

bool tud_audio_get_req_entity_cb(uint8_t rhport, tusb_control_request_t const *p_request)
{
  audio_control_request_t const *request = (audio_control_request_t const *)p_request;
  if (request->bEntityID == UAC2_ENTITY_CLOCK && request->bControlSelector == AUDIO_CS_CTRL_SAM_FREQ)
  {
    if (request->bRequest == AUDIO_CS_REQ_CUR)
    {
      audio_control_cur_4_t curf = { (int32_t) tu_htole32(samp_freq) };
      return tud_audio_buffer_and_schedule_control_xfer(rhport, (tusb_control_request_t const *)request, &curf, sizeof(curf));
    }
    else if (request->bRequest == AUDIO_CS_REQ_RANGE)
    {
      audio_control_range_4_n_t(1) rangef = { .wNumSubRanges = tu_htole16(1) };
      rangef.subrange[0].bMin = rangef.subrange[0].bMax = (int32_t) tu_htole32(SAMP_FREQ_48000);
      rangef.subrange[0].bRes = 0;
      return tud_audio_buffer_and_schedule_control_xfer(rhport, (tusb_control_request_t const *)request, &rangef, sizeof(rangef));
    }
  }
  else if (request->bControlSelector == AUDIO_CS_CTRL_CLK_VALID && request->bRequest == AUDIO_CS_REQ_CUR)
  {
    audio_control_cur_1_t cur_valid = { .bCur = 1 };
    return tud_audio_buffer_and_schedule_control_xfer(rhport, (tusb_control_request_t const *)request, &cur_valid, sizeof(cur_valid));
  }
  return false;
}

static constexpr int SAMPLES_PER_FRAME = CFG_TUD_AUDIO_FUNC_1_EP_IN_SW_BUF_SZ / 2 - 2;
static_assert(SAMPLES_PER_FRAME % 2 == 0);

bool tud_audio_tx_done_pre_load_cb(uint8_t rhport, uint8_t itf, uint8_t ep_in, uint8_t cur_alt_setting)
{
  uint16_t samples[SAMPLES_PER_FRAME], *p_sample = samples;
  uint32_t sample_req = SAMPLES_PER_FRAME;
  while (sample_req) {
    uint32_t get_count = spdif_rx_read_fifo(&subframe, sample_req);
    if (!get_count) {
      while(sample_req--) *(p_sample++) = 0;  /* Insert silence */
      break;
    }
    for (uint32_t i = 0; i < get_count; i++)
      *(p_sample++) = subframe[i] >> 12;
    sample_req -= get_count;
  }
  tud_audio_write(samples, (p_sample - samples) * 2);
  return true;
}

bool tud_audio_set_itf_close_EP_cb(uint8_t, tusb_control_request_t *) { return true; }
void tud_cdc_send_break_cb(uint8_t itf, uint16_t) { reset_usb_boot(0, 0); }
void tud_mount_cb(void) { }

