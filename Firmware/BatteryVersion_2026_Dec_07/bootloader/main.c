/**
 * Copyright (c) 2016 - 2021, Nordic Semiconductor ASA
 *
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this
 *    list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form, except as embedded into a Nordic
 *    Semiconductor ASA integrated circuit in a product or a software update for
 *    such product, must reproduce the above copyright notice, this list of
 *    conditions and the following disclaimer in the documentation and/or other
 *    materials provided with the distribution.
 *
 * 3. Neither the name of Nordic Semiconductor ASA nor the names of its
 *    contributors may be used to endorse or promote products derived from this
 *    software without specific prior written permission.
 *
 * 4. This software, with or without modification, must only be used with a
 *    Nordic Semiconductor ASA integrated circuit.
 *
 * 5. Any software provided in binary form under this license must not be reverse
 *    engineered, decompiled, modified and/or disassembled.
 *
 * THIS SOFTWARE IS PROVIDED BY NORDIC SEMICONDUCTOR ASA "AS IS" AND ANY EXPRESS
 * OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
 * OF MERCHANTABILITY, NONINFRINGEMENT, AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL NORDIC SEMICONDUCTOR ASA OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE
 * GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT
 * OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 */
/** @file
 *
 * @defgroup bootloader_secure_ble main.c
 * @{
 * @ingroup dfu_bootloader_api
 * @brief Bootloader project main file for secure DFU.
 *
 */

#include <stdint.h>
#include "boards.h"
#include "nrf_mbr.h"
#include "nrf_bootloader.h"
#include "nrf_bootloader_app_start.h"
#include "nrf_bootloader_dfu_timers.h"
#include "nrf_dfu.h"
#include "nrf_log.h"
#include "nrf_log_ctrl.h"
#include "nrf_log_default_backends.h"
#include "app_error.h"
#include "app_error_weak.h"
#include "nrf_bootloader_info.h"
#include "nrf_delay.h"

#define STIM_LED_ENABLE_PIN 12
#define STATUS_LED_PIN      10

static void on_error(void)
{
    NRF_LOG_FINAL_FLUSH();

#if NRF_MODULE_ENABLED(NRF_LOG_BACKEND_RTT)
    // To allow the buffer to be flushed by the host.
    nrf_delay_ms(100);
#endif
#ifdef NRF_DFU_DEBUG_VERSION
    NRF_BREAKPOINT_COND;
#endif
    NVIC_SystemReset();
}


void app_error_handler(uint32_t error_code, uint32_t line_num, const uint8_t * p_file_name)
{
    NRF_LOG_ERROR("%s:%d", p_file_name, line_num);
    on_error();
}


void app_error_fault_handler(uint32_t id, uint32_t pc, uint32_t info)
{
    NRF_LOG_ERROR("Received a fault! id: 0x%08x, pc: 0x%08x, info: 0x%08x", id, pc, info);
    on_error();
}


void app_error_handler_bare(uint32_t error_code)
{
    NRF_LOG_ERROR("Received an error: 0x%08x!", error_code);
    on_error();
}

/**
 * @brief Function notifies certain events in DFU process.
 */
static void dfu_observer(nrf_dfu_evt_type_t evt_type)
{
    switch (evt_type)
    {
        case NRF_DFU_EVT_DFU_FAILED:
        case NRF_DFU_EVT_DFU_ABORTED:
        case NRF_DFU_EVT_DFU_INITIALIZED:
            bsp_board_init(BSP_INIT_LEDS);
            bsp_board_led_on(BSP_BOARD_LED_0);
            bsp_board_led_on(BSP_BOARD_LED_1);
            bsp_board_led_off(BSP_BOARD_LED_2);
            break;
        case NRF_DFU_EVT_TRANSPORT_ACTIVATED:
            bsp_board_led_off(BSP_BOARD_LED_1);
            bsp_board_led_on(BSP_BOARD_LED_2);
            break;
        case NRF_DFU_EVT_DFU_STARTED:
            break;
        default:
            break;
    }
}

// /**@brief Wait until VCC rises above 3.0V using SAADC on VDD channel. */
// static void wait_for_vcc_ready(void)
// {
//     // SAADC result for VDD: result = (VDD / 3.6V) * 1024  (10-bit, 1/6 gain, 3.6V ref)
//     // For 3.0V: result = (3.0 / 3.6) * 1024 = ~853
//     #define VCC_THRESHOLD_COUNTS  853

//     NRF_SAADC->RESOLUTION    = SAADC_RESOLUTION_VAL_10bit;
//     NRF_SAADC->ENABLE        = SAADC_ENABLE_ENABLE_Enabled;

//     // Channel 0: VDD input, 1/6 gain, internal 3.6V reference, single-ended
//     NRF_SAADC->CH[0].PSELP  = SAADC_CH_PSELP_PSELP_VDD;
//     NRF_SAADC->CH[0].PSELN  = SAADC_CH_PSELN_PSELN_NC;
//     NRF_SAADC->CH[0].CONFIG  = (SAADC_CH_CONFIG_GAIN_Gain1_6   << SAADC_CH_CONFIG_GAIN_Pos)   |
//                                 (SAADC_CH_CONFIG_REFSEL_Internal << SAADC_CH_CONFIG_REFSEL_Pos) |
//                                 (SAADC_CH_CONFIG_TACQ_10us       << SAADC_CH_CONFIG_TACQ_Pos)   |
//                                 (SAADC_CH_CONFIG_MODE_SE         << SAADC_CH_CONFIG_MODE_Pos);

//     static int16_t adc_buf;

//     NRF_SAADC->RESULT.PTR    = (uint32_t)&adc_buf;
//     NRF_SAADC->RESULT.MAXCNT = 1;

//     do
//     {
//         NRF_SAADC->TASKS_START   = 1;
//         while (!NRF_SAADC->EVENTS_STARTED) {}
//         NRF_SAADC->EVENTS_STARTED = 0;

//         NRF_SAADC->TASKS_SAMPLE  = 1;
//         while (!NRF_SAADC->EVENTS_END) {}
//         NRF_SAADC->EVENTS_END    = 0;

//         NRF_SAADC->TASKS_STOP    = 1;
//         while (!NRF_SAADC->EVENTS_STOPPED) {}
//         NRF_SAADC->EVENTS_STOPPED = 0;

//         nrf_delay_ms(50); // small delay between polls to reduce current draw

//     } while (adc_buf < VCC_THRESHOLD_COUNTS);

//     NRF_SAADC->ENABLE = SAADC_ENABLE_ENABLE_Disabled;
// }

// Time slept between battery samples.
#define BATTERY_POLL_INTERVAL_MS   500

// RTC used for the sleep timer. RTC2 is used by nrf_bootloader_dfu_timers on nRF52832,
// so use RTC1 here and return it to its reset state before the bootloader proper runs.
#define BATTERY_POLL_RTC           NRF_RTC1
#define BATTERY_POLL_RTC_IRQn      RTC1_IRQn

/**@brief Start the 32kHz RC oscillator and the sleep RTC. Works without a 32kHz crystal fitted. */
static void sleep_timer_start(void)
{
    NRF_CLOCK->LFCLKSRC            = (CLOCK_LFCLKSRC_SRC_RC << CLOCK_LFCLKSRC_SRC_Pos);
    NRF_CLOCK->EVENTS_LFCLKSTARTED = 0;
    NRF_CLOCK->TASKS_LFCLKSTART    = 1;
    while (!NRF_CLOCK->EVENTS_LFCLKSTARTED) {}
    NRF_CLOCK->EVENTS_LFCLKSTARTED = 0;

    BATTERY_POLL_RTC->PRESCALER   = 0;
    BATTERY_POLL_RTC->EVTENCLR    = 0xFFFFFFFF;
    BATTERY_POLL_RTC->INTENCLR    = 0xFFFFFFFF;
    BATTERY_POLL_RTC->INTENSET    = RTC_INTENSET_COMPARE0_Msk; // Pends the IRQ, which wakes WFE.
    BATTERY_POLL_RTC->TASKS_CLEAR = 1;
    BATTERY_POLL_RTC->TASKS_START = 1;

    // The RTC IRQ stays disabled in the NVIC: SEVONPEND turns the pending IRQ into a wake-up event
    // without needing an interrupt handler.
    NVIC_DisableIRQ(BATTERY_POLL_RTC_IRQn);
    NVIC_ClearPendingIRQ(BATTERY_POLL_RTC_IRQn);
    SCB->SCR |= SCB_SCR_SEVONPEND_Msk;
}

/**@brief Return the RTC, LFCLK and SCB to their reset state so the bootloader/app see a clean chip. */
static void sleep_timer_stop(void)
{
    BATTERY_POLL_RTC->TASKS_STOP        = 1;
    BATTERY_POLL_RTC->TASKS_CLEAR       = 1;
    BATTERY_POLL_RTC->INTENCLR          = 0xFFFFFFFF;
    BATTERY_POLL_RTC->EVENTS_COMPARE[0] = 0;
    BATTERY_POLL_RTC->CC[0]             = 0;
    NVIC_ClearPendingIRQ(BATTERY_POLL_RTC_IRQn);
    SCB->SCR &= ~SCB_SCR_SEVONPEND_Msk;

    NRF_CLOCK->TASKS_LFCLKSTOP = 1;
    while (NRF_CLOCK->LFCLKSTAT & CLOCK_LFCLKSTAT_STATE_Msk) {}
}

/**@brief Sleep in System ON (CPU halted, HFCLK off) until the RTC compare fires. */
static void sleep_ms(uint32_t ms)
{
    uint32_t ticks = (ms * 32768UL) / 1000UL;
    if (ticks < 2)
    {
        ticks = 2; // CC must be at least 2 ticks ahead of COUNTER to be guaranteed to trigger.
    }

    BATTERY_POLL_RTC->EVENTS_COMPARE[0] = 0;
    BATTERY_POLL_RTC->CC[0] = (BATTERY_POLL_RTC->COUNTER + ticks) & RTC_COUNTER_COUNTER_Msk;

#if (__FPU_USED == 1)
    // A pending FPU exception would otherwise keep the CPU from sleeping (nRF52832 errata 87).
    __set_FPSCR(__get_FPSCR() & ~(0x0000009F));
    (void) __get_FPSCR();
    NVIC_ClearPendingIRQ(FPU_IRQn);
#endif

    while (!BATTERY_POLL_RTC->EVENTS_COMPARE[0])
    {
        __WFE();
    }

    BATTERY_POLL_RTC->EVENTS_COMPARE[0] = 0;
    (void) BATTERY_POLL_RTC->EVENTS_COMPARE[0]; // Ensure the write has taken effect.
    NVIC_ClearPendingIRQ(BATTERY_POLL_RTC_IRQn);
}

/**@brief Wait until battery voltage rises above 3.5V using SAADC on P0.28 (AIN4, net VBAT_ADC).
 *
 * P0.28 is the midpoint of a 2 x 1MOhm divider, so V(P0.28) = VBAT / 2.
 * Between samples the chip sleeps in System ON with only the LFRC and one RTC running.
 * If the battery is already good at the first sample, no sleep timer is started at all.
 */
static void wait_for_battery_ready(void)
{
    bool sleep_timer_running = false;

    // SAADC result for AIN4: result = (V_AIN4 / 3.6V) * 1024  (10-bit, 1/6 gain, 0.6V internal ref)
    // For VBAT = 3.5V: V_AIN4 = 1.75V, result = (1.75 / 3.6) * 1024 = ~498
    #define BATTERY_THRESHOLD_COUNTS  498

    NRF_SAADC->RESOLUTION    = SAADC_RESOLUTION_VAL_10bit;
    NRF_SAADC->ENABLE        = SAADC_ENABLE_ENABLE_Enabled;

    // Channel 0: AIN4 (P0.28) input, 1/6 gain, internal reference, single-ended.
    // 40us acquisition time is required for the 500kOhm source impedance of the divider.
    NRF_SAADC->CH[0].PSELP  = SAADC_CH_PSELP_PSELP_AnalogInput4;
    NRF_SAADC->CH[0].PSELN  = SAADC_CH_PSELN_PSELN_NC;
    NRF_SAADC->CH[0].CONFIG  = (SAADC_CH_CONFIG_GAIN_Gain1_6   << SAADC_CH_CONFIG_GAIN_Pos)   |
                                (SAADC_CH_CONFIG_REFSEL_Internal << SAADC_CH_CONFIG_REFSEL_Pos) |
                                (SAADC_CH_CONFIG_TACQ_40us       << SAADC_CH_CONFIG_TACQ_Pos)   |
                                (SAADC_CH_CONFIG_MODE_SE         << SAADC_CH_CONFIG_MODE_Pos);

    static int16_t adc_buf;

    NRF_SAADC->RESULT.PTR    = (uint32_t)&adc_buf;
    NRF_SAADC->RESULT.MAXCNT = 1;

    for (;;)
    {
        NRF_SAADC->TASKS_START   = 1;
        while (!NRF_SAADC->EVENTS_STARTED) {}
        NRF_SAADC->EVENTS_STARTED = 0;

        NRF_SAADC->TASKS_SAMPLE  = 1;
        while (!NRF_SAADC->EVENTS_END) {}
        NRF_SAADC->EVENTS_END    = 0;

        NRF_SAADC->TASKS_STOP    = 1;
        while (!NRF_SAADC->EVENTS_STOPPED) {}
        NRF_SAADC->EVENTS_STOPPED = 0;

        if (adc_buf >= BATTERY_THRESHOLD_COUNTS)
        {
            break;
        }

        if (!sleep_timer_running)
        {
            sleep_timer_start();
            sleep_timer_running = true;
        }
        sleep_ms(BATTERY_POLL_INTERVAL_MS);
    }

    if (sleep_timer_running)
    {
        sleep_timer_stop();
    }

    NRF_SAADC->CH[0].PSELP = SAADC_CH_PSELP_PSELP_NC;
    NRF_SAADC->ENABLE = SAADC_ENABLE_ENABLE_Disabled;
}

/**@brief Function for application main entry. */
int main(void)
{
    uint32_t ret_val;

    /* Configure STIM_LED_ENABLE_PIN as input with pull-down */
    nrf_gpio_cfg_input(STIM_LED_ENABLE_PIN, NRF_GPIO_PIN_PULLDOWN);

    /* Wait for battery to reach 3.5V, then read application image to boot*/
    wait_for_battery_ready();

    // Must happen before flash protection is applied, since it edits a protected page.
    nrf_bootloader_mbr_addrs_populate();

    // Protect MBR and bootloader code from being overwritten.
    ret_val = nrf_bootloader_flash_protect(0, MBR_SIZE);
    APP_ERROR_CHECK(ret_val);
    ret_val = nrf_bootloader_flash_protect(BOOTLOADER_START_ADDR, BOOTLOADER_SIZE);
    APP_ERROR_CHECK(ret_val);

    (void) NRF_LOG_INIT(nrf_bootloader_dfu_timer_counter_get);
    NRF_LOG_DEFAULT_BACKENDS_INIT();

    NRF_LOG_INFO("Inside main");

    ret_val = nrf_bootloader_init(dfu_observer);
    APP_ERROR_CHECK(ret_val);

    NRF_LOG_FLUSH();

    NRF_LOG_ERROR("After main, should never be reached.");
    NRF_LOG_FLUSH();

    APP_ERROR_CHECK_BOOL(false);
}

/**
 * @}
 */
