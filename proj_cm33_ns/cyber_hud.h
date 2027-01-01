#ifndef CYBER_HUD_H
#define CYBER_HUD_H

#include "cy_pdl.h"
#include "cybsp.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include "aegis_tts_ipc.h"
#include "hud_render.h"
#include "kepler_intro.h"
#include "board_io.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#define HUD_TFT_CS_PIN      6U          /* P16_6 */
#define HUD_TFT_DC_PIN      4U          /* P16_4 */
#define HUD_TFT_RST_PIN     5U          /* P16_5 */
#define HUD_TCH_CS_PORT     GPIO_PRT17  /* P17_3 */
#define HUD_TCH_CS_PIN      3U
#define HUD_TFT_BL_PORT     GPIO_PRT17  /* P17_5 */
#define HUD_TFT_BL_PIN      5U

#define HUD_FB_DESC_ADDR    (0x2633C000UL)
#define HUD_STATIC_FB_ADDR  (0x26340000UL)
#define HUD_WORK_FB_ADDR    (0x26366000UL)
#define HUD_FB_BYTES        ((uint32_t)HUD_W * (uint32_t)HUD_H * 2U)
#define HUD_FB_DESC_MAGIC   (0x48554446UL) /* "HUDF" */

typedef struct {
    uint32_t magic;
    uint16_t width;
    uint16_t height;
    uint16_t fmt;          /* 0 = RGB565_LE (<u2) */
    uint16_t meta;         /* (theme_id << 8) | (detail_id << 4) | screen */
    uint32_t work_fb_addr;
    uint32_t frame_seq;
} hud_fb_desc_t;

#define hud_fb_desc   ((volatile hud_fb_desc_t *)HUD_FB_DESC_ADDR)
#define hud_static_fb ((uint16_t *)HUD_STATIC_FB_ADDR)
#define hud_work_fb   ((uint16_t *)HUD_WORK_FB_ADDR)

static cy_stc_scb_spi_context_t hud_spi_ctx;
static uint8_t hud_scanline[HUD_W * 2U];

static SemaphoreHandle_t s_hud_spi_sem = NULL;
static bool s_hud_spi_in_flight = false;
static volatile const uint16_t * volatile s_tx_base = NULL;
static volatile uint16_t s_tx_w = 0U;
static volatile uint16_t s_tx_col = 0U;
static volatile uint16_t s_tx_rows_left = 0U;

static inline void hud_spi_wait(void)
{
    uint32_t guard = 200000UL;
    while (((!Cy_SCB_SPI_IsTxComplete(scb_10_HW)) || Cy_SCB_SPI_IsBusBusy(scb_10_HW)) && --guard) {}
    Cy_SCB_SPI_ClearRxFifo(scb_10_HW);
}

static inline void hud_spi_push_fifo(void)
{
    while (s_tx_rows_left > 0U && Cy_SCB_GetNumInTxFifo(scb_10_HW) <= 126U) {
        uint16_t px = s_tx_base[s_tx_col];
        Cy_SCB_WriteTxFifo(scb_10_HW, (uint32_t)(px >> 8));
        Cy_SCB_WriteTxFifo(scb_10_HW, (uint32_t)(px & 0xFFU));
        s_tx_col++;
        if (s_tx_col >= s_tx_w) {
            s_tx_col = 0U;
            s_tx_base += HUD_W;
            s_tx_rows_left--;
        }
    }
}

static void hud_scb10_isr(void)
{
    uint32_t tx_masked = Cy_SCB_GetTxInterruptStatusMasked(scb_10_HW);
    if ((tx_masked & CY_SCB_TX_INTR_LEVEL) != 0UL) {
        hud_spi_push_fifo();
        Cy_SCB_ClearTxInterrupt(scb_10_HW, CY_SCB_TX_INTR_LEVEL);
        if (s_tx_rows_left == 0U) {
            Cy_SCB_SetTxInterruptMask(scb_10_HW, 0UL);
            if (Cy_SCB_GetNumInTxFifo(scb_10_HW) > 2U) {
                Cy_SCB_ClearMasterInterrupt(scb_10_HW, CY_SCB_MASTER_INTR_SPI_DONE);
                Cy_SCB_SetMasterInterruptMask(scb_10_HW, CY_SCB_MASTER_INTR_SPI_DONE);
            } else {
                hud_spi_wait();
                Cy_GPIO_Write(GPIO_PRT16, HUD_TFT_CS_PIN, 1U);
                if (s_hud_spi_sem != NULL) {
                    BaseType_t woken = pdFALSE;
                    xSemaphoreGiveFromISR(s_hud_spi_sem, &woken);
                    portYIELD_FROM_ISR(woken);
                }
            }
        }
    }

    uint32_t m_masked = Cy_SCB_GetMasterInterruptStatusMasked(scb_10_HW);
    if ((m_masked & CY_SCB_MASTER_INTR_SPI_DONE) != 0UL) {
        Cy_SCB_ClearMasterInterrupt(scb_10_HW, CY_SCB_MASTER_INTR_SPI_DONE);
        Cy_SCB_SetMasterInterruptMask(scb_10_HW, 0UL);
        Cy_SCB_SPI_ClearRxFifo(scb_10_HW);
        Cy_GPIO_Write(GPIO_PRT16, HUD_TFT_CS_PIN, 1U);
        if (s_hud_spi_sem != NULL) {
            BaseType_t woken = pdFALSE;
            xSemaphoreGiveFromISR(s_hud_spi_sem, &woken);
            portYIELD_FROM_ISR(woken);
        }
    }
}

static void hud_spi_sync(void)
{
    if (s_hud_spi_in_flight) {
        if (s_hud_spi_sem != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
            (void)xSemaphoreTake(s_hud_spi_sem, pdMS_TO_TICKS(200));
        }
        Cy_SCB_SetTxInterruptMask(scb_10_HW, 0UL);
        Cy_SCB_SetMasterInterruptMask(scb_10_HW, 0UL);
        hud_spi_wait();
        Cy_GPIO_Write(GPIO_PRT16, HUD_TFT_CS_PIN, 1U);
        s_hud_spi_in_flight = false;
    }
}

static void hud_tft_cmd(uint8_t c)
{
    Cy_GPIO_Write(GPIO_PRT16, HUD_TFT_DC_PIN, 0U);
    Cy_GPIO_Write(GPIO_PRT16, HUD_TFT_CS_PIN, 0U);
    Cy_SCB_SPI_Write(scb_10_HW, c);
    hud_spi_wait();
    Cy_GPIO_Write(GPIO_PRT16, HUD_TFT_CS_PIN, 1U);
}

static void hud_tft_d8(uint8_t d)
{
    Cy_GPIO_Write(GPIO_PRT16, HUD_TFT_DC_PIN, 1U);
    Cy_GPIO_Write(GPIO_PRT16, HUD_TFT_CS_PIN, 0U);
    Cy_SCB_SPI_Write(scb_10_HW, d);
    hud_spi_wait();
    Cy_GPIO_Write(GPIO_PRT16, HUD_TFT_CS_PIN, 1U);
}

static void hud_tft_dbuf(const uint8_t *b, uint32_t n)
{
    Cy_GPIO_Write(GPIO_PRT16, HUD_TFT_DC_PIN, 1U);
    Cy_GPIO_Write(GPIO_PRT16, HUD_TFT_CS_PIN, 0U);
    Cy_SCB_SPI_WriteArrayBlocking(scb_10_HW, (void *)b, n);
    hud_spi_wait();
    Cy_GPIO_Write(GPIO_PRT16, HUD_TFT_CS_PIN, 1U);
}

static void hud_set_win(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    uint8_t cx[4] = { (uint8_t)(x0 >> 8), (uint8_t)x0, (uint8_t)(x1 >> 8), (uint8_t)x1 };
    uint8_t cy[4] = { (uint8_t)(y0 >> 8), (uint8_t)y0, (uint8_t)(y1 >> 8), (uint8_t)y1 };
    hud_tft_cmd(0x2AU); hud_tft_dbuf(cx, 4U);
    hud_tft_cmd(0x2BU); hud_tft_dbuf(cy, 4U);
    hud_tft_cmd(0x2CU);
}

static void hud_blit_rect_blocking(const uint16_t *fb, uint16_t x, uint16_t y, uint16_t w, uint16_t h)
{
    if (!fb || w == 0U || h == 0U || x >= HUD_W || y >= HUD_H) return;
    if ((uint32_t)x + w > HUD_W) w = (uint16_t)(HUD_W - x);
    if ((uint32_t)y + h > HUD_H) h = (uint16_t)(HUD_H - y);

    hud_set_win(x, y, (uint16_t)(x + w - 1U), (uint16_t)(y + h - 1U));
    Cy_GPIO_Write(GPIO_PRT16, HUD_TFT_DC_PIN, 1U);
    Cy_GPIO_Write(GPIO_PRT16, HUD_TFT_CS_PIN, 0U);
    for (uint16_t r = 0U; r < h; r++) {
        const uint16_t *src = &fb[(uint32_t)(y + r) * HUD_W + x];
        uint32_t i = 0U;
        if ((((uintptr_t)src) & 3U) == 0U) {
            const uint32_t *src32 = (const uint32_t *)src;
            uint32_t *dst32 = (uint32_t *)hud_scanline;
            uint32_t pairs = w >> 1;
            for (uint32_t p = 0U; p < pairs; p++) {
                dst32[p] = __REV16(src32[p]);
            }
            i = pairs << 1;
        }
        for (; i < w; i++) {
            uint16_t px = src[i];
            hud_scanline[i * 2U]      = (uint8_t)(px >> 8);
            hud_scanline[i * 2U + 1U] = (uint8_t)(px & 0xFFU);
        }
        Cy_SCB_SPI_WriteArrayBlocking(scb_10_HW, hud_scanline, (uint32_t)w * 2U);
    }
    hud_spi_wait();
    Cy_GPIO_Write(GPIO_PRT16, HUD_TFT_CS_PIN, 1U);
}

static void hud_spi_start_rect(const hud_dirty_rect_t *rect)
{
    if (!rect || rect->w == 0U || rect->h == 0U || rect->x >= HUD_W || rect->y >= HUD_H) return;
    uint16_t w = rect->w;
    uint16_t h = rect->h;
    if ((uint32_t)rect->x + w > HUD_W) w = (uint16_t)(HUD_W - rect->x);
    if ((uint32_t)rect->y + h > HUD_H) h = (uint16_t)(HUD_H - rect->y);

    if (s_hud_spi_sem == NULL || xTaskGetSchedulerState() != taskSCHEDULER_RUNNING) {
        hud_blit_rect_blocking(hud_work_fb, rect->x, rect->y, w, h);
        return;
    }

    (void)xSemaphoreTake(s_hud_spi_sem, 0);
    hud_set_win(rect->x, rect->y, (uint16_t)(rect->x + w - 1U), (uint16_t)(rect->y + h - 1U));

    Cy_SCB_SetTxInterruptMask(scb_10_HW, 0UL);
    Cy_SCB_SetMasterInterruptMask(scb_10_HW, 0UL);
    Cy_SCB_ClearMasterInterrupt(scb_10_HW, CY_SCB_MASTER_INTR_SPI_DONE);
    Cy_SCB_SPI_ClearRxFifo(scb_10_HW);

    s_tx_base = &hud_work_fb[(uint32_t)rect->y * HUD_W + rect->x];
    s_tx_w = w;
    s_tx_col = 0U;
    s_tx_rows_left = h;

    Cy_GPIO_Write(GPIO_PRT16, HUD_TFT_DC_PIN, 1U);
    Cy_GPIO_Write(GPIO_PRT16, HUD_TFT_CS_PIN, 0U);
    hud_spi_push_fifo();

    if (s_tx_rows_left > 0U) {
        s_hud_spi_in_flight = true;
        Cy_SCB_ClearTxInterrupt(scb_10_HW, CY_SCB_TX_INTR_LEVEL);
        Cy_SCB_SetTxInterruptMask(scb_10_HW, CY_SCB_TX_INTR_LEVEL);
    } else if (Cy_SCB_GetNumInTxFifo(scb_10_HW) > 2U) {
        s_hud_spi_in_flight = true;
        Cy_SCB_ClearMasterInterrupt(scb_10_HW, CY_SCB_MASTER_INTR_SPI_DONE);
        Cy_SCB_SetMasterInterruptMask(scb_10_HW, CY_SCB_MASTER_INTR_SPI_DONE);
    } else {
        hud_spi_wait();
        Cy_GPIO_Write(GPIO_PRT16, HUD_TFT_CS_PIN, 1U);
        s_hud_spi_in_flight = false;
    }
}

static void hud_show_toast(hud_state_t *st, const char *msg)
{
    snprintf(st->toast_msg, sizeof(st->toast_msg), "%.27s", msg);
    st->toast_ticks = 45U;
}

static void hud_display_init(void)
{
    if (s_hud_spi_sem == NULL) {
        s_hud_spi_sem = xSemaphoreCreateBinary();
    }
    s_hud_spi_in_flight = false;

    /* Boost clk_scb10 to 100 MHz (div 1) with oversample=4 -> 25.0 MHz SPI SCLK (high FPS) */
    Cy_SysClk_PeriPclkDisableDivider((en_clk_dst_t)PERI_0_GROUP_1_DIV_8_4_GRP_NUM, CY_SYSCLK_DIV_8_BIT, 4U);
    Cy_SysClk_PeriPclkSetDivider((en_clk_dst_t)PERI_0_GROUP_1_DIV_8_4_GRP_NUM, CY_SYSCLK_DIV_8_BIT, 4U, 0U);
    Cy_SysClk_PeriPclkEnableDivider((en_clk_dst_t)PERI_0_GROUP_1_DIV_8_4_GRP_NUM, CY_SYSCLK_DIV_8_BIT, 4U);

    Cy_GPIO_Pin_FastInit(GPIO_PRT16, 0U, CY_GPIO_DM_STRONG_IN_OFF, 0U, P16_0_SCB10_SPI_CLK);
    Cy_GPIO_Pin_FastInit(GPIO_PRT16, 1U, CY_GPIO_DM_STRONG_IN_OFF, 0U, P16_1_SCB10_SPI_MOSI);
    Cy_GPIO_Pin_FastInit(GPIO_PRT16, 2U, CY_GPIO_DM_HIGHZ,         1U, P16_2_SCB10_SPI_MISO);
    Cy_GPIO_SetSlewRate(GPIO_PRT16, 0U, CY_GPIO_SLEW_FAST);
    Cy_GPIO_SetDriveSel(GPIO_PRT16, 0U, CY_GPIO_DRIVE_1_8);
    Cy_GPIO_SetSlewRate(GPIO_PRT16, 1U, CY_GPIO_SLEW_FAST);
    Cy_GPIO_SetDriveSel(GPIO_PRT16, 1U, CY_GPIO_DRIVE_1_8);

    Cy_GPIO_Pin_FastInit(GPIO_PRT16, HUD_TFT_CS_PIN,  CY_GPIO_DM_STRONG_IN_OFF, 1U, HSIOM_SEL_GPIO);
    Cy_GPIO_Pin_FastInit(GPIO_PRT16, HUD_TFT_DC_PIN,  CY_GPIO_DM_STRONG_IN_OFF, 1U, HSIOM_SEL_GPIO);
    Cy_GPIO_Pin_FastInit(GPIO_PRT16, HUD_TFT_RST_PIN, CY_GPIO_DM_STRONG_IN_OFF, 1U, HSIOM_SEL_GPIO);
    Cy_GPIO_Pin_FastInit(HUD_TCH_CS_PORT, HUD_TCH_CS_PIN, CY_GPIO_DM_STRONG_IN_OFF, 1U, HSIOM_SEL_GPIO);
    Cy_GPIO_Pin_FastInit(HUD_TFT_BL_PORT, HUD_TFT_BL_PIN, CY_GPIO_DM_STRONG_IN_OFF, 1U, HSIOM_SEL_GPIO);

    cy_stc_scb_spi_config_t cfg = scb_10_config;
    cfg.oversample = 4UL;
    cfg.enableMisoLateSample = true;
    Cy_SCB_SPI_Disable(scb_10_HW, &hud_spi_ctx);
    Cy_SCB_SPI_Init(scb_10_HW, &cfg, &hud_spi_ctx);
    Cy_SCB_SetTxInterruptMask(scb_10_HW, 0UL);
    Cy_SCB_SetRxInterruptMask(scb_10_HW, 0UL);
    Cy_SCB_SetMasterInterruptMask(scb_10_HW, 0UL);
    Cy_SCB_SPI_Enable(scb_10_HW);

    cy_stc_sysint_t spi10_intr_cfg = { .intrSrc = scb_10_IRQ, .intrPriority = 4UL };
    (void)Cy_SysInt_Init(&spi10_intr_cfg, &hud_scb10_isr);
    NVIC_EnableIRQ(scb_10_IRQ);

    Cy_GPIO_Write(GPIO_PRT16, HUD_TFT_RST_PIN, 1U); Cy_SysLib_Delay(10U);
    Cy_GPIO_Write(GPIO_PRT16, HUD_TFT_RST_PIN, 0U); Cy_SysLib_Delay(40U);
    Cy_GPIO_Write(GPIO_PRT16, HUD_TFT_RST_PIN, 1U); Cy_SysLib_Delay(120U);

    hud_tft_cmd(0x01U); Cy_SysLib_Delay(120U);
    hud_tft_cmd(0x11U); Cy_SysLib_Delay(120U);
    hud_tft_cmd(0x20U);
    hud_tft_cmd(0x3AU); hud_tft_d8(0x55U);
    hud_tft_cmd(0x36U); hud_tft_d8(0x28U);
    hud_tft_cmd(0x13U);
    hud_tft_cmd(0x29U); Cy_SysLib_Delay(40U);

    hud_fb_desc->width        = (uint16_t)HUD_W;
    hud_fb_desc->height       = (uint16_t)HUD_H;
    hud_fb_desc->fmt          = 0U; /* RGB565_LE */
    hud_fb_desc->meta         = 0U;
    hud_fb_desc->work_fb_addr = HUD_WORK_FB_ADDR;
    hud_fb_desc->frame_seq    = 0U;
    __DMB();
    hud_fb_desc->magic        = HUD_FB_DESC_MAGIC;
    __DMB();
    hud_render_reset_cache();
}

static void hud_tft_sleep(bool sleep)
{
    if (sleep) {
        Cy_GPIO_Write(HUD_TFT_BL_PORT, HUD_TFT_BL_PIN, 0U);
        hud_tft_cmd(0x28U); /* DISPOFF */
        hud_tft_cmd(0x10U); /* SLPIN */
        vTaskDelay(pdMS_TO_TICKS(10));
    } else {
        hud_tft_cmd(0x11U); /* SLPOUT */
        vTaskDelay(pdMS_TO_TICKS(120));
        hud_tft_cmd(0x29U); /* DISPON */
        hud_render_reset_cache();
        Cy_GPIO_Write(HUD_TFT_BL_PORT, HUD_TFT_BL_PIN, 1U);
    }
}

static uint16_t hud_touch_read16(uint8_t cmd)
{
    for (int b = 7; b >= 0; b--) {
        Cy_GPIO_Write(GPIO_PRT16, 1U, (cmd >> b) & 1U);
        Cy_SysLib_DelayUs(3U);
        Cy_GPIO_Write(GPIO_PRT16, 0U, 1U);
        Cy_SysLib_DelayUs(3U);
        Cy_GPIO_Write(GPIO_PRT16, 0U, 0U);
    }
    Cy_GPIO_Write(GPIO_PRT16, 1U, 0U);
    uint16_t r16 = 0U;
    for (int b = 15; b >= 0; b--) {
        Cy_GPIO_Write(GPIO_PRT16, 0U, 1U);
        Cy_SysLib_DelayUs(3U);
        if (Cy_GPIO_Read(GPIO_PRT16, 2U) != 0U) r16 |= (uint16_t)(1U << b);
        Cy_GPIO_Write(GPIO_PRT16, 0U, 0U);
        Cy_SysLib_DelayUs(3U);
    }
    return (uint16_t)((r16 >> 3) & 0x0FFFU);
}

static bool hud_read_touch(hud_state_t *st, uint16_t *px, uint16_t *py)
{
    hud_spi_sync();

    Cy_GPIO_Pin_FastInit(GPIO_PRT16, 0U, CY_GPIO_DM_STRONG_IN_OFF, 0U, HSIOM_SEL_GPIO);
    Cy_GPIO_Pin_FastInit(GPIO_PRT16, 1U, CY_GPIO_DM_STRONG_IN_OFF, 0U, HSIOM_SEL_GPIO);
    Cy_GPIO_Pin_FastInit(GPIO_PRT16, 2U, CY_GPIO_DM_PULLUP,         1U, HSIOM_SEL_GPIO);
    Cy_GPIO_Write(GPIO_PRT16, HUD_TFT_CS_PIN, 1U);
    Cy_GPIO_Write(HUD_TCH_CS_PORT, HUD_TCH_CS_PIN, 0U);

    (void)hud_touch_read16(0x81U);
    st->last_z1 = hud_touch_read16(0xB1U);
    st->last_rx = hud_touch_read16(0xD1U);
    st->last_ry = hud_touch_read16(0x90U);

    Cy_GPIO_Write(HUD_TCH_CS_PORT, HUD_TCH_CS_PIN, 1U);
    Cy_GPIO_Pin_FastInit(GPIO_PRT16, 0U, CY_GPIO_DM_STRONG_IN_OFF, 0U, P16_0_SCB10_SPI_CLK);
    Cy_GPIO_Pin_FastInit(GPIO_PRT16, 1U, CY_GPIO_DM_STRONG_IN_OFF, 0U, P16_1_SCB10_SPI_MOSI);
    Cy_GPIO_Pin_FastInit(GPIO_PRT16, 2U, CY_GPIO_DM_HIGHZ,         1U, P16_2_SCB10_SPI_MISO);
    Cy_GPIO_SetSlewRate(GPIO_PRT16, 0U, CY_GPIO_SLEW_FAST);
    Cy_GPIO_SetDriveSel(GPIO_PRT16, 0U, CY_GPIO_DRIVE_1_8);
    Cy_GPIO_SetSlewRate(GPIO_PRT16, 1U, CY_GPIO_SLEW_FAST);
    Cy_GPIO_SetDriveSel(GPIO_PRT16, 1U, CY_GPIO_DRIVE_1_8);

    if (st->last_z1 < 60U || st->last_z1 > 3980U ||
        st->last_rx < 80U || st->last_rx > 4000U ||
        st->last_ry < 80U || st->last_ry > 4000U) {
        return false;
    }

    int sx = 320 - (((int)st->last_ry - 300) * 320 / 3200);
    int sy = 240 - (((int)st->last_rx - 350) * 240 / 3150);
    if (sx < 0) sx = 0;
    if (sx >= (int)HUD_W) sx = (int)HUD_W - 1;
    if (sy < 0) sy = 0;
    if (sy >= (int)HUD_H) sy = (int)HUD_H - 1;
    *px = (uint16_t)sx;
    *py = (uint16_t)sy;
    return true;
}

static void hud_boot_begin(void)
{
    hud_spi_sync();
    const hud_theme_t *t = hud_get_theme(0U);
    hud_fb_fill(hud_work_fb, 0, 0, (int)HUD_W, (int)HUD_H, t->panel);
    hud_fb_chamfer(hud_work_fb, 6, 6, 308, 228, 8, t->primary, t->panel);
    hud_fb_text(hud_work_fb, 18, 16, "KEPLER // SYSTEM CHECK", 1, t->accent);
    hud_fb_text(hud_work_fb, 234, 16, "EDGE CITY", 1, t->text_hi);
    hud_fb_line(hud_work_fb, 14, 28, 306, 28, t->dim);
    hud_fb_chamfer(hud_work_fb, 18, 200, 284, 20, 4, t->primary, t->panel);
    hud_blit_rect_blocking(hud_work_fb, 0U, 0U, HUD_W, HUD_H);
}

static void hud_boot_log_line(int row, const char *msg, int pct, bool ok)
{
    hud_spi_sync();
    const hud_theme_t *t = hud_get_theme(0U);
    board_io_boot_light((uint8_t)(75 + pct / 4));
    int y = 36 + row * 18;
    if (y < 192) {
        hud_fb_fill(hud_work_fb, 14, y - 2, 290, 14, t->panel);
        hud_fb_text(hud_work_fb, 18, y, msg, 1, ok ? t->primary : t->warn);
        hud_blit_rect_blocking(hud_work_fb, 14U, (uint16_t)(y - 2), 290U, 14U);
    }
    char percent[8];
    snprintf(percent, sizeof(percent), "%d%%", pct);
    hud_fb_fill(hud_work_fb,18,180,284,12,t->panel);
    hud_fb_text(hud_work_fb,20,182,pct==100 ? "CHECK COMPLETE" : "INITIALIZING",1,t->text_hi);
    hud_fb_text(hud_work_fb,274,182,percent,1,t->accent);
    hud_fb_seg_bar(hud_work_fb,22,204,276,12,pct,t->accent,t->dim);
    hud_blit_rect_blocking(hud_work_fb,18U,180U,284U,38U);
}

static void hud_draw_chrome(const hud_state_t *st)
{
    hud_spi_sync();
    hud_render_chrome(hud_static_fb, (uint8_t)st->screen, st->theme_id, (uint8_t)st->detail_id);
    hud_render_reset_cache();
}

static void hud_draw_dynamic(const hud_state_t *st)
{
    hud_spi_sync();

    const uint16_t *orb_ptr = NULL;
    if (AEGIS_TTS_IPC->magic == AEGIS_TTS_MAGIC && AEGIS_TTS_IPC->orb_ack_seq > 0U) {
        orb_ptr = AEGIS_TTS_IPC->orb_fb;
    }

    hud_dirty_list_t dirty;
    hud_render_dynamic(st, hud_static_fb, hud_work_fb, orb_ptr, &dirty);

    hud_fb_desc->meta = (uint16_t)((((uint16_t)st->theme_id & 0x0FU) << 8) |
                                   (((uint16_t)st->detail_id & 0x0FU) << 4) |
                                   ((uint16_t)st->screen & 0x0FU));
    __DMB();
    hud_fb_desc->frame_seq++;
    __DMB();

    for (uint8_t i = 0U; i < dirty.count; i++) {
        hud_spi_sync();
        hud_spi_start_rect(&dirty.rects[i]);
    }
}

#endif /* CYBER_HUD_H */
