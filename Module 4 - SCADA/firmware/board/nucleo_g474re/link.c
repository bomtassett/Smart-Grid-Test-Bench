/*
 * THE CITADEL - DEPARTMENT OF ELECTRICAL & COMPUTER ENGINEERING
 * Engineer:  Thomas Bassett
 * Created:   2026-11-25
 * Modified:  2026-11-29
 *
 * Project:   Smart Grid Test Bench
 * Module:    M4 - Supervisory Control and Data Acquisition (SCADA)
 * Level:     1C - Local Controllers
 * File:      TRIP Input & Controller Link Receiver, NUCLEO-G474RE (ICD-4; CAP-M4-36).
 *
 * Purpose:   Passes each TRIP edge to node application as it arrives, and collects controller
 *            frames received on USART1 for main loop.
 *
 * Notes:     TRIP: PB4, rising edge (active high, D-53), pull-down; edge within TRIP_HOLDOFF_MS of
 *            accepted edge is ignored.
 *            Controller frames: USART1 receive on PC5, 8N1; frame ends @ receiver timeout.
 *            PROVISIONAL until Module 2 fw header is shared: bit rate and framing of link.
 *            Node frames to controller (PC4) are not sent yet.
 */
#include "board.h"
#include "icd4.h"
#include "stm32g4xx_ll_bus.h"
#include "stm32g4xx_ll_exti.h"
#include "stm32g4xx_ll_gpio.h"
#include "stm32g4xx_ll_system.h"
#include "stm32g4xx_ll_usart.h"

static uint8_t           s_rx[ICD4_CTRL_LEN + 8u];   /* frame being received */
static volatile size_t   s_rx_len;                   /* length of that frame */
static volatile bool     s_rx_bad;                   /* true = frame has line error or is too long */
static volatile bool     s_rx_ready;                 /* true = complete frame waits for main loop */
static volatile uint32_t s_trip_ms;                  /* time of last accepted TRIP edge (ms) */
static volatile bool     s_tripped;                  /* true = TRIP edge has been accepted */

/* TRIP edge: time-stamp it in node application. */
void EXTI4_IRQHandler(void)
{
    if (LL_EXTI_IsActiveFlag_0_31(LL_EXTI_LINE_4)) {
        LL_EXTI_ClearFlag_0_31(LL_EXTI_LINE_4);
        uint32_t now = board_millis();
        if (!s_tripped || (uint32_t)(now - s_trip_ms) >= TRIP_HOLDOFF_MS) {
            s_tripped = true;
            s_trip_ms = now;
            node_app_trip(&g_node);
        }
    }
}

/* receive chars of controller frame; end frame on receiver timeout. */
void USART1_IRQHandler(void)
{
    uint32_t isr = USART1->ISR;

    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) {
        USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
        if ((isr & USART_ISR_RXNE) || s_rx_len > 0u) {
            s_rx_bad = true;
        }
    }
    if (isr & USART_ISR_RXNE) {
        uint8_t b = (uint8_t)USART1->RDR;
        if (!s_rx_ready) {   /* chars are dropped while frame waits for main loop */
            if (s_rx_len < sizeof s_rx) {
                s_rx[s_rx_len++] = b;
            } else {
                s_rx_bad = true;
            }
        }
    }
    if (isr & USART_ISR_RTOF) {
        USART1->ICR = USART_ICR_RTOCF;
        if (!s_rx_ready) {
            if (s_rx_len > 0u && !s_rx_bad) {
                s_rx_ready = true;   /* frame complete */
            } else {
                if (s_rx_len > 0u) {
                    g_diag.link_errors++;
                }
                s_rx_len = 0;
                s_rx_bad = false;
            }
        }
    }
}

/* prepare TRIP input and controller link receiver. */
void link_init(void)
{
    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOB | LL_AHB2_GRP1_PERIPH_GPIOC);
    LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_SYSCFG | LL_APB2_GRP1_PERIPH_USART1);

    /* TRIP: PB4, rising edge */
    LL_GPIO_SetPinPull(GPIOB, LL_GPIO_PIN_4, LL_GPIO_PULL_DOWN);   /* idle level held w/ no source connected */
    LL_GPIO_SetPinMode(GPIOB, LL_GPIO_PIN_4, LL_GPIO_MODE_INPUT);
    LL_SYSCFG_SetEXTISource(LL_SYSCFG_EXTI_PORTB, LL_SYSCFG_EXTI_LINE4);
    LL_EXTI_DisableFallingTrig_0_31(LL_EXTI_LINE_4);
    LL_EXTI_EnableRisingTrig_0_31(LL_EXTI_LINE_4);
    LL_EXTI_ClearFlag_0_31(LL_EXTI_LINE_4);
    LL_EXTI_EnableIT_0_31(LL_EXTI_LINE_4);
    NVIC_SetPriority(EXTI4_IRQn, PRIO_SAMPLING);
    NVIC_EnableIRQ(EXTI4_IRQn);

    /* controller frames: USART1 receive on PC5 */
    LL_GPIO_SetAFPin_0_7(GPIOC, LL_GPIO_PIN_5, LL_GPIO_AF_7);
    LL_GPIO_SetPinPull(GPIOC, LL_GPIO_PIN_5, LL_GPIO_PULL_UP);   /* idle level held w/ no controller connected */
    LL_GPIO_SetPinMode(GPIOC, LL_GPIO_PIN_5, LL_GPIO_MODE_ALTERNATE);
    LL_USART_SetTransferDirection(USART1, LL_USART_DIRECTION_RX);
    LL_USART_ConfigCharacter(USART1, LL_USART_DATAWIDTH_8B, LL_USART_PARITY_NONE, LL_USART_STOPBITS_1);
    LL_USART_SetBaudRate(USART1, SYSCLK_HZ, LL_USART_PRESCALER_DIV1, LL_USART_OVERSAMPLING_16, ICD4_BAUD);
    LL_USART_SetRxTimeout(USART1, ICD4_IDLE_BITS);
    LL_USART_EnableRxTimeout(USART1);
    LL_USART_Enable(USART1);
    LL_USART_EnableIT_RXNE_RXFNE(USART1);
    LL_USART_EnableIT_RTO(USART1);
    NVIC_SetPriority(USART1_IRQn, PRIO_RS485);
    NVIC_EnableIRQ(USART1_IRQn);
}

/* return true, and frame, when complete controller frame is waiting. */
bool link_frame(const uint8_t **frame, size_t *len)
{
    if (!s_rx_ready) {
        return false;
    }
    *frame = s_rx;
    *len = s_rx_len;
    return true;
}

/* drop frame and resume receiving. */
void link_release(void)
{
    s_rx_len = 0;
    s_rx_bad = false;
    s_rx_ready = false;
}
