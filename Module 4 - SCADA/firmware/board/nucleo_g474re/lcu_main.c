/*
 * THE CITADEL - DEPARTMENT OF ELECTRICAL & COMPUTER ENGINEERING
 * Engineer:  Thomas Bassett
 * Created:   2026-11-26
 * Modified:  2026-11-30
 *
 * Project:   Smart Grid Test Bench
 * Module:    M4 - Supervisory Control and Data Acquisition (SCADA)
 * Level:     1C - Local Controllers (stand-in)
 * File:      Stand-in Load Control Unit, NUCLEO-G474RE.
 *
 * Purpose:   Stands in for Module 3 load controller in stand-alone tests of Module 4. Host shed
 *            command is received over seg 2, each contact output is set to match it, and contact
 *            states are reported back, as ICD-6 defines.
 *
 * Notes:     LCU: load control unit. Contact: one load relay. Shed: commanded open.
 *            No relay is driven. Contact i is output PCi (i = 0..7): high = open, low = closed.
 *            An LED w/ series resistor on each output shows contact states.
 *            USART3 PB10 TX, PB11 RX, PB5 driver enable; 19 200 bit/s, 8N1; slave address 11.
 *            Built w/ -DNODE_LCU (make NODE=LCU).
 */
#include "board.h"
#include "lcu_regs.h"
#include "stm32g4xx_ll_bus.h"
#include "stm32g4xx_ll_gpio.h"

board_diag_t g_diag;   /* diagnostic counters */

static lcu_regs_t        s_lcu;               /* LCU register bank */
static mb_slave_t        s_slave;             /* Modbus slave description */
static mb_stats_t        s_stats;             /* Modbus frame counters */
static uint8_t           s_rsp[MB_MAX_ADU];   /* response buffer */
static volatile uint32_t s_ms;                /* time since start-up (ms) */

/* ---------------------------------------------------------------- time base */
/* 1 ms tick: advance time base. */
void SysTick_Handler(void)
{
    s_ms++;
}

/* return time since start-up (ms). */
uint32_t board_millis(void)
{
    return s_ms;
}

/* ----------------------------------------------------------- contact outputs */
/* set contact outputs PC0..PC7 (bit i = 1: contact i open). */
static void contacts_apply(uint16_t bits)
{
    LL_GPIO_WriteOutputPort(GPIOC, (LL_GPIO_ReadOutputPort(GPIOC) & ~(uint32_t)LCU_CONTACT_MASK) | (bits & LCU_CONTACT_MASK));
}

/* prepare contact outputs; every contact closed. */
static void contacts_init(void)
{
    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOC);
    contacts_apply(0u);
    for (uint32_t i = 0; i < LCU_CONTACTS; i++) {
        LL_GPIO_SetPinOutputType(GPIOC, 1u << i, LL_GPIO_OUTPUT_PUSHPULL);
        LL_GPIO_SetPinMode(GPIOC, 1u << i, LL_GPIO_MODE_OUTPUT);
    }
}

/* stop on hard fault: bus released, every contact closed. */
void HardFault_Handler(void)
{
    __disable_irq();
    LL_GPIO_ResetOutputPin(GPIOB, LL_GPIO_PIN_5);
    contacts_apply(0u);
    for (;;) {
        LL_GPIO_TogglePin(GPIOA, LL_GPIO_PIN_5);
        for (volatile uint32_t n = 0; n < 1500000u; n++) {
        }
    }
}

/* ------------------------------------------------------------------ console */
/* print 16-bit value as 0xHHHH. */
static void put_hex(uint16_t v)
{
    static const char hex[] = "0123456789ABCDEF";
    char b[7] = {'0', 'x', hex[(v >> 12) & 15u], hex[(v >> 8) & 15u], hex[(v >> 4) & 15u], hex[v & 15u], '\0'};
    dbg_puts(b);
}

/* print start-up banner. */
static void banner(void)
{
    dbg_puts("\nSGTB Module 4 " NODE_NAME "  address ");
    dbg_u32(NODE_ADDRESS);
    dbg_puts("  ");
    dbg_u32(RS485_BAUD);
    dbg_puts(" bit/s\nclock: ");
    dbg_puts(g_diag.hse ? "24 MHz crystal" : "INTERNAL OSCILLATOR (crystal did not start)");
    dbg_puts("\ncontacts: ");
    dbg_u32(LCU_CONTACTS);
    dbg_puts(" on PC0 to PC7, every contact closed\n");
}

/* print status report. */
static void report(void)
{
    dbg_puts("t ");
    dbg_u32(board_millis());
    dbg_puts(" shed ");
    put_hex(s_lcu.shed);
    dbg_puts(" contacts ");
    put_hex(s_lcu.contacts);
    dbg_puts(" fault ");
    put_hex(s_lcu.fault);
    dbg_puts(" mb ok ");
    dbg_u32(s_stats.frames_ok);
    dbg_puts(" other ");
    dbg_u32(s_stats.not_for_me);
    dbg_puts(" crc ");
    dbg_u32(s_stats.crc_errors);
    dbg_puts(" exc ");
    dbg_u32(s_stats.exceptions);
    dbg_puts(" line ");
    dbg_u32(g_diag.rx_errors);
    dbg_puts("\n");
}

/* --------------------------------------------------------------------- main */
/* run start-up, then main loop. */
int main(void)
{
    g_diag.hse = clock_init();

    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOA);
    LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_5, LL_GPIO_MODE_OUTPUT);   /* LD2 */
    dbg_init();
    contacts_init();
    lcu_regs_bind(&s_lcu, &s_slave);
    banner();

    rs485_init();
    SysTick_Config(SYSCLK_HZ / 1000u);
    NVIC_SetPriority(SysTick_IRQn, PRIO_TICK);

    uint32_t t_led = 0, t_report = 0;
    for (;;) {
        const uint8_t *req;
        size_t len;
        if (rs485_frame(&req, &len)) {
            size_t n = mb_slave_process(&s_slave, req, len, s_rsp, sizeof s_rsp, &s_stats);
            if (n > 0u) {
                rs485_send(s_rsp, n);
            } else {
                rs485_release();
            }
        }

        /* shed command: contacts follow it */
        if (s_lcu.shed_changed) {
            s_lcu.shed_changed = false;
            s_lcu.contacts = s_lcu.shed;
            contacts_apply(s_lcu.contacts);
            dbg_puts("shed command ");
            put_hex(s_lcu.shed);
            dbg_puts("\n");
        }
        s_lcu.seq++;   /* heartbeat */

        uint32_t now = board_millis();
        if ((uint32_t)(now - t_led) >= (g_diag.hse ? 500u : 100u)) {   /* LD2 blink period */
            t_led = now;
            LL_GPIO_TogglePin(GPIOA, LL_GPIO_PIN_5);
        }
        if ((uint32_t)(now - t_report) >= 1000u) {
            t_report = now;
            report();
        }
    }
}
