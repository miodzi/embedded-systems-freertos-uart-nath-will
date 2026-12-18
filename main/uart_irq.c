/**
 * @file uart_irq.c
 * @brief UART2 hardware configuration and CPU1 receive interrupt handler.
 *
 * Drain the hardware RX FIFO, acknowledge interrupt causes, and signal the receive task.
 */

#include "uart_irq.h"

#include "app_config.h"
#include "driver/uart.h"
#include "esp_intr_alloc.h"
#include "esp_log.h"
#include "hal/uart_ll.h"
#include "soc/interrupts.h"
#include "soc/uart_reg.h"

enum {
    RX_FIFO_THRESHOLD = 8,
    RX_TIMEOUT_BIT_TIMES = 24,
    RX_IRQ_MASK = UART_RXFIFO_FULL_INT_ST_M | UART_RXFIFO_TOUT_INT_ST_M |
                  UART_RXFIFO_OVF_INT_ST_M,
};

_Static_assert(RX_IRQ_MASK == (UART_RXFIFO_FULL_INT_CLR_M | UART_RXFIFO_TOUT_INT_CLR_M |
                               UART_RXFIFO_OVF_INT_CLR_M),
               "RX status and write-one-to-clear bits must match");
_Static_assert(__atomic_always_lock_free(sizeof(uint32_t), 0),
               "The ISR requires lock-free 32-bit atomic increments");

/**
 * @brief Configure the UART2 pins and line format with interrupt sources masked.
 * @return ESP_OK or the configuration error.
 * @note EXECUTION CONTEXT: ESP-IDF initialization task before RX starts.
 * @note SCHEDULING: Performs peripheral configuration without waiting on the UART tasks.
 * @note CONCURRENCY: Exclusive peripheral setup before the ISR is registered.
 */
esp_err_t SE_UART2_Configure(void)
{
    /*
     * TODO(student) Configure UART2 for 115200 baud, 8 data bits, no parity,
     * one stop bit, no hardware flow control and the APB clock. Keep all
     * interrupts masked and clear pending flags before routing TX to GPIO25
     * and RX to GPIO26. Propagate configuration and routing failures.
     * See main/app_config.h, driver/uart.h, hal/uart_types.h,
     * soc/clk_tree_defs.h and hal/uart_ll.h.
     */
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_APB,
    };

    esp_err_t error = uart_param_config(UART_NUM_2, &uart_config);
    if (error != ESP_OK)
        return error;

    uart_ll_disable_intr_mask(&UART2, UART_LL_INTR_MASK);
    uart_ll_clr_intsts_mask(&UART2, UART_LL_INTR_MASK);

    error = uart_set_pin(UART_NUM_2, UART_TX_GPIO, UART_RX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (error != ESP_OK)
        return error;

    if (error != ESP_OK) {
        return error;
    }
    return ESP_ERR_NOT_SUPPORTED;
}

/**
 * @brief Drain one FIFO snapshot, acknowledge enabled RX causes and signal receive progress.
 * @param arg Pointer to the service-owned RX channel.
 * @note EXECUTION CONTEXT: UART2 level 1 interrupt on CPU1. Hardware interrupt level is independent of task priority.
 * @note SCHEDULING: Never blocks. May make RX READY and request a local yield at interrupt exit.
 * @note CONCURRENCY: Sole ring producer. Overflow takes precedence over delivering bytes from the snapshot. Release ordering publishes a loss generation.
 */
static void Sa_UART2_IRQHandler(void *arg)
{
    uart_rx_channel_t *channel = arg;
    uint32_t status = uart_ll_get_intsts_mask(&UART2) & RX_IRQ_MASK;
    bool fifo_overflow = (status & UART_RXFIFO_OVF_INT_ST_M) != 0;
    bool deposited = false;
    uint32_t dropped = 0;

    if (status != 0) {
        // Snapshot the depth so the drain has a finite bound even after overflow.
        uint32_t count = uart_ll_get_rxfifo_len(&UART2);
        for (uint32_t i = 0; i < count; ++i) {
            uint8_t byte;
            uart_ll_read_rxfifo(&UART2, &byte, 1);
            if (!fifo_overflow) {
                if (SE_Ring_PushFromISR(&channel->ring, byte)) {
                    deposited = true;
                } else {
                    ++dropped;
                }
            }
        }
    }

    if (fifo_overflow) {
        channel->fifo_overflows++;
    }

    if (dropped) {
        channel->ring_dropped_bytes += dropped;
    }
    if (fifo_overflow || dropped) {
        atomic_fetch_add_explicit(&channel->loss_generation, 1, memory_order_release);
    }

    uart_ll_clr_intsts_mask(&UART2, status);
    if (deposited || fifo_overflow || dropped) {
        BaseType_t woken = pdFALSE;
        // @SCHED_EVENT: May make the CPU1 RX task READY if it is waiting.
        xSemaphoreGiveFromISR(channel->rx_event, &woken);
        if (woken == pdTRUE) {
            // @SCHED_EVENT: Request a local scheduling decision at interrupt exit.
            portYIELD_FROM_ISR();
        }
    }
}

/**
 * @brief Bind the UART2 interrupt source to the current CPU1 interrupt matrix.
 * @param channel Lifetime-stable context passed to the ISR.
 * @return ESP_OK or an allocation or affinity error.
 * @note EXECUTION CONTEXT: RX task on CPU1 during startup.
 * @note SCHEDULING: Registers a handler while UART sources are still masked.
 * @note CONCURRENCY: The RX task exclusively owns interrupt setup.
 */
static esp_err_t Si_UART2_InstallInterrupt(uart_rx_channel_t *channel)
{
    if (xPortGetCoreID() != UART_RX_CORE) {
        return ESP_ERR_INVALID_STATE;
    }
    intr_handle_t uart_interrupt;
    esp_err_t error = esp_intr_alloc(ETS_UART2_INTR_SOURCE, ESP_INTR_FLAG_LEVEL1,
                                    Sa_UART2_IRQHandler, channel, &uart_interrupt);
    if (error == ESP_OK) {
        int cpu = esp_intr_get_cpu(uart_interrupt);
        if (cpu != UART_RX_CORE) {
            return ESP_ERR_INVALID_STATE;
        }
        ESP_LOGI("UART2", "Level 1 interrupt allocated on CPU%d, interrupt %d",
                 cpu, esp_intr_get_intno(uart_interrupt));
    }
    return error;
}

/**
 * @brief Install the handler before enabling FIFO full, timeout and overflow sources.
 * @param channel Initialized RX ring, semaphore and counters.
 * @return ESP_OK or the interrupt setup error.
 * @note EXECUTION CONTEXT: RX task on CPU1 at priority 6, once during startup.
 * @note SCHEDULING: Enabling sources can allow UART2 to interrupt CPU1 immediately.
 * @note CONCURRENCY: The handler receives the already initialized channel before hardware is unmasked.
 */
esp_err_t SE_UART2_StartRx(uart_rx_channel_t *channel)
{
    esp_err_t error = Si_UART2_InstallInterrupt(channel);
    if (error != ESP_OK) {
        return error;
    }

     /*
 * TODO
 *
 * - Reset the RX FIFO:
 *   Call uart_ll_rxfifo_rst().
 *   Parameter: &UART2 (soc/uart_struct.h).
 *
 * - Set the RX FIFO-full threshold to 8 bytes:
 *   Call uart_ll_set_rxfifo_full_thr().
 *   Parameter 1: &UART2 (soc/uart_struct.h).
 *   Parameter 2: RX_FIFO_THRESHOLD (defined in this file).
 *
 * - Set the RX timeout to 24 bit times:
 *   Call uart_ll_set_rx_tout().
 *   Parameter 1: &UART2 (soc/uart_struct.h).
 *   Parameter 2: RX_TIMEOUT_BIT_TIMES (defined in this file).
 *
 * - Clear all pending UART2 interrupts:
 *   Call uart_ll_clr_intsts_mask().
 *   Parameter 1: &UART2 (soc/uart_struct.h).
 *   Parameter 2: UART_LL_INTR_MASK (hal/uart_ll.h).
 *
 * - Enable RX FIFO-full, timeout and overflow interrupts:
 *   Call uart_ll_ena_intr_mask().
 *   Parameter 1: &UART2 (soc/uart_struct.h).
 *   Parameter 2: RX_IRQ_MASK (defined in this file).
 *
 * - Return ESP_OK once the configuration is complete.
 *
 * All UART low-level APIs are defined in hal/uart_ll.h.
 */

    uart_ll_rxfifo_rst(&UART2);
    uart_ll_set_rxfifo_full_thr(&UART2, RX_FIFO_THRESHOLD);
    uart_ll_set_rx_tout(&UART2, RX_TIMEOUT_BIT_TIMES);
    uart_ll_clr_intsts_mask(&UART2, UART_LL_INTR_MASK);
    uart_ll_ena_intr_mask(&UART2, RX_IRQ_MASK);

    return ESP_OK;
}
