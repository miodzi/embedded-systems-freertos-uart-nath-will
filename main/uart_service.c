/**
 * @file uart_service.c
 * @brief UART service initialization and application-facing API.
 *
 * Own the queues and shared task state and coordinate startup.
 */

#include "uart_service.h"

#include <stdlib.h>

#include "app_config.h"
#include "application_task.h"
#include "esp_log.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "uart_tasks.h"
#include "uart_irq.h"

static const char *const TAG = "UART service";
static QueueHandle_t tx_queue;
static QueueHandle_t rx_queue;
static uart_rx_channel_t rx_channel;

static uart_tx_task_args_t tx_args;
static uart_rx_task_args_t rx_args = { .channel = &rx_channel };
static uint32_t tx_queue_errors;

/**
 * @brief Submit one application frame to the UART TX queue.
 * @param frame Source frame copied into the queue.
 * @param wait Maximum queue wait in ticks.
 * @return True if the queue accepted the frame.
 * @note EXECUTION CONTEXT: Application task on CPU0 at priority 4.
 * @note SCHEDULING: May block when full or make TX READY. A remote yield is conditional.
 * @note CONCURRENCY: FreeRTOS synchronizes the queue. Only Application counts failed submissions.
 */
bool SE_UART_Send(const frame_t *frame, TickType_t wait)
{
    // @SCHED_EVENT: May block CPU0 if TX queue is full and wait is nonzero.
    // @SCHED_EVENT: On success, may make TX READY and request a yield on CPU1.
    if (xQueueSend(tx_queue, frame, wait) == pdPASS) {
        return true;
    }
    tx_queue_errors++;
    return false;
}

/**
 * @brief Retrieve one decoded frame from the UART RX queue.
 * @param frame Destination for the frame copy.
 * @param wait Maximum queue wait in ticks.
 * @return True if a frame was copied.
 * @note EXECUTION CONTEXT: Application task on CPU0 at priority 4.
 * @note SCHEDULING: May block if the RX queue is empty and the wait is nonzero.
 * @note CONCURRENCY: RX is the producer and never waits for space.
 */
bool SE_UART_Receive(frame_t *frame, TickType_t wait)
{
    // @SCHED_EVENT: Application may block if RX queue is empty and wait is nonzero.
    return xQueueReceive(rx_queue, frame, wait) == pdPASS;
}

/**
 * @brief Configure UART2, create shared RTOS objects, and launch the RX task.
 * @note EXECUTION CONTEXT: ESP-IDF initialization task, CPU0 in this project.
 * @note SCHEDULING: RX may become READY on CPU1 after its creation.
 * @note CONCURRENCY: All shared objects and task arguments are initialized before RX can use them.
 */
void SE_UART_Start(void)
{
    ESP_ERROR_CHECK(SE_UART2_Configure());
    /*
     * TODO Create two queues of 16 complete frames each and an
     * initially empty binary RX event semaphore.
     * See freertos/queue.h, freertos/semphr.h, freertos/task.h,
     * freertos/idf_additions.h, main/uart_tasks.h and main/app_config.h
     * for the entry point, stack size in bytes, priorities and affinities.
     */

    /*tx_queue = xQueueCreate(TX_QUEUE_DEPTH, ... );
    rx_queue = xQueueCreate(RX_QUEUE_DEPTH, ...);*/ 
    tx_queue = xQueueCreate(TX_QUEUE_DEPTH, sizeof(frame_t));
    rx_queue = xQueueCreate(RX_QUEUE_DEPTH, sizeof(frame_t));

    tx_queue = NULL;
    rx_queue = NULL;


    /**rx_event.rx_event = xSemaphoreCreateBinary(); */
    rx_channel.rx_event = xSemaphoreCreateBinary();


    rx_channel.rx_event = NULL;
    if (!tx_queue || !rx_queue || !rx_channel.rx_event) {
        ESP_LOGE(TAG, "Could not allocate queues or RX semaphore");
        abort();
    }
    tx_args.queue = tx_queue;
    rx_args.queue = rx_queue;


    /**TODO start RX on CPU1 at priority 6 with its persistent
     * state. Replace both the handle placeholders and the RX creation result. 
    xTaskCreatePinnedToCore(Sa_UART_RxTask, "uart_rx", UART_RX_STACK_BYTES, &rx_args,
                               UART_RX_PRIORITY, NULL, UART_RX_CORE) != pdPASS)
     
     TODO => Use the upper call, and store the return value of xTaskCreatePinnedToCore in rx_created 
     to detect if creation has worked. 
     */

    BaseType_t rx_created = xTaskCreatePinnedToCore(Sa_UART_RxTask, "uart_rx", UART_RX_STACK_BYTES, &rx_args,
                               UART_RX_PRIORITY, NULL, UART_RX_CORE);
    if (rx_created != pdPASS) {
        ESP_LOGE(TAG, "Could not create RX task");
        abort();
    }
}

/**
 * @brief Launch TX and Application after the RX interrupt is ready.
 * @note EXECUTION CONTEXT: RX task on CPU1 at priority 6, called once during startup.
 * @note SCHEDULING: TX and Application may become READY on their assigned cores.
 * Application can run on CPU0 before this call returns.
 * @note CONCURRENCY: Task arguments point to initialized service-owned storage with firmware lifetime.
 */
void SE_UART_CreateTxAndApplicationTasks(void)
{
    /*
     * TODO Start TX on CPU1 at priority 5 with its persistent
     * state. See freertos/task.h,
     * freertos/idf_additions.h, main/uart_tasks.h, main/application_task.h
     * and main/app_config.h for task declarations and stack sizes in bytes.
     */
    BaseType_t tx_created = pdFAIL;
    BaseType_t app_created = pdFAIL;

     /** TODO 1   BaseType_t tx_created = xTaskCreatePinnedToCore(Sa_UART_TxTask, "uart_tx", UART_TX_STACK_BYTES,
                                                   &tx_args, UART_TX_PRIORITY, NULL, UART_TX_CORE);
     */

    tx_created = xTaskCreatePinnedToCore(Sa_UART_TxTask, "uart_tx", UART_TX_STACK_BYTES,
                    &tx_args, UART_TX_PRIORITY, NULL, UART_TX_CORE);

    if (tx_created == pdPASS) {
        app_created = pdFAIL;
    }

    /** TODO 2  app_created = xTaskCreatePinnedToCore(Sa_Application_Task, "application", APP_STACK_BYTES, NULL,
                               APP_PRIORITY, NULL, APP_CORE) != pdPASS) */
    app_created = xTaskCreatePinnedToCore(Sa_Application_Task, "application", APP_STACK_BYTES, NULL,
                               APP_PRIORITY, NULL, APP_CORE);
    if (tx_created != pdPASS || app_created != pdPASS) {
        ESP_LOGE(TAG, "Could not create TX or application task");
        abort();
    }
}
