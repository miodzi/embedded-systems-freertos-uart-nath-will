#include "application_task.h"

#include <stdint.h>

#include "app_config.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "uart_service.h"

#ifdef RTT_MEASUREMENT
#include "esp_timer.h"
#endif


/**
 * @brief Select the board role using GPIO27.
 */
static unit_role_t Si_Application_DetectRole(void)
{
    const gpio_config_t input = {
        .pin_bit_mask = UINT64_C(1) << ROLE_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    ESP_ERROR_CHECK(gpio_config(&input));

    return gpio_get_level(ROLE_GPIO) ? UNIT_A : UNIT_B;
}


/**
 * @brief UNIT A: send DATA and wait for the corresponding ACK.
 */
static void Si_Application_Client(void)
{
    uint16_t sequence = 1;

    #ifdef RTT_MEASUREMENT
    #define RTT_MAX_SAMPLES 150

    int64_t samples[RTT_MAX_SAMPLES];
    uint16_t current_sample = 0;
    #endif

    for (;;) {

        frame_t data = {
            .type = FRAME_DATA,
            .sequence = sequence,
            .length = 1,
            .payload = {0x42}
        };

        #ifdef RTT_MEASUREMENT
        int64_t t0 = esp_timer_get_time();
        #endif

        bool sent = SE_UART_Send(&data, 0);

        if (sent) {

            ESP_LOGI("UNIT A", "TX DATA seq=%u", sequence);

            frame_t response;

            bool received = SE_UART_Receive(
                &response,
                pdMS_TO_TICKS(ACK_TIMEOUT_MS)
            );

            bool valid_ack =
                received &&
                response.type == FRAME_ACK &&
                response.sequence == sequence &&
                response.length == 0;

            if (valid_ack) {
                #ifdef RTT_MEASUREMENT
                int64_t t1 = esp_timer_get_time();
                int64_t time = t1 - t0;
                samples[current_sample++] = time;

                if (current_sample >= RTT_MAX_SAMPLES)
                {
                    current_sample = 0;
                    ESP_LOGW("UNIT A", "RTT (us)");
                    for (uint16_t i = 0; i < RTT_MAX_SAMPLES; i++)
                        ESP_LOGW("UNIT A", "%llu", samples[i]);
                }
                #else
                ESP_LOGI("UNIT A", "RX ACK seq=%u", sequence);
                #endif
            } else {
                ESP_LOGW("UNIT A", "ACK missing or invalid: seq=%u",
                         sequence);
            }

        } else {
            ESP_LOGW("UNIT A", "TX Queue full");
        }

        sequence++;

        vTaskDelay(pdMS_TO_TICKS(DATA_PERIOD_MS));
    }
}


/**
 * @brief UNIT B: receive DATA and send the corresponding ACK.
 */
static void Si_Application_Server(void)
{
    for (;;) {

        frame_t request;

        bool received = SE_UART_Receive(
            &request,
            portMAX_DELAY
        );

        if (!received || request.type != FRAME_DATA) {
            continue;
        }

        ESP_LOGI("UNIT B", "RX DATA seq=%u", request.sequence);

        frame_t ack = {
            .type = FRAME_ACK,
            .sequence = request.sequence,
            .length = 0
        };

        bool sent = SE_UART_Send(&ack, 0);

        if (sent) {
            ESP_LOGI("UNIT B", "TX ACK seq=%u", ack.sequence);
        } else {
            ESP_LOGW("UNIT B", "TX Queue full");
        }
    }
}


/**
 * @brief Application task pinned to CPU0, priority 4.
 */
void Sa_Application_Task(void *arg)
{
    (void)arg;

    unit_role_t role = Si_Application_DetectRole();

    ESP_LOGI("APP", "CPU=%d, priority=%u",
             xPortGetCoreID(),
             (unsigned)uxTaskPriorityGet(NULL));

    if (role == UNIT_A) {
        Si_Application_Client();
    } else {
        Si_Application_Server();
    }
}
