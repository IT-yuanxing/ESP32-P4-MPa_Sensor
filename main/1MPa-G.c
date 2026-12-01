/*
 * Read a Beibo 0-1 MPa digital pressure sensor over 3.3 V TTL UART.
 *
 * Sensor wiring:
 *   red    -> 3.3 V
 *   black  -> GND
 *   yellow -> ESP32-P4 GPIO38 (CN2 RX0)
 *   green  -> ESP32-P4 GPIO37 (CN2 TX0)
 * Console logs use USB Serial/JTAG so UART0 is dedicated to the sensor.
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define SENSOR_UART UART_NUM_0
#define SENSOR_TX_GPIO GPIO_NUM_37
#define SENSOR_RX_GPIO GPIO_NUM_38
#define SENSOR_BAUD_RATE 9600
#define SENSOR_RX_BUF_SIZE 256
#define FIRST_BYTE_MS 700
#define FRAME_MS 700
#define BYTE_GAP_MS 80

static const char *TAG = "pressure_sensor";
static QueueHandle_t uart_events;
static unsigned uart_errors, retries, failures, late_bytes;
static unsigned first_max[3], frame_max[3], successes[3];
static char last_responses[3][128];
static const char *const commands[] = {"?0", "?2", "?P"};
static unsigned current_attempt;

static void report_failure(unsigned query, const char *reason,
                           const char *raw, size_t size, unsigned wait_ms)
{
    char hex[128 * 3 + 1];
    size_t count = size < 128 ? size : 128;
    for (size_t i = 0; i < count; ++i)
    {
        snprintf(hex + i * 3, 4, "%02X ", (unsigned char)raw[i]);
    }
    hex[count * 3] = '\0';
    ESP_LOGW(TAG, "query=%s attempt=%u reason=%s elapsed=%ums bytes=%u hex=[%s]",
             commands[query], current_attempt, reason, wait_ms, (unsigned)size, hex);
}

static unsigned elapsed_ms(TickType_t start)
{
    return (unsigned)((xTaskGetTickCount() - start) * portTICK_PERIOD_MS);
}

static void trim_reply(char *reply)
{
    char *end = reply + strlen(reply);
    while (end > reply && (end[-1] == '\r' || end[-1] == '\n' ||
                           end[-1] == ' ' || end[-1] == '\t'))
    {
        --end;
    }
    *end = '\0';

    char *start = reply;
    while (*start == ' ' || *start == '\t')
        ++start;
    if (start != reply)
        memmove(reply, start, strlen(start) + 1);
}

static bool valid_reply(unsigned query, char *reply)
{
    trim_reply(reply);
    const char *value = reply;

    if (query == 2 && strncmp(value, "P=", 2) == 0)
        value += 2;
    char *end;
    double number = strtod(value, &end);
    if (end == value || !isfinite(number))
        return false;
    while (*end == ' ' || *end == '\t')
        ++end;

    if (query == 0)
        return *end == '\0';
    return strcmp(end, "KPa") == 0 || strcmp(end, "kPa") == 0;
}

// Only this task consumes the UART queue. Drain delayed frames before another request.
static bool settle_rx(unsigned minimum_ms)
{
    TickType_t start = xTaskGetTickCount(), last = start;
    uart_event_t event;
    unsigned char discard[128];
    do
    {
        if (xQueueReceive(uart_events, &event, pdMS_TO_TICKS(10)))
        {
            if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL ||
                event.type == UART_FRAME_ERR || event.type == UART_PARITY_ERR)
            {
                ++uart_errors;
            }
            last = xTaskGetTickCount();
        }
        int n;
        while ((n = uart_read_bytes(SENSOR_UART, discard, sizeof(discard), 0)) > 0)
        {
            late_bytes += n;
            last = xTaskGetTickCount();
        }
        if (elapsed_ms(start) >= minimum_ms && elapsed_ms(last) >= 200)
            return true;
    } while (elapsed_ms(start) < 1000);
    return false;
}

static int sensor_query(unsigned query, char *response, size_t response_size)
{
    if (response_size < 2)
        return 0;

    response[0] = '\0';
    const char *command = commands[query];
    const char *sent_command = command;
    size_t command_length = strlen(command);
    const int written = uart_write_bytes(SENSOR_UART, sent_command, command_length);
    if (written != (int)command_length)
    {
        ESP_LOGW(TAG, "UART write incomplete: %d/%u bytes", written,
                 (unsigned)command_length);
        return 0;
    }
    ESP_ERROR_CHECK(uart_wait_tx_done(SENSOR_UART, pdMS_TO_TICKS(100)));

    size_t total = 0;
    TickType_t start = xTaskGetTickCount(), last = start;
    unsigned first_ms = 0;
    uart_event_t event;

    while (total < response_size - 1)
    {
        if (elapsed_ms(start) >= FRAME_MS)
            break;
        if (!total && elapsed_ms(start) >= FIRST_BYTE_MS)
            break;
        if (total && elapsed_ms(last) >= BYTE_GAP_MS)
            break;
        if (!xQueueReceive(uart_events, &event, pdMS_TO_TICKS(10)))
            continue;
        if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL ||
            event.type == UART_FRAME_ERR || event.type == UART_PARITY_ERR)
        {
            ++uart_errors;
            report_failure(query, "uart_error", response, total, elapsed_ms(start));
            response[0] = '\0';
            return 0;
        }
        if (event.type != UART_DATA)
            continue;

        const int received = uart_read_bytes(SENSOR_UART,
                                             (uint8_t *)response + total,
                                             response_size - 1 - total,
                                             0);
        if (received <= 0)
            continue;
        if (!total)
            first_ms = elapsed_ms(start);
        total += (size_t)received;
        last = xTaskGetTickCount();
        if (memchr(response, '\n', total) || memchr(response, '\r', total))
            break;
    }

    const size_t raw_size = total;
    char raw[128];
    memcpy(raw, response, raw_size < sizeof(raw) ? raw_size : sizeof(raw));
    response[total] = '\0';
    trim_reply(response);

    if (raw_size == response_size - 1 || !valid_reply(query, response))
    {
        const char *reason = !raw_size ? "no_bytes" : raw_size == response_size - 1                            ? "frame_too_long"
                                                  : memchr(raw, '\n', raw_size) || memchr(raw, '\r', raw_size) ? "invalid_format"
                                                                                                               : "incomplete_or_invalid";
        report_failure(query, reason, raw, raw_size, elapsed_ms(start));
        response[0] = '\0';
        return 0;
    }

    ++successes[query];
    if (first_ms > first_max[query])
        first_max[query] = first_ms;
    unsigned complete_ms = elapsed_ms(start);
    if (complete_ms > frame_max[query])
        frame_max[query] = complete_ms;
    return (int)total;
}

static void print_reading(const char *label, const char *reply,
                          const char *prefix, const char *wire_unit,
                          const char *display_unit)
{
    if (reply[0] == '\0')
    {
        printf("- %s: no response\n", label);
        return;
    }

    const char *value = reply;
    if (prefix[0] != '\0' && strncmp(value, prefix, strlen(prefix)) == 0)
    {
        value += strlen(prefix);
    }
    while (*value == ' ')
        ++value;

    char *end;
    (void)strtod(value, &end);
    const char *unit = end;
    while (*unit == ' ' || *unit == '\t')
        ++unit;
    if (end == value || (strcmp(unit, wire_unit) != 0 &&
                         !(strcmp(wire_unit, "KPa") == 0 && strcmp(unit, "kPa") == 0)))
    {
        printf("- %s: invalid reply (%s)\n", label, reply);
        return;
    }

    if (*value == '-')
    {
        printf("- %s: -%.*s%s\n", label, (int)(end - value - 1), value + 1, display_unit);
    }
    else
    {
        printf("- %s: %.*s%s\n", label, (int)(end - value), value, display_unit);
    }
}

void app_main(void)
{
    const uart_config_t uart_config = {
        .baud_rate = SENSOR_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(SENSOR_UART,
                                        SENSOR_RX_BUF_SIZE,
                                        0,
                                        20,
                                        &uart_events,
                                        0));
    ESP_ERROR_CHECK(uart_param_config(SENSOR_UART, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(SENSOR_UART,
                                 SENSOR_TX_GPIO,
                                 SENSOR_RX_GPIO,
                                 UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_flush_input(SENSOR_UART));

    ESP_LOGI(TAG, "UART0 sensor ready: TX=GPIO37 RX=GPIO38 baud=9600");

    char responses[3][128];
    memset(last_responses, 0, sizeof(last_responses));
    vTaskDelay(pdMS_TO_TICKS(500));

    while (true)
    {
        for (size_t i = 0; i < sizeof(commands) / sizeof(commands[0]); ++i)
        {
            memcpy(responses[i], last_responses[i], sizeof(responses[i]));
            for (unsigned attempt = 0; attempt < 2; ++attempt)
            {
                current_attempt = attempt + 1;
                if (!settle_rx(attempt ? 600 : 300))
                {
                    report_failure(i, "rx_not_idle", "", 0, 1000);
                    break;
                }
                if (attempt)
                    ++retries;
                if (sensor_query(i, responses[i], sizeof(responses[i])) > 0)
                    break;
            }
            if (responses[i][0])
            {
                memcpy(last_responses[i], responses[i], sizeof(responses[i]));
            }
            else
            {
                ++failures;
                memcpy(responses[i], last_responses[i], sizeof(responses[i]));
            }
            vTaskDelay(pdMS_TO_TICKS(1000));
        }

        print_reading("Temperature", responses[0], "", "", " C");
        print_reading("Range", responses[1], "", "KPa", " kPa");
        print_reading("Pressure", responses[2], "P=", "KPa", " kPa");
        printf("\n");
        fflush(stdout);
        vTaskDelay(pdMS_TO_TICKS(1500));
    }
}
