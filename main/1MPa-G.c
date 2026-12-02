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
#define SENSOR_COMMAND_TERMINATOR "\r\n"
#define SENSOR_RX_BUF_SIZE 256
#define FIRST_BYTE_MS 150
#define FRAME_MS 250
#define BYTE_GAP_MS 50
#define SENSOR_QUERY_MAX_ATTEMPTS 3
#define SENSOR_QUERY_COUNT 4
#define RX_SETTLE_MS 0
#define RX_RETRY_SETTLE_MS 150
#define SENSOR_POLL_INTERVAL_MS 150

static const char *TAG = "pressure_sensor";
static QueueHandle_t uart_events;
static unsigned uart_errors, retries, failures, late_bytes;
static unsigned first_max[SENSOR_QUERY_COUNT], frame_max[SENSOR_QUERY_COUNT];
static unsigned successes[SENSOR_QUERY_COUNT];
static char last_responses[SENSOR_QUERY_COUNT][128];
static const char *const commands[SENSOR_QUERY_COUNT] = {"?0", "?2", "?P", "?adc_raw"};
static const unsigned query_order[SENSOR_QUERY_COUNT] = {2, 0, 3, 1};
static const char *const reading_prefixes[SENSOR_QUERY_COUNT] = {
    "", "", "P=", "adc_raw="};
static const char *const wire_units[SENSOR_QUERY_COUNT] = {
    "", "KPa", "KPa", "mV"};
static const char *const display_units[SENSOR_QUERY_COUNT] = {
    " C", " kPa", " kPa", " mV"};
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
    ESP_LOGD(TAG, "query=%s attempt=%u reason=%s elapsed=%ums bytes=%u hex=[%s]",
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
    else if (query == 3 && strncmp(value, "adc_raw=", 8) == 0)
        value += 8;
    else if (query == 3)
        return false;

    char *end;
    double number = strtod(value, &end);
    if (end == value || !isfinite(number))
        return false;
    while (*end == ' ' || *end == '\t')
        ++end;

    if (query == 0)
        return *end == '\0';
    if (query == 3)
        return strcmp(end, "mV") == 0;
    return strcmp(end, "KPa") == 0 || strcmp(end, "kPa") == 0;
}

// Only this task consumes the UART queue. Drain pending bytes before another request.
static bool settle_rx(unsigned quiet_ms)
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
        unsigned discarded = 0;
        while ((n = uart_read_bytes(SENSOR_UART, discard, sizeof(discard), 0)) > 0)
        {
            late_bytes += (unsigned)n;
            discarded += (unsigned)n;
            last = xTaskGetTickCount();
        }
        if (discarded)
            ESP_LOGW(TAG, "discarded late UART bytes=%u total=%u", discarded,
                     late_bytes);
        if (elapsed_ms(last) >= quiet_ms)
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
    size_t command_length = strlen(command);
    const size_t terminator_length = sizeof(SENSOR_COMMAND_TERMINATOR) - 1;
    char tx_command[sizeof("?adc_raw") + sizeof(SENSOR_COMMAND_TERMINATOR) - 1];
    const size_t tx_length = command_length + terminator_length;
    if (tx_length >= sizeof(tx_command))
    {
        ESP_LOGE(TAG, "UART command is too long");
        return 0;
    }
    memcpy(tx_command, command, command_length);
    memcpy(tx_command + command_length, SENSOR_COMMAND_TERMINATOR,
           terminator_length + 1);

    const int written = uart_write_bytes(SENSOR_UART, tx_command, tx_length);
    if (written != (int)tx_length)
    {
        ESP_LOGW(TAG, "UART write incomplete: %d/%u bytes", written,
                 (unsigned)tx_length);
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

static void print_value(const char *reply, const char *prefix,
                        const char *wire_unit, const char *display_unit,
                        bool fresh)
{
    if (reply[0] == '\0')
    {
        printf("--");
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
        printf("--");
        return;
    }

    if (!fresh)
        putchar('~');
    if (*value == '-')
    {
        printf("-%.*s%s", (int)(end - value - 1), value + 1, display_unit);
    }
    else
    {
        printf("%.*s%s", (int)(end - value), value, display_unit);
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

    memset(last_responses, 0, sizeof(last_responses));
    vTaskDelay(pdMS_TO_TICKS(500));
    printf("Snapshot: ~ means cached value, -- means no value\n");

    bool range_loaded = false;
    while (true)
    {
        TickType_t cycle_start = xTaskGetTickCount();
        bool fresh[SENSOR_QUERY_COUNT] = {false};
        for (size_t order = 0; order < SENSOR_QUERY_COUNT; ++order)
        {
            const unsigned i = query_order[order];
            if (i == 1 && range_loaded)
                continue;

            char response[sizeof(last_responses[i])];
            bool received = false;
            const unsigned max_attempts = i < 2 ? 1 : SENSOR_QUERY_MAX_ATTEMPTS;
            for (unsigned attempt = 0; attempt < max_attempts; ++attempt)
            {
                current_attempt = attempt + 1;
                if (!settle_rx(attempt ? RX_RETRY_SETTLE_MS : RX_SETTLE_MS))
                {
                    report_failure(i, "rx_not_idle", "", 0, 1000);
                    break;
                }
                if (attempt)
                    ++retries;
                if (sensor_query(i, response, sizeof(response)) > 0)
                {
                    memcpy(last_responses[i], response, sizeof(response));
                    fresh[i] = true;
                    if (i == 1)
                        range_loaded = true;
                    received = true;
                    break;
                }
            }
            if (!received)
            {
                ++failures;
            }
        }
    
        printf("T=");
        print_value(last_responses[0], reading_prefixes[0], wire_units[0],
                    display_units[0], fresh[0]);
        printf(" | Range=");
        print_value(last_responses[1], reading_prefixes[1], wire_units[1],
                    display_units[1], fresh[1] || range_loaded);
        printf(" | Pressure=");
        print_value(last_responses[2], reading_prefixes[2], wire_units[2],
                    display_units[2], fresh[2]);
        printf(" | ADC raw=");
        print_value(last_responses[3], reading_prefixes[3], wire_units[3],
                    display_units[3], fresh[3]);
        printf("\n");
        fflush(stdout);
        unsigned cycle_ms = elapsed_ms(cycle_start);
        if (cycle_ms < SENSOR_POLL_INTERVAL_MS)
            vTaskDelay(pdMS_TO_TICKS(SENSOR_POLL_INTERVAL_MS - cycle_ms));
    }
}
