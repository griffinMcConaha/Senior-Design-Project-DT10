#include "console_io.h"
#include "robot_sm.h"
#include "robot_actions.h"
#include "diagnostics.h"
#include "sabertooth.h"
#include "uart_lora.h"
#include "dispersion.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <ctype.h>

// ----------------------------------------------------------------------------
// Small parsing helpers used by the interactive console/test menus.
// ----------------------------------------------------------------------------

static int ParseTwoInts(const char *s, int *out_a, int *out_b)
{
    if (!s || !out_a || !out_b) return 0;

    int found = 0;
    const char *p = s;
    while (*p && found < 2) {
        while (*p && !isdigit((unsigned char)*p) && *p != '-' && *p != '+') {
            p++;
        }
        if (!*p) break;
        char *end = NULL;
        long val = strtol(p, &end, 10);
        if (p == end) {
            p++;
            continue;
        }
        if (found == 0) *out_a = (int)val;
        else *out_b = (int)val;
        found++;
        p = end;
    }

    return (found == 2);
}

// Parse a percent-like field by key name, clamp to [0..100].
static int Console_ParseKeyedPercent(const char *input, const char *key_upper, int *out_value)
{
    if (!input || !key_upper || !out_value) return 0;

    char upper[192] = {0};
    size_t len = strnlen(input, sizeof(upper) - 1);
    for (size_t i = 0; i < len; i++) {
        upper[i] = (char)toupper((unsigned char)input[i]);
    }
    upper[len] = '\0';

    const char *hit = strstr(upper, key_upper);
    if (!hit) return 0;

    size_t idx = (size_t)(hit - upper) + strlen(key_upper);
    const char *p = input + idx;

    while (*p && (isspace((unsigned char)*p) || *p == ':' || *p == '=')) {
        p++;
    }

    if (!*p) return 0;

    char *end = NULL;
    long value = strtol(p, &end, 10);
    if (p == end) return 0;

    if (value < 0) value = 0;
    if (value > 100) value = 100;

    *out_value = (int)value;
    return 1;
}

// Skip whitespace and common command separators.
static const char *Console_SkipCommandDelims(const char *s)
{
    while (s && (*s == ' ' || *s == '\t' || *s == ',' || *s == ';')) {
        s++;
    }
    return s;
}

// Normalize command text: trim ends + collapse internal whitespace; optional uppercase.
static void Console_NormalizeCommandText(const char *input, char *output, size_t output_size, uint8_t uppercase)
{
    if (!output || output_size == 0) return;

    output[0] = '\0';
    if (!input) return;

    const char *start = input;
    while (*start && isspace((unsigned char)*start)) {
        start++;
    }

    const char *end = start + strlen(start);
    while (end > start && isspace((unsigned char)end[-1])) {
        end--;
    }

    size_t out_idx = 0;
    uint8_t last_was_space = 0;
    for (const char *p = start; p < end && out_idx < (output_size - 1); ++p) {
        unsigned char ch = (unsigned char)*p;
        if (isspace(ch)) {
            if (!last_was_space) {
                output[out_idx++] = ' ';
                last_was_space = 1;
            }
            continue;
        }

        output[out_idx++] = uppercase ? (char)toupper(ch) : (char)ch;
        last_was_space = 0;
    }

    if (out_idx > 0 && output[out_idx - 1] == ' ') {
        out_idx--;
    }
    output[out_idx] = '\0';
}

// Heuristic: determine whether a substring is likely the start of a command token.
static int Console_IsLikelyCommandStart(const char *text)
{
    char normalized[48] = {0};
    Console_NormalizeCommandText(text, normalized, sizeof(normalized), 1);
    if (normalized[0] == '\0') return 0;

    if ((normalized[0] >= '0' && normalized[0] <= '9')
        && (normalized[1] == '\0' || normalized[1] == ' ')) {
        return 1;
    }

    if (strchr("TABVFBNKYZGHMOWEQJULRXSIPD?", normalized[0]) != NULL
        && (normalized[1] == '\0' || normalized[1] == ' ')) {
        return 1;
    }

    if ((normalized[0] == 'M')
        && ((normalized[1] == '1') || (normalized[1] == '2'))
        && (normalized[2] == ':' || normalized[2] == ' ' || normalized[2] == '\0')) {
        return 1;
    }

    static const char *words[] = {
        "TEST", "HELP", "EXIT", "ESTOP", "RESET", "PAUSE", "AUTO", "MANUAL",
        "FORWARD", "REVERSE", "LEFTTURN", "RIGHTTURN",
        "TANKFORWARD", "TANKREVERSE", "TANKLEFT", "TANKRIGHT",
        "SALT:", "BRINE:", "PCT:",
        "AGITATOR", "THROWER", "RELAY",
        "STARTUP_CHECK", "STARTUP_BYPASS",
        "SBESP", "LORA", "CTRL", "TC", "CTRLHELP"
    };

    for (size_t i = 0; i < (sizeof(words) / sizeof(words[0])); ++i) {
        size_t word_len = strlen(words[i]);
        if (strncmp(normalized, words[i], word_len) == 0) {
            if (normalized[word_len] == '\0'
                || normalized[word_len] == ' '
                || normalized[word_len] == ':'
                || normalized[word_len] == '=') {
                return 1;
            }
        }
    }

    return 0;
}

// Decide whether a comma should be treated as a command separator.
static int Console_ShouldSplitAtComma(const char *input, size_t segment_start, size_t comma_index)
{
    const char *next = Console_SkipCommandDelims(input + comma_index + 1);
    if (!next || *next == '\0' || !Console_IsLikelyCommandStart(next)) {
        return 0;
    }

    char current[192] = {0};
    size_t span_len = (comma_index > segment_start) ? (comma_index - segment_start) : 0;
    if (span_len >= sizeof(current)) {
        span_len = sizeof(current) - 1;
    }
    memcpy(current, input + segment_start, span_len);
    current[span_len] = '\0';
    Console_NormalizeCommandText(current, current, sizeof(current), 1);

    char next_norm[48] = {0};
    Console_NormalizeCommandText(next, next_norm, sizeof(next_norm), 1);

    // Do not split inside payload-ish commands that may contain commas.
    if ((strncmp(current, "TEST SBESP ", 11) == 0)
        || (strncmp(current, "TEST DISP ", 10) == 0)
        || (strncmp(current, "TEST LORA ", 10) == 0)
        || (strncmp(current, "TEST RAWCMD ", 12) == 0)
        || (strncmp(current, "M1:", 3) == 0)
        || (strncmp(current, "M2:", 3) == 0)) {
        return 0;
    }

    // Keep paired salt/brine fields together.
    if ((strstr(current, "SALT:") != NULL) && (strncmp(next_norm, "BRINE:", 6) == 0)) {
        return 0;
    }

    if ((strstr(current, "BRINE:") != NULL) && (strncmp(next_norm, "SALT:", 5) == 0)) {
        return 0;
    }

    return 1;
}

// Fail-safe: stop all outputs that could move the robot or run actuators.
static void Console_ForceAllOutputsOff(const char *reason)
{
    Sabertooth_StopAll();
    Stop_Motors();
    Dispersion_SetRateDirect(0, 0);
    Dispersion_SendRaw("AGITATOR OFF");
    Dispersion_SendRaw("THROWER OFF");
    Dispersion_SendRaw("RELAY OFF");
    Dispersion_SendRaw("VIBRATION OFF");

    if (reason && reason[0] != '\0') {
        printf("\r\n[DIAG] Safe OFF applied (%s): AGITATOR=OFF THROWER=OFF RELAY=OFF VIBRATION=OFF\r\n", reason);
    } else {
        printf("\r\n[DIAG] Safe OFF applied: AGITATOR=OFF THROWER=OFF RELAY=OFF VIBRATION=OFF\r\n");
    }
}

// Called at boot: switch every spreader output (agitator, thrower, relay, vibration) off.
void Console_SendSafeState(void)
{
    Console_ForceAllOutputsOff("startup");
}

static int Console_TryHandleMixedMotorPercentCommand(const char *input);

// Support "command1; command2, command3" style sequences for demos/scripts.
static int Console_TryProcessCommandSequence(const char *input, RobotSM_t *sm)
{
    if (!input || !sm) return 0;

    size_t len = strlen(input);
    size_t start = 0;
    int commands_found = 0;

    // First pass: count how many real fragments exist.
    for (size_t i = 0; i <= len; ++i) {
        int split_here = 0;
        if (input[i] == '\0' || input[i] == ';') {
            split_here = 1;
        } else if (input[i] == ',' && Console_ShouldSplitAtComma(input, start, i)) {
            split_here = 1;
        }

        if (!split_here) continue;

        char fragment[192] = {0};
        size_t frag_len = (i > start) ? (i - start) : 0;
        if (frag_len >= sizeof(fragment)) {
            frag_len = sizeof(fragment) - 1;
        }
        memcpy(fragment, input + start, frag_len);
        fragment[frag_len] = '\0';
        Console_NormalizeCommandText(fragment, fragment, sizeof(fragment), 0);
        if (fragment[0] != '\0') {
            commands_found++;
        }
        start = i + 1;
    }

    if (commands_found <= 1) {
        return 0;
    }

    printf("[DIAG] Running %d commands\r\n", commands_found);

    // Second pass: execute each fragment.
    start = 0;
    for (size_t i = 0; i <= len; ++i) {
        int split_here = 0;
        if (input[i] == '\0' || input[i] == ';') {
            split_here = 1;
        } else if (input[i] == ',' && Console_ShouldSplitAtComma(input, start, i)) {
            split_here = 1;
        }

        if (!split_here) continue;

        char fragment[192] = {0};
        size_t frag_len = (i > start) ? (i - start) : 0;
        if (frag_len >= sizeof(fragment)) {
            frag_len = sizeof(fragment) - 1;
        }
        memcpy(fragment, input + start, frag_len);
        fragment[frag_len] = '\0';
        Console_NormalizeCommandText(fragment, fragment, sizeof(fragment), 0);
        if (fragment[0] != '\0') {
            if (Console_TryHandleMixedMotorPercentCommand(fragment)) {
                start = i + 1;
                continue;
            }
            Console_ProcessCommand(fragment, sm);
        }
        start = i + 1;
    }

    return 1;
}

// ----------------------------------------------------------------------------
// printf() redirection / console UART plumbing.
// ----------------------------------------------------------------------------

// Module-level pointer for printf redirection (USART2 by default)
static UART_HandleTypeDef *g_printf_uart = NULL;

#define CONSOLE_PRINTF_TX_CHUNK 24u
#define CONSOLE_PRINTF_TX_TIMEOUT_MS 2u

// Store UART handles for printf, GPS, and Sabertooth motor driver
void Console_Init(ConsoleIO_t *c,
                  UART_HandleTypeDef *uart_printf,
                  UART_HandleTypeDef *uart_gps,
                  UART_HandleTypeDef *uart_saber)
{
    if (!c) return;
    c->uart_printf = uart_printf;
    c->uart_gps    = uart_gps;
    c->uart_saber  = uart_saber;

    g_printf_uart = uart_printf;
}

// System hook for printf: redirect to USART2
int _write(int file, char *ptr, int len)
{
    (void)file;
    if (g_printf_uart == NULL) return len;

    // Send byte-by-byte to keep latency low; inject CR before LF for terminals.
    for (int i = 0; i < len; ++i) {
        if (ptr[i] == '\n' && (i == 0 || ptr[i - 1] != '\r')) {
            uint8_t cr = '\r';
            HAL_StatusTypeDef cr_status = HAL_UART_Transmit(
                g_printf_uart,
                &cr,
                1,
                CONSOLE_PRINTF_TX_TIMEOUT_MS);
            if (cr_status != HAL_OK) {
                break;
            }
        }

        HAL_StatusTypeDef st = HAL_UART_Transmit(
            g_printf_uart,
            (uint8_t *)&ptr[i],
            1,
            CONSOLE_PRINTF_TX_TIMEOUT_MS);

        if (st != HAL_OK) {
            break;
        }
    }

    return len;
}

// Reinitialize UARTs and clear terminal (use sparingly in live operation)
void Console_FlushAll(ConsoleIO_t *c)
{
    if (!c) return;

    if (c->uart_saber) {
        __HAL_UART_FLUSH_DRREGISTER(c->uart_saber);
        HAL_UART_DeInit(c->uart_saber);
        HAL_UART_Init(c->uart_saber);
    }

    if (c->uart_printf) {
        __HAL_UART_FLUSH_DRREGISTER(c->uart_printf);
        HAL_UART_DeInit(c->uart_printf);
        HAL_UART_Init(c->uart_printf);
    }

    if (c->uart_gps) {
        __HAL_UART_FLUSH_DRREGISTER(c->uart_gps);
        HAL_UART_DeInit(c->uart_gps);
        HAL_UART_Init(c->uart_gps);

        // IMPORTANT: re-init GPS parser after UART restart
        GPS_Init(c->uart_gps);
    }

    // Clear terminal + home cursor
    printf("\033[2J\033[H");
    printf("Serial buffers cleared.\r\n");
}

// Print sensor data (IMU, GPS, fusion) to console with color formatting
void Console_PrintStatus(const ConsoleIO_t *c,
                         const IMU_Status_t *imu,
                         const GPS_Data_t *gps,
                         const HeadingFusion_t *hf)
{
    (void)c;
    if (!imu || !gps || !hf) return;
    uint32_t now_ms = HAL_GetTick();
    uint32_t disp_last_tx = Dispersion_GetLastTxMs();
    uint32_t disp_last_rx = Dispersion_GetLastRxMs();
    uint32_t lora_last_tx = LoRA_GetLastTxMs();
    uint32_t lora_last_rx = LoRA_GetLastRxMs();

    uint32_t disp_tx_age = disp_last_tx ? (now_ms - disp_last_tx) : 0xFFFFFFFFu;
    uint32_t disp_rx_age = disp_last_rx ? (now_ms - disp_last_rx) : 0xFFFFFFFFu;
    uint32_t lora_tx_age = lora_last_tx ? (now_ms - lora_last_tx) : 0xFFFFFFFFu;
    uint32_t lora_rx_age = lora_last_rx ? (now_ms - lora_last_rx) : 0xFFFFFFFFu;

    const uint32_t disp_tx_stale_ms = 30000u;
    const uint32_t disp_rx_stale_ms = 30000u;

    uint32_t disp_tx_count = Dispersion_GetTxCount();
    uint32_t disp_rx_count = Dispersion_GetRawRxByteCount();
    uint32_t lora_tx_count = LoRA_GetTxCount();
    uint32_t lora_rx_count = LoRA_GetRawFrameCount();
    uint32_t lora_invalid_count = LoRA_GetInvalidCommandCount();
    uint32_t lora_start_drop_count = LoRA_GetStartFilterDropCount();
    uint32_t lora_prefix_reject_count = LoRA_GetPrefixRejectCount();
    uint32_t lora_overflow_count = LoRA_GetRxOverflowCount();
    uint32_t lora_isr_q_overflow_count = LoRA_GetIsrQueueOverflowCount();

    // Heartbeat markers: show if a counter advanced since last status print.
    static uint32_t prev_disp_tx_count = 0;
    static uint32_t prev_disp_rx_count = 0;
    static uint32_t prev_lora_tx_count = 0;
    static uint32_t prev_lora_rx_count = 0;

    char disp_tx_hb = (disp_tx_count != prev_disp_tx_count) ? '*' : '-';
    char disp_rx_hb = (disp_rx_count != prev_disp_rx_count) ? '*' : '-';
    char lora_tx_hb = (lora_tx_count != prev_lora_tx_count) ? '*' : '-';
    char lora_rx_hb = (lora_rx_count != prev_lora_rx_count) ? '*' : '-';

    prev_disp_tx_count = disp_tx_count;
    prev_disp_rx_count = disp_rx_count;
    prev_lora_tx_count = lora_tx_count;
    prev_lora_rx_count = lora_rx_count;

    printf(ANSI_MAGENTA "\r\n================ SENSOR STATUS ================\r\n" ANSI_RESET);

    printf(ANSI_CYAN "ACC (g):      %+10.6f  %+10.6f  %+10.6f\r\n" ANSI_RESET,
           imu->ax_g, imu->ay_g, imu->az_g);

    printf(ANSI_CYAN "GYR (rad/s):  %+10.6f  %+10.6f  %+10.6f\r\n" ANSI_RESET,
           imu->gx_rad_s, imu->gy_rad_s, imu->gz_rad_s);

    // If you later enable mag, add it here (for now keep consistent with your print)
    // printf(ANSI_CYAN "MAG (uT):     ...\r\n" ANSI_RESET);

    printf(ANSI_CYAN "YPR (deg):    " ANSI_YELLOW
           "Yaw=%+10.6f  Pitch=%+10.6f  Roll=%+10.6f\r\n" ANSI_RESET,
           hf->yaw_deg, hf->pitch_deg, hf->roll_deg);

    if (gps->has_fix)
        printf(ANSI_GREEN "GPS Fix:      VALID\r\n" ANSI_RESET);
    else
        printf(ANSI_RED   "GPS Fix:      NO FIX\r\n" ANSI_RESET);

    printf(ANSI_YELLOW "Latitude:     %+12.6f deg\r\n", gps->latitude_deg);
    printf("Longitude:    %+12.6f deg\r\n", gps->longitude_deg);
    printf("Speed:        %10.6f kn\r\n", gps->speed_knots);
    printf("Course:       %10.6f deg\r\n" ANSI_RESET, gps->course_deg);

    float gps_course_deg_filt = hf->gps_course_filt_rad * (57.2957795130823f);

    printf(ANSI_CYAN "Heading Fused:        " ANSI_YELLOW "%10.6f deg\r\n" ANSI_RESET,
           hf->yaw_deg);

    printf(ANSI_CYAN "GPS Course (raw/filt): %10.6f / %10.6f deg\r\n" ANSI_RESET,
           gps->course_deg, gps_course_deg_filt);

    printf(ANSI_CYAN "Speed (raw/filt):      %10.6f / %10.6f kn\r\n" ANSI_RESET,
           gps->speed_knots, hf->gps_speed_filt_kn);

    printf(ANSI_CYAN "Speed Accel Est.:      %10.6f kn\r\n" ANSI_RESET,
           hf->accel_speed_filt_kn);

    printf(ANSI_GREEN "Speed FUSED (best):    %10.6f kn\r\n" ANSI_RESET,
           hf->speed_fused_kn);

    printf(ANSI_GREEN "Heading Confidence:    %.2f  " ANSI_RESET
           "(GPS weight=%.3f, Gyro weight=%.3f)\r\n",
           hf->heading_confidence,
           hf->gps_weight,
           1.0f - hf->gps_weight);

        printf(ANSI_CYAN "ESP32 SB Link: " ANSI_RESET
            "TX[%c] %s  RX[%c] %s\r\n",
            disp_tx_hb,
            (disp_tx_age == 0xFFFFFFFFu) ? "--" : (disp_tx_age < disp_tx_stale_ms ? "OK" : "STALE"),
            disp_rx_hb,
            (disp_rx_age == 0xFFFFFFFFu) ? "--" : (disp_rx_age < disp_rx_stale_ms ? "OK" : "STALE"));

        printf(ANSI_CYAN "ESP32 LoRa Link: " ANSI_RESET
            "TX[%c] %s  RX[%c] %s\r\n",
            lora_tx_hb,
            (lora_tx_age == 0xFFFFFFFFu) ? "--" : (lora_tx_age < 5000u ? "OK" : "STALE"),
            lora_rx_hb,
            (lora_rx_age == 0xFFFFFFFFu) ? "--" : (lora_rx_age < 15000u ? "OK" : "STALE"));

        printf(ANSI_CYAN "LoRa Parser: " ANSI_RESET
            "invalid=%lu  startDrop=%lu  prefixReject=%lu  overflow=%lu  isrQOverflow=%lu\r\n",
            (unsigned long)lora_invalid_count,
            (unsigned long)lora_start_drop_count,
            (unsigned long)lora_prefix_reject_count,
            (unsigned long)lora_overflow_count,
            (unsigned long)lora_isr_q_overflow_count);

    printf(ANSI_MAGENTA "================================================\r\n" ANSI_RESET);
}

// ----------------------------------------------------------------------------
// Console RX handling (USART2): line buffering + ANSI escape filtering.
// ----------------------------------------------------------------------------

// Console input buffer and handler (USART2 polled RX)
static char console_input_buf[256] = {0};
static uint16_t console_input_idx = 0;
static volatile uint8_t *s_test_mode_flag = NULL;
static volatile uint8_t s_esc_pressed = 0;
static uint8_t s_console_ignore_lf_after_cr = 0;
static volatile uint32_t s_console_last_input_ms = 0;

// ANSI sequence state machine: filter out escape sequences from terminal noise
static volatile uint8_t s_ansi_state = 0;  // 0: normal, 1: saw ESC, 2: saw ESC+[, 3: in param
static volatile uint32_t s_ansi_last_time = 0;

#define CONSOLE_RX_ECHO 0

// Optional local echo (kept non-blocking to avoid input lag).
static inline void Console_EchoChar(uint8_t ch)
{
    if (!g_printf_uart) return;

    // Non-blocking single-byte echo keeps terminal typing responsive.
    if (__HAL_UART_GET_FLAG(g_printf_uart, UART_FLAG_TXE)) {
        g_printf_uart->Instance->DR = ch;
    }
}

// Echo a string to the console one character at a time (see Console_EchoChar).
static inline void Console_EchoString(const char *text)
{
    if (!text) return;
    while (*text) {
        Console_EchoChar((uint8_t)*text++);
    }
}

// Kick the independent watchdog while blocking in menus/prompts.
static inline void Console_WatchdogKick(void)
{
    IWDG->KR = 0xAAAA;
}

// Blocking line reader for interactive sub-menus (ESC cancels).
static int Console_ReadLineBlocking(const char *prompt, char *out, size_t out_size)
{
    if (!out || out_size < 2) return 0;

    extern UART_HandleTypeDef huart2;
    size_t idx = 0;
    out[0] = '\0';

    // Clear any buffered CR/LF from the command that entered this prompt
    while (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE)) {
        (void)(huart2.Instance->DR & 0xFF);
    }

    if (prompt && prompt[0] != '\0') {
        printf("%s", prompt);
    }

    while (1)
    {
        Console_WatchdogKick();

        if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE)) {
            uint8_t ch = (uint8_t)(huart2.Instance->DR & 0xFF);
            s_console_last_input_ms = HAL_GetTick();

            if (ch == 0x1B) {
                Console_ForceAllOutputsOff("ESC");
                printf("\r\n[DIAG] Input cancelled\r\n");
                out[0] = '\0';
                return 0;
            }

            if (ch == '\r' || ch == '\n') {
                // Ignore stray newline before user typed anything
                if (idx == 0) {
                    continue;
                }
                out[idx] = '\0';
                printf("\r\n");
                return 1;
            }

            if (ch == 0x08 || ch == 0x7F) {
                if (idx > 0) {
                    idx--;
                    printf("\b \b");
                }
                continue;
            }

            if (ch >= 32 && ch < 127) {
                if (idx < (out_size - 1)) {
                    out[idx++] = (char)ch;
                    printf("%c", ch);
                }
            }
        }

        if (Console_CheckEscPressed()) {
            printf("\r\n[DIAG] Input cancelled\r\n");
            out[0] = '\0';
            return 0;
        }

        HAL_Delay(1);
    }
}

// Send a canned LoRa command sequence for app-link bring-up tests.
static void Console_SendLoRaExampleCommands(void)
{
    static const char *examples[] = {
        "CMD:MANUAL",
        "RESET",
        "FORWARD",
        "DRIVE,THROTTLE:35,TURN:0",
        "TEST SALT 50",
        "AGITATOR ON",
        "RELAY ON",
        "ALLON",
        "CMD:PAUSE",
        "CMD:ESTOP"
    };

    printf(ANSI_CYAN "[DIAG] Sending example LoRa control commands...\r\n" ANSI_RESET);
    for (size_t i = 0; i < (sizeof(examples) / sizeof(examples[0])); i++) {
        Console_WatchdogKick();
        LoRA_SendRaw(examples[i]);
        printf("[DIAG] LoRa example TX: %s\r\n", examples[i]);
        HAL_Delay(120);
    }
    printf(ANSI_GREEN "[DIAG] LoRa example command sequence complete\r\n" ANSI_RESET);
}

// Send one raw LoRa frame and print whether TX counter advanced.
static void Console_SendLoRaCommandAndReport(const char *text)
{
    if (!text || text[0] == '\0') {
        printf("[DIAG] Usage: LORA <text>\r\n");
        return;
    }

    uint32_t tx_before = LoRA_GetTxCount();
    LoRA_SendRaw(text);
    uint32_t tx_after = LoRA_GetTxCount();
    if (tx_after > tx_before) {
        printf("[DIAG] LoRa TX OK: %s\r\n", text);
    } else {
        printf("[DIAG] LoRa TX FAILED (UART5 not ready?)\r\n");
    }
}

// Heuristic to avoid printing SB-ESP style payloads in the LoRa RX monitor.
static int Console_IsLikelySbEspFrame(const char *s)
{
    if (!s || s[0] == '\0') return 0;

    // Known SB-ESP payload markers from UART4 path
    if (strstr(s, "FLOW:") != NULL) return 1;
    if (strstr(s, "STATUS:") != NULL) return 1;
    if (strstr(s, "SALT:") != NULL) return 1;
    if (strstr(s, "BRINE:") != NULL) return 1;

    return 0;
}

// Printability filter: avoid spamming console with binary/noisy frames.
static int Console_IsMostlyPrintableAscii(const char *s)
{
    if (!s || s[0] == '\0') return 0;

    uint32_t printable = 0;
    uint32_t total = 0;
    for (const unsigned char *p = (const unsigned char *)s; *p != '\0'; ++p) {
        total++;
        if ((*p >= 32 && *p <= 126) || *p == '\t') {
            printable++;
        }
    }

    if (total == 0) return 0;

    // Require at least 85% printable bytes
    return (printable * 100u) >= (85u * total);
}

// Normalize SB-ESP commands so keyed salt/brine fields become a consistent payload.
static void Console_NormalizeSbEspCommand(const char *input, char *output, size_t output_size)
{
    if (!output || output_size < 2) return;

    output[0] = '\0';
    if (!input || input[0] == '\0') return;

    int salt = 0;
    int brine = 0;

    char upper[160] = {0};
    size_t len = strnlen(input, sizeof(upper) - 1);
    for (size_t i = 0; i < len; i++) {
        upper[i] = (char)toupper((unsigned char)input[i]);
    }
    upper[len] = '\0';

    int have_salt = Console_ParseKeyedPercent(input, "SALT", &salt);
    int have_brine = Console_ParseKeyedPercent(input, "BRINE", &brine);

    if (have_salt && have_brine) {
        snprintf(output, output_size, "SALT:%d,BRINE:%d", salt, brine);
        return;
    }

    if (have_salt) {
        snprintf(output, output_size, "SALT:%d", salt);
        return;
    }

    if (have_brine) {
        snprintf(output, output_size, "BRINE:%d", brine);
        return;
    }

    strncpy(output, input, output_size - 1);
    output[output_size - 1] = '\0';
}

// Whitelist of SB-ESP control commands that can be sent directly from the mixed shell.
static int Console_IsDirectSbEspControlCommand(const char *input)
{
    if (!input || input[0] == '\0') return 0;

    char upper[160] = {0};
    size_t len = strnlen(input, sizeof(upper) - 1);
    for (size_t i = 0; i < len; i++) {
        upper[i] = (char)toupper((unsigned char)input[i]);
    }
    upper[len] = '\0';

    if (strncmp(upper, "AGITATOR ", 9) == 0) return 1;
    if (strncmp(upper, "THROWER ", 8) == 0) return 1;
    if (strncmp(upper, "RELAY ", 6) == 0) return 1;
    if (strncmp(upper, "VIBRATION ", 10) == 0) return 1;
    if (strncmp(upper, "STARTUP_CHECK", 13) == 0) return 1;
    if (strncmp(upper, "STARTUP_BYPASS", 14) == 0) return 1;
    if (strncmp(upper, "PCT:", 4) == 0) return 1;
    int keyed_pct = 0;
    if (Console_ParseKeyedPercent(input, "SALT", &keyed_pct)) return 1;
    if (Console_ParseKeyedPercent(input, "BRINE", &keyed_pct)) return 1;
    if (strstr(upper, "SALT:") != NULL && strstr(upper, "BRINE:") != NULL) return 1;
    if (strncmp(upper, "TEST SALT", 9) == 0) return 1;
    if (strncmp(upper, "TEST BRINE", 10) == 0) return 1;

    return 0;
}

// Send a SB-ESP command and print whether the last-status string changed.
static void Console_SendSbEspCommandAndReport(const char *input)
{
    const char *before = Dispersion_GetLastStatus();
    char before_buf[128] = {0};
    if (before) {
        strncpy(before_buf, before, sizeof(before_buf) - 1);
        before_buf[sizeof(before_buf) - 1] = '\0';
    }

    char normalized[160] = {0};
    Console_NormalizeSbEspCommand(input, normalized, sizeof(normalized));
    if (strcmp(normalized, input) != 0) {
        printf("[DIAG] SB-ESP normalized TX: %s\r\n", normalized);
    }

    Dispersion_SetTestResponseMode(1);
    Dispersion_SendRaw(normalized);
    HAL_Delay(150);

    const char *after = Dispersion_GetLastStatus();
    if (after && after[0] != '\0') {
        if (strcmp(after, before_buf) != 0) {
            printf("[DIAG] SB-ESP RX: %s\r\n", after);
        } else {
            printf("[DIAG] SB-ESP RX unchanged: %s\r\n", after);
        }
    } else {
        printf("[DIAG] No response from SB-ESP\r\n");
    }

    Dispersion_SetTestResponseMode(0);
}

// Mixed-shell helper: accept "M1 30" / "1 30" shortcuts.
static int Console_TryHandleMixedMotorPercentCommand(const char *input)
{
    if (!input || input[0] == '\0') return 0;

    int motor = 0;
    int percent = 0;

    if (sscanf(input, "M%d %d", &motor, &percent) == 2) {
        if ((motor == 1 || motor == 2) && percent >= -100 && percent <= 100) {
            Diag_TestMotor((uint8_t)motor, percent);
            return 1;
        }
    }

    if (sscanf(input, "%d %d", &motor, &percent) == 2) {
        if ((motor == 1 || motor == 2) && percent >= -100 && percent <= 100) {
            Diag_TestMotor((uint8_t)motor, percent);
            return 1;
        }
    }

    return 0;
}

// Convenience macro: full-on actuator + full-speed motor preset (for demos only).
static void Console_ApplyFullActivationPreset(void)
{
    Dispersion_SetTestResponseMode(1);
    Dispersion_SendRaw("SALT:100,BRINE:100,AGITATOR ON,THROWER ON,RELAY ON,VIBRATION ON");
    Dispersion_SendRaw("RELAY ON");
    Dispersion_SendRaw("VIBRATION ON");

    Sabertooth_SetM1(100);
    Sabertooth_SetM2(100);

    HAL_Delay(120);
    Dispersion_SetTestResponseMode(0);

    printf(ANSI_GREEN "[DIAG] FULL ACTIVATION APPLIED\r\n" ANSI_RESET);
}

// Mixed interactive shell: one prompt controls both motors and SB-ESP outputs.
static void Console_RunMixedControlShell(RobotSM_t *sm)
{
    if (s_test_mode_flag) *s_test_mode_flag = 1;

    printf(ANSI_BOLD ANSI_CYAN "\r\n[DIAG] ===== MIXED CONTROL SHELL =====\r\n" ANSI_RESET);
    printf("[DIAG] Use one prompt for motors and SB-ESP controls\r\n");
    printf("[DIAG] Motor input is percent-based here: M1 30, M2 -30, or 1 30\r\n");
    printf("[DIAG] Examples: SALT:25,BRINE:75, AGITATOR ON, THROWER OFF, RELAY ON, VIBRATION OFF\r\n");
    printf("[DIAG] Vibration direct control: VIBRATION ON or VIBRATION OFF\r\n");
    printf("[DIAG] Full activation preset: ALLON (or FULLON)\r\n");
    printf("[DIAG] Chain commands with ';' or ',' for demos: M1 30; AGITATOR ON; RELAY ON; VIBRATION ON\r\n");
    printf("[DIAG] Press ESC at the prompt to exit back to the test menu\r\n");
    printf("[DIAG] Type HELP for normal commands, CTRLHELP for shell examples\r\n\r\n");

    while (1) {
        char control_text[160] = {0};
        if (!Console_ReadLineBlocking("[CTRL] Enter command (ESC to exit): ", control_text, sizeof(control_text))) {
            break;
        }

        if (control_text[0] == '\0') {
            continue;
        }

        char normalized[160] = {0};
        Console_NormalizeCommandText(control_text, normalized, sizeof(normalized), 0);
        if (normalized[0] == '\0') {
            continue;
        }

        char upper[160] = {0};
        Console_NormalizeCommandText(normalized, upper, sizeof(upper), 1);

        if (strcmp(upper, "CTRLHELP") == 0) {
            printf("[DIAG] Mixed control examples:\r\n");
            printf("[DIAG]   M1 30\r\n");
            printf("[DIAG]   M2 -30\r\n");
            printf("[DIAG]   1 30\r\n");
            printf("[DIAG]   TEST MOTOR 1 30\r\n");
            printf("[DIAG]   TEST RAWCMD M2: 500\r\n");
            printf("[DIAG]   SALT:25,BRINE:75\r\n");
            printf("[DIAG]   AGITATOR ON\r\n");
            printf("[DIAG]   THROWER OFF\r\n");
            printf("[DIAG]   RELAY ON\r\n");
            printf("[DIAG]   VIBRATION ON\r\n");
            printf("[DIAG]   M1 30; M2 -30; AGITATOR ON\r\n");
            printf("[DIAG]   M1 100, M2 100, BRINE:100, SALT:100, AGITATOR ON, THROWER ON, RELAY ON, VIBRATION ON\r\n");
            printf("[DIAG]   ALLON\r\n");
            printf("[DIAG]   STARTUP_BYPASS\r\n");
            continue;
        }

        if (strcmp(upper, "ALLON") == 0 || strcmp(upper, "FULLON") == 0) {
            Console_ApplyFullActivationPreset();
            continue;
        }

        if (strcmp(upper, "EXIT") == 0) {
            Console_ProcessCommand(control_text, sm);
            return;
        }

        if (Console_TryHandleMixedMotorPercentCommand(normalized)) {
            continue;
        }

        if (Console_IsDirectSbEspControlCommand(normalized)) {
            Console_SendSbEspCommandAndReport(normalized);
            continue;
        }

        Console_ProcessCommand(normalized, sm);
    }

    printf("[DIAG] Mixed control shell closed\r\n");
    Console_ShowTestMenu();
}

// Print the on-console quick test menu.
void Console_ShowTestMenu(void)
{
    // Clear console to remove old sensor status messages
    printf("\033[2J\033[H");

    printf(ANSI_BOLD ANSI_YELLOW "========== QUICK TEST MENU ==========" ANSI_RESET "\r\n");
    printf(ANSI_BOLD ANSI_MAGENTA "\r\n[Core Diagnostics]\r\n" ANSI_RESET);
    printf("  1. TEST ALL          - Run all diagnostics\r\n");
    printf("  4. TEST GPS          - GPS position + quality\r\n");
    printf("  5. TEST IMU          - Accel/Gyro/Magnetometer\r\n");
    printf("  6. TEST TEMP         - Temperature sensor\r\n");
    printf("  9. TEST STATE        - Show current state\r\n");
    printf("  I. TEST I2C          - Scan I2C bus\r\n");
    printf("  D. TEST IMUDETAIL    - Detailed IMU check\r\n");
    printf("  P. TEST PROXIMITY    - Ultrasonic sensors left/right (press ESC)\r\n");

    printf(ANSI_BOLD ANSI_CYAN "\r\n[Sabertooth Drive]\r\n" ANSI_RESET);
    printf("  2. TEST MOTOR 1 30   - Motor 1 forward (percent)\r\n");
    printf("  3. TEST MOTOR 2 30   - Motor 2 forward (percent)\r\n");
    printf("  0. TEST MOTORSWEEP   - Sweep motor speeds (percent)\r\n");
    printf("  C. TEST RAWCMD ...   - Send raw Sabertooth command\r\n");
    printf("  F. TEST FORWARD      - Both motors full speed forward\r\n");
    printf("  B. TEST REVERSE      - Both motors full speed reverse\r\n");
    printf("  V. TEST LEFTTURN     - Left turn (M1 fwd, M2 rev)\r\n");
    printf("  N. TEST RIGHTTURN    - Right turn (M1 rev, M2 fwd)\r\n");
    printf("  K. TEST FEEDBACK ... - Monitor motor feedback\r\n");
    printf("  Y. TEST TANKFORWARD  - Tank drive forward\r\n");
    printf("  Z. TEST TANKREVERSE  - Tank drive reverse\r\n");
    printf("  G. TEST TANKLEFT     - Tank drive forward + left\r\n");
    printf("  H. TEST TANKRIGHT    - Tank drive forward + right\r\n");
    printf("  M. TEST SABERTOOTH MONITOR - Live feedback polling\r\n");

    printf(ANSI_BOLD ANSI_GREEN "\r\n[Salt / Brine ESP]\r\n" ANSI_RESET);
    printf("  7. TEST SALT 50      - Salt pump 50%%\r\n");
    printf("  8. TEST BRINE 50     - Brine pump 50%%\r\n");
    printf("  A. TEST AGITATOR     - Brine agitator ON/OFF control\r\n");
    printf("  W. TEST THROWER      - Salt thrower ON/OFF control\r\n");
    printf("  O. TEST RELAY        - Sabertooth relay ON/OFF control\r\n");
    printf("  U. TEST VIBRATION    - Vibration motor ON/OFF control\r\n");
    printf("  E. TEST SBESP SEND   - Send Salt-Brine ESP32 string\r\n");
    printf("  Q. TEST SBESP RX     - Monitor Salt-Brine ESP32 RX\r\n");
    printf("  TEST CONTROL         - Mixed motor + SB-ESP control shell\r\n");

    printf(ANSI_BOLD ANSI_BLUE "\r\n[LoRa / Links]\r\n" ANSI_RESET);
    printf("  L. TEST LORA SEND    - Type and send raw LoRa string\r\n");
    printf("  R. TEST LORA RX      - Monitor incoming LoRa messages\r\n");
        printf("  TEST LORACMDS                   - Send expanded LoRa control command set\r\n");

    printf(ANSI_BOLD ANSI_YELLOW "\r\n[System]\r\n" ANSI_RESET);
    printf("  T. Show this test menu\r\n");
    printf("  CTRL or TC           - Enter mixed control shell\r\n");
    printf("  S. TEST HEALTH       - Show system health snapshot\r\n");
    printf("  Type full commands too (example: TEST MOTOR 1 25)\r\n");
    printf("  Multi-command demo: M1 30; AGITATOR ON; RELAY ON; VIBRATION ON\r\n");
    printf(ANSI_CYAN "  HELP or ?            - Show command parameters\r\n" ANSI_RESET);
    printf(ANSI_CYAN "  ESC                  - Return from live tests / prompts\r\n" ANSI_RESET);
    printf(ANSI_RED  "  EXIT                 - Resume normal operation\r\n" ANSI_RESET);
    printf(ANSI_YELLOW "\r\n======================================" ANSI_RESET "\r\n");
}

// Register main.c's g_test_mode flag so the console can set it when the test
// menu is opened (and clear it on EXIT). The flag is cleared here.
void Console_SetTestModeFlag(volatile uint8_t *flag)
{
    s_test_mode_flag = flag;
    if (s_test_mode_flag) {
        *s_test_mode_flag = 0;
    }
}

// Check-and-clear the ESC latch used by test menus.
uint8_t Console_CheckEscPressed(void)
{
    if (s_esc_pressed) {
        s_esc_pressed = 0;
        Console_ForceAllOutputsOff("ESC");
        return 1;
    }
    return 0;
}

// Call this from USART2 RX interrupt handler or polling loop to accumulate input

uint32_t Console_GetLastInputMs(void)
{
    return s_console_last_input_ms;
}

// USART2 RX byte handler: filters ANSI, tracks single-key shortcuts, line-buffers commands.
void Console_RxByte(uint8_t byte, RobotSM_t *sm)
{
    const uint8_t in_test_mode = (s_test_mode_flag && (*s_test_mode_flag != 0)) ? 1u : 0u;

    // ===== ANSI Sequence Filtering =====
    // Terminal can send ANSI escape sequences (arrow keys, etc.) as 0x1B + 0x5B + [params] + [final].
    // These must be filtered out to prevent random characters in commands.
    uint32_t now_ms = HAL_GetTick();

    if (s_ansi_state == 0) {
        // Not in an ANSI sequence. Check if this byte starts one.
        if (byte == 0x1B) {
            // ESC byte - is it a real ESC keypress or start of ANSI sequence?
            // If input buffer is empty (console_input_idx==0), treat as real ESC.
            // Otherwise it's likely ANSI sequence or noise - enter ANSI state.
            if (console_input_idx == 0 && in_test_mode) {
                // Real ESC in test mode (buffer empty, we're listening for single keys)
                s_esc_pressed = 1;
                Console_ForceAllOutputsOff("ESC");
                printf("\r\n[ESC pressed]\r\n");
                return;
            } else {
                // Likely ANSI sequence start (or noise). Enter escape state.
                s_ansi_state = 1;
                s_ansi_last_time = now_ms;
                return;  // Consume this byte, don't process it
            }
        }
    } else if (s_ansi_state == 1) {
        // Saw ESC, waiting for bracket (0x5B) or timeout
        if (byte == 0x5B) {
            // Standard ANSI CSI sequence: ESC [
            s_ansi_state = 2;
            s_ansi_last_time = now_ms;
            return;  // Consume, wait for params/final
        } else if (byte >= 0x40 && byte <= 0x5F && byte != 0x5B) {
            // Two-byte sequence like ESC N (various codes), exit sequence
            s_ansi_state = 0;
            return;  // Consume, done
        } else if ((now_ms - s_ansi_last_time) > 10) {
            // Timeout - ESC was standalone, treat as real keypress
            s_ansi_state = 0;
            if (in_test_mode && console_input_idx == 0) {
                s_esc_pressed = 1;
                Console_ForceAllOutputsOff("ESC");
                printf("\r\n[ESC pressed]\r\n");
                return;
            }
            // Timed-out ANSI is discarded; re-process this byte
            s_ansi_state = 0;
            // Fall through to normal processing of current byte
        } else {
            // Still waiting, consume this byte
            return;
        }
    } else if (s_ansi_state == 2) {
        // Saw ESC [, now consuming parameter/intermediate/final bytes
        if ((byte >= '0' && byte <= '9') || byte == ';' || byte == ':') {
            // Parameter or intermediate, keep consuming
            s_ansi_last_time = now_ms;
            return;
        } else if (byte >= 0x20 && byte <= 0x2F) {
            // Intermediate byte
            s_ansi_last_time = now_ms;
            return;
        } else if (byte >= 0x40 && byte <= 0x7E) {
            // Final byte - end of sequence
            s_ansi_state = 0;
            return;  // Consume, sequence complete
        } else if (byte == 0x1B) {
            // Another ESC start? Shouldn't happen, reset
            s_ansi_state = 1;
            s_ansi_last_time = now_ms;
            return;
        } else if ((now_ms - s_ansi_last_time) > 50) {
            // Sequence timeout, discard and reset
            s_ansi_state = 0;
            // Fall through to re-process current byte
        } else {
            // Invalid sequence byte, reset
            s_ansi_state = 0;
            // Fall through to re-process current byte
        }
    }

    // ===== Normal Command Input Processing (after ANSI filtering) =====

    // Single-key shortcuts: make menu entry and numeric quick tests reliable even
    // when Enter handling is flaky under heavy UART traffic.
    if (console_input_idx == 0) {
        if (!in_test_mode && (byte == 'T' || byte == 't')) {
            if (CONSOLE_RX_ECHO) {
                Console_EchoChar(byte);
                Console_EchoString("\r\n");
            }
            Console_ProcessCommand("T", sm);
            return;
        }

        if (in_test_mode && (byte >= '0' && byte <= '9')) {
            char quick_cmd[2] = {(char)byte, '\0'};
            if (CONSOLE_RX_ECHO) {
                Console_EchoChar(byte);
                Console_EchoString("\r\n");
            }
            Console_ProcessCommand(quick_cmd, sm);
            return;
        }
    }

    // Backspace handling
    if (byte == 0x08 || byte == 0x7F) {
        if (console_input_idx > 0) {
            console_input_idx--;
            if (CONSOLE_RX_ECHO) {
                Console_EchoString("\b \b");
            }
        }
        return;
    }

    // Enter/newline: process command
    if (byte == '\r' || byte == '\n') {
        if (byte == '\r') {
            s_console_ignore_lf_after_cr = 1;
        } else if (s_console_ignore_lf_after_cr) {
            s_console_ignore_lf_after_cr = 0;
            return;
        }

        console_input_buf[console_input_idx] = '\0';
        if (CONSOLE_RX_ECHO) {
            Console_EchoString("\r\n");
        }
        Console_ProcessCommand(console_input_buf, sm);
        console_input_idx = 0;
        return;
    }

    s_console_last_input_ms = HAL_GetTick();

    // Printable characters
    if (byte >= 32 && byte < 127 && console_input_idx < sizeof(console_input_buf) - 1) {
        console_input_buf[console_input_idx++] = (char)byte;
        if (CONSOLE_RX_ECHO) {
            Console_EchoChar(byte);
        }
    }
}

// Top-level command dispatcher for test menu + control commands.
void Console_ProcessCommand(const char *cmd, RobotSM_t *sm)
{
    if (!cmd || !sm) return;

    char cmd_clean[256] = {0};
    Console_NormalizeCommandText(cmd, cmd_clean, sizeof(cmd_clean), 0);

    if (cmd_clean[0] == '\0') return;

    if (Console_TryProcessCommandSequence(cmd_clean, sm)) {
        return;
    }

    char cmd_upper[256];
    Console_NormalizeCommandText(cmd_clean, cmd_upper, sizeof(cmd_upper), 1);

    // TeraTerm/local echo can mirror a single-key shortcut (e.g. "T" -> "TT").
    // Collapse duplicated one-key shortcuts so test-menu keys still work on one press.
    size_t cmd_len = strlen(cmd_upper);
    if (cmd_len == 2 && cmd_upper[0] == cmd_upper[1]) {
        const char key = cmd_upper[0];
        if (strchr("TABVFBNKYZGHMOWEQJULRXSIPD?0123456789", key) != NULL) {
            cmd_upper[1] = '\0';
        }
    }

    if (strcmp(cmd_upper, "ALLON") == 0 || strcmp(cmd_upper, "FULLON") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        Console_ApplyFullActivationPreset();
        return;
    }

    // Simple aliases to send raw LoRa commands from the console.
    if (strncmp(cmd_upper, "LORA ", 5) == 0 || strncmp(cmd_upper, "REMOTE ", 7) == 0 || strncmp(cmd_upper, "APPCMD ", 7) == 0)
    {
        const char *payload_orig = cmd_clean;
        if (strncmp(cmd_upper, "LORA ", 5) == 0) {
            payload_orig = Console_SkipCommandDelims(cmd_clean + 4);
        } else {
            payload_orig = Console_SkipCommandDelims(cmd_clean + 6);
        }
        Console_SendLoRaCommandAndReport(payload_orig);
        return;
    }

    // ========== EXIT TEST MODE ==========
    if (strcmp(cmd_upper, "EXIT") == 0)
    {
        Console_ForceAllOutputsOff("EXIT");
        if (s_test_mode_flag) {
            extern UART_HandleTypeDef huart2;
            *s_test_mode_flag = 0;
            // Wait for all pending TX to complete
            HAL_Delay(300);
            // Aggressive flush: disable, clear, reinit
            __HAL_UART_DISABLE(&huart2);
            __HAL_UART_FLUSH_DRREGISTER(&huart2);
            HAL_UART_DeInit(&huart2);
            HAL_UART_Init(&huart2);
            HAL_NVIC_DisableIRQ(USART2_IRQn);
            __HAL_UART_CLEAR_OREFLAG(&huart2);
            // Reassign global printf pointer after reinit
            g_printf_uart = &huart2;
            // Extra wait to ensure reinitialization complete
            HAL_Delay(150);
            // Clear console multiple times to ensure clean state
            printf("\033[2J\033[H");
            fflush(stdout);
            HAL_Delay(1000);
            printf(ANSI_GREEN "Exiting test mode. Resuming normal operation.\r\n" ANSI_RESET);
            fflush(stdout);
        } else {
            printf("Not in test mode.\r\n");
        }
        return;
    }

    if (strcmp(cmd_upper, "ESC") == 0) {
        Console_ForceAllOutputsOff("typed ESC");
        Console_ShowTestMenu();
        return;
    }

    // ========== QUICK TEST MENU ==========
    if (strcmp(cmd_upper, "T") == 0
        || strcmp(cmd_upper, "MENU") == 0
        || strcmp(cmd_upper, "TESTMENU") == 0)
    {
        if (s_test_mode_flag) {
            *s_test_mode_flag = 1;
        }
        Dispersion_BypassStartupCheck();
        printf("[DISP] Startup check bypassed via test menu entry\r\n");
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "CTRL") == 0 || strcmp(cmd_upper, "TC") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        Console_RunMixedControlShell(sm);
        return;
    }

    // ========== QUICK MENU SHORTCUTS ==========
    if (strcmp(cmd_upper, "1") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        Diag_TestAll();
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "2") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        Diag_TestMotor(1, 30);
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "3") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        Diag_TestMotor(2, 30);
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "4") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        Diag_TestGPS();
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "0") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        Diag_TestMotorSweep(100);
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "5") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        Diag_TestIMU();
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "6") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        extern UART_HandleTypeDef huart2;
        printf(ANSI_YELLOW "[DIAG] ========== IMU TEMPERATURE TEST ==========\r\n" ANSI_RESET);
        printf("[DIAG] Continuous display (press ESC to exit)\r\n\r\n");
        while (1)
        {
            Console_WatchdogKick();
            if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE)) {
                uint8_t ch = (uint8_t)(huart2.Instance->DR & 0xFF);
            s_console_last_input_ms = HAL_GetTick();
                if (ch == 0x1B) {
                    Console_ForceAllOutputsOff("ESC");
                    break;
                }
            }
            if (Console_CheckEscPressed()) break;
            IMU_Status_t imu = IMU_Read();
            printf("\r[DIAG] IMU Temp: %.1f deg C  ", imu.temperature_c);
            fflush(stdout);
            HAL_Delay(100);
        }
        printf("\r\n");
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "7") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        Diag_TestSaltRate(50);
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "8") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        Diag_TestBrineRate(50);
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "9") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        Diag_PrintState();
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "C") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        // Launch raw command prompt with example
        printf(ANSI_CYAN "[DIAG] Raw Sabertooth command (e.g. M2: 500)\r\n" ANSI_RESET);
        printf("[DIAG] Enter command: ");
        // Note: This would need additional input handling, for now show usage
        printf("\r\n[DIAG] Use: TEST RAWCMD M2: 500\r\n");
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "I") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        Diag_ScanI2C();
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "D") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        Diag_TestIMUDetailed();
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "P") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        Diag_TestProximity();
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "M") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        Diag_MonitorSabertoothFeedback();
        Console_ShowTestMenu();
        return;
    }

    // New explicit motor test shortcuts
    if (strcmp(cmd_upper, "F") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        Diag_TestMotorFullForward();
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "B") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        Diag_TestMotorFullReverse();
        Console_ShowTestMenu();
        return;
    }

    // Left/Right turn tests (use V and N as shortcuts)
    if (strcmp(cmd_upper, "V") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        Diag_TestMotorLeftTurn();
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "N") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        Diag_TestMotorRightTurn();
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "K") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        Diag_TestMotorFeedback(5000);  // Default 5 seconds
        Console_ShowTestMenu();
        return;
    }

    // Tank drive tests (Y, Z, G, H)
    if (strcmp(cmd_upper, "Y") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        Diag_TestTankDriveForward();
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "Z") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        Diag_TestTankDriveReverse();
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "G") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        Diag_TestTankDriveTurnLeft();
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "H") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        Diag_TestTankDriveTurnRight();
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "S") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        Diag_SystemHealth();
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "L") == 0 || strcmp(cmd_upper, "J") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        printf(ANSI_CYAN "\r\n[DIAG] ===== LoRa SEND MENU =====\r\n" ANSI_RESET);
        printf("[DIAG] Type text and press ENTER to send over UART5\r\n");
        printf("[DIAG] Press ESC to exit this send menu\r\n");
        printf("[DIAG] Example: PING or HELLO\r\n\r\n");
        while (1) {
            char lora_text[160] = {0};
            if (!Console_ReadLineBlocking("[DIAG] Enter LoRa text to send (ESC to exit): ", lora_text, sizeof(lora_text))) {
                break;
            }
            if (lora_text[0] == '\0') {
                printf("[DIAG] Empty input, nothing sent\r\n");
                continue;
            }
            uint32_t tx_before = LoRA_GetTxCount();
            LoRA_SendRaw(lora_text);
            uint32_t tx_after = LoRA_GetTxCount();
            if (tx_after > tx_before) {
                printf("[DIAG] LoRa TX OK: %s\r\n", lora_text);
            } else {
                printf("[DIAG] LoRa TX FAILED (UART5 not ready?)\r\n");
            }
        }
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "R") == 0 || strcmp(cmd_upper, "U") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        extern UART_HandleTypeDef huart2;
        uint32_t last_seen_count = LoRA_GetRawFrameCount();
        uint32_t filtered_count = 0;
        printf(ANSI_CYAN "[DIAG] LoRa RX monitor active (press ESC to exit)\r\n" ANSI_RESET);
        while (1)
        {
            Console_WatchdogKick();
            if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE)) {
                uint8_t ch = (uint8_t)(huart2.Instance->DR & 0xFF);
            s_console_last_input_ms = HAL_GetTick();
                if (ch == 0x1B) break;
            }
            if (Console_CheckEscPressed()) break;

            uint32_t current_count = LoRA_GetRawFrameCount();
            if (current_count != last_seen_count) {
                last_seen_count = current_count;
                const char *raw = LoRA_GetLastRawFrame();
                if (raw && raw[0] != '\0') {
                    if (!Console_IsMostlyPrintableAscii(raw) || Console_IsLikelySbEspFrame(raw)) {
                        filtered_count++;
                    } else {
                        printf("[DIAG] LoRa RX: %s\r\n", raw);
                    }
                }
            }

            HAL_Delay(50);
        }
        if (filtered_count > 0) {
            printf("[DIAG] LoRa RX filtered %lu SB-ESP-like frame(s)\r\n", filtered_count);
        }
        printf("[DIAG] LoRa RX monitor stopped\r\n");
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "X") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        Console_SendLoRaExampleCommands();
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "E") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        extern UART_HandleTypeDef huart2;
        uint8_t should_send_zero_on_exit = 1;
        printf(ANSI_CYAN "\r\n[DIAG] ===== SB-ESP SEND MENU =====\r\n" ANSI_RESET);
        printf("[DIAG] Type text and press ENTER to send over UART4\r\n");
        printf("[DIAG] Press ESC to exit this send menu\r\n");
        Dispersion_SetRateDirect(0, 0);
        Dispersion_SendRaw("AGITATOR OFF");
        Dispersion_SendRaw("THROWER OFF");
        Dispersion_SendRaw("RELAY ON");
        Dispersion_SendRaw("VIBRATION OFF");
        printf("[DIAG] SB-ESP send menu armed: SALT=0%% BRINE=0%% AGITATOR=OFF THROWER=OFF RELAY=ON VIBRATION=OFF\r\n");
        printf("[DIAG] Example: PING or SALT:25,BRINE:75\r\n\r\n");
        while (1) {
            char sb_text[160] = {0};
            if (!Console_ReadLineBlocking("[DIAG] Enter SB-ESP text to send (ESC to exit): ", sb_text, sizeof(sb_text))) {
                break;
            }
            if (sb_text[0] == '\0') {
                printf("[DIAG] Empty input, nothing sent\r\n");
                continue;
            }

            const char *before = Dispersion_GetLastStatus();
            char before_buf[128] = {0};
            if (before) {
                strncpy(before_buf, before, sizeof(before_buf) - 1);
                before_buf[sizeof(before_buf) - 1] = '\0';
            }

            char normalized_sb_text[160] = {0};
            Console_NormalizeSbEspCommand(sb_text, normalized_sb_text, sizeof(normalized_sb_text));
            if (strcmp(normalized_sb_text, sb_text) != 0) {
                printf("[DIAG] SB-ESP normalized TX: %s\r\n", normalized_sb_text);
            }

            Dispersion_SetTestResponseMode(1);
            Dispersion_SendRaw(normalized_sb_text);
            printf("[DIAG] Polling SB-ESP responses (press ESC to stop polling)\r\n");

            uint32_t last_seen_rx_count = Dispersion_GetRxCount();
            uint32_t last_wait_print_ms = HAL_GetTick();

            while (1) {
                Console_WatchdogKick();

                if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE)) {
                    uint8_t ch = (uint8_t)(huart2.Instance->DR & 0xFF);
            s_console_last_input_ms = HAL_GetTick();
                    if (ch == 0x1B) {
                        Console_ForceAllOutputsOff("ESC");
                        printf("\r\n[DIAG] Polling stopped\r\n");
                        break;
                    }
                }
                if (Console_CheckEscPressed()) {
                    printf("\r\n[DIAG] Polling stopped\r\n");
                    break;
                }

                uint32_t now_ms = HAL_GetTick();
                uint32_t rx_count = Dispersion_GetRxCount();

                if (rx_count != last_seen_rx_count) {
                    last_seen_rx_count = rx_count;
                    const char *msg = Dispersion_GetLastStatus();
                    if (msg && msg[0] != '\0') {
                        if ((strncmp(msg, "STATUS:", 7) == 0) || (strncmp(msg, "FLOW:", 5) == 0)) {
                            printf("[DIAG] SB-ESP RX[%lu]: %s\r\n", rx_count, msg);
                        } else {
                            printf("[DIAG] SB-ESP RX[%lu] ignored (non-protocol noise/echo): %s\r\n", rx_count, msg);
                        }
                    } else {
                        printf("[DIAG] SB-ESP RX[%lu]: <empty>\r\n", rx_count);
                    }
                    last_wait_print_ms = now_ms;
                } else if ((now_ms - last_wait_print_ms) >= 3000u) {
                    uint32_t age = Dispersion_GetLastRxMs() ? (now_ms - Dispersion_GetLastRxMs()) : 0xFFFFFFFFu;
                    uint32_t tx_count = Dispersion_GetTxCount();
                    if (age == 0xFFFFFFFFu) {
                        printf("[DIAG] SB-ESP RX waiting... tx=%lu rx=%lu age=--\r\n", tx_count, rx_count);
                    } else {
                        printf("[DIAG] SB-ESP RX waiting... tx=%lu rx=%lu age=%lums\r\n", tx_count, rx_count, age);
                    }
                    last_wait_print_ms = now_ms;
                }

                HAL_Delay(50);
            }

            break;
        }

        if (should_send_zero_on_exit) {
            Dispersion_SetRateDirect(0, 0);
              Dispersion_SendRaw("RELAY OFF");
              Dispersion_SendRaw("VIBRATION OFF");
              printf("[DIAG] SB-ESP safe-state sent on menu exit: SALT=0%% BRINE=0%% RELAY=OFF VIBRATION=OFF\r\n");
        }

        Dispersion_SetTestResponseMode(0);
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "Q") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        extern UART_HandleTypeDef huart2;
        uint32_t last_seen_rx_count = Dispersion_GetRxCount();
        uint32_t last_wait_print_ms = HAL_GetTick();
        Dispersion_SetTestResponseMode(1);
        printf(ANSI_CYAN "[DIAG] SB-ESP RX monitor active (press ESC to exit)\r\n" ANSI_RESET);
        while (1)
        {
            Console_WatchdogKick();
            if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE)) {
                uint8_t ch = (uint8_t)(huart2.Instance->DR & 0xFF);
            s_console_last_input_ms = HAL_GetTick();
                if (ch == 0x1B) {
                    Console_ForceAllOutputsOff("ESC");
                    break;
                }
            }
            if (Console_CheckEscPressed()) break;

            uint32_t now_ms = HAL_GetTick();

            uint32_t rx_count = Dispersion_GetRxCount();
            if (rx_count != last_seen_rx_count) {
                last_seen_rx_count = rx_count;
                const char *msg = Dispersion_GetLastStatus();
                if (msg && msg[0] != '\0') {
                    printf("[DIAG] SB-ESP RX[%lu]: %s\r\n", rx_count, msg);
                } else {
                    printf("[DIAG] SB-ESP RX[%lu]: <empty>\r\n", rx_count);
                }
                last_wait_print_ms = HAL_GetTick();
            } else {
                if ((now_ms - last_wait_print_ms) >= 3000u) {
                    uint32_t age = Dispersion_GetLastRxMs() ? (now_ms - Dispersion_GetLastRxMs()) : 0xFFFFFFFFu;
                    uint32_t tx_count = Dispersion_GetTxCount();
                    if (age == 0xFFFFFFFFu) {
                        printf("[DIAG] SB-ESP RX waiting... tx=%lu rx=%lu age=--\r\n", tx_count, rx_count);
                    } else {
                        printf("[DIAG] SB-ESP RX waiting... tx=%lu rx=%lu age=%lums\r\n", tx_count, rx_count, age);
                    }
                    last_wait_print_ms = now_ms;
                }
            }

            HAL_Delay(50);
        }
        Dispersion_SetTestResponseMode(0);
        printf("[DIAG] SB-ESP RX monitor stopped\r\n");
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "A") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        printf(ANSI_CYAN "\r\n[DIAG] ===== BRINE AGITATOR TEST =====\r\n" ANSI_RESET);
        printf("[DIAG] Type ON or OFF and press ENTER (ESC to exit)\r\n\r\n");
        while (1) {
            char ag_input[16] = {0};
            if (!Console_ReadLineBlocking("[DIAG] Agitator ON or OFF: ", ag_input, sizeof(ag_input))) {
                break;
            }
            for (int i = 0; ag_input[i]; i++) ag_input[i] = (char)toupper((unsigned char)ag_input[i]);
            if (strcmp(ag_input, "ON") == 0 || strcmp(ag_input, "OFF") == 0) {
                char ag_cmd[32];
                snprintf(ag_cmd, sizeof(ag_cmd), "AGITATOR %s", ag_input);
                Dispersion_SetTestResponseMode(1);
                Dispersion_SendRaw(ag_cmd);
                HAL_Delay(150);
                const char *resp = Dispersion_GetLastStatus();
                if (resp && resp[0] != '\0') {
                    printf("[DIAG] SB-ESP RX: %s\r\n", resp);
                } else {
                    printf("[DIAG] No response from SB-ESP\r\n");
                }
            } else if (ag_input[0] != '\0') {
                printf("[DIAG] Invalid input - type ON or OFF\r\n");
            }
        }
        Dispersion_SetTestResponseMode(0);
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "W") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        printf(ANSI_CYAN "\r\n[DIAG] ===== SALT THROWER TEST =====\r\n" ANSI_RESET);
        printf("[DIAG] Type ON or OFF and press ENTER (ESC to exit)\r\n\r\n");
        while (1) {
            char th_input[16] = {0};
            if (!Console_ReadLineBlocking("[DIAG] Thrower ON or OFF: ", th_input, sizeof(th_input))) {
                break;
            }
            for (int i = 0; th_input[i]; i++) th_input[i] = (char)toupper((unsigned char)th_input[i]);
            if (strcmp(th_input, "ON") == 0 || strcmp(th_input, "OFF") == 0) {
                char th_cmd[32];
                snprintf(th_cmd, sizeof(th_cmd), "THROWER %s", th_input);
                Dispersion_SetTestResponseMode(1);
                Dispersion_SendRaw(th_cmd);
                HAL_Delay(150);
                const char *resp = Dispersion_GetLastStatus();
                if (resp && resp[0] != '\0') {
                    printf("[DIAG] SB-ESP RX: %s\r\n", resp);
                } else {
                    printf("[DIAG] No response from SB-ESP\r\n");
                }
            } else if (th_input[0] != '\0') {
                printf("[DIAG] Invalid input - type ON or OFF\r\n");
            }
        }
        Dispersion_SetTestResponseMode(0);
        Console_ShowTestMenu();
        return;
    }

    if (strcmp(cmd_upper, "O") == 0)
    {
        if (s_test_mode_flag) *s_test_mode_flag = 1;
        printf(ANSI_CYAN "\r\n[DIAG] ===== SABERTOOTH RELAY TEST =====\r\n" ANSI_RESET);
        printf("[DIAG] Type ON or OFF and press ENTER (ESC to exit)\r\n\r\n");
        while (1) {
            char relay_input[16] = {0};
            if (!Console_ReadLineBlocking("[DIAG] Relay ON or OFF: ", relay_input, sizeof(relay_input))) {
                break;
            }
            for (int i = 0; relay_input[i]; i++) relay_input[i] = (char)toupper((unsigned char)relay_input[i]);
            if (strcmp(relay_input, "ON") == 0 || strcmp(relay_input, "OFF") == 0) {
                char relay_cmd[32];
                snprintf(relay_cmd, sizeof(relay_cmd), "RELAY %s", relay_input);
                Dispersion_SetTestResponseMode(1);
                Dispersion_SendRaw(relay_cmd);
                HAL_Delay(150);
                const char *resp = Dispersion_GetLastStatus();
                if (resp && resp[0] != '\0') {
                    printf("[DIAG] SB-ESP RX: %s\r\n", resp);
                } else {
                    printf("[DIAG] No response from SB-ESP\r\n");
                }
            } else if (relay_input[0] != '\0') {
                printf("[DIAG] Invalid input - type ON or OFF\r\n");
            }
        }
        Dispersion_SetTestResponseMode(0);
        Console_ShowTestMenu();
        return;
    }

    // ========== HELP COMMAND ==========
    if (strcmp(cmd_upper, "HELP") == 0 || strcmp(cmd_upper, "?") == 0)
    {
        printf(ANSI_CYAN "\r\n========== COMMAND HELP ==========\r\n" ANSI_RESET);
        printf("Quick Menu: 1, 2, 3, 4, 5, 6, 7, 8, 9, S, D, I, 0\r\n");
        printf("\r\n" ANSI_YELLOW "Direct Sabertooth Commands (no abstraction):\r\n" ANSI_RESET);
        printf("  M1: <value>                     - Motor 1 speed (-2047 to +2047)\r\n");
        printf("  M2: <value>                     - Motor 2 speed (-2047 to +2047)\r\n");
        printf("  Examples: M1: 1000   M2: -500   M2: 0\r\n");
        printf("\r\n" ANSI_YELLOW "Commands with Parameters:\r\n" ANSI_RESET);
        printf("  TEST MOTOR <motor> <speed>      - Motor 1 or 2, speed: -100 to +100 (percent)\r\n");
        printf("  TEST RAWCMD <text>              - Send raw Sabertooth text (e.g. M2: 500)\r\n");
        printf("  TEST MOTORSWEEP [delay]         - Sweep motors, delay in ms (default 100)\r\n");
        printf("  TEST SALT <percent>             - Salt pump, 0-100%% (default 50)\r\n");
        printf("  TEST SALTSWEEP [delay]          - Sweep salt pump, delay in ms (default 100)\r\n");
        printf("  TEST BRINE <percent>            - Brine pump, 0-100%% (default 50)\r\n");
        printf("  TEST BRINESWEEP [delay]         - Sweep brine pump, delay in ms (default 100)\r\n");
        printf("  TEST AGITATOR <ON/OFF>          - Brine agitator direct control\r\n");
        printf("  TEST THROWER  <ON/OFF>          - Salt thrower direct control\r\n");
        printf("  TEST RELAY    <ON/OFF>          - Sabertooth relay direct control\r\n");
        printf("  TEST CONTROL                    - Open mixed motor + SB-ESP shell\r\n");
        printf("  TEST SBESP <text>               - Send raw Salt-Brine ESP32 string\r\n");
        printf("  TEST SBESPRX                    - Monitor Salt-Brine ESP32 messages\r\n");
        printf("  TEST LORA <text>                - Send raw LoRa string to ESP32 (alias: LORA <text> / REMOTE <text>)\r\n");
        printf("  TEST LORARX                     - Monitor incoming LoRa messages\r\n");
        printf("  TEST LORACMDS                   - Send expanded LoRa control command set\r\n");
        printf("\r\n" ANSI_YELLOW "Other Commands:\r\n" ANSI_RESET);
        printf("  T                               - Show test menu\r\n");
        printf("  EXIT                            - Exit test mode\r\n");
        printf(ANSI_CYAN "=================================\r\n" ANSI_RESET "\r\n");
        return;
    }

    // ========== DIRECT SABERTOOTH COMMANDS ==========
    // Allow direct commands like "M1: 500" or "M2: -1000" without TEST prefix
    if ((strncmp(cmd_upper, "M1:", 3) == 0) || (strncmp(cmd_upper, "M2:", 3) == 0))
    {
        printf(ANSI_CYAN "[DIRECT] Sending to Sabertooth: %s\r\n" ANSI_RESET, cmd_clean);
        Sabertooth_SendRawCommand(cmd_clean);
        return;
    }

    // ========== TEST COMMANDS (Diagnostics) ==========
    if (strncmp(cmd_upper, "TEST", 4) == 0)
    {
        if (s_test_mode_flag) {
            *s_test_mode_flag = 1;
        }
        // Parse TEST subcommand: TEST <COMPONENT> [ARGS]
        const char *subcmd_up = Console_SkipCommandDelims(cmd_upper + 4);
        const char *subcmd_orig = Console_SkipCommandDelims(cmd_clean + 4);

        // TEST MOTORSWEEP <delay_ms> (also accept "TEST MOTOR SWEEP")
        {
            const char *sweep_up = NULL;
            const char *sweep_orig = NULL;

            if (strncmp(subcmd_up, "MOTORSWEEP", 10) == 0) {
                sweep_up = subcmd_up + 10;
                sweep_orig = subcmd_orig + 10;
            } else if (strncmp(subcmd_up, "MOTOR", 5) == 0) {
                const char *tmp_up = subcmd_up + 5;
                const char *tmp_orig = subcmd_orig + 5;
                while (*tmp_up == ' ' && *tmp_orig == ' ') {
                    tmp_up++;
                    tmp_orig++;
                }
                if (strncmp(tmp_up, "SWEEP", 5) == 0) {
                    sweep_up = tmp_up + 5;
                    sweep_orig = tmp_orig + 5;
                }
            }

            if (sweep_orig) {
                sweep_up = Console_SkipCommandDelims(sweep_up);
                sweep_orig = Console_SkipCommandDelims(sweep_orig);

                uint16_t delay_ms = 100; // Default 100ms
                sscanf(sweep_orig, "%hu", &delay_ms);

                Diag_TestMotorSweep(delay_ms);
                return;
            }
        }

        // TEST MOTOR <1|2> <speed>
        if (strncmp(subcmd_up, "MOTOR", 5) == 0)
        {
            subcmd_up += 5;
            subcmd_orig += 5;
            subcmd_up = Console_SkipCommandDelims(subcmd_up);
            subcmd_orig = Console_SkipCommandDelims(subcmd_orig);

            int motor = 0;
            int speed = 0;
            if (ParseTwoInts(subcmd_orig, &motor, &speed) && (motor == 1 || motor == 2))
                Diag_TestMotor((uint8_t)motor, speed);
            else
                printf("[DIAG] Usage: TEST MOTOR <1|2> <speed>\r\n");
            return;
        }

        // TEST FORWARD (full forward on both motors)
        if (strncmp(subcmd_up, "FORWARD", 7) == 0) {
            Diag_TestMotorFullForward();
            return;
        }

        // TEST REVERSE (full reverse on both motors)
        if (strncmp(subcmd_up, "REVERSE", 7) == 0) {
            Diag_TestMotorFullReverse();
            return;
        }

        // TEST LEFTTURN (left turn test)
        if (strncmp(subcmd_up, "LEFTTURN", 8) == 0) {
            Diag_TestMotorLeftTurn();
            return;
        }

        // TEST RIGHTTURN (right turn test)
        if (strncmp(subcmd_up, "RIGHTTURN", 9) == 0) {
            Diag_TestMotorRightTurn();
            return;
        }

        // TEST FEEDBACK <duration_ms> (monitor feedback consistency)
        if (strncmp(subcmd_up, "FEEDBACK", 8) == 0) {
            subcmd_up += 8;
            subcmd_orig += 8;
            subcmd_up = Console_SkipCommandDelims(subcmd_up);
            subcmd_orig = Console_SkipCommandDelims(subcmd_orig);
            uint16_t duration = 5000;  // Default 5 seconds
            sscanf(subcmd_orig, "%hu", &duration);
            Diag_TestMotorFeedback(duration);
            return;
        }

        // TEST TANKFORWARD (tank drive forward using mixed mode)
        if (strncmp(subcmd_up, "TANKFORWARD", 11) == 0) {
            Diag_TestTankDriveForward();
            return;
        }

        // TEST TANKREVERSE (tank drive reverse using mixed mode)
        if (strncmp(subcmd_up, "TANKREVERSE", 11) == 0) {
            Diag_TestTankDriveReverse();
            return;
        }

        // TEST TANKLEFT (tank drive forward + left turn)
        if (strncmp(subcmd_up, "TANKLEFT", 8) == 0) {
            Diag_TestTankDriveTurnLeft();
            return;
        }

        // TEST TANKRIGHT (tank drive forward + right turn)
        if (strncmp(subcmd_up, "TANKRIGHT", 9) == 0) {
            Diag_TestTankDriveTurnRight();
            return;
        }

        // TEST RAWCMD <text> (send raw Sabertooth command)
        if (strncmp(subcmd_up, "RAWCMD", 6) == 0 || strncmp(subcmd_up, "SABER", 5) == 0)
        {
            if (strncmp(subcmd_up, "RAWCMD", 6) == 0) {
                subcmd_up += 6;
                subcmd_orig += 6;
            } else {
                subcmd_up += 5;
                subcmd_orig += 5;
            }
            subcmd_up = Console_SkipCommandDelims(subcmd_up);
            subcmd_orig = Console_SkipCommandDelims(subcmd_orig);

            if (*subcmd_orig == '\0') {
                printf("[DIAG] Usage: TEST RAWCMD <text>\r\n");
            } else {
                Sabertooth_SendRawCommand(subcmd_orig);
            }
            return;
        }

        // TEST SALT <rate_0_100>
        if (strncmp(subcmd_up, "SALT", 4) == 0)
        {
            subcmd_up += 4;
            subcmd_orig += 4;
            subcmd_up = Console_SkipCommandDelims(subcmd_up);
            subcmd_orig = Console_SkipCommandDelims(subcmd_orig);

            uint8_t rate = 0;
            sscanf(subcmd_orig, "%hhu", &rate);

            Diag_TestSaltRate(rate);
            return;
        }

        // TEST SALTSWEEP <delay_ms>
        if (strncmp(subcmd_up, "SALTSWEEP", 9) == 0)
        {
            subcmd_up += 9;
            subcmd_orig += 9;
            subcmd_up = Console_SkipCommandDelims(subcmd_up);
            subcmd_orig = Console_SkipCommandDelims(subcmd_orig);

            uint16_t delay_ms = 100; // Default 100ms
            sscanf(subcmd_orig, "%hu", &delay_ms);

            Diag_TestSaltSweep(delay_ms);
            return;
        }

        // TEST BRINE <rate_0_100>
        if (strncmp(subcmd_up, "BRINE", 5) == 0)
        {
            subcmd_up += 5;
            subcmd_orig += 5;
            while (*subcmd_up == ' ' && *subcmd_orig == ' ') {
                subcmd_up++;
                subcmd_orig++;
            }

            uint8_t rate = 0;
            sscanf(subcmd_orig, "%hhu", &rate);

            Diag_TestBrineRate(rate);
            return;
        }

        // TEST BRINESWEEP <delay_ms>
        if (strncmp(subcmd_up, "BRINESWEEP", 10) == 0)
        {
            subcmd_up += 10;
            subcmd_orig += 10;
            while (*subcmd_up == ' ' && *subcmd_orig == ' ') {
                subcmd_up++;
                subcmd_orig++;
            }

            uint16_t delay_ms = 100; // Default 100ms
            sscanf(subcmd_orig, "%hu", &delay_ms);

            Diag_TestBrineSweep(delay_ms);
            return;
        }

        // TEST AGITATOR ON/OFF
        if (strncmp(subcmd_up, "AGITATOR", 8) == 0)
        {
            const char *ag_arg = Console_SkipCommandDelims(subcmd_up + 8);
            if (strcmp(ag_arg, "ON") == 0 || strcmp(ag_arg, "OFF") == 0) {
                char ag_cmd[24];
                snprintf(ag_cmd, sizeof(ag_cmd), "AGITATOR %s", ag_arg);
                Dispersion_SetTestResponseMode(1);
                Dispersion_SendRaw(ag_cmd);
                HAL_Delay(150);
                const char *resp = Dispersion_GetLastStatus();
                if (resp && resp[0] != '\0') {
                    printf("[DIAG] SB-ESP RX: %s\r\n", resp);
                }
                Dispersion_SetTestResponseMode(0);
            } else {
                printf("[DIAG] Usage: TEST AGITATOR ON  or  TEST AGITATOR OFF\r\n");
            }
            return;
        }

        // TEST THROWER ON/OFF
        if (strncmp(subcmd_up, "THROWER", 7) == 0)
        {
            const char *th_arg = Console_SkipCommandDelims(subcmd_up + 7);
            if (strcmp(th_arg, "ON") == 0 || strcmp(th_arg, "OFF") == 0) {
                char th_cmd[24];
                snprintf(th_cmd, sizeof(th_cmd), "THROWER %s", th_arg);
                Dispersion_SetTestResponseMode(1);
                Dispersion_SendRaw(th_cmd);
                HAL_Delay(150);
                const char *resp = Dispersion_GetLastStatus();
                if (resp && resp[0] != '\0') {
                    printf("[DIAG] SB-ESP RX: %s\r\n", resp);
                }
                Dispersion_SetTestResponseMode(0);
            } else {
                printf("[DIAG] Usage: TEST THROWER ON  or  TEST THROWER OFF\r\n");
            }
            return;
        }

        // TEST RELAY ON/OFF
        if (strncmp(subcmd_up, "RELAY", 5) == 0)
        {
            const char *relay_arg = Console_SkipCommandDelims(subcmd_up + 5);
            if (strcmp(relay_arg, "ON") == 0 || strcmp(relay_arg, "OFF") == 0) {
                char relay_cmd[24];
                snprintf(relay_cmd, sizeof(relay_cmd), "RELAY %s", relay_arg);
                Dispersion_SetTestResponseMode(1);
                Dispersion_SendRaw(relay_cmd);
                HAL_Delay(150);
                const char *resp = Dispersion_GetLastStatus();
                if (resp && resp[0] != '\0') {
                    printf("[DIAG] SB-ESP RX: %s\r\n", resp);
                }
                Dispersion_SetTestResponseMode(0);
            } else {
                printf("[DIAG] Usage: TEST RELAY ON  or  TEST RELAY OFF\r\n");
            }
            return;
        }

        // TEST VIBRATION ON/OFF
        if (strncmp(subcmd_up, "VIBRATION", 9) == 0)
        {
            const char *vibration_arg = Console_SkipCommandDelims(subcmd_up + 9);
            if (strcmp(vibration_arg, "ON") == 0 || strcmp(vibration_arg, "OFF") == 0) {
                char vibration_cmd[28];
                snprintf(vibration_cmd, sizeof(vibration_cmd), "VIBRATION %s", vibration_arg);
                Dispersion_SetTestResponseMode(1);
                Dispersion_SendRaw(vibration_cmd);
                HAL_Delay(150);
                const char *resp = Dispersion_GetLastStatus();
                if (resp && resp[0] != '\0') {
                    printf("[DIAG] SB-ESP RX: %s\r\n", resp);
                }
                Dispersion_SetTestResponseMode(0);
            } else {
                printf("[DIAG] Usage: TEST VIBRATION ON  or  TEST VIBRATION OFF\r\n");
            }
            return;
        }

        // TEST CONTROL
        if (strcmp(subcmd_up, "CONTROL") == 0)
        {
            Console_RunMixedControlShell(sm);
            return;
        }

        // TEST GPS
        if (strcmp(subcmd_up, "GPS") == 0)
        {
            Diag_TestGPS();
            return;
        }

        // TEST SBESP <text> (accept legacy alias TEST DISP <text>)
        if (strncmp(subcmd_up, "SBESP", 5) == 0 || strncmp(subcmd_up, "DISP", 4) == 0)
        {
            if (strncmp(subcmd_up, "SBESP", 5) == 0) {
                subcmd_up += 5;
                subcmd_orig += 5;
            } else {
                subcmd_up += 4;
                subcmd_orig += 4;
            }
            subcmd_up = Console_SkipCommandDelims(subcmd_up);
            subcmd_orig = Console_SkipCommandDelims(subcmd_orig);

            if (*subcmd_orig == '\0') {
                printf("[DIAG] Usage: TEST SBESP <text>\r\n");
            } else {
                const char *before = Dispersion_GetLastStatus();
                char before_buf[128] = {0};
                if (before) {
                    strncpy(before_buf, before, sizeof(before_buf) - 1);
                    before_buf[sizeof(before_buf) - 1] = '\0';
                }

                char normalized_sb_text[160] = {0};
                Console_NormalizeSbEspCommand(subcmd_orig, normalized_sb_text, sizeof(normalized_sb_text));
                if (strcmp(normalized_sb_text, subcmd_orig) != 0) {
                    printf("[DIAG] SB-ESP normalized TX: %s\r\n", normalized_sb_text);
                }

                Dispersion_SetTestResponseMode(1);
                Dispersion_SendRaw(normalized_sb_text);
                HAL_Delay(100);
                const char *after = Dispersion_GetLastStatus();
                if (after && strcmp(after, before_buf) != 0) {
                    if ((strncmp(after, "STATUS:", 7) == 0) || (strncmp(after, "FLOW:", 5) == 0)) {
                        printf("[DIAG] SB-ESP RX: %s\r\n", after);
                    } else {
                        printf("[DIAG] SB-ESP RX ignored (non-protocol noise/echo): %s\r\n", after);
                    }
                } else {
                    printf("[DIAG] SB-ESP: no new RX yet (use TEST SBESPRX to monitor)\r\n");
                }
                Dispersion_SetTestResponseMode(0);
            }
            return;
        }

        // TEST SBESPRX (accept legacy alias TEST DISPRX)
        if (strcmp(subcmd_up, "SBESPRX") == 0 || strcmp(subcmd_up, "DISPRX") == 0)
        {
            extern UART_HandleTypeDef huart2;
            uint32_t last_seen_rx_count = Dispersion_GetRxCount();
            uint32_t last_wait_print_ms = HAL_GetTick();
            Dispersion_SetTestResponseMode(1);
            printf(ANSI_CYAN "[DIAG] SB-ESP RX monitor active (press ESC to exit)\r\n" ANSI_RESET);
            while (1)
            {
                Console_WatchdogKick();
                if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE)) {
                    uint8_t ch = (uint8_t)(huart2.Instance->DR & 0xFF);
            s_console_last_input_ms = HAL_GetTick();
                    if (ch == 0x1B) {
                        Console_ForceAllOutputsOff("ESC");
                        break;
                    }
                }
                if (Console_CheckEscPressed()) break;

                uint32_t now_ms = HAL_GetTick();

                uint32_t rx_count = Dispersion_GetRxCount();
                if (rx_count != last_seen_rx_count) {
                    last_seen_rx_count = rx_count;
                    const char *msg = Dispersion_GetLastStatus();
                    if (msg && msg[0] != '\0') {
                        printf("[DIAG] SB-ESP RX[%lu]: %s\r\n", rx_count, msg);
                    } else {
                        printf("[DIAG] SB-ESP RX[%lu]: <empty>\r\n", rx_count);
                    }
                    last_wait_print_ms = HAL_GetTick();
                } else {
                    if ((now_ms - last_wait_print_ms) >= 3000u) {
                        uint32_t age = Dispersion_GetLastRxMs() ? (now_ms - Dispersion_GetLastRxMs()) : 0xFFFFFFFFu;
                        uint32_t tx_count = Dispersion_GetTxCount();
                        if (age == 0xFFFFFFFFu) {
                            printf("[DIAG] SB-ESP RX waiting... tx=%lu rx=%lu age=--\r\n", tx_count, rx_count);
                        } else {
                            printf("[DIAG] SB-ESP RX waiting... tx=%lu rx=%lu age=%lums\r\n", tx_count, rx_count, age);
                        }
                        last_wait_print_ms = now_ms;
                    }
                }

                HAL_Delay(50);
            }
            Dispersion_SetTestResponseMode(0);
            printf("[DIAG] SB-ESP RX monitor stopped\r\n");
            Console_ShowTestMenu();
            return;
        }

        printf("  TEST LORACMDS                   - Send expanded LoRa control command set\r\n");
        if (strcmp(subcmd_up, "LORACMDS") == 0)
        {
            Console_SendLoRaExampleCommands();
            return;
        }

        // TEST LORA <text>
        if (strncmp(subcmd_up, "LORA", 4) == 0)
        {
            subcmd_up += 4;
            subcmd_orig += 4;
            subcmd_up = Console_SkipCommandDelims(subcmd_up);
            subcmd_orig = Console_SkipCommandDelims(subcmd_orig);

            if (*subcmd_orig == '\0') {
                printf("[DIAG] Usage: TEST LORA <text>\r\n");
            } else {
                uint32_t tx_before = LoRA_GetTxCount();
                LoRA_SendRaw(subcmd_orig);
                uint32_t tx_after = LoRA_GetTxCount();
                if (tx_after > tx_before) {
                    printf("[DIAG] LoRa TX OK: %s\r\n", subcmd_orig);
                } else {
                    printf("[DIAG] LoRa TX FAILED (UART5 not ready?)\r\n");
                }
            }
            return;
        }

        // TEST LORARX
        if (strcmp(subcmd_up, "LORARX") == 0)
        {
            extern UART_HandleTypeDef huart2;
            uint32_t last_seen_count = LoRA_GetRawFrameCount();
            uint32_t filtered_count = 0;
            printf(ANSI_CYAN "[DIAG] LoRa RX monitor active (press ESC to exit)\r\n" ANSI_RESET);
            while (1)
            {
                Console_WatchdogKick();
                if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE)) {
                    uint8_t ch = (uint8_t)(huart2.Instance->DR & 0xFF);
            s_console_last_input_ms = HAL_GetTick();
                    if (ch == 0x1B) {
                        Console_ForceAllOutputsOff("ESC");
                        break;
                    }
                }
                if (Console_CheckEscPressed()) break;

                uint32_t current_count = LoRA_GetRawFrameCount();
                if (current_count != last_seen_count) {
                    last_seen_count = current_count;
                    const char *raw = LoRA_GetLastRawFrame();
                    if (raw && raw[0] != '\0') {
                        if (!Console_IsMostlyPrintableAscii(raw) || Console_IsLikelySbEspFrame(raw)) {
                            filtered_count++;
                        } else {
                            printf("[DIAG] LoRa RX: %s\r\n", raw);
                        }
                    }
                }

                HAL_Delay(50);
            }
            if (filtered_count > 0) {
                printf("[DIAG] LoRa RX filtered %lu SB-ESP-like frame(s)\r\n", filtered_count);
            }
            printf("[DIAG] LoRa RX monitor stopped\r\n");
            Console_ShowTestMenu();
            return;
        }

        // TEST IMU
        if (strcmp(subcmd_up, "IMU") == 0)
        {
            Diag_TestIMU();
            return;
        }

        // TEST IMUDETAIL - Detailed IMU communication check
        if (strcmp(subcmd_up, "IMUDETAIL") == 0)
        {
            Diag_TestIMUDetailed();
            return;
        }

        // TEST I2C - Scan I2C bus
        if (strcmp(subcmd_up, "I2C") == 0)
        {
            Diag_ScanI2C();
            return;
        }

        // TEST TEMP - Read temperature sensor continuously
        if (strcmp(subcmd_up, "TEMP") == 0)
        {
            extern UART_HandleTypeDef huart2;
            printf(ANSI_YELLOW "[DIAG] ========== IMU TEMPERATURE TEST ==========\r\n" ANSI_RESET);
            printf(ANSI_CYAN "[DIAG] Reading temperature sensor (press ESC to exit)...\r\n\r\n" ANSI_RESET);

            while (1)
            {
                Console_WatchdogKick();
                if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE)) {
                    uint8_t ch = (uint8_t)(huart2.Instance->DR & 0xFF);
            s_console_last_input_ms = HAL_GetTick();
                    if (ch == 0x1B) {
                        Console_ForceAllOutputsOff("ESC");
                        break;
                    }
                }
                if (Console_CheckEscPressed()) {
                    break;
                }

                IMU_Status_t imu = IMU_Read();
                if (imu.ok)
                {
                    // Color code temperature: Blue (cold), Green (normal), Yellow (warm), Red (hot)
                    const char *temp_color = ANSI_BLUE;
                    if (imu.temperature_c > 25.0f) temp_color = ANSI_GREEN;
                    if (imu.temperature_c > 40.0f) temp_color = ANSI_YELLOW;
                    if (imu.temperature_c > 60.0f) temp_color = ANSI_RED;

                    printf("\r[DIAG] Temp: %s%.2f°C" ANSI_RESET "    ", temp_color, imu.temperature_c);
                }
                else
                {
                    printf("\r" ANSI_RED "[DIAG] ERROR: IMU read failed" ANSI_RESET "    ");
                }
                fflush(stdout);
                HAL_Delay(1000);  // Update 1x per second
            }
            printf("\r\n" ANSI_GREEN "[DIAG] Temperature test complete\r\n" ANSI_RESET);
            Console_ShowTestMenu();
            return;
        }

        // TEST PROXIMITY
        if (strcmp(subcmd_up, "PROXIMITY") == 0)
        {
            Diag_TestProximity();
            return;
        }

        // TEST STATE
        if (strcmp(subcmd_up, "STATE") == 0)
        {
            Diag_PrintState();
            return;
        }

        // TEST SABERTOOTH MONITOR (live feedback polling)
        if (strncmp(subcmd_up, "SABERTOOTH", 10) == 0)
        {
            const char *extra_up = subcmd_up + 10;
            const char *extra_orig = subcmd_orig + 10;
            extra_up = Console_SkipCommandDelims(extra_up);
            extra_orig = Console_SkipCommandDelims(extra_orig);
            if (strcmp(extra_up, "MONITOR") == 0)
            {
                Diag_MonitorSabertoothFeedback();
                return;
            }
        }

        // TEST ALL
        if (strcmp(subcmd_up, "ALL") == 0)
        {
            Diag_TestAll();
            return;
        }

        // Unknown test command
        printf("[DIAG] Unknown test command. Options:\r\n");
        printf("  TEST MOTOR <1|2> <speed>     - Single motor test (percent)\r\n");
        printf("  TEST RAWMOTOR <1|2> <value>  - Raw motor command (-2047 to +2047)\r\n");
        printf("  TEST RAWCMD <text>           - Send raw Sabertooth text (e.g. M2: 500)\r\n");
        printf("  TEST MOTORSWEEP [delay_ms]   - Sweep motors -100 to +100\r\n");
        printf("  TEST SALT <0-100>            - Single salt rate test\r\n");
        printf("  TEST SALTSWEEP [delay_ms]    - Sweep salt 0-100%%\r\n");
        printf("  TEST BRINE <0-100>           - Single brine rate test\r\n");
        printf("  TEST BRINESWEEP [delay_ms]   - Sweep brine 0-100%%\r\n");
        printf("  TEST SBESP <text>            - Send raw Salt-Brine ESP32 string (alias: TEST DISP)\r\n");
        printf("  TEST SBESPRX                 - Monitor Salt-Brine ESP32 messages (alias: TEST DISPRX)\r\n");
        printf("  TEST LORA <text>                - Send raw LoRa string to ESP32 (alias: LORA <text> / REMOTE <text>)\r\n");
        printf("  TEST LORARX                  - Monitor incoming LoRa messages\r\n");
        printf("  TEST LORACMDS                   - Send expanded LoRa control command set\r\n");
        printf("  TEST GPS                     - Read GPS data\r\n");
        printf("  TEST IMU                     - Read IMU data\r\n");
        printf("  TEST IMUDETAIL               - Detailed IMU I2C check\r\n");
        printf("  TEST I2C                     - Scan I2C bus for devices\r\n");
        printf("  TEST TEMP                    - Read IMU temperature sensor\r\n");
        printf("  TEST PROXIMITY               - Read proximity sensors\r\n");
        printf("  TEST STATE                   - Print state machine info\r\n");
        printf("  TEST ALL                     - Run all basic tests\r\n");
        return;
    }

    // ========== CONTROL COMMANDS ==========
    if (strcmp(cmd_upper, "ESTOP") == 0) {
        RobotSM_Request(sm, STATE_ESTOP);
        return;
    }

    if (strcmp(cmd_upper, "RESET") == 0) {
        RobotState_t cur = RobotSM_Current(sm);
        if (cur == STATE_ESTOP) {
            RobotSM_RequestEstopReset(sm);
        } else if (cur == STATE_ERROR) {
            RobotSM_Request(sm, STATE_PAUSE);
        }
        return;
    }

    if (strcmp(cmd_upper, "PAUSE") == 0) {
        RobotSM_Request(sm, STATE_PAUSE);
        return;
    }

    if (strcmp(cmd_upper, "AUTO") == 0) {
        RobotSM_Request(sm, STATE_AUTO);
        return;
    }

    if (strcmp(cmd_upper, "MANUAL") == 0) {
        RobotSM_Request(sm, STATE_MANUAL);
        return;
    }

    // Only parse speed commands in MANUAL
    if (RobotSM_Current(sm) == STATE_MANUAL) {
        ParseManualSpeedCommand(cmd_clean);
        return;
    }

    // Always provide feedback so partial/dropped serial input is visible to user.
    printf(ANSI_YELLOW "[DIAG] Unrecognized command: %s\r\n" ANSI_RESET, cmd_clean);
    printf("[DIAG] Try: TEST MOTOR 1 30  (or type HELP)\r\n");
}
