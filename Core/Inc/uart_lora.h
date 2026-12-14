#ifndef UART_LORA_H
#define UART_LORA_H

#include <stdint.h>
#include "stm32f4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    LORA_MANUAL_CMD_NONE = 0,
    LORA_MANUAL_CMD_FORWARD,
    LORA_MANUAL_CMD_BACK,
    LORA_MANUAL_CMD_LEFT,
    LORA_MANUAL_CMD_RIGHT,
    LORA_MANUAL_CMD_DRIVE,
    LORA_MANUAL_CMD_STOP,
    LORA_MANUAL_CMD_TEST_SALT,
    LORA_MANUAL_CMD_TEST_BRINE,
    LORA_MANUAL_CMD_AGITATOR_ON,
    LORA_MANUAL_CMD_AGITATOR_OFF,
    LORA_MANUAL_CMD_THROWER_ON,
    LORA_MANUAL_CMD_THROWER_OFF,
    LORA_MANUAL_CMD_RELAY_ON,
    LORA_MANUAL_CMD_RELAY_OFF,
    LORA_MANUAL_CMD_VIBRATION_ON,
    LORA_MANUAL_CMD_VIBRATION_OFF,
    LORA_MANUAL_CMD_ALL_ON
} LoRA_ManualCommand_t;

// Initialize LoRA UART interface (UART5, 921600 baud)
void LoRA_Init(UART_HandleTypeDef *huart5);

// Process incoming byte from UART 5 RX (call from ISR)
void LoRA_RxByte(uint8_t byte);

// Drain queued UART5 bytes and run parser in main-loop context.
// max_bytes=0 processes all currently queued bytes.
void LoRA_ProcessRxQueue(uint16_t max_bytes);

// Periodic update (call from main loop)
void LoRA_Tick(uint32_t now_ms);

// Send state diagnostics to base station
// state: current robot state (0=MANUAL, 1=AUTO, 2=PAUSE, 3=ERROR, 4=ESTOP)
// gps_lat, gps_lon: current GPS position (or 0 if no fix)
// motor_m1, motor_m2: current motor speeds (-100 to +100)
void LoRA_SendState(uint8_t state, float gps_lat, float gps_lon,
                    int motor_m1, int motor_m2);

// Send comprehensive telemetry to base station
// state: current robot state
// gps_lat, gps_lon: GPS position
// gps_has_fix: 1 if GPS has valid fix
// gps_num_sat: number of satellites used
// gps_hdop: horizontal dilution of precision
// motor_m1, motor_m2: motor speeds (-100 to +100)
// yaw_deg: heading from IMU/GPS fusion (degrees)
// pitch_deg: pitch angle from IMU (degrees)
// salt_rate, brine_rate: dispersion rates (0-100%)
// temp_c: IMU temperature (Celsius)
// prox_left_cm, prox_right_cm: proximity sensor distances (cm)
void LoRA_SendTelemetry(uint8_t state, float gps_lat, float gps_lon, uint8_t gps_has_fix,
                        uint8_t gps_num_sat, float gps_hdop,
                        int motor_m1, int motor_m2, float yaw_deg, float pitch_deg,
                        uint8_t salt_rate, uint8_t brine_rate, float temp_c,
                        uint16_t prox_left_cm, uint16_t prox_right_cm);

// Send compact manual-drive telemetry during STATE_MANUAL. main.c checks every
// 300 ms and sends only when a value changed, with a 1200 ms heartbeat.
// Frame: M:<yaw>,<m1>,<m2>,<imu_ok>,<gps_ok>,<lora_ok>,<degraded>
// (proximity arguments are accepted but not sent).
void LoRA_SendManualTelemetry(int motor_m1, int motor_m2,
                               float yaw_deg,
                               uint16_t prox_left_cm, uint16_t prox_right_cm);

// Send fault information to base station
// fault_code: fault code number (0-8)
// action: action taken (0=PAUSE, 1=ESTOP, 2=LOG_ONLY)
void LoRA_SendFault(uint8_t fault_code, uint8_t action);

// Inject a text command into the pending-command path. Returns 1 if accepted,
// 0 if invalid. Note: this uses lora_accept_command_text(), which is a
// separate, fuller parser than the one radio lines go through (it also knows
// DEMOON/DEMOOFF, WPB: and the short aliases). Nothing calls this function in
// the current firmware; see the header comment in uart_lora.c.
uint8_t LoRA_InjectCommandText(const char *text);

// Parse and execute incoming command
// Returns: 1 if command valid, 0 if invalid
// Sets *out_state to requested state if valid command received
uint8_t LoRA_GetPendingCommand(uint8_t *out_state);

// Get pending RESET request command (used for explicit ESTOP unlatch flow).
// Returns 1 if RESET was requested, 0 otherwise.
uint8_t LoRA_GetPendingResetRequest(void);

// Get pending manual drive command from LoRa text/JSON command input
// Returns: 1 if command available, 0 otherwise
uint8_t LoRA_GetPendingManualCommand(LoRA_ManualCommand_t *out_cmd);

// Demo mode helpers (set only by DEMOON/DEMOOFF via LoRA_InjectCommandText)
uint8_t LoRA_IsDemoModeEnabled(void);
uint8_t LoRA_GetPendingDemoModeChange(uint8_t *out_enabled);

// Get the latest joystick-style drive/turn request percentages [-100..100]
int LoRA_GetManualDrivePct(void);
int LoRA_GetManualTurnPct(void);

// Get last command for debugging
const char* LoRA_GetLastCommand(void);

// Raw UART5 receive monitor helpers (line-based)
const char* LoRA_GetLastRawFrame(void);
uint32_t LoRA_GetRawFrameCount(void);

// Get last transmitted LoRa payload for console/debug visibility
const char* LoRA_GetLastTxPayload(void);

// Send raw test string over LoRa UART (appends CRLF if missing)
void LoRA_SendRaw(const char *text);

// Enable/disable LoRa debug prints (default disabled for normal runtime)
void LoRA_SetVerbose(uint8_t enable);

// Link heartbeat metrics for console status
uint32_t LoRA_GetLastTxMs(void);
uint32_t LoRA_GetLastRxMs(void);
uint32_t LoRA_GetTxCount(void);
uint32_t LoRA_GetRxCount(void);
uint32_t LoRA_GetInvalidCommandCount(void);
uint32_t LoRA_GetStartFilterDropCount(void);
uint32_t LoRA_GetPrefixRejectCount(void);
uint32_t LoRA_GetRxOverflowCount(void);
uint32_t LoRA_GetIsrQueueOverflowCount(void);

#ifdef __cplusplus
}
#endif

#endif // UART_LORA_H
