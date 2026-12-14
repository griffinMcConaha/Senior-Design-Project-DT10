#include "system_health.h"
#include "stm32f4xx_hal.h"
#include "main.h"   // for LD3_Pin/LD4_Pin/LD5_Pin/LD6_Pin and GPIOD
#include "sabertooth.h"
#include <stdio.h>
#include <string.h>

/* system_health.c centralizes emergency-stop, degraded-sensor tracking, and
 * operator-visible health reporting so safety policy stays in one place rather
 * than being duplicated across individual device drivers.
 */

// ANSI color codes for terminal output
#define ANSI_RED      "\033[31m"
#define ANSI_YELLOW   "\033[33m"
#define ANSI_MAGENTA  "\033[35m"
#define ANSI_RESET    "\033[0m"

extern volatile uint8_t g_demo_mode_active;
// ============================================================================
// SYSTEM HEALTH STATE
// ============================================================================

static SystemHealthState_t health_state = {
    .emergency_stop_active = 0,
    .last_healthy_tick_ms = 0,
    .error_count = 0,
    .degraded_sensor_flags = 0
};

static uint32_t s_sensor_last_log_ms[SENSOR_COUNT] = {0};
static SensorHealth_t s_sensor_last_logged_status[SENSOR_COUNT] = {0};

#define SENSOR_STATUS_LOG_THROTTLE_MS 5000u
#define GPS_STATUS_LOG_THROTTLE_MS 30000u

// ============================================================================
// INITIALIZATION
// ============================================================================

void SystemHealth_Init(void)
{
    memset(&health_state, 0, sizeof(health_state));
    memset(s_sensor_last_log_ms, 0, sizeof(s_sensor_last_log_ms));
    memset(s_sensor_last_logged_status, 0, sizeof(s_sensor_last_logged_status));
    
    // Initialize all sensors as OK; drivers update this as they initialize and run
    for (int i = 0; i < SENSOR_COUNT; i++) {
        health_state.sensor_status[i] = SENSOR_OK;
    }
    
    health_state.last_healthy_tick_ms = HAL_GetTick();
    printf("[HEALTH] System health monitoring initialized\r\n");
}

// ============================================================================
// EMERGENCY STOP FUNCTIONS
// ============================================================================

// Latch the health-level ESTOP flag and stop every Sabertooth channel at once.
// While the flag is set, SystemHealth_SafetyCheck() keeps requesting ESTOP.
// A second call while latched does nothing.
void SystemHealth_TriggerEmergencyStop(const char *reason)
{
    if (health_state.emergency_stop_active)
        return;  // Already triggered
    
    health_state.emergency_stop_active = 1;
    health_state.error_count++;
    
    // Kill motors immediately (Sabertooth_StopAll also stops drivetrain and pump)
    Sabertooth_StopAll();
    
    // Log the event
    printf(ANSI_RED "[HEALTH] *** EMERGENCY STOP TRIGGERED ***\r\n");
    printf("[HEALTH] Reason: %s\r\n", reason ? reason : "unknown");
    printf("[HEALTH] Motors disabled, drivetrain stopped" ANSI_RESET "\r\n");
}

// Clear the health-level ESTOP flag (RESET command path). IMU and GPS health
// are not required, so this always succeeds and returns 1.
uint8_t SystemHealth_ResetEmergencyStop(void)
{
    if (!health_state.emergency_stop_active)
        return 1;  // Not in ESTOP, nothing to reset
    
    // GPS is intentionally not required here because manual operation is valid
    // without GPS lock; requiring GPS would trap recovery indoors.
    // IMU unhealthy is now a warning-only condition so RESET cannot be blocked
    // forever when the IMU is offline.
    if (health_state.sensor_status[SENSOR_IMU] != SENSOR_OK) {
        printf(ANSI_YELLOW "[HEALTH] RESET with IMU unhealthy: continuing in degraded mode\r\n" ANSI_RESET);
    }

    health_state.emergency_stop_active = 0;
    
    printf("[HEALTH] Emergency stop reset, resuming normal operation\r\n");
    return 1;
}

// 1 while the health-level ESTOP flag is latched.
uint8_t SystemHealth_IsEmergencyStopActive(void)
{
    return health_state.emergency_stop_active;
}

// ============================================================================
// SENSOR HEALTH TRACKING
// ============================================================================

// Record a sensor's health and log changes. Logging is throttled (5 s per
// sensor, 30 s for GPS flapping between bad states) so a weak GPS signal does
// not flood the console. Status is informational: it drives LEDs and reports,
// not state changes.
void SystemHealth_SetSensorStatus(SensorName_t sensor, SensorHealth_t status)
{
    if (sensor >= SENSOR_COUNT)
        return;
    
    SensorHealth_t old_status = health_state.sensor_status[sensor];
    health_state.sensor_status[sensor] = status;
    
    // Track degraded sensors for summary reporting
    if (status == SENSOR_DEGRADED) {
        health_state.degraded_sensor_flags |= (1 << sensor);
    } else if (status == SENSOR_OK) {
        health_state.degraded_sensor_flags &= ~(1 << sensor);
    }
    
    // Log status changes for operator visibility
    const char *sensor_names[] = {"IMU", "GPS", "ProxL", "ProxR", "LoRA", "Sabertooth"};
    const char *status_names[] = {"OK", "TIMEOUT", "INVALID", "DEGRADED"};
    
    if (old_status != status) {
        const uint32_t now_ms = HAL_GetTick();
        const uint8_t old_was_ok = (old_status == SENSOR_OK);
        const uint8_t new_is_ok = (status == SENSOR_OK);
        const uint32_t throttle_ms =
            (sensor == SENSOR_GPS && status != SENSOR_OK && old_status != SENSOR_OK)
                ? GPS_STATUS_LOG_THROTTLE_MS
                : SENSOR_STATUS_LOG_THROTTLE_MS;
        uint8_t allow_log =
            new_is_ok ||
            old_was_ok ||
            (s_sensor_last_logged_status[sensor] != status) ||
            ((now_ms - s_sensor_last_log_ms[sensor]) >= throttle_ms);

        if (sensor == SENSOR_GPS && status != SENSOR_OK && old_status != SENSOR_OK) {
            // GPS can oscillate between TIMEOUT and DEGRADED quickly when signal is unstable.
            // Treat this as one degraded period and emit at most one log per throttle window.
            allow_log = (uint8_t)(
                s_sensor_last_log_ms[sensor] == 0u ||
                (now_ms - s_sensor_last_log_ms[sensor]) >= throttle_ms
            );
        }

        if (allow_log) {
            if (status == SENSOR_OK) {
                printf("[HEALTH] %s: %s (recovered)\r\n", sensor_names[sensor], status_names[status]);
            } else {
                printf(ANSI_YELLOW "[HEALTH] %s: %s\r\n" ANSI_RESET "\r\n", sensor_names[sensor], status_names[status]);
            }
            s_sensor_last_log_ms[sensor] = now_ms;
            s_sensor_last_logged_status[sensor] = status;
        }
    }

    // Update last healthy tick when all sensors are OK
    uint8_t all_ok = 1;
    for (int i = 0; i < SENSOR_COUNT; i++) {
        if (health_state.sensor_status[i] != SENSOR_OK) {
            all_ok = 0;
            break;
        }
    }
    if (all_ok) {
        health_state.last_healthy_tick_ms = HAL_GetTick();
    }
}

// Current health of one sensor (SENSOR_INVALID for an out-of-range index).
SensorHealth_t SystemHealth_GetSensorStatus(SensorName_t sensor)
{
    if (sensor >= SENSOR_COUNT)
        return SENSOR_INVALID;
    
    return health_state.sensor_status[sensor];
}

// ============================================================================
// SYSTEM STATE QUERY
// ============================================================================

// Direct pointer to the health record (for diagnostics; do not free).
SystemHealthState_t* SystemHealth_GetState(void)
{
    return &health_state;
}

// Print the ESTOP flag, error count, uptime and every sensor's status.
void SystemHealth_PrintReport(void)
{
    printf("\r\n");
    printf(ANSI_MAGENTA "========== SYSTEM HEALTH REPORT ==========" ANSI_RESET "\r\n");
    printf("Emergency Stop: %s\r\n", health_state.emergency_stop_active ? "ACTIVE" : "inactive");
    printf("Total Errors: %lu\r\n", health_state.error_count);
    printf("Uptime: %lu ms\r\n", HAL_GetTick());
    
    printf("\nSensor Status:\r\n");
    const char *sensor_names[] = {"  IMU", "  GPS", "  Prox-L", "  Prox-R", "  LoRA", "  Sabertooth"};
    const char *status_names[] = {"OK", "TIMEOUT", "INVALID", "DEGRADED"};
    
    for (int i = 0; i < SENSOR_COUNT; i++) {
        printf("  %s: %s\r\n", sensor_names[i], status_names[health_state.sensor_status[i]]);
    }
    
    printf(ANSI_MAGENTA "==========================================" ANSI_RESET "\r\n");
}

// ============================================================================
// LEGACY SAFETY CHECK (kept for compatibility)
// ============================================================================

// Safety priority check: determines if a state change is needed based on
// hard safety inputs. Called once per control tick from main.c.
// Returns 1 and sets *out_request_state = STATE_ESTOP when the ESTOP button
// was pressed or the ESTOP flag is still latched; otherwise returns 0. Sensor degradation is now warning-only so commanded
// movement from the app/LoRa path is not blocked indoors.
uint8_t SystemHealth_SafetyCheck(const SystemHealthInputs_t *in,
                                 RobotState_t current,
                                 RobotState_t *out_request_state)
{
    (void)current;
    (void)out_request_state;

    // Update sensor health from inputs for reporting/LEDs only.
    SystemHealth_SetSensorStatus(SENSOR_IMU, in->imu_ok ? SENSOR_OK : SENSOR_TIMEOUT);
    SystemHealth_SetSensorStatus(SENSOR_GPS, in->gps_fix ? SENSOR_OK : SENSOR_TIMEOUT);
    
    // Only a real ESTOP input or an already-latched ESTOP is allowed to
    // force drivetrain shutdown here. IMU/GPS issues remain visible but do
    // not block motion commands.
    if (in->estop_button || health_state.emergency_stop_active) {
        *out_request_state = STATE_ESTOP;
        if (!health_state.emergency_stop_active) {
            SystemHealth_TriggerEmergencyStop("ESTOP button pressed");
        }
        return 1;
    }

    return 0;
}

// Set the Discovery board LEDs on GPIOD from the robot state and sensor health.
// Called every control tick. LD6 (blue) is not used here.
void SystemHealth_UpdateLeds(RobotState_t state, uint8_t imu_ok, uint8_t gps_fix)
{
    // Clear LEDs
    HAL_GPIO_WritePin(GPIOD, LD3_Pin|LD4_Pin|LD5_Pin|LD6_Pin, GPIO_PIN_RESET);

    /* LED Status:
       - ESTOP/ERROR => red (LD5)
       - IMU or GPS degraded => orange (LD3)
       - else => green (LD4)
    */

    if (state == STATE_ESTOP || state == STATE_ERROR) {
        HAL_GPIO_WritePin(GPIOD, LD5_Pin, GPIO_PIN_SET);
    } else if (!imu_ok || !gps_fix) {
        HAL_GPIO_WritePin(GPIOD, LD3_Pin, GPIO_PIN_SET);
    } else {
        HAL_GPIO_WritePin(GPIOD, LD4_Pin, GPIO_PIN_SET);
    }
}
