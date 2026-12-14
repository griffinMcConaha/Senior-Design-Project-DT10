#include "robot_sm.h"
#include "robot_actions.h"
#include "system_health.h"
#include "mission.h"
#include "stdio.h"

/* robot_sm.c owns the authoritative robot state machine. It is responsible for
 * safe transitions, latching fault/estop behavior, and coordinating mission
 * persistence when autonomy pauses, aborts, or resumes.
 */

// Convert fault code to human-readable string for logging
static const char* FaultCodeToString(FaultCode_t fault)
{
    switch (fault)
    {
        case FAULT_NONE:            return "NONE";
        case FAULT_IMU_TIMEOUT:     return "IMU_TIMEOUT";
        case FAULT_GPS_LOSS:        return "GPS_LOSS";
        case FAULT_MOTOR_FEEDBACK:  return "MOTOR_FEEDBACK";
        case FAULT_BATTERY_COLD:    return "BATTERY_COLD";
        case FAULT_PROXIMITY_WARN:  return "PROXIMITY_WARN";
        case FAULT_PROXIMITY_CRIT:  return "PROXIMITY_CRIT";
        case FAULT_DISPERSION:      return "DISPERSION";
        case FAULT_GENERIC:         return "GENERIC";
        default:                    return "UNKNOWN";
    }
}

// Convert state enum to human-readable string for logging
static const char* StateToString(RobotState_t state)
{
    switch (state)
    {
        case STATE_MANUAL: return "MANUAL";
        case STATE_AUTO:   return "AUTO";
        case STATE_PAUSE:  return "PAUSE";
        case STATE_ERROR:  return "ERROR";
        case STATE_ESTOP:  return "ESTOP";
        default:           return "UNKNOWN";
    }
}

// Write the loaded mission and its progress to the flash checkpoint.
// Does nothing when no mission is loaded. Each call erases a flash sector,
// so it is only used on state entry, mission load/reset and waypoint advance.
static void PersistMissionState(const RobotSM_t *sm)
{
    if (!sm || !sm->mission.waypoints || sm->mission.total_waypoints == 0) {
        return;
    }

    (void)Mission_PersistCurrent(sm->mission.current_index, sm->mission.mission_active ? 1u : 0u);
}

// Called when entering a new state; enforces safe motor behavior by state
void RobotSM_OnEnter(RobotState_t s, RobotSM_t *sm)
{
    printf("[SM] Entering state: %s\r\n", StateToString(s));

    switch (s)
    {
        case STATE_ESTOP:
            // Emergency stop: immediate motor shutdown, latched
            Stop_Motors();
            if (sm) {
                sm->estop_latched = true;
                sm->estop_reset_requested = false;
                if (sm->mission.waypoints && sm->mission.total_waypoints > 0) {
                    sm->mission.mission_active = false;
                    PersistMissionState(sm);
                }
            }
            printf("[SM] ESTOP LATCHED - manual reset required\r\n");
            break;

        case STATE_ERROR:
            // Error state: stop motors, preserve fault code for diagnostics
            Stop_Motors();
            if (sm) {
                if (sm->mission.waypoints && sm->mission.total_waypoints > 0) {
                    sm->mission.mission_active = false;
                    PersistMissionState(sm);
                }
                printf("[SM] Error state: fault=%s\r\n", FaultCodeToString(sm->fault_code));
            }
            break;

        case STATE_PAUSE:
            // Safe idle: stop motors, wait for next command
            Stop_Motors();
            if (sm && sm->mission.waypoints && sm->mission.total_waypoints > 0) {
                sm->mission.mission_active = false;
                PersistMissionState(sm);
            }
            printf("[SM] Safe idle, ready for next command\r\n");
            break;

        case STATE_MANUAL:
            // Manual control: motors disabled until operator sends commands
            Stop_Motors();
            if (sm && sm->mission.waypoints && sm->mission.total_waypoints > 0) {
                sm->mission.mission_active = false;
                PersistMissionState(sm);
            }
            printf("[SM] Manual control enabled - waiting for RC input\r\n");
            break;

        case STATE_AUTO:
            // Autonomous mode: prepare mission and preserve restored waypoint progress.
            Stop_Motors();
            if (sm)
            {
                if ((!sm->mission.waypoints || sm->mission.total_waypoints == 0) && Mission_GetWaypointCount() > 0u)
                {
                    RobotSM_LoadMission(sm, Mission_GetWaypoints(), Mission_GetWaypointCount());
                    printf("[SM] Recovered AUTO mission from staged waypoint buffer\r\n");
                }

                if (sm->mission.waypoints && sm->mission.total_waypoints > 0)
                {
                    if (sm->mission.current_index >= sm->mission.total_waypoints) {
                        sm->mission.current_index = 0;
                    }
                    sm->mission.mission_active = true;
                    sm->mission.start_time_ms = 0; // Populated by AutonomousControl_Task
                    PersistMissionState(sm);
                    printf("[SM] Autonomous mission ready: waypoint %d/%d\r\n",
                           (int)sm->mission.current_index + 1,
                           (int)sm->mission.total_waypoints);
                }
                else
                {
                    printf("[SM] WARNING: No mission loaded yet - waiting for waypoint sync\r\n");
                }
            }
            break;

        default:
            Stop_Motors();
            break;
    }
}

// Initialize state machine to given state (safe default is STATE_PAUSE)
void RobotSM_Init(RobotSM_t *sm, RobotState_t initial_state)
{
    if (!sm) return;

    sm->current = initial_state;
    sm->requested = initial_state;
    sm->prev = initial_state;
    sm->fault_code = FAULT_NONE;
    sm->fault_timestamp_ms = 0;
    sm->estop_latched = false;
    sm->estop_reset_requested = false;

    // Initialize mission state
    sm->mission.waypoints = NULL;
    sm->mission.total_waypoints = 0;
    sm->mission.current_index = 0;
    sm->mission.mission_active = false;
    sm->mission.start_time_ms = 0;

    RobotSM_OnEnter(initial_state, sm);
    printf("[SM] State machine initialized to %s\r\n", StateToString(initial_state));
}

// Request a state change; validation happens in HandleTransitions
void RobotSM_Request(RobotSM_t *sm, RobotState_t new_state)
{
    if (!sm) return;

    if (new_state != sm->requested)
    {
        printf("[SM] State transition requested: %s -> %s\r\n",
               StateToString(sm->current), StateToString(new_state));
        sm->requested = new_state;
    }
}

// Handle the RESET / X command: ask to leave ESTOP for PAUSE. The health
// module's ESTOP flag is cleared right away; the state machine latch is
// released on the next RobotSM_HandleTransitions(). A new ESTOP button press
// after this latches ESTOP again.
void RobotSM_RequestEstopReset(RobotSM_t *sm)
{
    if (!sm) return;

    sm->estop_reset_requested = true;
    sm->requested = STATE_PAUSE;

    // Clear health ESTOP latch immediately so the next safety pass does not
    // force STATE_ESTOP again before transition handling runs.
    if (!SystemHealth_ResetEmergencyStop()) {
        printf("[SM] ESTOP reset requested, waiting for healthy conditions\r\n");
        return;
    }

    printf("[SM] ESTOP reset requested (RESET command)\r\n");
}

// Record a fault and request ERROR. The transition itself happens on the next
// RobotSM_HandleTransitions(). The timestamp is not filled in yet (always 0).
void RobotSM_SetFault(RobotSM_t *sm, FaultCode_t fault)
{
    if (!sm) return;

    sm->fault_code = fault;
    sm->fault_timestamp_ms = 0; // TODO: get actual system time
    printf("[SM] Fault detected: %s\r\n", FaultCodeToString(fault));

    // Request transition to ERROR state
    sm->requested = STATE_ERROR;
}

// Clear fault code and allow recovery
void RobotSM_ClearFault(RobotSM_t *sm)
{
    if (!sm) return;

    printf("[SM] Fault cleared: %s -> NONE\r\n", FaultCodeToString(sm->fault_code));
    sm->fault_code = FAULT_NONE;
    sm->fault_timestamp_ms = 0;
}

// Get current active state
RobotState_t RobotSM_Current(const RobotSM_t *sm)
{
    return sm ? sm->current : STATE_ERROR;
}

// Get requested state waiting for transition
RobotState_t RobotSM_Requested(const RobotSM_t *sm)
{
    return sm ? sm->requested : STATE_ERROR;
}

// Get current fault code
FaultCode_t RobotSM_GetFault(const RobotSM_t *sm)
{
    return sm ? sm->fault_code : FAULT_NONE;
}

// Point the state machine at a waypoint array (normally the mission module's
// buffer) and restart progress at the first waypoint. The array is not copied,
// so it must stay valid while the mission runs.
void RobotSM_LoadMission(RobotSM_t *sm, Waypoint_t *waypoints, uint16_t count)
{
    if (!sm || !waypoints || count == 0) return;

    sm->mission.waypoints = waypoints;
    sm->mission.total_waypoints = count;
    sm->mission.current_index = 0;
    sm->mission.mission_active = false;

    PersistMissionState(sm);
    printf("[SM] Mission loaded: %d waypoints\r\n", (int)count);
}

// Reset mission progress
void RobotSM_ResetMission(RobotSM_t *sm)
{
    if (!sm || !sm->mission.waypoints) return;

    sm->mission.current_index = 0;
    sm->mission.mission_active = false;
    PersistMissionState(sm);
    printf("[SM] Mission reset to waypoint 0\r\n");
}

// Advance to next waypoint (returns true if more exist, false if complete).
// On completion the flash checkpoint is erased so the mission is not restored
// after the next reset.
bool RobotSM_AdvanceWaypoint(RobotSM_t *sm)
{
    if (!sm || !sm->mission.waypoints) return false;

    sm->mission.current_index++;
    bool has_more = (sm->mission.current_index < sm->mission.total_waypoints);

    if (has_more)
    {
        PersistMissionState(sm);
        printf("[SM] Advanced to waypoint %d/%d\r\n",
               (int)sm->mission.current_index + 1,
               (int)sm->mission.total_waypoints);
    }
    else
    {
        printf("[SM] Mission complete - all waypoints reached\r\n");
        sm->mission.mission_active = false;
        Mission_ClearPersisted();
    }

    return has_more;
}

// Apply a pending state request, called once per control tick.
// Any requested state is accepted, with two rules: leaving a latched ESTOP
// needs a RESET request first, and leaving ERROR for
// MANUAL, AUTO or PAUSE clears the stored fault. RobotSM_OnEnter() then runs
// the entry actions for the new state.
void RobotSM_HandleTransitions(RobotSM_t *sm)
{
    if (!sm) return;

    // No transition needed if already in requested state
    if (sm->requested == sm->current)
        return;

    RobotState_t from = sm->current;
    RobotState_t to = sm->requested;

    // ESTOP recovery path requires explicit RESET request first.
    if (from == STATE_ESTOP && sm->estop_latched)
    {
        if (!sm->estop_reset_requested) {
            printf("[SM] SAFETY: ESTOP latched - send RESET before recovery\r\n");
            return;
        }
        if (!SystemHealth_ResetEmergencyStop()) {
            printf("[SM] SAFETY: ESTOP health reset rejected\r\n");
            return;
        }
        sm->estop_latched = false;
        sm->estop_reset_requested = false;
        printf("[SM] ESTOP latch cleared - robot ready for commands\r\n");
        Emergency_Stop_ResetOnce();
    }

    // Operator-commanded recovery from ERROR is allowed directly so field
    // commands do not get silently blocked once a recoverable fault has been
    // latched. ESTOP remains the only hard latch.
    if (from == STATE_ERROR &&
        (to == STATE_MANUAL || to == STATE_AUTO || to == STATE_PAUSE))
    {
        RobotSM_ClearFault(sm);
        printf("[SM] Recovery command accepted: %s -> %s\r\n",
               StateToString(from), StateToString(to));
    }

    // SAFETY RULE 4: Exiting ESTOP through PAUSE clears latch
    if (from == STATE_ESTOP && to == STATE_PAUSE)
    {
        // Latch/health reset are handled above for all allowed ESTOP exits.
    }

    // All validations passed - perform transition
    sm->prev = sm->current;
    sm->current = sm->requested;

    printf("[SM] STATE CHANGE: %s -> %s\r\n", StateToString(sm->prev), StateToString(sm->current));

    RobotSM_OnEnter(sm->current, sm);
}

// Dispatch to state-specific control task based on current state.
// Called once per 50 Hz control tick after RobotSM_HandleTransitions().
void RobotSM_Update(RobotSM_t *sm)
{
    if (!sm) return;

    switch (sm->current)
    {
        case STATE_MANUAL:
            ManualControl_Task();
            break;

        case STATE_AUTO:
            AutonomousControl_Task();
            break;

        case STATE_PAUSE:
            Stop_Motors();
            break;

        case STATE_ERROR:
            Handle_Error();
            break;

        case STATE_ESTOP:
            Emergency_Stop();
            break;

        default:
            /* Unknown state -> fail safe */
            Stop_Motors();
            printf("[SM] Unknown state %d - defaulting to safe stop\r\n", (int)sm->current);
            break;
    }
}
