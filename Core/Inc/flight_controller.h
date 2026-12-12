#ifndef FLIGHT_CONTROLLER_H
#define FLIGHT_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>
#include "imu_port.h"
#include "fc_attitude.h"
#include "fc_estimator.h"
#include "fc_mixer.h"
#include "fc_position.h"
#include "fc_land.h"
#include "fc_guard.h"
#include "fc_mission.h"


typedef struct {
    bool imu_ready;
    bool estimator_ready;
    bool dual_imu_consistent;
    bool output_valid;
    uint32_t fault_flags;
    uint32_t last_update_tick;
    uint32_t guard_mode;      /* FC_GUARD_MODE_NORMAL/STAB/RECOVER */
    uint32_t guard_teleport;  /* 1 -> host should teleport + reset guard */
    uint32_t land_landed;     /* 1 -> land detector fired */
} fc_health_t;

#define FC_FAULT_IMU_NOT_READY       (1UL << 0)
#define FC_FAULT_DUAL_DISAGREEMENT   (1UL << 1)
#define FC_FAULT_ESTIMATOR          (1UL << 2)
#define FC_FAULT_CONTROLLER         (1UL << 3)
#define FC_FAULT_OUTPUT             (1UL << 4)

#ifdef __cplusplus
extern "C" {
#endif

bool FC_Init(const imu_port_t *primary, const imu_port_t *secondary);
void FC_Setpoint_Update(const fc_setpoint_t *setpoint);
void FC_PositionSetpoint_Update(const fc_position_setpoint_t *setpoint);
bool FC_Mission_Begin(uint32_t count);
bool FC_Mission_Add(uint32_t seq, const fc_mission_item_t *item);
bool FC_Mission_Commit(void);
bool FC_Mission_StartCommand(void);
void FC_Mission_Abort(void);
void FC_Request_Disarm(void);
void FC_Task(void *argument);
const fc_health_t *FC_GetHealth(void);

/* Rate-loop PID tuning (roll=0, pitch=1, yaw=2), safe to call from any task.
 * Request queues new gains; FC_Task applies them between control cycles while the
 * guard is in NORMAL mode (it owns the gains in STAB/RECOVER). Returns false if a
 * request for that axis is still pending or the values are not finite / out of range. */
bool FC_RatePid_Request(uint32_t axis, float kp, float ki, float kd);
/* Gains currently applied to the rate controller. */
bool FC_RatePid_Get(uint32_t axis, float *kp, float *ki, float *kd);

#ifdef __cplusplus
}
#endif

#endif
