/*
 * Nino on the Sirena Link protocol: the same ws://<ip>/ws control channel as
 * Perro and Twist. Each entry forwards to the motion task (nino_actions.c).
 *
 * Joints are IDs 1..20 in order: 1-12 MX-28 (0..4095), 13-20 AX-18 (0..1023).
 * A clip row is "move_ms,hold_ms" then a goal for each of the 20 servos.
 */
#include "nino_link.h"

#include "nino_actions.h"
#include "sirena_link.h"

static const sirena_link_ops_t s_ops = {
    .walk_action = "walk front",
    .play = nino_action_play,
    .loops = nino_action_loops,
    .stop = nino_action_stop,
    .relax = nino_action_relax,
    .state = nino_action_state,
    .speed = nino_action_speed,
    .set_speed = nino_action_set_speed,
    .action_count = nino_action_count,
    .action_name = nino_action_name,
    .joints = nino_action_joints,
    .servo_move = nino_action_servo_move,
    .servo_torque = nino_action_servo_torque,
    .servo_torque_on = nino_action_servo_torque_on,
    .clip_clear = nino_action_clip_clear,
    .clip_add = nino_action_clip_add,
    .clip_rows = nino_action_clip_rows,
    .stop_neutral = nino_action_stop_neutral,
    .stream = nino_action_stream,
};

esp_err_t nino_link_start(void)
{
    return sirena_link_start(&s_ops);
}
