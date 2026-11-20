/*
 * Control channel for the app, Sirena Studio and the USB console.
 *
 * Wi-Fi is the only wireless control path: a WebSocket at ws://<robot-ip>/ws on
 * port 80, on the hotspot or on a home network. There is no HTTP API. The first
 * text frame after the socket opens is the robot's info. Each text message after
 * that is one JSON command and gets one JSON reply:
 *   {"action":"greet"}            plays an action by name
 *   {"action":"stop"}             stops it and holds the pose. Also: relax, state, info, status, actions
 *   {"action":"stop","neutral":true}  stops it, then returns to neutral (N-stop)
 *   {"action":"hold"}             keeps a repeating walk going, see below
 *   {"action":"speed","value":40} 10..100 percent, where the robot supports it
 * Replies:
 *   {"ok":true,"state":1,"speed":100}  or  {"ok":false,"error":"ESP_ERR_NOT_FOUND"}
 *
 * A new action can be played without rebuilding the firmware. The client sends
 * the rows of the robot's own action .txt file, a few per message, and the robot
 * checks each row as it would a built-in file and keeps them in RAM until the
 * next clip_clear or a restart. It plays as the action "clip":
 *   {"action":"clip_clear","loop":false}  empties it; loop = repeat until stop
 *   {"action":"clip_add","rows":["...","..."]}  appends rows, reply adds "rows"
 *   {"action":"clip"}                     plays it, like any action
 * A bad row is refused and the rows before it in that message stay; clear and
 * send again. The clip can't change while an action is playing.
 *
 * Streaming moves the joints live, a goal per joint each message, for a client
 * that animates the robot itself (Studio's live preview):
 *   {"action":"stream","ticks":[512,...],"ms":50}  ms = time to get there
 * It is refused while an action plays. Each goal is final: when the messages
 * stop, the robot holds the last pose, so nothing keeps moving.
 *
 * BLE never controls the robot. It only sets up the network (sirena_net).
 *
 * USB takes the same commands as lines on the serial console, with "cmd" or
 * "action" as the name, and each reply is one line starting with
 * SIRENA_LINK_USB_PREFIX between the robot's log lines. USB also accepts the
 * network commands (set_hn, go_sa, retry_hn, forget_hn) and the servo tools:
 *   {"cmd":"joints"}                             adds "ids" and "ticks" (null = no answer)
 *   {"cmd":"joints","torque":true}               also adds "torque": true/false/null per joint
 * joints and servo_torque also work over Wi-Fi.
 *   {"cmd":"servo_read","id":3}                  adds "table": control table bytes 0..49
 *   {"cmd":"servo_move","id":3,"ticks":512,"speed":100}
 *   {"cmd":"servo_torque","id":3,"on":false}     also over Wi-Fi; on holds the joint where it is
 *   {"cmd":"pose","ticks":[512,...],"time_ms":600}   null relaxes a joint
 *   {"cmd":"servos"}                             logs each joint's position
 * The servo tools read and move only. Servo settings (ID, baud rate, limits) need
 * the servo on a USB adapter.
 *
 * Safety: an action that repeats until stop must be renewed. The client sends
 * "hold" at least once a second while the user holds the control, otherwise the
 * robot stops by itself. A closed socket also stops it. Text commands typed on
 * the console are not subject to this: the person typing them sends stop.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Marks reply lines on the USB console. */
#define SIRENA_LINK_USB_PREFIX "SIRENA "

/** The WebSocket port, /ws on every robot. */
#define SIRENA_LINK_PORT 80

/** What the shared channel needs from a robot's own firmware. Optional entries may be NULL. */
typedef struct {
    const char *walk_action;                     /* what "walk" plays */
    esp_err_t (*play)(const char *action);
    bool (*loops)(const char *action);           /* repeats until stop */
    esp_err_t (*stop)(void);
    esp_err_t (*relax)(void);
    int (*state)(void);                          /* 0 off, 1 standing, 2 moving, 3 holding */
    int (*speed)(void);                          /* optional, percent */
    esp_err_t (*set_speed)(uint8_t percent);     /* optional */
    size_t (*action_count)(void);
    const char *(*action_name)(size_t index);
    /* Optional servo tools. Each fills or moves one servo; -1 means no answer. */
    size_t (*joints)(uint8_t *ids, int *ticks, size_t max);
    esp_err_t (*servo_read)(uint8_t id, uint8_t *table, size_t size);
    esp_err_t (*servo_move)(uint8_t id, uint16_t ticks, uint16_t speed);
    esp_err_t (*servo_torque)(uint8_t id, bool on);
    /* Optional. 1 torque on, 0 off, -1 no answer. */
    int (*servo_torque_on)(uint8_t id);
    /* Optional. One goal per joint, in joint order; -1 relaxes that joint. */
    esp_err_t (*pose)(const int *ticks, size_t count, uint16_t time_ms);
    /* Optional. The clip: an action sent as rows of the robot's .txt format. */
    esp_err_t (*clip_clear)(bool loop);
    esp_err_t (*clip_add)(const char *row);
    size_t (*clip_rows)(void);
    /* Optional. Stop, then go to neutral; from rest, just go to neutral. */
    esp_err_t (*stop_neutral)(void);
    /* Optional. One live goal per joint, reached in about time_ms. */
    esp_err_t (*stream)(const int *ticks, size_t count, uint16_t time_ms);
} sirena_link_ops_t;

/** Starts the WebSocket server and the walk watchdog. Call after sirena_net_start(). */
esp_err_t sirena_link_start(const sirena_link_ops_t *ops);

/** One JSON line from the USB console. Prints the reply line. Never echoes the input. */
void sirena_link_usb_line(const char *line);

#ifdef __cplusplus
}
#endif
