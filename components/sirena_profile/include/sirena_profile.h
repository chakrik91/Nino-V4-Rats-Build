/*
 * Robot identity and profile. The identity tells the app what kind of robot it
 * is talking to; joints, buses and limits are added in later phases.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    SIRENA_ROBOT_TYPE_NINO = 1,
    SIRENA_ROBOT_TYPE_PERRO = 2,
    SIRENA_ROBOT_TYPE_TWIST = 3,
    SIRENA_ROBOT_TYPE_ARM_S = 4,
    SIRENA_ROBOT_TYPE_ARM_B = 5,
} sirena_robot_type_t;

/** Robot type this firmware was built for. The numeric value goes out over BLE. */
sirena_robot_type_t sirena_profile_type(void);

/** Short name used in the BLE name, e.g. "Nino", "Twist". */
const char *sirena_profile_type_name(void);

/**
 * Label the app shows after it joins the hotspot.
 * An R&D serial, and a board that is not provisioned, is "<Type> R&D".
 * A production serial is the type name alone.
 */
const char *sirena_profile_display_name(void);

/** "rd" or "production". An unprovisioned board is "rd". */
const char *sirena_profile_stage(void);

/**
 * The ID at the end of the robot's name: R for R&D or P for production, then
 * the last two bytes of the P4's factory MAC, e.g. "R9C66".
 */
const char *sirena_profile_short_id(void);

/** True when the sirena_id partition holds a valid identity for this robot type. */
bool sirena_profile_provisioned(void);

/** Serial such as "R0001" or "P0001", or "" when not provisioned. */
const char *sirena_profile_serial(void);

/** Hardware revision recorded at provisioning, or "" when not provisioned. */
const char *sirena_profile_hw_rev(void);

/** 6-digit BLE pairing PIN printed on the robot's label; 123456 when not provisioned. */
uint32_t sirena_profile_pin(void);

#ifdef __cplusplus
}
#endif
