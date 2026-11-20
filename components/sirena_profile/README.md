# `sirena_profile`

The robot's identity, read once from the `sirena_id` partition: type, serial (`R0001` R&D, `P0001` production), hardware revision and pairing PIN.

- **Runs on:** HP0, at boot.
- **Shared:** the same component is on every robot branch. It is advised to keep it identical; shared changes are synced across robots.
- **State:** working code.

## `include/sirena_profile.h`

Robot identity and profile. The identity tells the app what kind of robot it is talking to; joints, buses and limits are added in later phases.

| Function | What it does |
| --- | --- |
| `sirena_robot_type_t sirena_profile_type(void)` | Robot type this firmware was built for. |
| `const char *sirena_profile_type_name(void)` | Short name used in the BLE name and hotspot name, e.g. "Nino", "ArmS". |
| `const char *sirena_profile_short_id(void)` | The ID at the end of the robot's name. |
| `bool sirena_profile_provisioned(void)` | True when the sirena_id partition holds a valid identity for this robot type. |
| `const char *sirena_profile_serial(void)` | Serial such as "R0001" or "P0001", or "" when not provisioned. |
| `const char *sirena_profile_hw_rev(void)` | Hardware revision recorded at provisioning, or "" when not provisioned. |
| `uint32_t sirena_profile_pin(void)` | 6-digit BLE pairing PIN printed on the robot's label; 123456 when not provisioned. |

## Settings (`idf.py menuconfig`)

| Option | Meaning |
| --- | --- |
| `CONFIG_SIRENA_ROBOT_NINO` | Nino (biped) |
| `CONFIG_SIRENA_ROBOT_PERRO` | Perro (robot dog) |
| `CONFIG_SIRENA_ROBOT_TWIST` | Twist (quadruped) |
| `CONFIG_SIRENA_ROBOT_ARM_S` | Arm-S (Robotic Arm V1) |
| `CONFIG_SIRENA_ROBOT_ARM_B` | Arm-B (Robotic Arm V2) |

## Files

| File | Role |
| --- | --- |
| `CMakeLists.txt` | Build entry |
| `Kconfig` | Settings |
| `include/sirena_profile.h` | Public header |
| `src/profile.c` | Code |

## Depends on

- Components: `esp_hw_support`, `esp_partition`, `log`, `nvs_flash`

## Rule

Never hard-code names, serials or PINs; `tools/provision.py` writes them. Never move or resize the `sirena_id` partition.
