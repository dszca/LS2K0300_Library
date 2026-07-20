# Separate Classification Detour Speed Design

## Goal

Give classification-driven left and right detours an independent speed setting. Roadblock detours must retain their existing speed setting and behavior.

## Scope

- Add `g_class_raoxing_fixed_speed` beside the existing fixed-speed parameters in `image.cpp`.
- Set its default to `55.0f`, matching the current shared speed so the first build preserves driving behavior.
- In `speed_juece()`, use the new parameter only when `g_task_mode` is `TASK_MODE_LEFT` or `TASK_MODE_RIGHT` and the existing roadblock/slope guards allow classification detour control.
- Keep the `luzhang == 1` branch on `g_luzhang_fixed_speed`.

## Non-Goals

- Do not split left and right classification detours into separate speed parameters.
- Do not change state-machine priority, encoder-distance completion, preview selection, PID selection, or speed values outside the two detour branches.
- Do not alter the current default speed of either roadblock or classification detour.

## Behavior

The decision order remains unchanged: stop conditions are highest priority, followed by roadblock detour, classification detour, crossroad, slope, and normal speed logic. The only changed lookup is the classification-detour branch:

| Active state | Speed parameter |
| --- | --- |
| `luzhang == 1` | `g_luzhang_fixed_speed` |
| `TASK_MODE_LEFT` or `TASK_MODE_RIGHT` | `g_class_raoxing_fixed_speed` |
| Any other state | Existing logic |

Changing one parameter must not change the other branch's speed. With both defaults at `55.0f`, the generated speed command matches the current build for all states.

## Verification

- Add a focused host-side test or static test for the state-to-parameter selection.
- Build the target project with the existing CMake command.
- Confirm the roadblock branch references only `g_luzhang_fixed_speed` and the classification left/right branch references only `g_class_raoxing_fixed_speed`.
- On the vehicle, tune the two exposed values independently and confirm each detour type follows its own configured speed.
