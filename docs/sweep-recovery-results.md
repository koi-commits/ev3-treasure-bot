# Calibrated sweep recovery

## Failure accounting at 1f07eb9

The matched runs use realistic noise, three tyre placements per seed, and standard seeds 0–49 or held-out seeds 50–99. The instrumentation reproduces the archived paths for all 300 runs. Each run belongs to exactly one outcome. Never touched is a separate diagnostic and can overlap an outcome below.

| Exclusive outcome | Standard | Held-out |
|---|---:|---:|
| Delivered, strict | 1 | 0 |
| Delivered, within one marker side | 3 | 0 |
| Delivery unconfirmed | 1 | 0 |
| False delivered | 3 | 4 |
| Tyre pushed out | 12 | 13 |
| Robot left arena | 0 | 0 |
| Tyre lost and never recaptured | 10 | 12 |
| Marker never found | 28 | 28 |
| Boundary and map disagree | 60 | 62 |
| Blocked lane change | 25 | 29 |
| Localization failed | 7 | 2 |
| **Total** | **150** | **150** |

| Former “other” | Phase | Last rule that prevented progress | Standard | Held-out |
|---|---|---|---:|---:|
| Boundary and map disagree | `lane_emergency` | Detected white more than 90 mm from the mapped wall | 60 | 62 |
| Blocked lane change | `lane_change` | Two blocked lane entries, with the last fenced reverse making under 5 mm progress | 25 | 29 |
| Localization failed | `loc_drive` | No verified inward retreat for another survey | 6 | 2 |
| Localization failed | `seek` | Localization attempts exhausted | 1 | 0 |
| **Total** | | | **92** | **93** |

The never-touched counts were 34 and 32. No former “other” run ended in the right-guard odometry wait, a completed sweep, or a stand-alone blind-retreat cap. The grid sweep uses its own straight-line and emergency squaring logic. The archived [placement and fixed-scale tables](sweep-lab-calibration.md#step-1--calibrated-defaults) apply to this diagnostic commit.

## Printed paper and hardware corrections

The left and right motors are configured on C and B, respectively. The mission reads the ports from config through the hardware module. Both colour spots are 67 mm ahead of the axle, 32 mm off centre, and 7 mm above the floor. The simulator uses the measured floor and tape reflection of each spot. Its 2D geometry already represents the measured horizontal offsets.

The lab simulator profile models a centered white “1” on the 150 mm red square. The simulated glyph dimensions are an assumption because the print dimensions were unavailable. A short white run after genuine red on the same spot can still trigger braking, but is excluded from white-line fixes. Red geometry still comes from genuine red hits on either spot.
