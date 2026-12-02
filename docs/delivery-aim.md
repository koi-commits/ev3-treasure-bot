# Lab1203 delivery aim

| Cohort | Placement | Runs | Strict | Centre on full paper | Claimed | False claims | Full-paper-only claims | Median claimed Δx / Δy / Euclidean (mm) |
|---|---|---:|---:|---:|---:|---:|---:|---|
| Standard | centre | 50 | 8 | 9 | 12 | 4 | 0 | 45.9 / 27.2 / 70.0 |
| Standard | near_edge | 50 | 5 | 6 | 7 | 1 | 1 | -20.6 / 28.0 / 67.1 |
| Standard | corner | 50 | 1 | 1 | 6 | 5 | 0 | 41.5 / 35.4 / 99.5 |
| Standard | all | 150 | 14 | 16 | 25 | 10 | 1 | 17.1 / 28.0 / 74.1 |
| Held-out | centre | 50 | 9 | 10 | 14 | 5 | 0 | 49.6 / -40.9 / 81.0 |
| Held-out | near_edge | 50 | 4 | 5 | 7 | 2 | 1 | -27.3 / -27.3 / 63.3 |
| Held-out | corner | 50 | 2 | 3 | 2 | 0 | 0 | 6.3 / -47.2 / 49.3 |
| Held-out | all | 150 | 15 | 18 | 23 | 7 | 1 | 18.6 / -31.6 / 77.0 |

The full-paper column is a geometric count. It includes one standard and two held-out tyre exits that ended on the overhanging paper. Their exclusive bucket remains tyre pushed out.

| Exclusive benchmark bucket | Standard centre / edge / corner | Held-out centre / edge / corner | Standard total | Held-out total |
|---|---|---|---:|---:|
| delivered (strict) | 8 / 5 / 1 | 9 / 4 / 2 | 14 | 15 |
| delivered (within MARKER_SIDE_MM) | 0 / 1 / 0 | 0 / 1 / 0 | 1 | 1 |
| delivery unconfirmed | 0 / 0 / 0 | 0 / 0 / 0 | 0 | 0 |
| false delivered | 4 / 1 / 5 | 5 / 2 / 0 | 10 | 7 |
| tyre pushed out | 8 / 10 / 5 | 4 / 5 / 8 | 23 | 17 |
| robot left arena | 0 / 0 / 0 | 0 / 0 / 0 | 0 | 0 |
| tyre lost and never recaptured | 6 / 8 / 10 | 12 / 10 / 10 | 24 | 32 |
| marker never found | 11 / 10 / 2 | 9 / 16 / 11 | 23 | 36 |
| timeout | 0 / 0 / 0 | 0 / 0 / 0 | 0 | 0 |
| crash/exception | 0 / 0 / 0 | 0 / 0 / 0 | 0 | 0 |
| other | 13 / 15 / 27 | 11 / 12 / 19 | 55 | 42 |
| Total | 50 / 50 / 50 | 50 / 50 / 50 | 150 | 150 |

## Claimed deliveries by likely error source

| Cohort | Placement | Claims | Marker/map aim | Short | Long | Lateral drift | Lateral at contact | Release or re-touch | Small |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Standard | centre | 12 | 9 | 0 | 0 | 0 | 3 | 0 | 0 |
| Standard | near_edge | 7 | 6 | 0 | 0 | 0 | 1 | 0 | 0 |
| Standard | corner | 6 | 6 | 0 | 0 | 0 | 0 | 0 | 0 |
| Standard | all | 25 | 21 | 0 | 0 | 0 | 4 | 0 | 0 |
| Held-out | centre | 14 | 12 | 1 | 0 | 0 | 1 | 0 | 0 |
| Held-out | near_edge | 7 | 6 | 0 | 0 | 0 | 1 | 0 | 0 |
| Held-out | corner | 2 | 2 | 0 | 0 | 0 | 0 | 0 | 0 |
| Held-out | all | 23 | 20 | 1 | 0 | 0 | 2 | 0 | 0 |

## Every delivery claim

Offsets, aim errors, shifts and residuals are in mm. The paper-estimate column gives its signed error relative to the full paper centre. The aim column gives signed error relative to the usable paper centre, projected at planning and again at contact. The lateral column shows error at contact, error at the stop and the difference. The shift is the distance between those two projections. The aim label indicates which part contributed more toward the miss or final offset.

| Seed | Placement | Result | Final Δx / Δy / Euclidean | Marker estimate Δx / Δy (kind, red hits) | Aim Δx / Δy at plan → contact | Aim shift | Stop rule, residual | Lateral entry / stop / change | After stop | Likely source |
|---:|---|---|---|---|---|---:|---|---|---:|---|
| 3 | centre | strict | +46.6 / +57.5 / 74.1 | +48.5 / +0.3 (fitted, 12) | +53.0 / +14.0 → +47.0 / +20.7 | 9.0 | ok, +0.8 | +1.1 / +0.1 / -1.0 | 0.9 | marker/map aim (at planning) |
| 4 | centre | strict | +45.2 / -8.8 / 46.1 | -4.3 / +39.4 (fitted, 9) | +2.5 / +38.2 → -16.1 / -27.2 | 68.0 | ok, -16.8 | -20.2 / -21.5 / -1.4 | 0.9 | marker/map aim (pose shift) |
| 8 | centre | strict | +50.1 / +9.0 / 50.9 | -8.3 / +36.7 (fitted, 8) | +9.1 / +38.0 → -2.3 / +33.0 | 12.5 | ok, -15.1 | +16.1 / +21.7 / +5.5 | 0.9 | marker/map aim (at planning) |
| 10 | centre | strict | -18.1 / +70.1 / 72.4 | -16.0 / -4.0 (fitted, 11) | -2.7 / +10.2 → -3.6 / +12.5 | 2.5 | ok, -8.4 | -17.4 / -16.9 / +0.5 | 1.0 | lateral at contact |
| 19 | centre | false delivered | -21.7 / +105.2 / 107.5 | -28.8 / +32.9 (fitted, 5) | -25.5 / +46.6 → -21.7 / +38.0 | 9.5 | ok, -10.6 | -0.7 / +0.7 / +1.4 | 1.0 | marker/map aim (at planning) |
| 21 | centre | strict | +66.7 / -11.3 / 67.7 | -6.9 / +7.5 (fitted, 6) | +18.0 / +2.2 → +23.3 / +12.4 | 11.4 | ok, -7.0 | +22.2 / +23.1 / +0.9 | 1.0 | marker/map aim (at planning) |
| 29 | centre | false delivered | +76.7 / +58.9 / 96.7 | +96.2 / +5.7 (fitted, 7) | +90.1 / +10.3 → +53.9 / +19.9 | 37.4 | ok, -6.0 | +22.3 / +22.4 / +0.1 | 0.9 | marker/map aim (at planning) |
| 31 | centre | strict | +17.1 / -41.8 / 45.2 | +20.3 / +7.3 (fitted, 10) | +18.3 / -5.1 → +33.2 / +6.6 | 18.9 | ok, -11.0 | +10.1 / +14.0 / +4.0 | 0.9 | marker/map aim (at planning) |
| 35 | centre | false delivered | +146.8 / +65.9 / 160.9 | +89.1 / +85.1 (fitted, 5) | +102.6 / +84.0 → +95.8 / +49.5 | 35.2 | ok, -16.6 | -16.7 / -18.3 / -1.5 | 0.9 | marker/map aim (at planning) |
| 43 | centre | false delivered | +48.5 / -106.5 / 117.0 | +35.1 / -57.6 (fitted, 12) | +31.5 / -71.3 → +25.2 / -73.8 | 6.8 | ok, -12.5 | -17.5 / -20.9 / -3.4 | 1.1 | marker/map aim (at planning) |
| 47 | centre | strict | -57.7 / -14.2 / 59.4 | +0.9 / +4.6 (fitted, 8) | -9.9 / +6.2 → -12.2 / +7.5 | 2.7 | ok, -5.3 | -20.3 / -21.6 / -1.2 | 0.9 | lateral at contact |
| 48 | centre | strict | -29.1 / +45.5 / 54.0 | -45.6 / -45.6 (fitted, 10) | -43.3 / -20.2 → -7.3 / +1.1 | 41.8 | ok, -1.5 | -20.2 / -21.8 / -1.6 | 1.0 | lateral at contact |
| 1 | near_edge | strict | -27.3 / -44.4 / 52.1 | -30.2 / +3.2 (fitted, 12) | -20.5 / -12.1 → -36.9 / -4.2 | 18.3 | ok, -5.4 | -8.5 / -8.7 / -0.2 | 0.9 | marker/map aim (at planning) |
| 13 | near_edge | full paper only | -19.8 / +45.0 / 49.2 | -5.1 / -16.0 (fitted, 13) | -12.7 / -38.2 → -2.6 / -41.7 | 10.6 | ok, -13.0 | -21.9 / -25.9 / -4.0 | 6.4 | marker/map aim (at planning) |
| 19 | near_edge | strict | -71.5 / +28.0 / 76.7 | -8.3 / +25.4 (fitted, 7) | -11.5 / +23.9 → -4.1 / +8.4 | 17.2 | ok, -5.9 | +22.0 / +19.9 / -2.2 | 1.0 | lateral at contact |
| 31 | near_edge | strict | -5.6 / +68.2 / 68.4 | -10.4 / +9.3 (fitted, 8) | -15.4 / +16.5 → +0.8 / +14.6 | 16.4 | ok, +9.8 | -7.6 / -7.6 / -0.0 | 0.0 | marker/map aim (at planning) |
| 45 | near_edge | strict | -28.1 / +33.2 / 43.5 | +28.9 / +30.8 (fitted, 9) | +16.1 / +32.1 → +16.8 / +43.8 | 11.7 | ok, -2.9 | -6.6 / -11.3 / -4.6 | 1.1 | marker/map aim (at planning) |
| 46 | near_edge | strict | -20.6 / -63.9 / 67.1 | -4.4 / +2.9 (fitted, 7) | -6.4 / -2.3 → -26.9 / -14.4 | 23.8 | ok, -9.4 | -3.9 / -7.5 / -3.6 | 1.0 | marker/map aim (pose shift) |
| 49 | near_edge | false delivered | +54.2 / -87.2 / 102.7 | -3.8 / -96.3 (fitted, 8) | +1.2 / -93.2 → +4.6 / -58.2 | 35.2 | ok, -8.3 | +22.7 / +28.7 / +6.0 | 1.0 | marker/map aim (at planning) |
| 1 | corner | false delivered | -12.0 / +83.0 / 83.9 | -5.6 / +16.0 (fitted, 11) | -6.5 / +28.9 → -11.0 / +26.2 | 5.3 | ok, -3.9 | +1.8 / -0.4 / -2.2 | 0.9 | marker/map aim (at planning) |
| 24 | corner | false delivered | +87.3 / +1.2 / 87.3 | +3.4 / +30.4 (fitted, 5) | +11.1 / +25.9 → +12.0 / +25.9 | 0.9 | ok, -7.7 | +22.4 / +24.1 / +1.7 | 5.3 | marker/map aim (at planning) |
| 28 | corner | false delivered | +24.7 / +126.5 / 128.9 | +31.6 / +77.3 (fitted, 13) | +23.0 / +78.0 → +47.9 / +76.3 | 25.0 | ok, -2.1 | -21.9 / -24.0 / -2.1 | 1.0 | marker/map aim (at planning) |
| 37 | corner | false delivered | -87.3 / +69.7 / 111.7 | +2.5 / -3.7 (fitted, 8) | -11.3 / -7.3 → -37.8 / +53.7 | 66.5 | ok, -3.3 | +21.3 / +16.4 / -5.0 | 0.9 | marker/map aim (pose shift) |
| 47 | corner | strict | +62.5 / -53.2 / 82.1 | +49.7 / +9.0 (fitted, 11) | +44.5 / +9.2 → +70.6 / -3.6 | 29.0 | ok, -12.8 | +9.6 / +4.6 / -5.0 | 0.9 | marker/map aim (at planning) |
| 49 | corner | false delivered | +58.4 / -104.5 / 119.7 | -16.5 / -106.9 (fitted, 6) | -1.8 / -95.4 → -6.9 / -80.1 | 16.1 | ok, -6.7 | +20.3 / +25.4 / +5.0 | 1.0 | marker/map aim (at planning) |
| 51 | centre | false delivered | +118.1 / -132.3 / 177.3 | +92.8 / -43.1 (fitted, 9) | +87.6 / -51.0 → +125.0 / -81.7 | 48.3 | ok, -0.5 | +22.1 / +9.6 / -12.5 | 0.9 | marker/map aim (at planning) |
| 59 | centre | false delivered | +18.6 / -80.5 / 82.6 | +0.0 / +0.1 (fitted, 6) | +0.7 / -26.5 → +9.9 / -49.7 | 25.0 | ok, -1.8 | -3.8 / -8.6 / -4.9 | 1.1 | marker/map aim (at planning) |
| 60 | centre | false delivered | +78.3 / +86.5 / 116.7 | +85.2 / +12.9 (fitted, 14) | +77.2 / +30.9 → +65.1 / +35.0 | 12.8 | ok, -6.4 | +12.9 / +15.1 / +2.2 | 1.0 | marker/map aim (at planning) |
| 64 | centre | strict | +55.5 / -69.0 / 88.5 | -8.9 / -43.3 (fitted, 10) | +3.3 / -42.1 → -3.4 / -61.0 | 20.0 | ok, -11.7 | +6.4 / +6.5 / +0.0 | 0.9 | marker/map aim (at planning) |
| 66 | centre | strict | +67.0 / +64.2 / 92.8 | +66.8 / -5.9 (fitted, 5) | +63.9 / +3.6 → +68.3 / -5.8 | 10.4 | ok, -14.3 | +0.6 / -2.0 / -2.5 | 1.1 | marker/map aim (at planning) |
| 67 | centre | strict | +47.5 / +22.1 / 52.4 | +42.2 / -15.4 (fitted, 6) | +42.6 / -23.2 → +71.7 / -19.5 | 29.3 | ok, -10.5 | -22.4 / -22.3 / +0.1 | 1.1 | marker/map aim (at planning) |
| 78 | centre | strict | +51.6 / -31.6 / 60.5 | -24.2 / -56.8 (fitted, 5) | -8.8 / -53.6 → +7.4 / -33.4 | 25.9 | ok, -9.8 | -5.6 / -2.5 / +3.1 | 0.9 | marker/map aim (at planning) |
| 81 | centre | strict | -33.3 / -46.2 / 56.9 | +23.0 / -38.6 (fitted, 12) | +13.1 / -38.8 → +5.0 / -31.3 | 11.1 | ok, -12.0 | -12.0 / -13.7 / -1.7 | 1.0 | marker/map aim (at planning) |
| 83 | centre | strict | -66.0 / -43.6 / 79.1 | -9.3 / -57.0 (fitted, 10) | -19.4 / -53.2 → -20.4 / -54.4 | 1.5 | ok, -4.5 | +5.5 / +10.7 / +5.2 | 1.0 | marker/map aim (at planning) |
| 84 | centre | strict | -61.3 / +50.6 / 79.5 | +3.4 / +11.8 (fitted, 5) | -8.9 / +12.5 → -11.0 / +27.3 | 14.9 | ok, -3.6 | +23.6 / +23.7 / +0.1 | 0.9 | marker/map aim (at planning) |
| 87 | centre | false delivered | +89.0 / +54.7 / 104.5 | +18.6 / +69.3 (fitted, 4) | +32.9 / +66.9 → +33.1 / +75.6 | 8.7 | ok, -2.8 | +18.0 / +20.9 / +2.9 | 1.0 | marker/map aim (at planning) |
| 93 | centre | strict | -25.6 / -48.5 / 54.9 | -7.3 / +6.2 (fitted, 6) | -8.4 / -6.8 → +4.6 / -13.3 | 14.5 | ok, -8.5 | +22.3 / +27.0 / +4.7 | 6.8 | lateral at contact |
| 95 | centre | strict | +65.3 / -38.1 / 75.6 | -5.3 / -37.3 (fitted, 4) | -1.0 / -39.5 → -8.4 / -39.4 | 7.4 | ok, -11.6 | +2.9 / +1.7 / -1.3 | 1.2 | marker/map aim (at planning) |
| 98 | centre | false delivered | +46.6 / -76.4 / 89.5 | +38.6 / +6.1 (fitted, 5) | +34.8 / -1.9 → +21.8 / -7.5 | 14.1 | ok, -13.2 | -22.1 / -22.3 / -0.2 | 0.9 | stop short |
| 51 | near_edge | false delivered | -122.8 / -86.6 / 150.3 | -41.3 / -75.8 (fitted, 13) | -54.0 / -72.3 → -52.1 / -72.0 | 2.0 | ok, -25.7 | -9.7 / -21.8 / -12.1 | 1.2 | marker/map aim (at planning) |
| 63 | near_edge | strict | -44.3 / -27.3 / 52.0 | +14.0 / -41.6 (fitted, 8) | +7.6 / -35.8 → +0.2 / -16.0 | 21.2 | ok, -9.3 | -15.1 / -13.7 / +1.4 | 1.1 | marker/map aim (at planning) |
| 65 | near_edge | full paper only | +34.4 / -29.5 / 45.3 | +33.4 / +37.7 (fitted, 5) | +21.4 / +22.8 → +36.5 / +28.1 | 16.0 | ok, -3.4 | +2.6 / +1.0 / -1.6 | 1.0 | marker/map aim (at planning) |
| 66 | near_edge | strict | -3.2 / +61.7 / 61.8 | -1.8 / -2.9 (fitted, 8) | +2.8 / +17.6 → -5.6 / +25.2 | 11.4 | ok, +1.1 | +7.5 / +3.2 / -4.3 | 0.9 | marker/map aim (at planning) |
| 67 | near_edge | false delivered | +78.3 / -111.7 / 136.4 | -3.9 / -66.8 (fitted, 5) | +10.5 / -70.2 → +13.0 / -111.8 | 41.7 | ok, -8.6 | +1.0 / +0.4 / -0.6 | 0.9 | marker/map aim (at planning) |
| 80 | near_edge | strict | -27.3 / +57.1 / 63.3 | -0.0 / -14.8 (fitted, 7) | +1.4 / -6.8 → -6.0 / -2.3 | 8.6 | ok, -9.6 | -20.2 / -21.4 / -1.2 | 1.0 | lateral at contact |
| 91 | near_edge | strict | -73.5 / +22.9 / 77.0 | -13.7 / +5.8 (fitted, 5) | -21.0 / +1.8 → -22.0 / +2.7 | 1.3 | ok, -5.2 | +22.0 / +20.2 / -1.7 | 0.9 | marker/map aim (at planning) |
| 62 | corner | strict | +16.5 / -31.4 / 35.5 | -18.9 / +7.8 (fitted, 19) | -12.0 / +6.6 → -17.6 / -13.6 | 21.1 | white, -4.8 | -3.0 / +17.3 / +20.3 | 1.2 | marker/map aim (pose shift) |
| 79 | corner | strict | -3.8 / -63.0 / 63.1 | -2.1 / +0.9 (fitted, 12) | -4.2 / -14.1 → -12.7 / -16.3 | 8.8 | ok, -6.1 | -8.7 / -8.0 / +0.7 | 1.0 | marker/map aim (at planning) |

## One setting at a time

The paired held-out gate requires at least three extra strict deliveries, zero robot exits, no rise in tyre exits, and no run with worse near-wall motion. Clearance is the whole-run minimum signed distance to the inner tape edge, sampled at every simulator physics step for both wheels and the body/plow outline. Whole-run time and travel include retries after an aiming change. Zero is the inner tape edge. Negative values are past that edge. Near-tape travel and moving time accumulate at footprint clearance of 50 mm or less. Travel charges axle translation plus half-track times true heading change, so in-place turns count. Every safety cell gives the count of held-out seeds that worsened against their own baseline and the largest deterioration, in the units shown. The gate ignores only floating-point roundoff. [Replay measurements](../tools/delivery_aim.py)

| Setting | Standard strict / tyre out / robot out | Held-out strict / tyre out / robot out | Wheel closer, count / mm | Footprint closer, count / mm | More near-tape time, count / s | More near-tape travel, count / mm | Qualifies |
|---|---|---|---:|---:|---:|---:|---|
| Baseline | 14 / 23 / 0 | 15 / 17 / 0 | — | — | — | — | reference |
| GRID_TARGET_SLACK_MM = 0.0 | 16 / 23 / 0 | 17 / 19 / 0 | 4 / 53.68 | 2 / 9.76 | 25 / 202.16 | 25 / 13662.79 | no |
| GRID_TARGET_SLACK_MM = 36.0 | 16 / 23 / 0 | 12 / 16 / 0 | 6 / 18.43 | 2 / 4.73 | 9 / 128.93 | 9 / 9407.01 | no |
| DELIVER_TOL_MM = 4.0 | 14 / 23 / 0 | 16 / 17 / 0 | 0 | 0 | 20 / 0.56 | 20 / 27.44 | no |
| DELIVER_TOL_MM = 16.0 | 12 / 25 / 0 | 13 / 20 / 0 | 1 / 42.78 | 0 | 8 / 214.41 | 8 / 14598.51 | no |
| MARKER_MIN_HITS = 2 | 17 / 26 / 0 | 15 / 21 / 0 | 1 / 8.88 | 3 / 1.06 | 7 / 257.00 | 7 / 16938.57 | no |
| MARKER_MIN_HITS = 4 | 14 / 24 / 0 | 16 / 15 / 0 | 12 / 56.69 | 1 / 17.71 | 12 / 202.68 | 12 / 13936.39 | no |
| MARKER_HIT_DEDUPE_MM = 10 | 16 / 25 / 0 | 15 / 21 / 0 | 13 / 47.50 | 1 / 1.72 | 21 / 200.16 | 19 / 13108.13 | no |
| MARKER_REJECT_MM = 90 | 14 / 23 / 0 | 15 / 17 / 0 | 1 / 1.18 | 0 | 1 / 2.59 | 1 / 116.36 | no |
| GRID_ALONG_TOL_MM = 45.0 | 14 / 23 / 0 | 15 / 17 / 0 | 0 | 0 | 0 | 0 | no |
| GRID_CONFIRM_TOL_MM = 35.0 | 14 / 23 / 0 | 15 / 17 / 0 | 0 | 0 | 0 | 0 | no |
| GRID_PUSH_PRESSED_FRAC = 0.95 | 14 / 23 / 0 | 15 / 17 / 0 | 0 | 0 | 0 | 0 | no |

The best held-out strict count was 17/150 with GRID_TARGET_SLACK_MM = 0.0. The baseline delivered 15/150.

## Proposed config lines

No settings qualified.

## Measurement

Strict means the tyre centre is in the intersection of the paper and arena, and the tyre has stayed within the tape. The paper column checks centre membership in the full physical square. Signed offsets are final tyre centre minus the full square's centre in simulator world coordinates. The Euclidean offset is the length of that vector. The JSON keys are centre_on_paper and paper_offset_mm. The intended delivery target is in the part of the paper inside the arena, so a nonzero full-square offset can be correct. The 150 mm paper can straddle the tape. [Geometry](../tests/sweep_report.py)

The aim replay registers the controller's reported points to the simulated robot's true pose twice, at delivery planning and at the first sampled touch on the last push. The fitted paper centre uses the estimated along-wall midpoint and the estimated inner edge minus half the paper side. The raw red-hit centroid describes where the sensors saw red. The final-push analysis uses the fitted centre and the actual target passed to the last push. This allows a change in the odometry-to-world registration between planning and contact to show up in the effective aim. [Marker measurement](../src/mission.py#L4403) [Target](../src/mission.py#L4065)

The error relative to the centre of the **in-arena** paper is the vector sum of effective aim error at contact, signed stop error along the push, lateral error at the stop, and movement after the stop. Negative longitudinal error means short. Lateral error at contact and its change during the push distinguish crooked entry from drift. For a miss, the component that contributes most in the direction of the missed edge supplies the likely source. For a strict delivery, the component with the largest magnitude supplies it. A largest contribution below 8 mm is marked small. The classification uses simulated pose and tyre positions and can include coupled effects from odometry error, initial seating, and contact. [Final push](../src/mission.py#L4311) [Confirmation and release](../src/mission.py#L4561)

## Existing settings

| Config value on candidate-teacher-test | Role in lab1203 | Alternate values replayed |
|---|---|---|
| GRID_TARGET_SLACK_MM = 18.0 | Uses max(4, min((measured depth + slack) / 2, measured depth − 3)) for the aim depth. [Config](../src/config.py#L508) [Aim](../src/mission.py#L4065) | 0.0, 36.0 |
| DELIVER_TOL_MM = 8.0 | Stops the final push at this much estimated along-track travel remaining. The distance is computed per run from the seated tyre estimate and the target. [Config](../src/config.py#L396) [Stop](../src/mission.py#L4365) | 4.0, 16.0 |
| MARKER_MIN_HITS = 3 | Minimum distinct points for the raw red estimate and fallback target. [Config](../src/config.py#L402) [Estimate](../src/mission.py#L1317) | 2, 4 |
| MARKER_HIT_DEDUPE_MM = 15 | Spatial minimum separation for logging another red point. [Config](../src/config.py#L401) [Collection](../src/mission.py#L553) | 10 |
| MARKER_REJECT_MM = 150 | Drops red points outside each axis's median window and limits the fallback's accepted inward hit depth. [Config](../src/config.py#L403) [Fallback](../src/boundary.py#L335) | 90 |
| GRID_ALONG_TOL_MM = 30.0 | Acceptance uses the greater of this value and half the measured along-wall extent minus 25 mm. The depth allowance is 5 mm beyond either end in code. [Config](../src/config.py#L535) [Acceptance](../src/mission.py#L4583) | 45.0 |
| GRID_CONFIRM_TOL_MM = 25.0 | Controls post-release confirmation creep distance and tolerance for re-touch near the estimated tyre pose. [Config](../src/config.py#L536) [Confirmation](../src/mission.py#L4611) | 35.0 |
| GRID_PUSH_PRESSED_FRAC = 0.8 | Minimum fraction of held touch samples on the last push. [Config](../src/config.py#L534) [Acceptance](../src/mission.py#L4590) | 0.95 |
| OBJ_LEAD_MM = 120 and MARKER_SIDE_MM = 150.0 | Measured axle-to-seated-tyre distance and printed paper side. These fix the geometry. [Lead](../src/config.py#L268) [Paper](../src/config.py#L302) [Lab model](../tests/sim.py#L145) | Measured inputs |
| EDGE_CONFIRM_SAMPLES = 2, LOST_MS = 400, SAMPLE_PERIOD_MS = 50 | Boundary braking, sustained touch release and controller sampling also affect when a push stops. [Edge](../src/config.py#L154) [Lost](../src/config.py#L370) [Period](../src/config.py#L76) | Safety and timing held fixed |
| MARKER_CONFIRM = 2, MARKER_WHITE_BRIDGE_MM = 25.0, GRID_SCAN_OFFSET_MM = 42.0 | Sensor debouncing, white-ink bridge and wall scan geometry determine which spots become observations. [Debounce](../src/config.py#L186) [Bridge](../src/config.py#L303) [Scan](../src/config.py#L507) | Sensor and scan policy held fixed |
| APPROACH_STANDOFF_MM = 250, GRID_STAGE_MM = 150.0, GRID_STAGE_WALL_MM = 70.0, GRID_MISS_MM = 90.0 | Waypoint, staging pose and no-contact stop for starting the push. [Standoff](../src/config.py#L306) [Staging](../src/config.py#L496) | Approach geometry held fixed |
| CARRY_SPEED = 70, GRID_CT_GAIN = 0.3, KP_HEADING = 2.0, FINISH_BACK_MM = 150 | Push speed, cross-track correction, steering gain and post-delivery reverse. [Speed](../src/config.py#L322) [Cross-track](../src/config.py#L464) [Steering](../src/config.py#L365) [Release](../src/config.py#L253) | Motion settings held fixed |

The operative lab1203 path uses aligned pushes. Paper measurement takes the midpoint of the red-hit extent along the wall and averages the available red-onset depths across the wall. It uses 25 mm when it measures no depth. The fallback target uses the hit extent midpoint or mean along the wall and half the deepest inside hit clamped to 8–40 mm. A red reading within the last 60 mm can skip post-release creep. These constants and procedures are in the controller. [Paper measurement](../src/mission.py#L4403) [Fallback](../src/boundary.py#L335) [Release](../src/mission.py#L4561)

## Reproduce

Run from the repository root. The benchmark and replay use the lab1203 profile, physical geometry, printed glyph, standard seeds 0–49 and held-out seeds 50–99. The source revision is 93b7a498e81a635c4046fced364d598345ccb481. The fresh benchmark used CPython and the observed replay used PyPy 3.11. All 300 observed baseline replays matched the fresh benchmark fields, including the sampled path signature. One sweep worker hit the environment memory limit, and its single missing replay was completed with CPython. The config experiments change one existing value at a time through the mock harness. A setting keeps the matched baseline receipt when the controller never read that setting in the baseline run. An unread setting cannot change that deterministic trajectory. [Benchmark](../tests/sweep_report.py) [Replay](../tools/delivery_aim.py)

~~~sh
D=/tmp/delivery-aim
mkdir -p "$D"
python tests/sweep_report.py --jobs 2 --json "$D/standard.json" --logs "$D/standard"
python tests/sweep_report.py --jobs 2 --offset 50 --json "$D/held.json" --logs "$D/held"
python tools/delivery_aim.py "$D/standard.json" "$D/held.json" > "$D/measured.ndjson"
python tools/delivery_aim.py "$D/standard.json" "$D/held.json" --measurements "$D/measured.ndjson" > "$D/variants.ndjson"
~~~

## Lab report note

The robot claimed delivery in 48 runs and the tyre finished on the usable red paper in 29. Among the 19 misses, the largest reconstructed error was the marker/map aim on 18 (17 dominated by the aim at planning and 1 by its shift before contact), longitudinal stopping on 1, and lateral entry or drift on 0. Median errors among the misses were 67.4 mm for the fitted paper centre, 6.7 mm along the push at the stop, and 2.2 mm of lateral change during the push. Every miss reached the controller’s along-track stop threshold. The raw red readings describe the area sampled by the spots, and the controller combines that evidence with a wall map to aim inside the paper. Post-stop movement did not dominate any claimed miss. Post-release touch confirms that the tyre is near the controller’s estimated placement. That relative check can succeed even when the estimated paper position is displaced. [Paper estimate](../src/mission.py#L4403) [Touch confirmation](../src/mission.py#L4611)
