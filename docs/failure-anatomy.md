# Failure anatomy

| Cohort | Placement | Runs | Strict deliveries | Never touched | Tyre exits | Robot exits | At least one wheel out | Mean coverage |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Standard | centre | 50 | 8 | 3 | 8 | 0 | 0 | 76.6% |
| Standard | near_edge | 50 | 5 | 3 | 10 | 0 | 0 | 80.6% |
| Standard | corner | 50 | 1 | 13 | 5 | 0 | 1 | 79.2% |
| Standard | all | 150 | 14 | 19 | 23 | 0 | 1 | 78.8% |
| Held-out | centre | 50 | 9 | 2 | 4 | 0 | 0 | 78.8% |
| Held-out | near_edge | 50 | 4 | 2 | 5 | 0 | 1 | 81.3% |
| Held-out | corner | 50 | 2 | 7 | 8 | 0 | 0 | 78.9% |
| Held-out | all | 150 | 15 | 11 | 17 | 0 | 1 | 79.7% |

| Exclusive outcome | Standard C/E/K | Held-out C/E/K | Standard / held-out |
|---|---|---|---|
| marker never found | 11 / 10 / 2 | 9 / 16 / 11 | 23 / 36 |
| tyre lost and never recaptured | 6 / 8 / 10 | 12 / 10 / 10 | 24 / 32 |
| tyre pushed out | 8 / 10 / 5 | 4 / 5 / 8 | 23 / 17 |
| blocked lane change | 1 / 10 / 13 | 2 / 5 / 6 | 24 / 13 |
| boundary / map disagreement | 5 / 4 / 7 | 5 / 5 / 7 | 16 / 17 |
| false delivered | 4 / 1 / 5 | 5 / 2 / 0 | 10 / 7 |
| localization failed | 7 / 1 / 4 | 2 / 1 / 2 | 12 / 5 |
| contact without capture | 0 / 0 / 3 | 2 / 1 / 4 | 3 / 7 |
| delivered (strict) | 8 / 5 / 1 | 9 / 4 / 2 | 14 / 15 |
| delivered (within MARKER_SIDE_MM) | 0 / 1 / 0 | 0 / 1 / 0 | 1 / 1 |
| **Total** | **50 / 50 / 50** | **50 / 50 / 50** | **150 / 150** |

| Bucket | Mechanism | Standard C/E/K | Held-out C/E/K | Hardware assessment | Basis |
|---|---|---|---|---|---|
| marker never found | Both spot centres missed paper | 6 / 4 / 0 | 5 / 9 / 7 | LIKELY REAL ON HARDWARE | A shallow paper edge and limited wall sweep can miss the RGB footprints. Hit spacing and sample timing affect threshold failures. |
| marker never found | Post-capture red below marker threshold | 3 / 4 / 1 | 2 / 4 / 1 | LIKELY REAL ON HARDWARE | Brief scan sightings survive RGB classification but fail the three-point spatial threshold. Spot and sample timing affect coverage. |
| marker never found | Pre-capture red below marker threshold | 2 / 2 / 1 | 2 / 2 / 3 | LIKELY REAL ON HARDWARE | The sweep records the hits promptly. Deduplication and the three-point threshold leave too little evidence to plan delivery. |
| marker never found | Spot reached paper, zero recorded red | 0 / 0 / 0 | 0 / 1 / 0 | LIKELY SIM ARTEFACT | A single geometric overlap can sample blended RGB or the assumed white glyph. The exact all-missed label is sensitive to spot and timing model. |
| tyre lost and never recaptured | Carry-out seat leg returned ok without holding tyre | 0 / 7 / 5 | 2 / 3 / 7 | LIKELY REAL ON HARDWARE | The planned 10 mm move fits inside the 15 mm tolerance, so the leg can report success before driving. This control path is independent of the touch model. |
| tyre lost and never recaptured | Staging approach fell short | 6 / 1 / 0 | 8 / 5 / 1 | LIKELY REAL ON HARDWARE | A guarded drive can stop before the staging waypoint. The route gives up when it is more than 25 mm short. |
| tyre lost and never recaptured | Carry-out fence blocked the route | 0 / 0 / 2 | 0 / 1 / 0 | LIKELY REAL ON HARDWARE | The carried tyre or plow reaches the estimated fence before the waypoint. Real corner clearance and odometry determine when. |
| tyre lost and never recaptured | Pocket entry without stable capture | 0 / 0 / 2 | 0 / 0 / 1 | LIKELY SIM ARTEFACT | The simulator’s geometric pocket metric can mark a run seated without a stable bumper latch. |
| tyre lost and never recaptured | Planned push missed parked or staged tyre | 0 / 0 / 1 | 1 / 0 / 0 | LIKELY REAL ON HARDWARE | Parking, staging and loss of open-plow contact can strand a real tyre. Fixed friction and the geometric bumper window set exact touch durations. |
| tyre lost and never recaptured | Staging pose violated wall clearance | 0 / 0 / 0 | 1 / 0 / 1 | LIKELY REAL ON HARDWARE | The requested final staging pose falls within the wall margin, so the planner declines the approach. |
| tyre lost and never recaptured | Intermediate push stopped on white | 0 / 0 / 0 | 0 / 1 / 0 | LIKELY REAL ON HARDWARE | The straight intermediate push saw tape before reaching the waypoint. A forward sensor can stop the push on real tape. |
| tyre pushed out | Wall-survey traverse contact | 3 / 5 / 0 | 1 / 3 / 0 | LIKELY REAL ON HARDWARE | The straight survey is guided by its wall estimate. The body or open plow can drag a tyre while surveying. |
| tyre pushed out | Line-squaring creep or settle | 2 / 3 / 3 | 0 / 0 / 1 | LIKELY REAL ON HARDWARE | The forward spots trail the plow, so it can contact a tyre during creep even with both wheels protected. |
| tyre pushed out | Plow swing during rotation | 2 / 0 / 1 | 0 / 1 / 4 | LIKELY REAL ON HARDWARE | A plow arm sweeps outside the wheel path. Simulated rigid contact determines exact release and exit. |
| tyre pushed out | Lane or marker-scan approach | 0 / 1 / 1 | 2 / 1 / 0 | LIKELY REAL ON HARDWARE | The plow and tyre reach the tape ahead of the wheels. Quasi-static friction sets the exact push direction and crossing time. |
| tyre pushed out | Lane change or guarded retreat | 0 / 0 / 0 | 1 / 0 / 1 | LIKELY REAL ON HARDWARE | The plow and tyre reach the tape ahead of the wheels. Quasi-static friction sets the exact push direction and crossing time. |
| tyre pushed out | Recovery search | 1 / 0 / 0 | 0 / 0 / 1 | LIKELY REAL ON HARDWARE | The plow and tyre reach the tape ahead of the wheels. Quasi-static friction sets the exact push direction and crossing time. |
| tyre pushed out | Carry arc or pursuit | 0 / 1 / 0 | 0 / 0 / 0 | LIKELY REAL ON HARDWARE | The plow and tyre reach the tape ahead of the wheels. Quasi-static friction sets the exact push direction and crossing time. |
| tyre pushed out | Initial wall-seek contact | 0 / 0 / 0 | 0 / 0 / 1 | LIKELY REAL ON HARDWARE | The plow and tyre reach the tape ahead of the wheels. Quasi-static friction sets the exact push direction and crossing time. |
| blocked lane change | Projected wheel clearance halted reverse | 1 / 10 / 13 | 2 / 5 / 6 | LIKELY REAL ON HARDWARE | The reverse projects both wheels against measured walls. Odometry drift and real clearance can both place a projected wheel outside that limit. |
| boundary / map disagreement | White tape, mapped wall >90 mm | 5 / 4 / 7 | 5 / 5 / 7 | LIKELY REAL ON HARDWARE | True tape can disagree with an odometry-only map after scale error, bias and slip. The noise distribution sets the frequency. |
| false delivered | Final estimate plus post-release touch | 4 / 1 / 5 | 5 / 2 / 0 | LIKELY REAL ON HARDWARE | Red is sampled at the spots and re-touch confirms a pose-relative tyre. The estimated paper frame can be wrong on both axes. |
| localization failed | Observed line rejected inward retreat | 2 / 1 / 2 | 1 / 1 / 2 | LIKELY REAL ON HARDWARE | A corner or red paper can frustrate squaring and the retry needs a verified inward reverse. Slip and spot geometry affect which attempt fails. |
| localization failed | Repeated early capture exhausted the survey | 3 / 0 / 0 | 0 / 0 / 0 | LIKELY REAL ON HARDWARE | The tyre interrupts localization, is parked and costs another outer attempt. Repeated contact can recur before a map exists. |
| localization failed | Repeated free squaring failed | 1 / 0 / 2 | 0 / 0 / 0 | LIKELY REAL ON HARDWARE | The first line could never supply a usable two-spot square. Printed paper and mixed spot readings affect the approach. |
| localization failed | Guarded localization retreat <105 mm | 1 / 0 / 0 | 1 / 0 / 0 | LIKELY REAL ON HARDWARE | A corner or red paper can frustrate squaring and the retry needs a verified inward reverse. Slip and spot geometry affect which attempt fails. |

| Targeted replay | Baseline bucket | Runs S/H | Strict deliveries S/H | Robot exits S/H | At least one wheel out S/H | Tyre exits S/H |
|---|---|---|---|---|---|---|
| continue-map | boundary / map disagreement | 16 / 17 | 0 / 1 | 1 / 2 | 4 / 6 | 2 / 1 |
| force-blocked-turn | blocked lane change | 24 / 13 | 0 / 1 | 0 / 0 | 1 / 0 | 7 / 2 |
| forward-clearance | blocked lane change | 24 / 13 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| red-two | marker never found | 23 / 36 | 3 / 0 | 0 / 0 | 0 / 0 | 2 / 1 |
| inset-scan | marker never found | 11 / 19 | 0 / 1 | 0 / 0 | 1 / 0 | 2 / 2 |
| long-touch | tyre lost and never recaptured | 14 / 15 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| recovery | tyre lost and never recaptured | 24 / 32 | 0 / 2 | 0 / 0 | 0 / 0 | 1 / 2 |
| shorter-stage | tyre lost and never recaptured | 24 / 32 | 2 / 3 | 0 / 0 | 0 / 0 | 2 / 0 |
| stricter-paper | false delivered | 10 / 7 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| survey-offset | localization failed | 12 / 5 | 3 / 1 | 0 / 0 | 0 / 0 | 2 / 1 |
| carry-seat | tyre lost and never recaptured | 24 / 32 | 0 / 1 | 0 / 0 | 0 / 0 | 0 / 0 |

| Regression control | Strict baseline runs S/H | Retained strict S/H | Robot exits S/H | At least one wheel out S/H | Tyre exits S/H |
|---|---|---|---|---|---|
| red-two | 14 / 15 | 14 / 13 | 0 / 0 | 0 / 0 | 0 / 1 |
| shorter-stage | 14 / 15 | 11 / 14 | 0 / 0 | 0 / 0 | 1 / 0 |
| survey-offset | 14 / 15 | 4 / 2 | 0 / 0 | 0 / 0 | 0 / 2 |
| carry-seat | 14 / 15 | 11 / 10 | 0 / 0 | 0 / 0 | 1 / 1 |
| recovery | 14 / 15 | 14 / 14 | 0 / 0 | 0 / 0 | 0 / 0 |

The tyre moved in 241 of 271 runs that missed strict delivery.

C/E/K denotes centre, near edge and corner. A robot exit requires both wheels beyond the tape at the same instant. The wheel column counts either wheel beyond the tape. Event times are the controller stopwatch in milliseconds. Coordinates are in millimetres.

Baseline revision is origin/candidate-teacher-test at 93b7a498e81a635c4046fced364d598345ccb481. Each cohort uses 50 seeds per placement on the 1100 × 730 mm arena, with printed paper and CW correction. The unmodified baseline runs use the repository benchmark. Every instrumented baseline row is checked against all original result fields, including the path signature. Hardware labels are mechanism judgments. The model uses ±3% odometry scales, 1% random turn slip, 1.35° physical clockwise bias, 0.5° carry heading walk per square root of 100 mm, fixed tangential friction and a geometric touch threshold. [Benchmark](../tests/sweep_report.py#L45) [Simulator](../tests/sim.py#L157) [Contact and touch](../tests/sim.py#L442) [Contact solver](../tests/sim.py#L637)


### Reproduce the replays

Run from the repository root. The probe uses the mocked test harness and loads experiment changes in memory. It checks that the observation-only replay preserves the original outcome fields and sampled path.

~~~sh
mkdir -p /tmp/ev3-failure-anatomy
R=/tmp/ev3-failure-anatomy
python tests/sweep_report.py --jobs 2 --json "$R/standard.json" --logs "$R/standard"
python tests/sweep_report.py --jobs 2 --offset 50 --json "$R/held.json" --logs "$R/held"
python tools/failure_anatomy.py "$R/standard.json" "$R/held.json" > "$R/evidence.ndjson"
python tools/failure_anatomy.py "$R/standard.json" "$R/held.json" --variant continue-map --bucket 'boundary / map disagreement' > "$R/map.ndjson"
python tools/failure_anatomy.py "$R/standard.json" "$R/held.json" --variant force-blocked-turn --bucket 'blocked lane change' > "$R/turn.ndjson"
~~~

The replay table lists the remaining variant and bucket combinations. Use even seeds for inset-scan and long-touch. The other replay rows use every run in the named bucket. Use the controls option with each named variant to replay all 29 strict baseline deliveries. All event timings, physical exits and ground-truth paper gaps come from the model. The hardware assessments describe the mechanisms implied by the control code. [Replay tool](../tools/failure_anatomy.py)

## Marker never found

Red hits already feed the marker estimate during sweep. A trusted red hit must be at least 15 mm apart from existing hits, and a usable centre needs three hits. RED log entries require a frame. Probe first-hit times include pre-frame hits. Gaps are the least distance from sampled spot centres to the full paper rectangle before and after the first debounced latch and during marker scan. A zero gap includes white ink. Paper cell coverage uses the 30 mm simulator plow grid for the full mission. The wall scan advances to the next leg after a blocked entry. [src/mission.py:553](../src/mission.py#L553) [src/mission.py:1317](../src/mission.py#L1317) [src/mission.py:2640](../src/mission.py#L2640) [src/mission.py:4677](../src/mission.py#L4677) [src/mission.py:4820](../src/mission.py#L4820)

31 runs missed the paper with both spot centres. 12 recorded a red hit before the first latch, and 15 first recorded red after it. The remaining 1 overlapped the paper without a stored red point.

| Placement | Seed | Mechanism | Run evidence |
|---|---:|---|---|
| centre | 1 | Both spot centres missed paper | y-max paper [869.8, 708.5, 1019.8, 858.5]. RED pre/total 0/0, first hit/latch —/125292 ms. Minimum spot gaps pre/post/scan 82.9/57.1/57.1 mm, 0 inside reads. Plow covered 0/5 paper cells. Scan end 6, blocked 3. |
| centre | 5 | Pre-capture red below marker threshold | x-min paper [-118.2, 82.4, 31.8, 232.4]. RED pre/total 2/2, first hit/latch 48193/183692 ms. Minimum spot gaps pre/post/scan 0.0/8.4/8.4 mm, 76 inside reads. Plow covered 5/5 paper cells. Scan end 8, blocked 1. |
| centre | 6 | Both spot centres missed paper | x-max paper [1063.5, 354.0, 1213.5, 504.0]. RED pre/total 0/0, first hit/latch —/2714 ms. Minimum spot gaps pre/post/scan 302.2/17.5/356.8 mm, 0 inside reads. Plow covered 0/10 paper cells. Scan blocked 8, end 1. |
| centre | 13 | Both spot centres missed paper | y-max paper [305.8, 657.7, 455.8, 807.7]. RED pre/total 0/0, first hit/latch —/48418 ms. Minimum spot gaps pre/post/scan 85.6/5.3/5.3 mm, 0 inside reads. Plow covered 1/15 paper cells. Scan blocked 6, end 3. |
| centre | 14 | Pre-capture red below marker threshold | y-min paper [193.0, -86.2, 343.0, 63.8]. RED pre/total 2/2, first hit/latch 216760/349620 ms. Minimum spot gaps pre/post/scan 0.0/69.0/69.0 mm, 8 inside reads. Plow covered 10/10 paper cells. Scan blocked 7, end 2. |
| centre | 17 | Both spot centres missed paper | y-min paper [150.8, -131.4, 300.8, 18.6]. RED pre/total 0/0, first hit/latch —/81208 ms. Minimum spot gaps pre/post/scan 29.1/98.4/150.9 mm, 0 inside reads. Plow covered 0/5 paper cells. Scan blocked 5, end 4. |
| centre | 20 | Both spot centres missed paper | y-min paper [291.1, -83.6, 441.1, 66.4]. RED pre/total 0/0, first hit/latch —/140456 ms. Minimum spot gaps pre/post/scan 26.3/162.7/164.1 mm, 0 inside reads. Plow covered 0/10 paper cells. Scan blocked 7, end 2. |
| centre | 23 | Both spot centres missed paper | x-max paper [1033.9, 258.6, 1183.9, 408.6]. RED pre/total 0/0, first hit/latch —/120032 ms. Minimum spot gaps pre/post/scan 38.6/24.9/24.9 mm, 0 inside reads. Plow covered 9/15 paper cells. Scan end 7, blocked 2. |
| centre | 27 | Post-capture red below marker threshold | y-max paper [663.6, 663.9, 813.6, 813.9]. RED pre/total 0/2, first hit/latch 143870/35181 ms. Minimum spot gaps pre/post/scan 19.3/0.0/0.0 mm, 20 inside reads. Plow covered 9/15 paper cells. Scan end 7, blocked 2. |
| centre | 46 | Post-capture red below marker threshold | y-max paper [284.8, 706.9, 434.8, 856.9]. RED pre/total 0/2, first hit/latch 61943/57796 ms. Minimum spot gaps pre/post/scan 64.9/0.0/3.6 mm, 11 inside reads. Plow covered 5/5 paper cells. Scan blocked 8, end 1. |
| centre | 49 | Post-capture red below marker threshold | x-max paper [1030.9, 79.6, 1180.9, 229.6]. RED pre/total 0/2, first hit/latch 126704/120442 ms. Minimum spot gaps pre/post/scan 0.7/0.0/0.0 mm, 6 inside reads. Plow covered 8/15 paper cells. Scan end 5, blocked 4. |
| near_edge | 10 | Pre-capture red below marker threshold | x-min paper [-109.9, 211.3, 40.1, 361.3]. RED pre/total 2/2, first hit/latch 53386/232031 ms. Minimum spot gaps pre/post/scan 0.0/432.3/432.7 mm, 32 inside reads. Plow covered 4/5 paper cells. Scan blocked 7, end 2. |
| near_edge | 12 | Post-capture red below marker threshold | x-min paper [-121.4, 532.5, 28.6, 682.5]. RED pre/total 0/2, first hit/latch 81827/55903 ms. Minimum spot gaps pre/post/scan 338.1/0.0/353.6 mm, 43 inside reads. Plow covered 3/5 paper cells. Scan capture 7, end 1, blocked 1. |
| near_edge | 21 | Post-capture red below marker threshold | x-min paper [-71.2, 559.6, 78.8, 709.6]. RED pre/total 0/2, first hit/latch 177841/164518 ms. Minimum spot gaps pre/post/scan 71.8/0.0/0.0 mm, 14 inside reads. Plow covered 15/15 paper cells. Scan blocked 7, end 2. |
| near_edge | 26 | Post-capture red below marker threshold | y-min paper [785.2, -114.0, 935.2, 36.0]. RED pre/total 0/2, first hit/latch 169565/47025 ms. Minimum spot gaps pre/post/scan 489.5/0.0/650.5 mm, 19 inside reads. Plow covered 5/5 paper cells. Scan blocked 7, end 2. |
| near_edge | 29 | Pre-capture red below marker threshold | x-max paper [1064.2, 305.4, 1214.2, 455.4]. RED pre/total 2/2, first hit/latch 49943/254223 ms. Minimum spot gaps pre/post/scan 0.0/196.5/422.9 mm, 82 inside reads. Plow covered 7/10 paper cells. Scan blocked 8, end 1. |
| near_edge | 30 | Both spot centres missed paper | y-max paper [511.1, 701.4, 661.1, 851.4]. RED pre/total 0/0, first hit/latch —/102421 ms. Minimum spot gaps pre/post/scan 26.7/5.0/5.0 mm, 0 inside reads. Plow covered 3/10 paper cells. Scan blocked 6, end 3. |
| near_edge | 35 | Both spot centres missed paper | x-max paper [1023.2, 189.8, 1173.2, 339.8]. RED pre/total 0/0, first hit/latch —/173798 ms. Minimum spot gaps pre/post/scan 22.1/264.9/434.7 mm, 0 inside reads. Plow covered 12/15 paper cells. Scan blocked 6, end 3. |
| near_edge | 40 | Both spot centres missed paper | y-min paper [78.6, -127.0, 228.6, 23.0]. RED pre/total 0/0, first hit/latch —/4887 ms. Minimum spot gaps pre/post/scan 282.0/173.3/573.8 mm, 0 inside reads. Plow covered 0/5 paper cells. Scan blocked 8, end 1. |
| near_edge | 41 | Both spot centres missed paper | y-max paper [782.3, 697.3, 932.3, 847.3]. RED pre/total 0/0, first hit/latch —/6795 ms. Minimum spot gaps pre/post/scan 436.8/153.3/560.6 mm, 0 inside reads. Plow covered 0/10 paper cells. Scan blocked 8, end 1. |
| near_edge | 44 | Post-capture red below marker threshold | x-min paper [-122.6, 187.6, 27.4, 337.6]. RED pre/total 0/2, first hit/latch 66158/55119 ms. Minimum spot gaps pre/post/scan 123.0/0.0/204.7 mm, 17 inside reads. Plow covered 3/5 paper cells. Scan blocked 7, end 2. |
| corner | 2 | Pre-capture red below marker threshold | y-min paper [798.0, -94.8, 948.0, 55.2]. RED pre/total 2/2, first hit/latch 72698/96962 ms. Minimum spot gaps pre/post/scan 0.0/69.4/70.1 mm, 27 inside reads. Plow covered 8/10 paper cells. Scan blocked 8, end 1. |
| corner | 29 | Post-capture red below marker threshold | y-max paper [903.4, 707.7, 1053.4, 857.7]. RED pre/total 0/1, first hit/latch 407638/89108 ms. Minimum spot gaps pre/post/scan 12.6/0.0/13.2 mm, 1 inside reads. Plow covered 5/5 paper cells. Scan end 5, capture 2, blocked 2. |
| centre | 52 | Both spot centres missed paper | x-min paper [-118.8, 85.7, 31.2, 235.7]. RED pre/total 0/0, first hit/latch —/103477 ms. Minimum spot gaps pre/post/scan 68.1/71.6/76.1 mm, 0 inside reads. Plow covered 3/5 paper cells. Scan end 9. |
| centre | 57 | Pre-capture red below marker threshold | x-min paper [-122.3, 13.8, 27.7, 163.8]. RED pre/total 2/2, first hit/latch 52808/203596 ms. Minimum spot gaps pre/post/scan 0.0/44.7/44.7 mm, 58 inside reads. Plow covered 5/5 paper cells. Scan blocked 6, end 3. |
| centre | 62 | Both spot centres missed paper | y-min paper [511.0, -68.9, 661.0, 81.1]. RED pre/total 0/0, first hit/latch —/139799 ms. Minimum spot gaps pre/post/scan 199.5/21.0/21.0 mm, 0 inside reads. Plow covered 1/15 paper cells. Scan blocked 7, end 2. |
| centre | 63 | Pre-capture red below marker threshold | x-max paper [1070.7, 437.3, 1220.7, 587.3]. RED pre/total 2/2, first hit/latch 99978/220983 ms. Minimum spot gaps pre/post/scan 0.0/229.7/229.7 mm, 16 inside reads. Plow covered 4/5 paper cells. Scan blocked 6, end 3. |
| centre | 65 | Post-capture red below marker threshold | x-min paper [-70.4, 551.6, 79.6, 701.6]. RED pre/total 0/2, first hit/latch 144678/136715 ms. Minimum spot gaps pre/post/scan 58.8/0.0/0.0 mm, 2 inside reads. Plow covered 12/15 paper cells. Scan blocked 5, end 4. |
| centre | 76 | Post-capture red below marker threshold | x-max paper [1015.3, 452.5, 1165.3, 602.5]. RED pre/total 0/1, first hit/latch 130456/53010 ms. Minimum spot gaps pre/post/scan 180.5/0.0/0.0 mm, 3 inside reads. Plow covered 6/15 paper cells. Scan blocked 6, end 3. |
| centre | 79 | Both spot centres missed paper | y-min paper [676.5, -128.5, 826.5, 21.5]. RED pre/total 0/0, first hit/latch —/15513 ms. Minimum spot gaps pre/post/scan 406.8/4.2/283.7 mm, 0 inside reads. Plow covered 1/5 paper cells. Scan blocked 6, end 3. |
| centre | 92 | Both spot centres missed paper | y-min paper [15.0, -110.0, 165.0, 40.0]. RED pre/total 0/0, first hit/latch —/7325 ms. Minimum spot gaps pre/post/scan 321.9/150.2/527.9 mm, 0 inside reads. Plow covered 0/6 paper cells. Scan capture 5, end 3, blocked 1. |
| centre | 96 | Both spot centres missed paper | y-min paper [411.8, -67.0, 561.8, 83.0]. RED pre/total 0/0, first hit/latch —/88047 ms. Minimum spot gaps pre/post/scan 105.6/491.4/527.2 mm, 0 inside reads. Plow covered 0/15 paper cells. Scan blocked 8, end 1. |
| near_edge | 55 | Pre-capture red below marker threshold | y-min paper [881.8, -132.1, 1031.8, 17.9]. RED pre/total 2/2, first hit/latch 65819/202022 ms. Minimum spot gaps pre/post/scan 0.0/637.5/637.5 mm, 28 inside reads. Plow covered 2/5 paper cells. Scan capture 4, blocked 3, end 2. |
| near_edge | 56 | Both spot centres missed paper | y-min paper [895.1, -60.0, 1045.1, 90.0]. RED pre/total 0/0, first hit/latch —/184839 ms. Minimum spot gaps pre/post/scan 76.5/35.1/304.7 mm, 0 inside reads. Plow covered 3/15 paper cells. Scan capture 7, blocked 2. |
| near_edge | 62 | Post-capture red below marker threshold | x-max paper [1082.4, 388.1, 1232.4, 538.1]. RED pre/total 0/1, first hit/latch 167215/32220 ms. Minimum spot gaps pre/post/scan 144.4/0.0/0.0 mm, 4 inside reads. Plow covered 5/5 paper cells. Scan end 6, capture 2, blocked 1. |
| near_edge | 68 | Both spot centres missed paper | y-min paper [142.0, -127.7, 292.0, 22.3]. RED pre/total 0/0, first hit/latch —/4198 ms. Minimum spot gaps pre/post/scan 396.7/36.0/36.4 mm, 0 inside reads. Plow covered 2/5 paper cells. Scan blocked 8, end 1. |
| near_edge | 69 | Post-capture red below marker threshold | x-min paper [-72.4, 579.2, 77.6, 729.2]. RED pre/total 0/2, first hit/latch 120474/75732 ms. Minimum spot gaps pre/post/scan 127.1/0.0/0.0 mm, 3 inside reads. Plow covered 12/15 paper cells. Scan end 4, blocked 4, capture 1. |
| near_edge | 71 | Post-capture red below marker threshold | x-max paper [1038.7, 32.4, 1188.7, 182.4]. RED pre/total 0/2, first hit/latch 131725/54326 ms. Minimum spot gaps pre/post/scan 294.5/0.0/0.0 mm, 4 inside reads. Plow covered 7/10 paper cells. Scan blocked 5, end 4. |
| near_edge | 73 | Both spot centres missed paper | x-max paper [1036.1, 360.4, 1186.1, 510.4]. RED pre/total 0/0, first hit/latch —/96361 ms. Minimum spot gaps pre/post/scan 25.3/337.5/337.8 mm, 0 inside reads. Plow covered 0/10 paper cells. Scan blocked 8, end 1. |
| near_edge | 75 | Spot reached paper, zero recorded red | y-max paper [825.4, 700.9, 975.4, 850.9]. RED pre/total 0/0, first hit/latch —/103744 ms. Minimum spot gaps pre/post/scan 167.3/0.0/0.0 mm, 5 inside reads. Plow covered 7/10 paper cells. Scan end 8, blocked 1. |
| near_edge | 76 | Both spot centres missed paper | y-max paper [418.2, 702.6, 568.2, 852.6]. RED pre/total 0/0, first hit/latch —/53759 ms. Minimum spot gaps pre/post/scan 233.1/1.2/1.2 mm, 0 inside reads. Plow covered 5/10 paper cells. Scan blocked 5, end 3, capture 1. |
| near_edge | 79 | Both spot centres missed paper | x-max paper [1046.7, 267.9, 1196.7, 417.9]. RED pre/total 0/0, first hit/latch —/71406 ms. Minimum spot gaps pre/post/scan 38.4/125.9/125.9 mm, 0 inside reads. Plow covered 0/10 paper cells. Scan blocked 6, end 2, capture 1. |
| near_edge | 83 | Both spot centres missed paper | y-min paper [922.3, -109.8, 1072.3, 40.2]. RED pre/total 0/0, first hit/latch —/66392 ms. Minimum spot gaps pre/post/scan 407.4/113.5/631.7 mm, 0 inside reads. Plow covered 0/5 paper cells. Scan blocked 8, end 1. |
| near_edge | 87 | Both spot centres missed paper | y-min paper [193.8, -102.4, 343.8, 47.6]. RED pre/total 0/0, first hit/latch —/137270 ms. Minimum spot gaps pre/post/scan 77.6/532.1/532.1 mm, 0 inside reads. Plow covered 0/10 paper cells. Scan capture 9. |
| near_edge | 89 | Both spot centres missed paper | x-max paper [1075.9, 281.7, 1225.9, 431.7]. RED pre/total 0/0, first hit/latch —/189885 ms. Minimum spot gaps pre/post/scan 48.3/313.1/560.1 mm, 0 inside reads. Plow covered 0/5 paper cells. Scan blocked 7, end 2. |
| near_edge | 92 | Pre-capture red below marker threshold | x-min paper [-125.5, 399.7, 24.5, 549.7]. RED pre/total 2/2, first hit/latch 142844/172981 ms. Minimum spot gaps pre/post/scan 0.0/285.1/285.1 mm, 36 inside reads. Plow covered 5/5 paper cells. Scan blocked 6, end 2, capture 1. |
| near_edge | 96 | Both spot centres missed paper | x-max paper [1074.7, 115.1, 1224.7, 265.1]. RED pre/total 0/0, first hit/latch —/283724 ms. Minimum spot gaps pre/post/scan 94.2/218.6/218.6 mm, 0 inside reads. Plow covered 0/5 paper cells. Scan blocked 8, end 1. |
| near_edge | 98 | Post-capture red below marker threshold | x-max paper [1014.3, 537.2, 1164.3, 687.2]. RED pre/total 0/2, first hit/latch 187394/176027 ms. Minimum spot gaps pre/post/scan 41.0/0.0/0.0 mm, 6 inside reads. Plow covered 14/15 paper cells. Scan end 7, blocked 2. |
| corner | 55 | Both spot centres missed paper | y-max paper [636.0, 684.4, 786.0, 834.4]. RED pre/total 0/0, first hit/latch —/73206 ms. Minimum spot gaps pre/post/scan 57.8/4.7/5.3 mm, 0 inside reads. Plow covered 6/10 paper cells. Scan blocked 7, end 2. |
| corner | 57 | Pre-capture red below marker threshold | x-min paper [-130.3, 231.0, 19.7, 381.0]. RED pre/total 1/1, first hit/latch 48036/241508 ms. Minimum spot gaps pre/post/scan 0.0/8.0/57.0 mm, 57 inside reads. Plow covered 5/5 paper cells. Scan end 9. |
| corner | 58 | Post-capture red below marker threshold | x-max paper [1014.8, 563.6, 1164.8, 713.6]. RED pre/total 0/1, first hit/latch 199623/192126 ms. Minimum spot gaps pre/post/scan 7.0/0.0/0.0 mm, 2 inside reads. Plow covered 14/15 paper cells. Scan blocked 7, end 2. |
| corner | 66 | Both spot centres missed paper | x-min paper [-129.3, 501.5, 20.7, 651.5]. RED pre/total 0/0, first hit/latch —/144273 ms. Minimum spot gaps pre/post/scan 12.5/593.6/593.8 mm, 0 inside reads. Plow covered 2/5 paper cells. Scan blocked 8, end 1. |
| corner | 72 | Both spot centres missed paper | x-min paper [-107.1, 208.9, 42.9, 358.9]. RED pre/total 0/0, first hit/latch —/80459 ms. Minimum spot gaps pre/post/scan 122.7/300.8/425.6 mm, 0 inside reads. Plow covered 0/5 paper cells. Scan blocked 8, end 1. |
| corner | 76 | Pre-capture red below marker threshold | y-min paper [484.9, -68.0, 634.9, 82.0]. RED pre/total 1/1, first hit/latch 74486/304267 ms. Minimum spot gaps pre/post/scan 0.0/387.9/459.8 mm, 2 inside reads. Plow covered 14/15 paper cells. Scan blocked 7, end 2. |
| corner | 81 | Both spot centres missed paper | x-min paper [-105.6, 224.8, 44.4, 374.8]. RED pre/total 0/0, first hit/latch —/78176 ms. Minimum spot gaps pre/post/scan 8.2/368.8/369.1 mm, 0 inside reads. Plow covered 1/5 paper cells. Scan blocked 8, end 1. |
| corner | 82 | Both spot centres missed paper | x-max paper [1014.9, 537.7, 1164.9, 687.7]. RED pre/total 0/0, first hit/latch —/87236 ms. Minimum spot gaps pre/post/scan 25.3/664.8/665.2 mm, 0 inside reads. Plow covered 0/15 paper cells. Scan blocked 8, end 1. |
| corner | 87 | Both spot centres missed paper | y-min paper [467.0, -125.5, 617.0, 24.5]. RED pre/total 0/0, first hit/latch —/171878 ms. Minimum spot gaps pre/post/scan 24.7/21.8/21.8 mm, 0 inside reads. Plow covered 0/5 paper cells. Scan end 5, capture 3, blocked 1. |
| corner | 90 | Pre-capture red below marker threshold | y-max paper [154.4, 676.5, 304.4, 826.5]. RED pre/total 2/2, first hit/latch 67015/94887 ms. Minimum spot gaps pre/post/scan 0.0/355.7/355.7 mm, 24 inside reads. Plow covered 8/10 paper cells. Scan end 6, blocked 3. |
| corner | 96 | Both spot centres missed paper | y-min paper [452.4, -130.4, 602.4, 19.6]. RED pre/total 0/0, first hit/latch —/188990 ms. Minimum spot gaps pre/post/scan 51.3/34.1/34.1 mm, 0 inside reads. Plow covered 0/5 paper cells. Scan blocked 6, end 3. |

## Tyre lost and never recaptured

The benchmark calls a run lost if it entered the model pocket and eventually ended with END object not found. The rows use the last LOSS and its spiral when present, or the terminal delivery manoeuvre. The checked release duration is measured from the last sampled press and is compared with LOST_MS = 400 ms. The raw duration is measured from the simulated switch window. During recovery, forward calls include short or fenced attempts. A controller latch can still fail the reseat check. [src/mission.py:299](../src/mission.py#L299) [src/mission.py:3967](../src/mission.py#L3967) [src/mission.py:4132](../src/mission.py#L4132) [src/mission.py:4199](../src/mission.py#L4199) [src/mission.py:4276](../src/mission.py#L4276) [src/mission.py:4311](../src/mission.py#L4311) [src/mission.py:4647](../src/mission.py#L4647) [src/mission.py:4751](../src/mission.py#L4751) [src/mission.py:4850](../src/mission.py#L4850)

0 runs in this bucket fired the 400 ms carry timeout. 26 ran a recovery spiral. The carry-out fallback can request a 10 mm seat leg with a 15 mm completion tolerance. That path can return ok before moving, then report miss because the tyre was never held. [src/mission.py:4317](../src/mission.py#L4317) [src/mission.py:4664](../src/mission.py#L4664)

| Placement | Seed | Mechanism | Run evidence |
|---|---:|---|---|
| centre | 9 | Staging approach fell short | No LOSS or spiral. grid_capture_flow=resume at 299276, grid_seat=True at 469969, grid_push_leg=blocked at 475345, grid_capture_flow=resume at 475345. Last seat True. |
| centre | 18 | Staging approach fell short | No LOSS or spiral. grid_seat=True at 75916, grid_push_leg=blocked at 112658, grid_capture_flow=resume at 112658. Last seat True. |
| centre | 25 | Staging approach fell short | No LOSS or spiral. grid_push_leg=blocked at 230571, grid_capture_flow=resume at 230571. Last seat —. |
| centre | 37 | Staging approach fell short | No LOSS or spiral. grid_seat=True at 133806, grid_push_leg=blocked at 162477, grid_capture_flow=resume at 162477. Last seat True. |
| centre | 41 | Staging approach fell short | No LOSS or spiral. grid_push_leg=blocked at 146365, grid_capture_flow=resume at 146365. Last seat —. |
| centre | 42 | Staging approach fell short | No LOSS or spiral. grid_seat=True at 117925, grid_push_leg=blocked at 178655, grid_capture_flow=resume at 178655. Last seat True. |
| near_edge | 0 | Carry-out seat leg returned ok without holding tyre | LOSS at 212690 ms. Carry-out seat leg returned ok. Carry-out requires a live carrying flag. 1 LOSS event(s), last spiral no touch latch, 1 blocked turns, 9 forward calls, longest raw press 0 ms. |
| near_edge | 4 | Carry-out seat leg returned ok without holding tyre | LOSS at 170711 ms. Carry-out seat leg returned ok. Carry-out requires a live carrying flag. 1 LOSS event(s), last spiral latched and reseated, 0 blocked turns, 2 forward calls, longest raw press 786 ms. Spiral history 176898 ms latch, 1 full reseats. Last later delivery leg blocked. |
| near_edge | 6 | Carry-out seat leg returned ok without holding tyre | LOSS at 208051 ms. Carry-out seat leg returned ok. Carry-out requires a live carrying flag. 1 LOSS event(s), last spiral no touch latch, 0 blocked turns, 10 forward calls, longest raw press 0 ms. |
| near_edge | 7 | Carry-out seat leg returned ok without holding tyre | LOSS at 115973 ms. Carry-out seat leg returned ok. Carry-out requires a live carrying flag. 1 LOSS event(s), last spiral no touch latch, 0 blocked turns, 10 forward calls, longest raw press 0 ms. |
| near_edge | 9 | Carry-out seat leg returned ok without holding tyre | LOSS at 135550 ms. Carry-out seat leg returned ok. Carry-out requires a live carrying flag. 1 LOSS event(s), last spiral latched, reseat failed, 0 blocked turns, 2 forward calls, longest raw press 388 ms. |
| near_edge | 36 | Staging approach fell short | No LOSS or spiral. grid_seat=True at 137464, grid_push_leg=blocked at 185971, grid_capture_flow=resume at 185971. Last seat True. |
| near_edge | 38 | Carry-out seat leg returned ok without holding tyre | LOSS at 160996 ms. Carry-out seat leg returned ok. Carry-out requires a live carrying flag. 1 LOSS event(s), last spiral no touch latch, 10 blocked turns, 0 forward calls, longest raw press 0 ms. |
| near_edge | 43 | Carry-out seat leg returned ok without holding tyre | LOSS at 187020 ms. Carry-out seat leg returned ok. Carry-out requires a live carrying flag. 1 LOSS event(s), last spiral no touch latch, 0 blocked turns, 10 forward calls, longest raw press 0 ms. |
| corner | 3 | Carry-out seat leg returned ok without holding tyre | LOSS at 192105 ms. Carry-out seat leg returned ok. Carry-out requires a live carrying flag. 1 LOSS event(s), last spiral no touch latch, 0 blocked turns, 10 forward calls, longest raw press 0 ms. |
| corner | 6 | Carry-out fence blocked the route | No LOSS or spiral. grid_capture_flow=resume at 389762, grid_seat=True at 575656, grid_carry_to=blocked at 575712, grid_capture_flow=resume at 577358. Last seat True. |
| corner | 8 | Carry-out seat leg returned ok without holding tyre | LOSS at 114422 ms. Carry-out seat leg returned ok. Carry-out requires a live carrying flag. 1 LOSS event(s), last spiral no touch latch, 0 blocked turns, 10 forward calls, longest raw press 0 ms. |
| corner | 12 | Pocket entry without stable capture | No LOSS or spiral. No controller capture flow. Last seat —. |
| corner | 13 | Carry-out seat leg returned ok without holding tyre | LOSS at 165494 ms. Carry-out seat leg returned ok. Carry-out requires a live carrying flag. 1 LOSS event(s), last spiral no touch latch, 0 blocked turns, 10 forward calls, longest raw press 0 ms. |
| corner | 18 | Carry-out seat leg returned ok without holding tyre | LOSS at 262588 ms. Carry-out seat leg returned ok. Carry-out requires a live carrying flag. 1 LOSS event(s), last spiral no touch latch, 1 blocked turns, 9 forward calls, longest raw press 0 ms. |
| corner | 27 | Carry-out seat leg returned ok without holding tyre | LOSS at 200199 ms. Carry-out seat leg returned ok. Carry-out requires a live carrying flag. 1 LOSS event(s), last spiral latched, reseat failed, 0 blocked turns, 6 forward calls, longest raw press 649 ms. Last later delivery leg blocked. |
| corner | 44 | Pocket entry without stable capture | No LOSS or spiral. No controller capture flow. Last seat —. |
| corner | 46 | Carry-out fence blocked the route | No LOSS or spiral. grid_capture_flow=resume at 179676, grid_seat=True at 411768, grid_carry_to=blocked at 412248, grid_capture_flow=resume at 413894. Last seat True. |
| corner | 48 | Planned push missed parked or staged tyre | LOSS at 297536 ms. grid_push_leg=miss. 1 LOSS event(s), last spiral no touch latch, 0 blocked turns, 10 forward calls, longest raw press 0 ms. |
| centre | 50 | Staging approach fell short | No LOSS or spiral. grid_seat=True at 148388, grid_push_leg=blocked at 182020, grid_capture_flow=resume at 182020. Last seat True. |
| centre | 54 | Staging approach fell short | No LOSS or spiral. grid_push_leg=ok at 213942, grid_carry_to=arrived at 218821, grid_push_leg=blocked at 224036, grid_capture_flow=resume at 224036. Last seat —. |
| centre | 56 | Staging approach fell short | No LOSS or spiral. grid_seat=True at 104298, grid_push_leg=blocked at 124148, grid_capture_flow=resume at 124148. Last seat True. |
| centre | 58 | Staging approach fell short | No LOSS or spiral. grid_capture_flow=resume at 193404, grid_seat=True at 223182, grid_push_leg=blocked at 226683, grid_capture_flow=resume at 226683. Last seat True. |
| centre | 71 | Staging pose violated wall clearance | No LOSS or spiral. grid_seat=True at 328768, grid_carry_to=missed at 337092, grid_push_leg=infeasible at 337092, grid_capture_flow=resume at 338738. Last seat True. |
| centre | 72 | Staging approach fell short | No LOSS or spiral. grid_push_leg=blocked at 135323, grid_capture_flow=resume at 135323. Last seat —. |
| centre | 73 | Planned push missed parked or staged tyre | LOSS at 212173 ms. grid_push_leg=miss. 1 LOSS event(s), last spiral no touch latch, 0 blocked turns, 10 forward calls, longest raw press 0 ms. Last later delivery leg blocked. |
| centre | 74 | Staging approach fell short | No LOSS or spiral. grid_seat=True at 231121, grid_push_leg=blocked at 277764, grid_capture_flow=resume at 277764. Last seat True. |
| centre | 88 | Carry-out seat leg returned ok without holding tyre | LOSS at 142531 ms. Carry-out seat leg returned ok. Carry-out requires a live carrying flag. 1 LOSS event(s), last spiral no touch latch, 10 blocked turns, 0 forward calls, longest raw press 0 ms. |
| centre | 90 | Carry-out seat leg returned ok without holding tyre | LOSS at 147957 ms. Carry-out seat leg returned ok. Carry-out requires a live carrying flag. 1 LOSS event(s), last spiral no touch latch, 0 blocked turns, 10 forward calls, longest raw press 0 ms. |
| centre | 91 | Staging approach fell short | No LOSS or spiral. grid_seat=True at 108978, grid_push_leg=blocked at 158474, grid_capture_flow=resume at 158474. Last seat True. |
| centre | 99 | Staging approach fell short | No LOSS or spiral. grid_push_leg=blocked at 105483, grid_capture_flow=resume at 105483. Last seat —. |
| near_edge | 50 | Carry-out seat leg returned ok without holding tyre | LOSS at 367342 ms. Carry-out seat leg returned ok. Carry-out requires a live carrying flag. 1 LOSS event(s), last spiral no touch latch, 0 blocked turns, 10 forward calls, longest raw press 0 ms. |
| near_edge | 54 | Carry-out seat leg returned ok without holding tyre | LOSS at 137320 ms. Carry-out seat leg returned ok. Carry-out requires a live carrying flag. 1 LOSS event(s), last spiral no touch latch, 10 blocked turns, 0 forward calls, longest raw press 0 ms. |
| near_edge | 57 | Intermediate push stopped on white | No LOSS or spiral. grid_seat=True at 177297, grid_push_leg=white at 287546, grid_capture_flow=resume at 287546. Last seat True. |
| near_edge | 58 | Staging approach fell short | No LOSS or spiral. grid_seat=True at 71560, grid_capture_flow=resume at 143022, grid_push_leg=blocked at 183472, grid_capture_flow=resume at 183472. Last seat True. |
| near_edge | 59 | Staging approach fell short | No LOSS or spiral. grid_seat=True at 472706, grid_push_leg=blocked at 510190, grid_capture_flow=resume at 510190. Last seat True. |
| near_edge | 61 | Staging approach fell short | No LOSS or spiral. grid_push_leg=blocked at 188663, grid_capture_flow=resume at 188663. Last seat —. |
| near_edge | 70 | Staging approach fell short | No LOSS or spiral. grid_push_leg=blocked at 172155, grid_capture_flow=resume at 172155. Last seat —. |
| near_edge | 81 | Carry-out seat leg returned ok without holding tyre | LOSS at 147143 ms. Carry-out seat leg returned ok. Carry-out requires a live carrying flag. 1 LOSS event(s), last spiral no touch latch, 0 blocked turns, 10 forward calls, longest raw press 0 ms. |
| near_edge | 85 | Carry-out fence blocked the route | No LOSS or spiral. grid_capture_flow=resume at 284755, grid_seat=True at 495370, grid_carry_to=blocked at 495373, grid_capture_flow=resume at 497019. Last seat True. |
| near_edge | 97 | Staging approach fell short | No LOSS or spiral. grid_push_leg=blocked at 165204, grid_capture_flow=resume at 165204. Last seat —. |
| corner | 50 | Carry-out seat leg returned ok without holding tyre | LOSS at 154988 ms. Carry-out seat leg returned ok. Carry-out requires a live carrying flag. 1 LOSS event(s), last spiral no touch latch, 10 blocked turns, 0 forward calls, longest raw press 0 ms. |
| corner | 59 | Pocket entry without stable capture | No LOSS or spiral. No controller capture flow. Last seat —. |
| corner | 63 | Carry-out seat leg returned ok without holding tyre | LOSS at 269581 ms. Carry-out seat leg returned ok. Carry-out requires a live carrying flag. 1 LOSS event(s), last spiral no touch latch, 0 blocked turns, 10 forward calls, longest raw press 0 ms. |
| corner | 64 | Staging approach fell short | No LOSS or spiral. grid_seat=True at 86453, grid_push_leg=blocked at 160527, grid_capture_flow=resume at 160527. Last seat True. |
| corner | 65 | Carry-out seat leg returned ok without holding tyre | LOSS at 124078 ms. Carry-out seat leg returned ok. Carry-out requires a live carrying flag. 1 LOSS event(s), last spiral no touch latch, 10 blocked turns, 0 forward calls, longest raw press 0 ms. |
| corner | 75 | Carry-out seat leg returned ok without holding tyre | LOSS at 122381 ms. Carry-out seat leg returned ok. Carry-out requires a live carrying flag. 1 LOSS event(s), last spiral no touch latch, 0 blocked turns, 10 forward calls, longest raw press 0 ms. |
| corner | 86 | Staging pose violated wall clearance | No LOSS or spiral. grid_seat=True at 308195, grid_carry_to=missed at 316360, grid_push_leg=infeasible at 316360, grid_capture_flow=resume at 318059. Last seat True. |
| corner | 89 | Carry-out seat leg returned ok without holding tyre | LOSS at 276168 ms. Carry-out seat leg returned ok. Carry-out requires a live carrying flag. 1 LOSS event(s), last spiral no touch latch, 10 blocked turns, 0 forward calls, longest raw press 0 ms. |
| corner | 93 | Carry-out seat leg returned ok without holding tyre | LOSS at 193239 ms. Carry-out seat leg returned ok. Carry-out requires a live carrying flag. 1 LOSS event(s), last spiral no touch latch, 0 blocked turns, 10 forward calls, longest raw press 0 ms. |
| corner | 99 | Carry-out seat leg returned ok without holding tyre | LOSS at 273769 ms. Carry-out seat leg returned ok. Carry-out requires a live carrying flag. 1 LOSS event(s), last spiral no touch latch, 10 blocked turns, 0 forward calls, longest raw press 0 ms. |

## Tyre pushed out

Exit is the step when the tyre centre crosses the outer edge of the 40 mm tape. Wall names use simulator coordinates, f/l gives forward and lateral tyre offset in the robot frame, and mouth membership uses the simulator’s pocket rectangle. v/w is measured in mm/s and degrees/s. The call stack and actual speeds identify contact during turns and braking. [src/mission.py:2957](../src/mission.py#L2957) [src/mission.py:3055](../src/mission.py#L3055) [src/mission.py:3229](../src/mission.py#L3229) [src/mission.py:3321](../src/mission.py#L3321) [src/mission.py:3675](../src/mission.py#L3675) [src/mission.py:4276](../src/mission.py#L4276) [src/mission.py:4311](../src/mission.py#L4311) [src/mission.py:4611](../src/mission.py#L4611)

36 of 40 crossed with the tyre centre outside the pocket. 1 crossed while the controller was carrying. x-min and x-max denote the left and right walls, and y-min and y-max denote the bottom and top walls. [tests/sim.py:691](../tests/sim.py#L691)

| Placement | Seed | Mechanism | Run evidence |
|---|---:|---|---|
| centre | 7 | Plow swing during rotation | 162547 ms, recover, grid_spiral_recover → grid_spiral → grid_turn_to → rotate, x-min. Tyre [-40.1, 582.7], outside mouth (f/l 181.2/68.3), v/w 0.0/-63.1, carry 0. |
| centre | 11 | Wall-survey traverse contact | 168460 ms, loc_drive, grid_localize → grid_drive_to_wall, y-min. Tyre [798.8, -40.5], outside mouth (f/l 121.2/-89.5), v/w 60.0/0.1, carry 0. |
| centre | 22 | Line-squaring creep or settle | 137827 ms, loc_square, grid_localize → grid_drive_to_wall → grid_square_known → square_measure, y-max. Tyre [200.4, 770.0], inside mouth (f/l 149.9/-22.5), v/w 20.0/-0.1, carry 0. |
| centre | 30 | Line-squaring creep or settle | 547759 ms, lane_square, grid_lanes → grid_run_lane → grid_square_known → square_measure, x-max. Tyre [1140.0, 349.2], outside mouth (f/l 181.4/-44.4), v/w 20.0/-0.2, carry 0. |
| centre | 32 | Plow swing during rotation | 87574 ms, lane_change, grid_lanes → grid_turn_to → rotate, y-min. Tyre [505.9, -40.2], outside mouth (f/l 143.1/89.5), v/w 0.0/-27.2, carry 0. |
| centre | 38 | Wall-survey traverse contact | 133151 ms, loc_drive, grid_localize → grid_drive_to_wall, y-min. Tyre [895.6, -40.2], outside mouth (f/l 150.0/22.5), v/w 60.0/0.2, carry 0. |
| centre | 39 | Wall-survey traverse contact | 102982 ms, loc_drive, grid_localize → grid_drive_to_wall, y-max. Tyre [381.9, 771.2], outside mouth (f/l 132.8/-89.5), v/w 60.0/0.2, carry 0. |
| centre | 45 | Recovery search | 196428 ms, recover, grid_capture_flow → grid_spiral_recover → grid_spiral → grid_straight, y-min. Tyre [840.0, -40.3], outside mouth (f/l 178.5/-73.7), v/w 100.0/0.2, carry 0. |
| near_edge | 2 | Wall-survey traverse contact | 63322 ms, loc_drive, grid_localize → grid_drive_to_wall, y-max. Tyre [144.2, 770.2], outside mouth (f/l 177.5/75.1), v/w 60.0/-0.1, carry 0. |
| near_edge | 3 | Wall-survey traverse contact | 53185 ms, loc_drive, grid_localize → grid_drive_to_wall, x-min. Tyre [-40.1, 274.3], outside mouth (f/l 181.7/45.1), v/w 60.0/-0.3, carry 0. |
| near_edge | 8 | Line-squaring creep or settle | 286014 ms, lane_square, grid_lanes → grid_run_lane → grid_square_known → square_measure, y-min. Tyre [530.9, -40.0], outside mouth (f/l 172.6/80.7), v/w 20.0/-0.3, carry 0. |
| near_edge | 16 | Wall-survey traverse contact | 67747 ms, loc_drive, grid_localize → grid_drive_to_wall, x-max. Tyre [1140.0, 537.2], outside mouth (f/l 177.4/75.2), v/w 60.0/0.3, carry 0. |
| near_edge | 17 | Line-squaring creep or settle | 561357 ms, lane_square, grid_lanes → grid_run_lane → grid_square_known → square_measure, x-min. Tyre [-40.0, 332.4], outside mouth (f/l 160.4/-24.2), v/w 20.0/0.3, carry 0. |
| near_edge | 24 | Wall-survey traverse contact | 47642 ms, loc_drive, grid_localize → grid_drive_to_wall, x-min. Tyre [-40.1, 465.8], outside mouth (f/l 168.2/27.9), v/w 60.0/-0.7, carry 0. |
| near_edge | 27 | Line-squaring creep or settle | 116534 ms, lane_square, grid_lanes → grid_run_lane → grid_square_known → square_measure, x-max. Tyre [1140.0, 529.5], outside mouth (f/l 183.1/50.9), v/w 20.0/-0.4, carry 0. |
| near_edge | 33 | Lane or marker-scan approach | 454702 ms, lane, grid_lanes → grid_run_lane, x-min. Tyre [-40.0, 391.3], outside mouth (f/l 51.9/94.8), v/w 100.0/-1.5, carry 0. |
| near_edge | 34 | Carry arc or pursuit | 190168 ms, carry, grid_capture_flow → grid_aligned_deliver → grid_carry_out → grid_carry_to, y-min. Tyre [125.8, -40.1], inside mouth (f/l 120.0/-22.4), v/w 40.0/-35.0, carry 1. |
| near_edge | 48 | Wall-survey traverse contact | 25274 ms, loc_drive, grid_localize → grid_drive_to_wall, y-min. Tyre [134.5, -40.0], outside mouth (f/l 164.1/-86.4), v/w 60.0/0.0, carry 0. |
| corner | 4 | Line-squaring creep or settle | 354541 ms, lane_square, grid_lanes → grid_run_lane → grid_square_known → square_measure, y-max. Tyre [946.6, 770.0], outside mouth (f/l 183.5/-57.2), v/w 20.0/0.2, carry 0. |
| corner | 16 | Lane or marker-scan approach | 277963 ms, lane, grid_lanes → grid_run_lane, y-min. Tyre [1061.9, -40.1], inside mouth (f/l 149.7/22.5), v/w 100.0/2.7, carry 0. |
| corner | 22 | Plow swing during rotation | 282588 ms, recover, grid_spiral_recover → grid_spiral → grid_turn_to → rotate, x-max. Tyre [1140.1, 590.4], outside mouth (f/l 150.0/-22.5), v/w 0.0/-90.0, carry 0. |
| corner | 36 | Line-squaring creep or settle | 508557 ms, lane_square, grid_lanes → grid_run_lane → grid_square_known → square_measure, y-min. Tyre [936.8, -40.1], outside mouth (f/l 183.4/59.1), v/w 20.0/-0.0, carry 0. |
| corner | 42 | Line-squaring creep or settle | 476994 ms, lane_square, grid_lanes → grid_run_lane → grid_square_known → square_measure, x-max. Tyre [1140.1, 645.7], outside mouth (f/l 179.3/39.8), v/w 20.0/0.2, carry 0. |
| centre | 61 | Lane change or guarded retreat | 328934 ms, lane_change, grid_lanes → grid_straight, x-min. Tyre [-40.1, 253.2], outside mouth (f/l 177.3/-36.7), v/w 96.2/0.4, carry 0. |
| centre | 85 | Lane or marker-scan approach | 71773 ms, lane, grid_lanes → grid_run_lane, y-max. Tyre [631.2, 770.2], outside mouth (f/l -28.3/95.5), v/w 100.0/4.2, carry 0. |
| centre | 89 | Lane or marker-scan approach | 599579 ms, lane, grid_lanes → grid_run_lane, y-max. Tyre [669.4, 770.0], outside mouth (f/l 183.4/-57.9), v/w 100.0/-3.9, carry 0. |
| centre | 94 | Wall-survey traverse contact | 93608 ms, loc_drive, grid_localize → grid_drive_to_wall, y-min. Tyre [891.2, -40.3], inside mouth (f/l 145.2/22.5), v/w 60.0/0.1, carry 0. |
| near_edge | 60 | Lane or marker-scan approach | 170006 ms, scan, grid_capture_flow → grid_marker_scan → grid_run_lane, x-max. Tyre [1140.1, 184.9], outside mouth (f/l 183.1/60.9), v/w 100.0/7.5, carry 0. |
| near_edge | 88 | Wall-survey traverse contact | 96982 ms, loc_drive, grid_localize → grid_drive_to_wall, y-max. Tyre [767.9, 771.3], outside mouth (f/l 149.6/89.5), v/w 60.0/-0.6, carry 0. |
| near_edge | 93 | Wall-survey traverse contact | 29211 ms, loc_drive, grid_localize → grid_drive_to_wall, y-min. Tyre [212.5, -40.0], outside mouth (f/l 150.1/-22.5), v/w 60.0/-0.2, carry 0. |
| near_edge | 94 | Plow swing during rotation | 461512 ms, recover, grid_spiral_recover → grid_spiral → grid_turn_to → rotate, y-min. Tyre [355.7, -40.3], outside mouth (f/l 175.0/33.7), v/w 0.0/80.9, carry 0. |
| near_edge | 99 | Wall-survey traverse contact | 23892 ms, loc_drive, grid_localize → grid_drive_to_wall, x-max. Tyre [1140.2, 313.4], outside mouth (f/l 143.2/89.5), v/w 60.0/-0.3, carry 0. |
| corner | 56 | Plow swing during rotation | 570172 ms, lane_change, grid_lanes → grid_turn_to → rotate, x-min. Tyre [-40.2, 715.0], outside mouth (f/l 181.7/-45.1), v/w 0.0/-44.8, carry 0. |
| corner | 69 | Plow swing during rotation | 106393 ms, lane_change, grid_capture_flow → grid_marker_scan → grid_turn_to → rotate, x-min. Tyre [-40.3, 118.5], outside mouth (f/l 183.0/50.3), v/w 0.0/90.0, carry 0. |
| corner | 70 | Lane change or guarded retreat | 280716 ms, lane_change, grid_lanes → grid_straight, x-max. Tyre [1140.1, 92.6], outside mouth (f/l 175.9/-77.3), v/w 82.9/0.1, carry 0. |
| corner | 71 | Plow swing during rotation | 164712 ms, recover, grid_spiral_recover → grid_spiral → grid_turn_to → rotate, x-max. Tyre [1140.5, 152.4], outside mouth (f/l 176.6/35.6), v/w 0.0/90.0, carry 0. |
| corner | 77 | Recovery search | 245971 ms, recover, grid_capture_flow → grid_spiral_recover → grid_spiral → grid_straight, y-max. Tyre [108.8, 770.3], outside mouth (f/l 175.7/-34.6), v/w 100.0/0.2, carry 0. |
| corner | 88 | Line-squaring creep or settle | 204940 ms, marker_probe, grid_capture_flow → grid_aligned_deliver → grid_measure_paper → square_measure, y-min. Tyre [298.4, -40.2], outside mouth (f/l 181.9/-45.7), v/w 40.0/0.1, carry 0. |
| corner | 91 | Plow swing during rotation | 323942 ms, lane_change, grid_lanes → grid_turn_to → rotate, x-min. Tyre [-40.3, 665.6], outside mouth (f/l 183.2/-51.8), v/w 0.0/-83.7, carry 0. |
| corner | 98 | Initial wall-seek contact | 3736 ms, seek, seek_edge, x-max. Tyre [1140.1, 665.6], outside mouth (f/l 157.3/23.3), v/w 90.0/0.0, carry 0. |

## Blocked lane change

The turn planner rejects both rotation directions, then the fenced reverse travels less than 5 mm. The lane planner skips, tries a verified re-anchor, and can exhaust the grid. The diagnostic replay takes the short planned rotation specifically at this lane-change trigger, then uses ordinary drive guards. The override evaluates whether taking the rejected turn would produce an exit. One or more wheels can exit without a whole-robot exit. [src/mission.py:2817](../src/mission.py#L2817) [src/mission.py:3009](../src/mission.py#L3009) [src/mission.py:3798](../src/mission.py#L3798) [src/mission.py:3903](../src/mission.py#L3903)

Across the 37 replays, 0 exited with both wheels, 1 crossed with at least one wheel, 9 lost the tyre over the tape and 1 delivered strictly. These are whole-mission replays. The listed exit phase may follow later manoeuvres.

| Placement | Seed | Mechanism | Run evidence |
|---|---:|---|---|
| centre | 26 | Projected wheel clearance halted reverse | 175719 ms, estimated rear 270.7 mm, true wheels [17.9, 0] mm past inner line, 46 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn ABORT ('boundary/map disagreement',), robot/wheel/tyre out 0/1/1, strict 0, tyre exit in lane. |
| near_edge | 5 | Projected wheel clearance halted reverse | 79995 ms, estimated rear 675.2 mm, true wheels [0, 14.4] mm past inner line, 57 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn ABORT ('boundary/map disagreement',), robot/wheel/tyre out 0/0/0, strict 0. |
| near_edge | 14 | Projected wheel clearance halted reverse | 318865 ms, estimated rear 229.9 mm, true wheels [0, 16.6] mm past inner line, 25 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn END object not found, robot/wheel/tyre out 0/0/1, strict 0, tyre exit in lane. |
| near_edge | 15 | Projected wheel clearance halted reverse | 83176 ms, estimated rear 612.6 mm, true wheels [15.5, 0] mm past inner line, 57 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn END object not found, robot/wheel/tyre out 0/0/1, strict 0, tyre exit in lane_square. |
| near_edge | 18 | Projected wheel clearance halted reverse | 317232 ms, estimated rear 814.6 mm, true wheels [0, 0] mm past inner line, 26 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn ABORT ('boundary/map disagreement',), robot/wheel/tyre out 0/0/1, strict 0, tyre exit in capture. |
| near_edge | 20 | Projected wheel clearance halted reverse | 455767 ms, estimated rear 157.9 mm, true wheels [0, 14.0] mm past inner line, 16 such blocks. 0 mm moved, 40.0 mm projected, 158.0 mm reported room. Forced turn ABORT ('boundary/map disagreement',), robot/wheel/tyre out 0/0/0, strict 0. |
| near_edge | 23 | Projected wheel clearance halted reverse | 188353 ms, estimated rear 389.0 mm, true wheels [14.1, 0] mm past inner line, 45 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn DELIVERED (touch + position confirmed), robot/wheel/tyre out 0/0/0, strict 0. |
| near_edge | 25 | Projected wheel clearance halted reverse | 321974 ms, estimated rear 780.0 mm, true wheels [0, 0] mm past inner line, 26 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn ABORT ('boundary/map disagreement',), robot/wheel/tyre out 0/0/0, strict 0. |
| near_edge | 28 | Projected wheel clearance halted reverse | 198891 ms, estimated rear 487.1 mm, true wheels [15.5, 0] mm past inner line, 46 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn DELIVERED (touch + position confirmed), robot/wheel/tyre out 0/0/0, strict 0. |
| near_edge | 39 | Projected wheel clearance halted reverse | 77421 ms, estimated rear 666.7 mm, true wheels [16.5, 0] mm past inner line, 53 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn ABORT ('boundary/map disagreement',), robot/wheel/tyre out 0/0/0, strict 0. |
| near_edge | 47 | Projected wheel clearance halted reverse | 80511 ms, estimated rear 696.4 mm, true wheels [0, 15.7] mm past inner line, 57 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn END object not found, robot/wheel/tyre out 0/0/0, strict 0. |
| corner | 0 | Projected wheel clearance halted reverse | 78030 ms, estimated rear 678.5 mm, true wheels [0, 15.1] mm past inner line, 57 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn END object not found, robot/wheel/tyre out 0/0/1, strict 0, tyre exit in recover. |
| corner | 7 | Projected wheel clearance halted reverse | 80848 ms, estimated rear 721.5 mm, true wheels [0, 15.7] mm past inner line, 57 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn ABORT ('boundary/map disagreement',), robot/wheel/tyre out 0/0/0, strict 0. |
| corner | 9 | Projected wheel clearance halted reverse | 185180 ms, estimated rear 361.2 mm, true wheels [13.4, 0] mm past inner line, 45 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn END object not found, robot/wheel/tyre out 0/0/0, strict 0. |
| corner | 11 | Projected wheel clearance halted reverse | 85086 ms, estimated rear 747.4 mm, true wheels [0, 16.0] mm past inner line, 55 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn ABORT ('boundary/map disagreement',), robot/wheel/tyre out 0/0/0, strict 0. |
| corner | 14 | Projected wheel clearance halted reverse | 326054 ms, estimated rear 409.7 mm, true wheels [0, 12.3] mm past inner line, 29 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn ABORT ('boundary/map disagreement',), robot/wheel/tyre out 0/0/0, strict 0. |
| corner | 17 | Projected wheel clearance halted reverse | 80794 ms, estimated rear 694.1 mm, true wheels [0, 15.2] mm past inner line, 57 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn ABORT ('boundary/map disagreement',), robot/wheel/tyre out 0/0/0, strict 0. |
| corner | 19 | Projected wheel clearance halted reverse | 177288 ms, estimated rear 289.3 mm, true wheels [17.9, 0] mm past inner line, 46 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn END object not found, robot/wheel/tyre out 0/0/0, strict 0. |
| corner | 21 | Projected wheel clearance halted reverse | 148949 ms, estimated rear 728.9 mm, true wheels [17.4, 0] mm past inner line, 53 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn ABORT ('boundary/map disagreement',), robot/wheel/tyre out 0/0/0, strict 0. |
| corner | 26 | Projected wheel clearance halted reverse | 83587 ms, estimated rear 751.4 mm, true wheels [0, 16.1] mm past inner line, 57 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn ABORT ('boundary/map disagreement',), robot/wheel/tyre out 0/0/0, strict 0. |
| corner | 33 | Projected wheel clearance halted reverse | 178746 ms, estimated rear 707.7 mm, true wheels [14.3, 0] mm past inner line, 43 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn END object not found, robot/wheel/tyre out 0/0/1, strict 0, tyre exit in lane. |
| corner | 34 | Projected wheel clearance halted reverse | 178679 ms, estimated rear 212.6 mm, true wheels [14.3, 0] mm past inner line, 42 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn END object not found, robot/wheel/tyre out 0/0/0, strict 0. |
| corner | 35 | Projected wheel clearance halted reverse | 402009 ms, estimated rear 463.7 mm, true wheels [14.9, 0] mm past inner line, 17 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn END object not found, robot/wheel/tyre out 0/0/0, strict 0. |
| corner | 40 | Projected wheel clearance halted reverse | 166131 ms, estimated rear 381.4 mm, true wheels [15.3, 0] mm past inner line, 46 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn END marker not found, robot/wheel/tyre out 0/0/1, strict 0, tyre exit in lane. |
| centre | 77 | Projected wheel clearance halted reverse | 69986 ms, estimated rear 598.4 mm, true wheels [14.1, 0] mm past inner line, 57 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn END marker not found, robot/wheel/tyre out 0/0/0, strict 0. |
| centre | 80 | Projected wheel clearance halted reverse | 178703 ms, estimated rear 317.1 mm, true wheels [18.0, 0] mm past inner line, 46 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn ABORT ('boundary/map disagreement',), robot/wheel/tyre out 0/0/0, strict 0. |
| near_edge | 64 | Projected wheel clearance halted reverse | 311269 ms, estimated rear 274.6 mm, true wheels [14.9, 0] mm past inner line, 27 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn END marker not found, robot/wheel/tyre out 0/0/1, strict 0, tyre exit in lane_change. |
| near_edge | 74 | Projected wheel clearance halted reverse | 150336 ms, estimated rear 736.9 mm, true wheels [17.5, 0] mm past inner line, 53 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn ABORT ('boundary/map disagreement',), robot/wheel/tyre out 0/0/0, strict 0. |
| near_edge | 78 | Projected wheel clearance halted reverse | 189595 ms, estimated rear 344.6 mm, true wheels [0, 15.9] mm past inner line, 44 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn END object not found, robot/wheel/tyre out 0/0/0, strict 0. |
| near_edge | 84 | Projected wheel clearance halted reverse | 873495 ms, estimated rear 277.9 mm, true wheels [15.5, 0] mm past inner line, 16 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn ABORT ('mission timeout',), robot/wheel/tyre out 0/0/0, strict 0. |
| near_edge | 90 | Projected wheel clearance halted reverse | 70979 ms, estimated rear 570.4 mm, true wheels [14.8, 0] mm past inner line, 57 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn ABORT ('boundary/map disagreement',), robot/wheel/tyre out 0/0/0, strict 0. |
| corner | 53 | Projected wheel clearance halted reverse | 73404 ms, estimated rear 646.9 mm, true wheels [15.6, 0] mm past inner line, 53 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn END object not found, robot/wheel/tyre out 0/0/0, strict 0. |
| corner | 54 | Projected wheel clearance halted reverse | 78590 ms, estimated rear 722.8 mm, true wheels [17.1, 0] mm past inner line, 53 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn DELIVERED (touch + position confirmed), robot/wheel/tyre out 0/0/0, strict 1. |
| corner | 67 | Projected wheel clearance halted reverse | 205686 ms, estimated rear 401.4 mm, true wheels [0, 0] mm past inner line, 45 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn ABORT ('boundary/map disagreement',), robot/wheel/tyre out 0/0/0, strict 0. |
| corner | 85 | Projected wheel clearance halted reverse | 76904 ms, estimated rear 672.8 mm, true wheels [17.0, 0] mm past inner line, 53 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn END object not found, robot/wheel/tyre out 0/0/0, strict 0. |
| corner | 92 | Projected wheel clearance halted reverse | 178500 ms, estimated rear 662.4 mm, true wheels [14.4, 0] mm past inner line, 43 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn END object not found, robot/wheel/tyre out 0/0/0, strict 0. |
| corner | 97 | Projected wheel clearance halted reverse | 427714 ms, estimated rear 154.5 mm, true wheels [0, 17.8] mm past inner line, 17 such blocks. 0 mm moved, 40.0 mm projected, 160.0 mm reported room. Forced turn END object not found, robot/wheel/tyre out 0/0/1, strict 0, tyre exit in lane. |

## Boundary / map disagreement

The white brake has already fired when the white sample exceeds the 90 mm nearest-wall tolerance. The replay ends that lane with no odometry snap and uses the remaining ordinary lane planner, retaining white braking and footprint checks. This evaluates suppressing the mission abort while preserving the immediate stop. A spot centre on floor can still sample adjacent tape through its 4 mm footprint. [src/mission.py:3530](../src/mission.py#L3530) [src/mission.py:3722](../src/mission.py#L3722)

Across the 33 replays, 3 exited with both wheels, 10 crossed with at least one wheel, 3 lost the tyre over the tape and 1 delivered strictly. These are whole-mission replays. The listed exit phase may follow later manoeuvres.

| Placement | Seed | Mechanism | Run evidence |
|---|---:|---|---|
| centre | 0 | White tape, mapped wall >90 mm | 365593 ms, R spot [607.2, -0.2], white tape, map residual 99.0 mm, wheel overhangs [11.0, 0]. Brake and continue END object not found, robot/wheel/tyre out 0/0/1, strict 0, tyre exit in lane_square. |
| centre | 2 | White tape, mapped wall >90 mm | 109446 ms, L spot [395.7, 730.4], white tape, map residual 112.2 mm, wheel overhangs [0, 6.5]. Brake and continue END object not found, robot/wheel/tyre out 0/0/1, strict 0, tyre exit in scan. |
| centre | 34 | White tape, mapped wall >90 mm | 235586 ms, R spot [433.5, 730.1], white tape, map residual 97.9 mm, wheel overhangs [16.0, 0]. Brake and continue END object not found, robot/wheel/tyre out 1/1/0, strict 0, robot exit in lane_change. |
| centre | 36 | White tape, mapped wall >90 mm | 344387 ms, R spot [292.5, 730.2], white tape, map residual 103.0 mm, wheel overhangs [11.6, 0]. Brake and continue DELIVERED (touch + position confirmed), robot/wheel/tyre out 0/0/0, strict 0. |
| centre | 40 | White tape, mapped wall >90 mm | 211203 ms, L spot [982.6, 730.3], white tape, map residual 132.4 mm, wheel overhangs [0, 15.5]. Brake and continue END object not found, robot/wheel/tyre out 0/0/0, strict 0. |
| near_edge | 22 | White tape, mapped wall >90 mm | 306610 ms, L spot [871.0, 738.0], white tape, map residual 117.6 mm, wheel overhangs [0, 17.8]. Brake and continue END object not found, robot/wheel/tyre out 0/0/0, strict 0. |
| near_edge | 32 | White tape, mapped wall >90 mm | 236154 ms, L spot [228.9, -0.5], white tape, map residual 103.0 mm, wheel overhangs [0, 12.5]. Brake and continue DELIVERED (touch + position confirmed), robot/wheel/tyre out 0/0/0, strict 0. |
| near_edge | 37 | White tape, mapped wall >90 mm | 230648 ms, R spot [249.1, -0.6], white tape, map residual 91.8 mm, wheel overhangs [14.6, 0]. Brake and continue END marker not found, robot/wheel/tyre out 0/0/0, strict 0. |
| near_edge | 42 | White tape, mapped wall >90 mm | 187420 ms, L spot [228.4, 730.9], white tape, map residual 95.7 mm, wheel overhangs [0, 1.4]. Brake and continue END object not found, robot/wheel/tyre out 0/0/0, strict 0. |
| corner | 15 | White tape, mapped wall >90 mm | 168814 ms, L spot [872.2, -17.4], white tape, map residual 118.1 mm, wheel overhangs [0, 41.1]. Brake and continue END object not found, robot/wheel/tyre out 0/1/0, strict 0. |
| corner | 23 | White tape, mapped wall >90 mm | 137471 ms, R spot [89.2, 733.5], white tape, map residual 102.7 mm, wheel overhangs [0, 0]. Brake and continue END object not found, robot/wheel/tyre out 0/0/0, strict 0. |
| corner | 25 | White tape, mapped wall >90 mm | 236744 ms, R spot [868.8, 730.2], white tape, map residual 108.0 mm, wheel overhangs [10.9, 0]. Brake and continue END object not found, robot/wheel/tyre out 0/0/0, strict 0. |
| corner | 31 | White tape, mapped wall >90 mm | 214844 ms, L spot [622.8, -0.2], white tape, map residual 183.6 mm, wheel overhangs [0, 15.9]. Brake and continue END object not found, robot/wheel/tyre out 0/1/0, strict 0. |
| corner | 39 | White tape, mapped wall >90 mm | 216213 ms, R spot [712.1, 730.3], white tape, map residual 97.0 mm, wheel overhangs [13.0, 0]. Brake and continue END object not found, robot/wheel/tyre out 0/0/0, strict 0. |
| corner | 43 | White tape, mapped wall >90 mm | 534811 ms, L spot [-0.2, 658.0], white tape, map residual 125.7 mm, wheel overhangs [0, 8.3]. Brake and continue END object not found, robot/wheel/tyre out 0/1/0, strict 0. |
| corner | 45 | White tape, mapped wall >90 mm | 173000 ms, L spot [846.5, -0.9], white tape, map residual 104.0 mm, wheel overhangs [0, 10.3]. Brake and continue END object not found, robot/wheel/tyre out 0/0/0, strict 0. |
| centre | 53 | White tape, mapped wall >90 mm | 173651 ms, L spot [468.0, -1.6], white tape, map residual 96.6 mm, wheel overhangs [0, 8.2]. Brake and continue DELIVERED (touch + position confirmed), robot/wheel/tyre out 0/0/0, strict 1. |
| centre | 55 | White tape, mapped wall >90 mm | 432470 ms, R spot [335.2, -0.5], white tape, map residual 140.2 mm, wheel overhangs [8.4, 0]. Brake and continue END marker not found, robot/wheel/tyre out 0/0/0, strict 0. |
| centre | 68 | White tape, mapped wall >90 mm | 199634 ms, R spot [504.0, 730.9], white tape, map residual 96.7 mm, wheel overhangs [0, 0]. Brake and continue END object not found, robot/wheel/tyre out 0/0/0, strict 0. |
| centre | 69 | White tape, mapped wall >90 mm | 614881 ms, L spot [343.4, 730.2], white tape, map residual 161.2 mm, wheel overhangs [0, 11.8]. Brake and continue END object not found, robot/wheel/tyre out 0/1/0, strict 0. |
| centre | 75 | White tape, mapped wall >90 mm | 402234 ms, R spot [835.5, 730.3], white tape, map residual 120.4 mm, wheel overhangs [2.8, 0]. Brake and continue END object not found, robot/wheel/tyre out 0/0/0, strict 0. |
| near_edge | 52 | White tape, mapped wall >90 mm | 166793 ms, R spot [216.0, 730.4], white tape, map residual 161.0 mm, wheel overhangs [14.4, 0]. Brake and continue END object not found, robot/wheel/tyre out 1/1/0, strict 0, robot exit in lane_change. |
| near_edge | 53 | White tape, mapped wall >90 mm | 495891 ms, R spot [-0.8, 514.8], white tape, map residual 91.0 mm, wheel overhangs [2.2, 0]. Brake and continue END object not found, robot/wheel/tyre out 0/0/0, strict 0. |
| near_edge | 72 | White tape, mapped wall >90 mm | 345021 ms, R spot [924.1, -0.1], white tape, map residual 120.8 mm, wheel overhangs [4.8, 0]. Brake and continue END object not found, robot/wheel/tyre out 0/1/0, strict 0. |
| near_edge | 77 | White tape, mapped wall >90 mm | 167436 ms, L spot [578.8, 759.7], white tape, map residual 117.9 mm, wheel overhangs [0, 54.1]. Brake and continue END object not found, robot/wheel/tyre out 0/1/0, strict 0. |
| near_edge | 95 | White tape, mapped wall >90 mm | 155120 ms, R spot [293.7, -0.3], white tape, map residual 109.1 mm, wheel overhangs [15.1, 0]. Brake and continue END object not found, robot/wheel/tyre out 0/0/0, strict 0. |
| corner | 52 | White tape, mapped wall >90 mm | 179166 ms, R spot [492.8, 730.3], white tape, map residual 201.5 mm, wheel overhangs [13.3, 0]. Brake and continue END object not found, robot/wheel/tyre out 1/1/0, strict 0, robot exit in lane_change. |
| corner | 61 | White tape, mapped wall >90 mm | 197481 ms, L spot [800.7, -0.5], white tape, map residual 164.3 mm, wheel overhangs [0, 4.8]. Brake and continue END object not found, robot/wheel/tyre out 0/1/0, strict 0. |
| corner | 68 | White tape, mapped wall >90 mm | 166066 ms, L spot [853.4, -0.2], white tape, map residual 106.2 mm, wheel overhangs [0, 14.2]. Brake and continue END object not found, robot/wheel/tyre out 0/0/1, strict 0, tyre exit in lane_change. |
| corner | 73 | White tape, mapped wall >90 mm | 135801 ms, L spot [707.9, 730.1], white tape, map residual 233.4 mm, wheel overhangs [0, 10.4]. Brake and continue END object not found, robot/wheel/tyre out 0/0/0, strict 0. |
| corner | 74 | White tape, mapped wall >90 mm | 236807 ms, R spot [886.3, 739.4], white tape, map residual 117.4 mm, wheel overhangs [32.0, 0]. Brake and continue DELIVERED (touch + position confirmed), robot/wheel/tyre out 0/0/0, strict 0. |
| corner | 83 | White tape, mapped wall >90 mm | 346554 ms, L spot [216.5, 730.9], white tape, map residual 104.0 mm, wheel overhangs [0, 7.7]. Brake and continue END object not found, robot/wheel/tyre out 0/0/0, strict 0. |
| corner | 95 | White tape, mapped wall >90 mm | 102114 ms, L spot [899.1, 730.6], white tape, map residual 103.1 mm, wheel overhangs [0, 3.9]. Brake and continue END object not found, robot/wheel/tyre out 0/0/0, strict 0. |

## False delivered

After an ok or white final leg, the controller checks sustained touch and estimated paper position. A red sample within the last 60 mm can skip creep confirmation. Creep confirmation can pass with a wrong overall pose because touch is tested against the same predicted tyre position. The reported official gap sums the outside distances on both axes to the interior paper rectangle. [src/mission.py:4065](../src/mission.py#L4065) [src/mission.py:4403](../src/mission.py#L4403) [src/mission.py:4561](../src/mission.py#L4561) [src/mission.py:4583](../src/mission.py#L4583) [src/mission.py:4611](../src/mission.py#L4611)

The tyre was 1.4–100.4 mm off the interior paper rectangle, with a median miss of 14.8 mm. Every reported confirmation used the post-release touch. [src/mission.py:4611](../src/mission.py#L4611)

| Placement | Seed | Mechanism | Run evidence |
|---|---:|---|---|
| centre | 19 | Final estimate plus post-release touch | Tyre [879, 65], paper y-min, along/depth miss 0.0/30.2 mm (official gap 30.2). Final leg ok, pressed/total ticks [70, 70], paper 0 depth probes, confirmation True. |
| centre | 29 | Final estimate plus post-release touch | Tyre [482, 50], paper y-min, along/depth miss 1.7/0.0 mm (official gap 1.7). Final leg ok, pressed/total ticks [56, 56], paper 1 depth probes, confirmation True. |
| centre | 35 | Final estimate plus post-release touch | Tyre [155, 515], paper x-min, along/depth miss 0.0/71.8 mm (official gap 71.8). Final leg ok, pressed/total ticks [99, 99], paper 1 depth probes, confirmation True. |
| centre | 43 | Final estimate plus post-release touch | Tyre [401, 607], paper y-max, along/depth miss 0.0/31.5 mm (official gap 31.5). Final leg ok, pressed/total ticks [64, 64], paper 2 depth probes, confirmation True. |
| near_edge | 49 | Final estimate plus post-release touch | Tyre [42, 297], paper x-min, along/depth miss 12.3/0.0 mm (official gap 12.2). Final leg ok, pressed/total ticks [49, 49], paper 1 depth probes, confirmation True. |
| corner | 1 | Final estimate plus post-release touch | Tyre [462, 50], paper y-min, along/depth miss 0.0/8.1 mm (official gap 8.0). Final leg ok, pressed/total ticks [61, 61], paper 2 depth probes, confirmation True. |
| corner | 24 | Final estimate plus post-release touch | Tyre [34, 151], paper x-min, along/depth miss 0.0/12.3 mm (official gap 12.3). Final leg ok, pressed/total ticks [24, 24], paper 2 depth probes, confirmation True. |
| corner | 28 | Final estimate plus post-release touch | Tyre [648, 88], paper y-min, along/depth miss 0.0/51.5 mm (official gap 51.5). Final leg ok, pressed/total ticks [61, 61], paper 2 depth probes, confirmation True. |
| corner | 37 | Final estimate plus post-release touch | Tyre [1028, 673], paper x-max, along/depth miss 0.0/12.3 mm (official gap 12.3). Final leg ok, pressed/total ticks [57, 57], paper 2 depth probes, confirmation True. |
| corner | 49 | Final estimate plus post-release touch | Tyre [21, 247], paper x-min, along/depth miss 29.5/0.0 mm (official gap 29.5). Final leg ok, pressed/total ticks [56, 56], paper 1 depth probes, confirmation True. |
| centre | 51 | Final estimate plus post-release touch | Tyre [972, 638], paper y-max, along/depth miss 43.1/57.3 mm (official gap 100.4). Final leg ok, pressed/total ticks [95, 95], paper 2 depth probes, confirmation True. |
| centre | 59 | Final estimate plus post-release touch | Tyre [791, 637], paper y-max, along/depth miss 0.0/5.5 mm (official gap 5.5). Final leg ok, pressed/total ticks [64, 64], paper 2 depth probes, confirmation True. |
| centre | 60 | Final estimate plus post-release touch | Tyre [677, 77], paper y-min, along/depth miss 3.2/11.6 mm (official gap 14.8). Final leg ok, pressed/total ticks [58, 58], paper 1 depth probes, confirmation True. |
| centre | 87 | Final estimate plus post-release touch | Tyre [49, 217], paper x-min, along/depth miss 0.0/14.0 mm (official gap 14.0). Final leg ok, pressed/total ticks [52, 52], paper 1 depth probes, confirmation True. |
| centre | 98 | Final estimate plus post-release touch | Tyre [347, 706], paper y-max, along/depth miss 0.0/1.4 mm (official gap 1.4). Final leg ok, pressed/total ticks [87, 87], paper 2 depth probes, confirmation True. |
| near_edge | 51 | Final estimate plus post-release touch | Tyre [985, 99], paper x-max, along/depth miss 11.7/47.9 mm (official gap 59.5). Final leg ok, pressed/total ticks [177, 177], paper 2 depth probes, confirmation True. |
| near_edge | 67 | Final estimate plus post-release touch | Tyre [38, 402], paper x-min, along/depth miss 36.6/3.3 mm (official gap 39.9). Final leg ok, pressed/total ticks [57, 57], paper 1 depth probes, confirmation True. |

## Localization failed

The survey squares, sets an axis, and measures the arena walls. With a partial map, a retry must show an inward-consistent bearing and travel at least 105 mm on a 140 mm guarded reverse. The outer loop gives six attempts, including early tyre interruptions. [src/mission.py:2851](../src/mission.py#L2851) [src/mission.py:3108](../src/mission.py#L3108) [src/mission.py:3321](../src/mission.py#L3321) [src/mission.py:3392](../src/mission.py#L3392) [src/mission.py:4881](../src/mission.py#L4881) [src/mission.py:4938](../src/mission.py#L4938)

| Placement | Seed | Mechanism | Run evidence |
|---|---:|---|---|
| centre | 12 | Observed line rejected inward retreat | 30903 ms, loc_drive. White/marker map residual 302.8 mm (limit 90.0), bearing error 179.8° (limit 60°). Survey returns fail, last traverse fail, no square 0/1. Never touched 1. |
| centre | 15 | Repeated early capture exhausted the survey | seek, localization attempts exhausted. Survey returns interrupted, last traverse ok, no square 0/6. Never touched 0. |
| centre | 16 | Repeated early capture exhausted the survey | seek, localization attempts exhausted. Survey returns interrupted, last traverse —, no square 0/6. Never touched 0. |
| centre | 24 | Guarded localization retreat <105 mm | 109145 ms, loc_drive, moved 96 of 140 mm. Stopped by rear travel budget. Survey returns fail, last traverse fail, no square 0/2. Never touched 0. |
| centre | 28 | Repeated free squaring failed | loc_square, localization attempts exhausted. Survey returns fail/fail/fail/fail/fail/fail, last traverse —, no square 6/6. Never touched 1. |
| centre | 33 | Observed line rejected inward retreat | 174891 ms, loc_square. White/marker map residual 286.8 mm (limit 55.0), bearing error 90.0° (limit 60°). Survey returns fail/fail, last traverse red, no square 0/3. Never touched 0. |
| centre | 44 | Repeated early capture exhausted the survey | seek, localization attempts exhausted. Survey returns fail/fail, last traverse ok, no square 0/6. Never touched 0. |
| near_edge | 11 | Observed line rejected inward retreat | 127880 ms, loc_drive. White/marker map residual 60.6 mm (limit 90.0), bearing error 89.7° (limit 60°). Survey returns fail, last traverse fail, no square 0/2. Never touched 0. |
| corner | 5 | Repeated free squaring failed | loc_square, localization attempts exhausted. Survey returns fail/fail/fail/fail/fail/fail, last traverse —, no square 6/6. Never touched 1. |
| corner | 10 | Observed line rejected inward retreat | 37211 ms, loc_drive. White/marker map residual 298.5 mm (limit 90.0), bearing error 179.8° (limit 60°). Survey returns fail, last traverse fail, no square 0/1. Never touched 1. |
| corner | 30 | Observed line rejected inward retreat | 37733 ms, loc_drive. White/marker map residual 297.7 mm (limit 90.0), bearing error 179.7° (limit 60°). Survey returns fail, last traverse fail, no square 0/1. Never touched 1. |
| corner | 38 | Repeated free squaring failed | loc_square, localization attempts exhausted. Survey returns fail/fail/fail/fail/fail/fail, last traverse —, no square 6/6. Never touched 1. |
| centre | 82 | Observed line rejected inward retreat | 40874 ms, loc_drive. White/marker map residual 299.9 mm (limit 90.0), bearing error 179.9° (limit 60°). Survey returns fail, last traverse fail, no square 0/1. Never touched 0. |
| centre | 97 | Guarded localization retreat <105 mm | 69774 ms, loc_drive, moved 0 of 140 mm. Stopped by rear travel budget. Survey returns fail, last traverse fail, no square 0/1. Never touched 1. |
| near_edge | 86 | Observed line rejected inward retreat | 27947 ms, loc_drive. White/marker map residual 299.8 mm (limit 90.0), bearing error 179.6° (limit 60°). Survey returns fail, last traverse fail, no square 0/1. Never touched 1. |
| corner | 78 | Observed line rejected inward retreat | 32055 ms, loc_drive. White/marker map residual 302.1 mm (limit 90.0), bearing error 179.7° (limit 60°). Survey returns fail, last traverse fail, no square 0/1. Never touched 1. |
| corner | 80 | Observed line rejected inward retreat | 36204 ms, loc_drive. White/marker map residual 302.9 mm (limit 90.0), bearing error 179.8° (limit 60°). Survey returns fail, last traverse fail, no square 0/1. Never touched 1. |

## Ranked fix candidates

The delivery estimate is matched strict gains among the targeted failures minus strict losses among the 29 original deliveries. Each candidate uses a config ablation as a proxy for the proposed targeted change. These are partial-cohort estimates and the candidates may overlap. Confidence is a judgment on a 0–1 scale. Hardware risk uses 1 for low, 2 for changed near-wall trajectories under existing guards, and 3 for an experiment that bypasses a guard. Score is estimated extra strict deliveries × confidence ÷ risk.

| Rank | Candidate | Gains S/H | Lost controls S/H | Estimated extra | Confidence | Risk | Score | Change size | Motion near walls |
|---:|---|---|---|---:|---:|---:|---:|---|---|
| 1 | Try a shorter guarded staging approach when the normal waypoint is unreachable [src/config.py:496](../src/config.py#L496) [src/mission.py:4276](../src/mission.py#L4276) [src/mission.py:4311](../src/mission.py#L4311) | 2 / 3 | 3 / 1 | +1 | 0.65 | 2 | 0.33 | One-line replay, small conditional planner change | Yes. The shorter route can change where the empty plow turns. Use the existing footprint checks. |
| 2 | Extend recovery only when a guarded spiral leg can still approach the tyre [src/config.py:487](../src/config.py#L487) [src/mission.py:4199](../src/mission.py#L4199) | 0 / 2 | 0 / 1 | +1 | 0.55 | 2 | 0.28 | One-line replay, small recovery-policy change | Yes. Extra search legs can swing the plow or touch a tyre near the tape. |
| 3 | Use two spaced red hits as a fallback after the guarded wall scan [src/config.py:402](../src/config.py#L402) [src/mission.py:1317](../src/mission.py#L1317) [src/mission.py:4820](../src/mission.py#L4820) | 3 / 0 | 0 / 2 | +1 | 0.40 | 2 | 0.20 | One-line replay, small evidence gate | Yes, indirectly. A usable marker estimate advances the mission to wall-side paper probing and delivery. |

- The 150 → 100 mm staging ablation recovered deliveries in both cohorts and also caused tyre exits and some lost controls. The default staging pose and guarded approach are valuable when they succeed.
- The three-point threshold already failed runs with recorded red. The two-point ablation’s delivery gain depends on the cohort. The tested global threshold also caused tyre exits.
- The replay extended the spiral from 10 to 15 legs. The extra coverage can recover a tyre after a staging error and can also sweep a tyre over the tape. Increasing the touch timeout from 400 to 650 ms recovered zero deliveries on the tested runs.

The tighter carry-out seating tolerance gained 1 strict delivery and lost 8 in the controls. The 270 mm survey offset recovered four localization failures but lost 23 baseline strict deliveries in the controls. Every false delivery already used confirmation, so requiring it produced zero extra strict deliveries. The forward-clearance toggle recovered no blocked-lane runs. The map and forced-turn replays each recovered one delivery and introduced exits. [Survey](../src/mission.py#L3321) [Confirmation](../src/mission.py#L4572) [Turn clearance](../src/mission.py#L2994)
