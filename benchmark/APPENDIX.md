# Appendix — Per-Feature Statistics

Detailed F1–F8 results for the 153 retained repeats (35 N=3 scenario repeats and 118 N=1 route baselines) across simulation and hardware. Every hardware condition holds five repeats; simulation N=3 holds three for Bottleneck and two for Head-on, and Bottleneck R2 holds three N=1 repeats. N=3 robot-tasks within a repeat are dependent. Source data: data/. See [RESULTS.md](RESULTS.md) for the main findings and [METRIC_DESIGN.md](METRIC_DESIGN.md) for metric definitions.

### A1 — F1: Task Dispatch and Planning Latency

All 105 N=3 tasks were dispatched and reported completed by RMF (45 in simulation and 60 on hardware). Planning latency remained below 8 ms for all matched bids. The hardware analysis includes 43 of 60 bid records; missing records affect bid-dependent metrics, not the recorded dispatch or completion outcomes.

The 17 missing hardware bid notices were associated with a recorder startup race. In each affected batch, the first solicitation was published approximately 0.1 s after task submission, before the recorder subscribed to /rmf_task/bid_notice. All 17 missing notices corresponded to first submissions. The scenario runner now waits for the subscription before submitting tasks; the effectiveness of this change requires verification in subsequent collections.

| Scenario | Platform | Dispatched/submitted | Bids matched | Mean (ms) | SD | Min | Max | Bids > 8 ms |
|---|---|---|---|---|---|---|---|---|
| Bottleneck | simulation | 9/9 | 9/9 | 1.39 | 0.49 | 0.84 | 2.41 | 0 |
| Bottleneck | hardware | 15/15 | 11/15 | 1.32 | 0.32 | 0.91 | 1.73 | 0 |
| Crossing | simulation | 15/15 | 15/15 | 2.20 | 1.13 | 1.08 | 4.06 | 0 |
| Crossing | hardware | 15/15 | 10/15 | 1.47 | 0.36 | 1.19 | 2.36 | 0 |
| Head-on | simulation | 6/6 | 6/6 | 1.76 | 1.46 | 0.59 | 4.56 | 0 |
| Head-on | hardware | 15/15 | 11/15 | 1.28 | 0.47 | 0.71 | 1.82 | 0 |
| Shared Lane | simulation | 15/15 | 15/15 | 3.07 | 0.99 | 1.83 | 5.41 | 0 |
| Shared Lane | hardware | 15/15 | 11/15 | 2.37 | 0.78 | 1.61 | 3.88 | 0 |

### A2 — F1: Route-Level Execution Time

Execution time increased from N=1 to N=3 in 22 of 24 route–platform comparisons. Crossing R3 had the largest absolute increase on both platforms (+92.7 s in simulation; +142.1 s on hardware). Execution time is measured from task award to RMF-reported completion and excludes dispatcher queueing.

The wide N=1 hardware ranges in Crossing R1, Shared Lane R1 and Shared Lane R3 each included one slow third repeat. Crossing R1 and Shared Lane R1 accumulated 49.2 s and 40.5 s of command-based stationary time, respectively, with motion commands present during 73% and 75% of their task windows. Shared Lane R3 showed a lower mean speed (0.094 m/s versus 0.171 m/s in its fastest repeat), without a prolonged stop. Adapter logs recorded no replan, aborted Nav2 goal or localisation loss. These observations describe the delays but do not establish their underlying causes; N=1 runs have no inter-robot traffic contention.

| Route | Platform | N=1 mean | SD | Min | Max | N=3 mean | SD | Min | Max | Δ (s) | Δ (%) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| Bottleneck R1 | simulation | 34.2 | 3.4 | 30.9 | 39.7 | 49.0 | 2.4 | 46.3 | 50.9 | +14.7 | +43.1% |
| Bottleneck R1 | hardware | 55.2 | 7.2 | 45.6 | 61.3 | 124.6 | 30.2 | 99.9 | 168.3 | +69.4 | +125.7% |
| Bottleneck R2 | simulation | 58.8 | 13.8 | 48.1 | 74.4 | 111.4 | 9.0 | 101.1 | 116.8 | +52.6 | +89.5% |
| Bottleneck R2 | hardware | 44.9 | 8.5 | 37.2 | 55.5 | 96.7 | 39.9 | 63.3 | 150.2 | +51.7 | +115.2% |
| Bottleneck R3 | simulation | 35.9 | 2.9 | 32.7 | 38.9 | 44.1 | 5.3 | 38.1 | 47.6 | +8.2 | +22.8% |
| Bottleneck R3 | hardware | 69.8 | 5.8 | 61.4 | 77.5 | 208.7 | 77.9 | 134.2 | 302.4 | +138.9 | +199.0% |
| Crossing R1 | simulation | 50.4 | 0.6 | 49.6 | 51.2 | 51.1 | 0.5 | 50.4 | 51.7 | +0.7 | +1.3% |
| Crossing R1 | hardware | 102.8 | 56.7 | 54.1 | 195.8 | 88.7 | 37.0 | 53.9 | 146.1 | -14.1 | -13.7% |
| Crossing R2 | simulation | 60.6 | 6.2 | 51.1 | 68.4 | 63.1 | 9.3 | 52.5 | 73.5 | +2.4 | +4.0% |
| Crossing R2 | hardware | 64.3 | 10.4 | 56.1 | 80.3 | 81.2 | 17.0 | 63.2 | 108.0 | +17.0 | +26.4% |
| Crossing R3 | simulation | 61.4 | 4.5 | 55.6 | 67.2 | 154.1 | 25.3 | 131.7 | 194.5 | +92.7 | +151.1% |
| Crossing R3 | hardware | 61.5 | 5.7 | 53.6 | 68.4 | 203.6 | 52.9 | 163.9 | 296.2 | +142.1 | +231.0% |
| Head-on R1 | simulation | 32.7 | 1.0 | 31.5 | 34.0 | 100.9 | 35.1 | 76.0 | 125.7 | +68.1 | +208.0% |
| Head-on R1 | hardware | 61.3 | 14.1 | 42.4 | 78.0 | 137.7 | 21.4 | 107.5 | 161.8 | +76.3 | +124.4% |
| Head-on R2 | simulation | 41.8 | 2.9 | 39.6 | 46.6 | 112.4 | 1.4 | 111.4 | 113.4 | +70.7 | +169.2% |
| Head-on R2 | hardware | 64.5 | 9.4 | 55.0 | 78.7 | 143.7 | 30.8 | 90.7 | 165.9 | +79.2 | +122.9% |
| Head-on R3 | simulation | 71.3 | 4.5 | 65.4 | 76.4 | 73.9 | 5.4 | 70.0 | 77.7 | +2.6 | +3.6% |
| Head-on R3 | hardware | 81.5 | 17.2 | 57.3 | 105.6 | 96.6 | 39.2 | 62.4 | 146.1 | +15.1 | +18.5% |
| Shared Lane R1 | simulation | 66.9 | 9.2 | 61.3 | 83.0 | 78.1 | 9.0 | 63.9 | 86.6 | +11.2 | +16.7% |
| Shared Lane R1 | hardware | 113.6 | 34.6 | 79.7 | 168.7 | 112.7 | 19.8 | 93.3 | 134.7 | -0.9 | -0.8% |
| Shared Lane R2 | simulation | 64.5 | 5.2 | 57.2 | 71.6 | 80.8 | 5.5 | 73.3 | 87.8 | +16.3 | +25.3% |
| Shared Lane R2 | hardware | 113.5 | 7.6 | 103.2 | 123.0 | 142.2 | 37.5 | 99.9 | 191.9 | +28.7 | +25.2% |
| Shared Lane R3 | simulation | 73.9 | 7.6 | 64.6 | 85.8 | 102.0 | 13.2 | 90.1 | 123.0 | +28.1 | +38.1% |
| Shared Lane R3 | hardware | 99.7 | 27.5 | 68.0 | 144.0 | 122.2 | 14.5 | 104.0 | 142.8 | +22.5 | +22.6% |

### A3 — F2: Scheduling Feasibility and Event Counts

Scheduling feasibility reached 100% in all conditions with classified conflicts except Crossing simulation (99.5%) and Bottleneck hardware (79.4%). The latter had 20 unrecovered conflicts out of 97, compared with one out of 189 in Crossing simulation. Shared Lane had no classified conflicts, so feasibility is not applicable. Conflict-free itinerary rates and scheduling feasibility use different denominators: itineraries and classified conflict versions, respectively.

| Scenario | Platform | Itineraries | Triggering negotiation | Conflicts | Resolved | Recovered by replan | Unrecovered | Feasibility |
|---|---|---|---|---|---|---|---|---|
| Bottleneck | simulation | 81 | 9 | 4 | 4 | 0 | 0 | 100.0% |
| Bottleneck | hardware | 296 | 118 | 97 | 33 | 44 | 20 | 79.4% |
| Crossing | simulation | 672 | 372 | 189 | 183 | 5 | 1 | 99.5% |
| Crossing | hardware | 255 | 67 | 32 | 32 | 0 | 0 | 100.0% |
| Head-on | simulation | 44 | 8 | 4 | 4 | 0 | 0 | 100.0% |
| Head-on | hardware | 123 | 23 | 8 | 8 | 0 | 0 | 100.0% |
| Shared Lane | simulation | 86 | 0 | 0 | 0 | 0 | 0 | N/A |
| Shared Lane | hardware | 98 | 0 | 0 | 0 | 0 | 0 | N/A |

### A4 — F2: Scheduling Latency

Mean scheduling-update latency was 5.11 ms in simulation and 5.69 ms on hardware. All matched updates remained below the 2.85 s reference budget. The interval runs from itinerary registration to the first matched schedule update; it does not measure negotiation completion or robot waiting time.

| Platform | Itineraries with a matched update | Mean (ms) | SD | Min | Max | Above 2.85 s |
|---|---|---|---|---|---|---|
| simulation | 879 | 5.11 | 3.06 | 0.19 | 10.85 | 0 |
| hardware | 762 | 5.69 | 2.84 | 0.15 | 10.54 | 0 |

### A5 — F3: Negotiation Notices by Repeat

Negotiation notices were concentrated in a few repeats: Crossing simulation R1 accounted for 165 of 189, and Bottleneck hardware R2 for 44 of 97. No notices were recorded in Shared Lane. Notice totals equal classified conflict-version counts in A3 for this dataset. Em dashes identify repeats not retained for a condition, not zero notices.

| Scenario | Platform | R1 | R2 | R3 | R4 | R5 | Median | Total |
|---|---|---|---|---|---|---|---|---|
| Bottleneck | simulation | 1 | 1 | 2 | — | — | 1 | 4 |
| Bottleneck | hardware | 11 | 44 | 18 | 12 | 12 | 12 | 97 |
| Crossing | simulation | 165 | 1 | 20 | 1 | 2 | 2 | 189 |
| Crossing | hardware | 2 | 1 | 1 | 2 | 26 | 2 | 32 |
| Head-on | simulation | 2 | 2 | — | — | — | 2 | 4 |
| Head-on | hardware | 1 | 1 | 3 | 2 | 1 | 1 | 8 |
| Shared Lane | simulation | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| Shared Lane | hardware | 0 | 0 | 0 | 0 | 0 | 0 | 0 |

### A6 — F3: Negotiation Outcomes and Latency

Crossing simulation recorded 183 resolved negotiations out of 189 classified conflicts; all 32 classified conflicts in Crossing hardware were resolved. Bottleneck hardware recorded 64 search-failed outcomes, with a maximum conclusion latency of 24.454 s. Resolved-only latency does not capture these unsuccessful outcomes. Counts and extrema are conflict-level; reported means and SDs are unweighted across repeats containing the outcome.

| Scenario | Platform | Outcome | Count | Mean (s) | SD | Min | Max |
|---|---|---|---|---|---|---|---|
| Bottleneck | simulation | resolved | 4 | 0.039 | 0.002 | 0.038 | 0.043 |
| Bottleneck | hardware | resolved | 33 | 0.057 | 0.073 | 0.002 | 0.560 |
| Bottleneck | hardware | search failed | 64 | 6.777 | 5.174 | 0.056 | 24.454 |
| Crossing | simulation | resolved | 183 | 0.028 | 0.013 | 0.001 | 0.428 |
| Crossing | simulation | search failed | 6 | 2.001 | 0.000 | 2.001 | 2.002 |
| Crossing | hardware | resolved | 32 | 0.123 | 0.172 | 0.002 | 0.405 |
| Head-on | simulation | resolved | 4 | 0.108 | 0.012 | 0.012 | 0.221 |
| Head-on | hardware | resolved | 8 | 0.186 | 0.074 | 0.003 | 0.300 |

### A7 — F4: Throughput, Scaling and Utilisation

All N=3 tasks in retained repeats reached the RMF completed state. Throughput scaling ranged from 25.8% of ideal in Bottleneck hardware to 71.2% in Shared Lane hardware; Shared Lane led on both platforms. Utilisation measures commanded motion within the observation window, not independently verified physical movement.

Scaling is Th(3) / [3 × Th(1)], using a reference throughput constructed from separate N=1 route runs. That reference excludes travel between consecutive routes; including such travel would reduce Th(1) and increase the corresponding scaling ratio. The workload ceiling is a separate baseline-derived reference, not an independently established physical limit.

| Scenario | Platform | 4a completed | Th(1) /min | Th(3) /min | Scaling, % of ideal | Workload ceiling | U(1) routes alone | U(3) |
|---|---|---|---|---|---|---|---|---|
| Bottleneck | simulation | 9/9 | 1.480 | 1.544 | 34.8% | 73.1% | 98.9% | 54.4% |
| Bottleneck | hardware | 15/15 | 1.059 | 0.820 | 25.8% | 81.1% | 99.1% | 45.7% |
| Crossing | simulation | 15/15 | 1.044 | 1.094 | 34.9% | 93.7% | 99.5% | 48.9% |
| Crossing | hardware | 15/15 | 0.787 | 0.840 | 35.5% | 74.1% | 96.1% | 58.8% |
| Head-on | simulation | 6/6 | 1.235 | 1.486 | 40.1% | 68.2% | 99.5% | 78.5% |
| Head-on | hardware | 15/15 | 0.868 | 1.120 | 43.0% | 84.8% | 97.8% | 68.5% |
| Shared Lane | simulation | 15/15 | 0.877 | 1.600 | 60.9% | 92.6% | 99.4% | 65.1% |
| Shared Lane | hardware | 15/15 | 0.551 | 1.177 | 71.2% | 95.9% | 96.9% | 69.3% |

### A8 — F5: Execution Fidelity

Mean relative duration error increased from N=1 to N=3 in all eight scenario–platform conditions. The highest N=3 errors were recorded in Head-on simulation (136.6%) and Bottleneck hardware (348.9%). These results indicate substantial underestimation of task duration in the tested concurrent workloads. Hardware N=3 statistics include only 10–11 tasks with matched bid records per scenario. F5a is relative duration error; F5b is actual-minus-predicted finish-time offset.

| Scenario | Platform | 5a N=1 mean % | SD | Min | Max | 5a N=3 mean % | SD | Min | Max | 5b mean (s) | SD | Min | Max |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Bottleneck | simulation | 18.7 | 36.4 | -11.5 | 119.6 | 100.2 | 98.6 | 12.7 | 246.1 | 39.0 | 33.2 | 9.3 | 88.0 |
| Bottleneck | hardware | 66.7 | 37.8 | 11.0 | 131.5 | 348.9 | 233.9 | 87.7 | 796.9 | 123.2 | 78.8 | 34.8 | 273.9 |
| Crossing | simulation | 20.6 | 13.7 | 4.2 | 42.8 | 86.8 | 104.6 | 3.7 | 310.3 | 46.5 | 49.9 | 6.8 | 152.1 |
| Crossing | hardware | 61.9 | 76.0 | 14.0 | 313.0 | 196.8 | 155.3 | 31.3 | 517.7 | 99.6 | 74.4 | 20.3 | 253.4 |
| Head-on | simulation | 2.6 | 14.2 | -14.2 | 34.5 | 136.6 | 118.2 | -8.0 | 259.9 | 52.1 | 41.8 | -1.1 | 95.8 |
| Head-on | hardware | 76.7 | 32.7 | 19.1 | 125.3 | 216.1 | 138.2 | 26.2 | 374.3 | 86.9 | 45.9 | 18.2 | 136.1 |
| Shared Lane | simulation | 16.6 | 14.8 | -5.3 | 47.9 | 46.4 | 25.1 | 10.7 | 109.1 | 32.5 | 14.6 | 11.2 | 69.2 |
| Shared Lane | hardware | 86.5 | 42.7 | 19.2 | 191.9 | 113.8 | 46.3 | 61.3 | 210.7 | 73.8 | 29.0 | 40.7 | 135.3 |

### A9 — F6: Route-Level Stationary Time

Additional stationary time varied by route. The largest increases were Crossing R3 simulation (+42.8 s) and Bottleneck R3 hardware (+88.1 s). Three route–platform comparisons decreased, while two were unchanged. Values compare N=3 route means against their matched N=1 means; command-based stationary time does not establish why a robot stopped.

| Route | Platform | N=1 mean | SD | Min | Max | N=3 mean | SD | Min | Max | Δ stationary time (s) |
|---|---|---|---|---|---|---|---|---|---|---|
| Bottleneck R1 | simulation | 0.0 | 0.0 | 0.0 | 0.0 | 5.1 | 0.0 | 5.1 | 5.1 | +5.1 |
| Bottleneck R1 | hardware | 0.3 | 0.7 | 0.0 | 1.5 | 17.9 | 27.3 | 5.5 | 66.7 | +17.6 |
| Bottleneck R2 | simulation | 0.9 | 0.8 | 0.0 | 1.4 | 0.0 | 0.0 | 0.0 | 0.0 | -0.9 |
| Bottleneck R2 | hardware | 0.1 | 0.3 | 0.0 | 0.7 | 25.8 | 21.7 | 3.8 | 50.1 | +25.7 |
| Bottleneck R3 | simulation | 0.0 | 0.0 | 0.0 | 0.0 | 9.2 | 8.0 | 0.0 | 14.1 | +9.2 |
| Bottleneck R3 | hardware | 0.3 | 0.4 | 0.0 | 0.8 | 88.4 | 68.3 | 31.1 | 206.6 | +88.1 |
| Crossing R1 | simulation | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | +0.0 |
| Crossing R1 | hardware | 10.1 | 21.9 | 0.0 | 49.2 | 1.4 | 3.1 | 0.0 | 6.8 | -8.7 |
| Crossing R2 | simulation | 0.0 | 0.0 | 0.0 | 0.0 | 6.0 | 8.2 | 0.9 | 20.5 | +6.0 |
| Crossing R2 | hardware | 0.0 | 0.0 | 0.0 | 0.0 | 5.5 | 0.1 | 5.3 | 5.5 | +5.5 |
| Crossing R3 | simulation | 0.0 | 0.0 | 0.0 | 0.0 | 42.8 | 36.1 | 0.7 | 99.0 | +42.8 |
| Crossing R3 | hardware | 0.0 | 0.0 | 0.0 | 0.0 | 29.7 | 25.2 | 0.4 | 62.5 | +29.7 |
| Head-on R1 | simulation | 0.0 | 0.0 | 0.0 | 0.0 | 2.4 | 3.4 | 0.0 | 4.8 | +2.4 |
| Head-on R1 | hardware | 0.4 | 0.4 | 0.0 | 1.0 | 27.6 | 20.7 | 3.0 | 51.4 | +27.2 |
| Head-on R2 | simulation | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | +0.0 |
| Head-on R2 | hardware | 0.1 | 0.3 | 0.0 | 0.6 | 1.2 | 2.1 | 0.0 | 4.8 | +1.0 |
| Head-on R3 | simulation | 0.1 | 0.1 | 0.0 | 0.3 | 6.6 | 0.7 | 6.1 | 7.1 | +6.5 |
| Head-on R3 | hardware | 3.1 | 6.3 | 0.0 | 14.5 | 16.8 | 33.6 | 0.0 | 76.7 | +13.7 |
| Shared Lane R1 | simulation | 0.0 | 0.0 | 0.0 | 0.0 | 0.1 | 0.3 | 0.0 | 0.6 | +0.1 |
| Shared Lane R1 | hardware | 8.2 | 18.1 | 0.0 | 40.5 | 0.0 | 0.0 | 0.0 | 0.0 | -8.2 |
| Shared Lane R2 | simulation | 0.2 | 0.2 | 0.0 | 0.4 | 22.3 | 5.3 | 16.1 | 30.3 | +22.1 |
| Shared Lane R2 | hardware | 0.1 | 0.2 | 0.0 | 0.5 | 27.4 | 10.1 | 16.8 | 43.6 | +27.3 |
| Shared Lane R3 | simulation | 0.0 | 0.0 | 0.0 | 0.0 | 20.4 | 4.2 | 16.5 | 25.4 | +20.4 |
| Shared Lane R3 | hardware | 0.3 | 0.4 | 0.0 | 0.8 | 30.8 | 0.6 | 30.1 | 31.7 | +30.5 |

### A10 — F6: Waiting Episode Statistics

At the 0.3 s episode floor, the longest mean qualifying episodes occurred in Crossing simulation (15.82 s) and Bottleneck hardware (16.48 s). Increasing the floor to 1.0 s changes both episode counts and duration summaries. Episode counts are pooled across retained repeats, whereas mean duration and SD are calculated across per-repeat means rather than treating individual episodes as independent observations.

| Scenario | Platform | Episode floor | Episodes | Mean duration (s) | SD across repeats |
|---|---|---|---|---|---|
| Bottleneck | simulation | 0.3 s | 9 | 4.54 | 1.86 |
| Bottleneck | simulation | 1.0 s | 8 | 5.01 | 2.12 |
| Bottleneck | hardware | 0.3 s | 46 | 16.48 | 11.53 |
| Bottleneck | hardware | 1.0 s | 40 | 18.11 | 10.47 |
| Crossing | simulation | 0.3 s | 16 | 15.82 | 10.69 |
| Crossing | simulation | 1.0 s | 11 | 22.56 | 8.58 |
| Crossing | hardware | 0.3 s | 19 | 9.15 | 5.77 |
| Crossing | hardware | 1.0 s | 15 | 12.09 | 8.64 |
| Head-on | simulation | 0.3 s | 3 | 5.99 | 0.09 |
| Head-on | simulation | 1.0 s | 3 | 5.99 | 0.09 |
| Head-on | hardware | 0.3 s | 19 | 11.87 | 8.98 |
| Head-on | hardware | 1.0 s | 13 | 13.90 | 9.59 |
| Shared Lane | simulation | 0.3 s | 20 | 11.00 | 2.43 |
| Shared Lane | simulation | 1.0 s | 15 | 14.22 | 1.24 |
| Shared Lane | hardware | 0.3 s | 34 | 9.40 | 2.86 |
| Shared Lane | hardware | 1.0 s | 24 | 13.16 | 3.72 |

### A11 — F7: Pose-Based Separation and Events

RMF-reported separation fell below the model-derived 0.076 m reference in seven retained repeats, including four on hardware. At 0.356 m, 12 pose-based threshold events were recorded across both platforms. These distances are between RMF-reported reference points, not verified physical clearances; waypoint merging can yield 0.000 m reported separation without physical contact.

| Scenario | Platform | 7a min per repeat | Median | Repeats below 0.076 m | Threshold | 7b events | Samples | Affected repeats |
|---|---|---|---|---|---|---|---|---|
| Bottleneck | simulation | 1.111, 1.202, 0.937 | 1.111 | 0 | 0.356 m | 0 | 0 | 0/3 |
| Bottleneck | hardware | 0.131, 0.000, 0.000, 0.000, 0.408 | 0.000 | 3 | 0.356 m | 5 | 2700 | 4/5 |
| Crossing | simulation | 0.000, 0.000, 2.640, 0.666, 0.000 | 0.000 | 3 | 0.356 m | 3 | 199 | 3/5 |
| Crossing | hardware | 2.982, 0.000, 0.376, 0.925, 2.412 | 0.925 | 1 | 0.356 m | 1 | 817 | 1/5 |
| Head-on | simulation | 0.508, 0.120 | 0.314 | 0 | 0.356 m | 3 | 56 | 1/2 |
| Head-on | hardware | 1.661, 1.647, 1.146, 0.918, 1.545 | 1.545 | 0 | 0.356 m | 0 | 0 | 0/5 |
| Shared Lane | simulation | 2.455, 1.934, 2.274, 2.001, 1.759 | 2.001 | 0 | 0.356 m | 0 | 0 | 0/5 |
| Shared Lane | hardware | 1.719, 1.693, 2.045, 1.896, 1.716 | 1.719 | 0 | 0.356 m | 0 | 0 | 0/5 |

### A12 — F7: Laser Separation and Its Validation

LiDAR-based separation coverage ranged from 23.3% to 78.0% across conditions, limiting conclusions about periods without usable estimates. The table reports per-repeat minimum estimates and threshold observations. Simulation validation is summarised separately below; hardware has no independent separation ground truth. Contact-suspected flags do not establish physical collisions.

| Scenario | Platform | 7c min per repeat | Median | Coverage | Instants < 0.356 m | Episodes < 0.356 m | Pair-repeats | Contact suspected |
|---|---|---|---|---|---|---|---|---|
| Bottleneck | simulation | 0.719, 0.732, 0.731 | 0.731 | 24.1% | 0 | 0 | 9 | 0/3 |
| Bottleneck | hardware | 0.197, 0.189, 0.215, 0.181, 0.365 | 0.197 | 70.8% | 1307 | 13 | 15 | 0/5 |
| Crossing | simulation | 0.371, 0.293, 0.972, 0.358, 0.278 | 0.358 | 65.4% | 53 | 2 | 15 | 0/5 |
| Crossing | hardware | 0.533, 0.181, 0.358, 0.309, 0.361 | 0.358 | 78.0% | 532 | 12 | 15 | 0/5 |
| Head-on | simulation | 0.225, 0.167 | 0.196 | 36.7% | 92 | 3 | 6 | 0/2 |
| Head-on | hardware | 0.824, 0.663, 0.185, 0.437, 0.755 | 0.663 | 61.9% | 13 | 1 | 15 | 0/5 |
| Shared Lane | simulation | 1.084, 0.462, 0.750, 0.307, 0.852 | 0.750 | 23.3% | 7 | 1 | 15 | 0/5 |
| Shared Lane | hardware | 0.547, 0.651, 0.219, 1.012, 0.185 | 0.547 | 63.8% | 31 | 3 | 15 | 0/5 |

Simulation validation: Of 564 ground-truth close instants (<0.628 m), 561 had an attributable laser match (99.5%). At the separate 0.356 m classification threshold, TP = 131, FP = 21 and FN = 1 (precision 86.2%; recall 99.2%). Unmatched true-close instants count as false negatives; these classifications are not confirmed collisions. The two thresholds use different denominators.

| Scenario | Close instants, true separation < 0.628 m | With an attributable match | TP | FP | FN |
|---|---|---|---|---|---|
| Bottleneck | 0 | 0 | 0 | 0 | 0 |
| Crossing | 310 | 308 | 47 | 6 | 0 |
| Head-on | 202 | 201 | 80 | 12 | 1 |
| Shared Lane | 52 | 52 | 4 | 3 | 0 |
| **All** | **564** | **561 (99.5%)** | **131** | **21** | **1** |

### A13 — F8: Planning Growth and Throughput Scaling

Mean planning latency increased from N=1 to N=3 by 90.6% in simulation and 13.9% on hardware. First-bid comparisons showed larger increases (+156.3% and +70.9%, respectively). Hardware first-bid estimates require care because missing records are concentrated at batch startup; the contributing sample count should be reported alongside these estimates. Throughput scaling varied from 25.8% to 71.2% of ideal across the tested conditions. Only N=1 and N=3 were evaluated.

| Platform | Set | P(3) mean (ms) | Median | P(1) mean (ms) | Median | G mean | G median |
|---|---|---|---|---|---|---|---|
| simulation | all bids | 2.27 | 1.97 | 1.19 | 1.15 | +90.6% | +70.3% |
| simulation | first bid per batch | 3.06 | 3.37 | 1.19 | 1.15 | +156.3% | +192.0% |
| hardware | all bids | 1.61 | 1.58 | 1.41 | 1.25 | +13.9% | +26.9% |
| hardware | first bid per batch | 2.42 | 1.73 | 1.41 | 1.25 | +70.9% | +38.5% |

| Scenario | Platform | P(3) mean (ms) | P(1) mean | G mean | Throughput scaling | Workload ceiling |
|---|---|---|---|---|---|---|
| Bottleneck | simulation | 1.39 | 1.12 | +24.4% | 34.8% | 73.1% |
| Crossing | simulation | 2.20 | 1.03 | +114.1% | 34.9% | 93.7% |
| Head-on | simulation | 1.76 | 1.23 | +43.2% | 40.1% | 68.2% |
| Shared Lane | simulation | 3.07 | 1.39 | +121.9% | 60.9% | 92.6% |
| Bottleneck | hardware | 1.32 | 1.02 | +28.9% | 25.8% | 81.1% |
| Crossing | hardware | 1.47 | 1.23 | +20.0% | 35.5% | 74.1% |
| Head-on | hardware | 1.28 | 1.61 | -20.6% | 43.0% | 84.8% |
| Shared Lane | hardware | 2.37 | 1.80 | +31.6% | 71.2% | 95.9% |

### A14 — Cross-Feature Route-Level Comparison

Execution overhead and additional stationary time did not rise uniformly across routes. Crossing R3 simulation combined +92.7 s execution overhead with +42.8 s stationary time, while Head-on R1 simulation showed +68.1 s execution overhead but only +2.4 s stationary time. Bottleneck R3 hardware combined +138.9 s execution overhead, +88.1 s stationary time and +411 percentage points of duration-error increase. Shared Lane had no classified conflicts despite stationary time on several routes.

Execution and stationary values below are N=3 route means; duration-error changes compare N=3 with matched N=1 in percentage points. Conflicts per repeat are scenario-level values repeated across routes for context, not independent route-specific counts.

| Route | Platform | Execution (s) | Stationary (s) | Δ duration error (pp) | Conflicts per repeat |
|---|---|---|---|---|---|
| Bottleneck R1 | simulation | 49.0 | 5.1 | +42 | 1.3 |
| Bottleneck R1 | hardware | 124.6 | 17.9 | +254 | 19.4 |
| Bottleneck R2 | simulation | 111.4 | 0.0 | +156 | 1.3 |
| Bottleneck R2 | hardware | 96.7 | 25.8 | +153 | 19.4 |
| Bottleneck R3 | simulation | 44.1 | 9.2 | +24 | 1.3 |
| Bottleneck R3 | hardware | 208.7 | 88.4 | +411 | 19.4 |
| Crossing R1 | simulation | 51.1 | 0.0 | +0 | 37.8 |
| Crossing R1 | hardware | 88.7 | 1.4 | — | 6.4 |
| Crossing R2 | simulation | 63.1 | 6.0 | +5 | 37.8 |
| Crossing R2 | hardware | 81.2 | 5.5 | +31 | 6.4 |
| Crossing R3 | simulation | 154.1 | 42.8 | +194 | 37.8 |
| Crossing R3 | hardware | 203.6 | 29.7 | +292 | 6.4 |
| Head-on R1 | simulation | 100.9 | 2.4 | +195 | 2.0 |
| Head-on R1 | hardware | 137.7 | 27.6 | +269 | 1.6 |
| Head-on R2 | simulation | 112.4 | 0.0 | +204 | 2.0 |
| Head-on R2 | hardware | 143.7 | 1.2 | +227 | 1.6 |
| Head-on R3 | simulation | 73.9 | 6.6 | +4 | 2.0 |
| Head-on R3 | hardware | 96.6 | 16.8 | +26 | 1.6 |
| Shared Lane R1 | simulation | 78.1 | 0.1 | +19 | 0.0 |
| Shared Lane R1 | hardware | 112.7 | 0.0 | -35 | 0.0 |
| Shared Lane R2 | simulation | 80.8 | 22.3 | +24 | 0.0 |
| Shared Lane R2 | hardware | 142.2 | 27.4 | +42 | 0.0 |
| Shared Lane R3 | simulation | 102.0 | 20.4 | +46 | 0.0 |
| Shared Lane R3 | hardware | 122.2 | 30.8 | +33 | 0.0 |

### A15 — Simulation Localisation and Ground-Truth Arrival

The simulation occupancy map is a 2D grid generated from a single horizontal scan plane, so differences remain between the mapped environment and the geometry observed by the robot's LiDAR. Their contribution to the pose discrepancies reported below was not independently quantified. Across 73 retained simulation repeats, the mean deviation between RMF-reported poses and Gazebo ground truth was 0.588 m, with peak errors exceeding 1.0 m in 54 of 103 robot-tasks.

Ground-truth arrival was evaluated separately using a 1.0 m destination tolerance. All 58 retained N=1 repeats satisfied this criterion. Among N=3 repeats, the criterion left three retained for Bottleneck and two for Head-on, against five each for Crossing and Shared Lane.

These findings highlight the limitations of relying solely on RMF-reported task completion and the importance of ground-truth validation when evaluating navigation performance in simulation.
