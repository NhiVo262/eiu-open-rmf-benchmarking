# Benchmark Results — Open-RMF Multi-Robot Coordination

## 1. Evaluation Dataset

The benchmark includes 153 retained repeats and 223 robot-tasks across simulation and hardware. Hardware comprises five repeats for each of the four N=3 scenarios and 12 matched N=1 routes. Simulation includes 15 N=3 repeats (Bottleneck: 3; Crossing: 5; Head-on: 2; Shared Lane: 5) and 58 N=1 repeats.

The uneven simulation repeat counts result from the ground-truth arrival screening described in [APPENDIX.md](APPENDIX.md), Section A15. Results are descriptive and apply only to the retained dataset. Robot-tasks within the same N=3 repeat are not independent observations. Metric definitions and detailed statistics are provided in [METRIC_DESIGN.md](METRIC_DESIGN.md) and [APPENDIX.md](APPENDIX.md).

## 2. F1 — Task Planning and Execution

All 223 retained robot-tasks were dispatched and reported completed by RMF (103 in simulation and 120 on hardware). Mean N=3 planning latency was 2.27 ms in simulation and 1.61 ms on hardware. All 45 simulation bids were matched, compared with 43 of 60 hardware bids. The 17 missing hardware records resulted from recorder subscription timing and did not affect task dispatch or completion.

**Execution duration relative to matched N=1 baselines**

| Scenario | Simulation: N=1 → N=3 (s) | Added (%) | Hardware: N=1 → N=3 (s) | Added (%) |
|---|---|---|---|---|
| Bottleneck | 40.6 → 68.2 | +68.1 | 56.6 → 143.3 | +153.1 |
| Crossing | 57.5 → 89.4 | +55.6 | 76.2 → 124.5 | +63.4 |
| Head-on | 48.6 → 95.7 | +96.9 | 69.1 → 126.0 | +82.3 |
| Shared Lane | 68.4 → 87.0 | +27.1 | 108.9 → 125.7 | +15.4 |

Mean execution duration increased under N=3 in all eight scenario–platform conditions, although the increase varied considerably by workload. Head-on had the greatest relative overhead in simulation (+96.9%), while Bottleneck had the greatest on hardware (+153.1%). Shared Lane showed the smallest increase on both platforms.

At the route level, execution duration increased in 22 of 24 comparisons. The exceptions were hardware Crossing R1 (−14.1 s) and Shared Lane R1 (−0.9 s), both affected by longer N=1 baseline durations. Execution duration excludes dispatcher queueing, and completion statistics apply only to retained repeats.

## 3. F2 — Traffic Scheduling

| Scenario | Platform | Conflict-free itineraries (%) | Resolved / Replanned / Unrecovered conflicts | Schedule feasibility (%) |
|---|---|---|---|---|
| Bottleneck | Simulation | 88.9 | 4 / 0 / 0 | 100.0 |
| Bottleneck | Hardware | 60.1 | 33 / 44 / 20 | 79.4 |
| Crossing | Simulation | 44.6 | 183 / 5 / 1 | 99.5 |
| Crossing | Hardware | 73.7 | 32 / 0 / 0 | 100.0 |
| Head-on | Simulation | 81.8 | 4 / 0 / 0 | 100.0 |
| Head-on | Hardware | 81.3 | 8 / 0 / 0 | 100.0 |
| Shared Lane | Simulation | 100.0 | 0 / 0 / 0 | N/A |
| Shared Lane | Hardware | 100.0 | 0 / 0 / 0 | N/A |

Scheduling feasibility remained high in most conditions, but the distribution of conflict outcomes differed across workloads and platforms. Bottleneck hardware had 20 unrecovered conflicts out of 97 (79.4% feasibility), whereas Crossing simulation had only one unrecovered conflict out of 189 (99.5% feasibility).

Crossing simulation also had the lowest conflict-free itinerary rate (44.6%), despite its high scheduling feasibility. This distinction shows why conflict occurrence and conflict recovery should be evaluated separately. Shared Lane produced no classified conflicts on either platform.

Mean scheduling-update latency was 5.11 ms in simulation and 5.69 ms on hardware. These measurements capture itinerary-update latency rather than the complete duration of negotiation or robot waiting. Unrecovered conflict classifications do not necessarily indicate unsuccessful task completion.

## 4. F3 — Traffic Negotiation

| Scenario | Platform | Median notices / repeat | Resolved | Refused | Search failed |
|---|---|---|---|---|---|
| Bottleneck | Simulation | 1 | 4 | 0 | 0 |
| Bottleneck | Hardware | 12 | 33 | 0 | 64 |
| Crossing | Simulation | 2 | 183 | 0 | 6 |
| Crossing | Hardware | 2 | 32 | 0 | 0 |
| Head-on | Simulation | 2 | 4 | 0 | 0 |
| Head-on | Hardware | 1 | 8 | 0 | 0 |
| Shared Lane | Simulation | 0 | 0 | 0 | 0 |
| Shared Lane | Hardware | 0 | 0 | 0 | 0 |

Negotiation activity and outcomes differed substantially across workloads. Crossing simulation recorded 189 notices, with 165 occurring in a single repeat. Bottleneck hardware recorded 97 notices, including 64 search-failed outcomes, while Shared Lane had no negotiation activity on either platform.

Reported aggregate resolution times averaged 0.042 s in simulation (191 resolved outcomes) and 0.062 s on hardware (73 resolved outcomes). All resolved negotiations completed within the 15 s timeout. However, resolved-only latency does not capture the cost of unsuccessful negotiations, particularly the search failures observed in Bottleneck hardware.

## 5. F4 — Fleet Throughput and Utilisation

| Scenario | Platform | Batch throughput N=3 (tasks/min) | Scaling vs ideal 3× (%) | Workload ceiling (%) | Utilisation N=3 (%) |
|---|---|---|---|---|---|
| Bottleneck | Simulation | 1.544 | 34.8 | 73.1 | 54.4 |
| Bottleneck | Hardware | 0.820 | 25.8 | 81.1 | 45.7 |
| Crossing | Simulation | 1.094 | 34.9 | 93.7 | 48.9 |
| Crossing | Hardware | 0.840 | 35.5 | 74.1 | 58.8 |
| Head-on | Simulation | 1.486 | 40.1 | 68.2 | 78.5 |
| Head-on | Hardware | 1.120 | 43.0 | 84.8 | 68.5 |
| Shared Lane | Simulation | 1.600 | 60.9 | 92.6 | 65.1 |
| Shared Lane | Hardware | 1.177 | 71.2 | 95.9 | 69.3 |

Shared Lane achieved the highest throughput scaling on both platforms (60.9% in simulation and 71.2% on hardware), while Bottleneck had the lowest scaling (34.8% and 25.8%). Bottleneck hardware also had the lowest N=3 utilisation (45.7%).

Throughput scaling compares observed N=3 performance with an ideal threefold increase over the matched N=1 throughput reference. The workload ceiling is calculated separately from baseline route durations and should not be interpreted as an independently measured physical capacity limit.

Utilisation represents the proportion of time with commanded robot motion. It provides an indication of movement activity during concurrent execution but does not distinguish traffic-related waiting from navigation or other stationary periods.

## 6. F5 — Execution Fidelity

**Mean relative duration prediction error (%)**

| Scenario | Simulation N=1 | Simulation N=3 | Hardware N=1 | Hardware N=3 |
|---|---|---|---|---|
| Bottleneck | +18.7 | +100.2 | +66.7 | +348.9 |
| Crossing | +20.6 | +86.8 | +61.9 | +196.8 |
| Head-on | +2.6 | +136.6 | +76.7 | +216.1 |
| Shared Lane | +16.6 | +46.4 | +86.5 | +113.8 |

Mean relative duration prediction error increased from N=1 to N=3 in every scenario on both platforms. The largest N=3 errors occurred in Head-on simulation (+136.6%) and Bottleneck hardware (+348.9%), indicating that the winning bid estimates were less representative of actual execution times under the evaluated concurrent workloads.

Hardware also showed higher mean N=1 errors than simulation in all four scenarios. N=3 results include 6–15 robot-tasks per simulation condition and 10–11 matched bids per hardware condition. The missing hardware bid records limit the completeness of these comparisons. Finish-time offset statistics are reported in [APPENDIX.md](APPENDIX.md), Section A8.

## 7. F6 — Stationary Time

**Additional stationary time: N=3 minus matched N=1 mean (s/robot-task)**

| Scenario | Simulation | Hardware |
|---|---|---|
| Bottleneck | +4.6 | +43.8 |
| Crossing | +16.3 | +8.8 |
| Head-on | +3.0 | +14.0 |
| Shared Lane | +14.2 | +16.6 |

Additional stationary time was observed in every scenario, but its distribution differed between platforms. Crossing had the largest increase in simulation (+16.3 s), whereas Bottleneck had the largest on hardware (+43.8 s).

Stationary-time increases did not consistently follow execution-time overhead. For example, Head-on simulation had the greatest relative execution overhead (+96.9%) despite the smallest additional stationary time (+3.0 s). This indicates that command-based stationary time alone does not account for all observed execution delays.

The measurements do not establish whether stationary periods resulted from traffic coordination, navigation behaviour, or other factors.

## 8. F7 — Inter-Robot Separation

F7a and F7b measure separation between RMF-reported robot poses, whereas F7c estimates LiDAR-based separation from `/scan`. Independent position validation is available in simulation through Gazebo ground truth, but not on hardware.

| Scenario | Platform | F7a minimum range across repeats (m) | Pose-based threshold events (below 0.356 m) | F7c minimum range (m) |
|---|---|---|---|---|
| Bottleneck | Simulation | 0.937–1.202 | 0 | 0.719–0.732 |
| Bottleneck | Hardware | 0.000–0.408 | 5 | 0.181–0.365 |
| Crossing | Simulation | 0.000–2.640 | 3 | 0.278–0.972 |
| Crossing | Hardware | 0.000–2.982 | 1 | 0.181–0.533 |
| Head-on | Simulation | 0.120–0.508 | 3 | 0.167–0.225 |
| Head-on | Hardware | 0.918–1.661 | 0 | 0.185–0.824 |
| Shared Lane | Simulation | 1.759–2.455 | 0 | 0.307–1.084 |
| Shared Lane | Hardware | 1.693–2.045 | 0 | 0.185–1.012 |

Twelve pose-based threshold events were recorded across both platforms. Some RMF-reported minimum separations reached 0.000 m, particularly in Crossing simulation and Bottleneck hardware. These values require cautious interpretation because waypoint merging and localisation discrepancies can affect reported robot positions.

In simulation, F7c achieved 86.2% precision (131 TP, 21 FP) and 99.2% recall (1 FN) at the 0.356 m classification threshold. Attribution coverage was 99.5% (561/564) using the separate 0.628 m distance gate. These statistics use different reference sets and do not establish clearance during intervals without valid LiDAR estimates.

Across retained simulation repeats, RMF-reported poses differed from Gazebo ground truth by a mean of 0.588 m per robot-task ([APPENDIX.md](APPENDIX.md), Section A15). Reported pose separation must therefore not be treated as an independently verified physical distance. Hardware separation estimates remain unvalidated against an external position reference.

## 9. F8 — Fleet-Size Comparison

| Platform | N=1 mean planning latency (ms) | N=3 mean (ms) | Growth (%) | N=3 throughput scaling range (% of ideal) |
|---|---|---|---|---|
| Simulation | 1.19 | 2.27 | +90.6 | 34.8–60.9 |
| Hardware | 1.41 | 1.61 | +13.9 | 25.8–71.2 |

Mean planning latency increased from 1.19 to 2.27 ms in simulation (+90.6%) and from 1.41 to 1.61 ms on hardware (+13.9%). Although relative growth differed, observed planning latency remained in the millisecond range on both platforms.

Hardware achieved higher throughput scaling in Crossing, Head-on and Shared Lane, while simulation performed better in Bottleneck. These differences indicate workload-dependent behaviour rather than a consistent advantage for either platform.

Planning comparisons on hardware are limited by incomplete bid recording. Only N=1 and N=3 were evaluated, so the results do not establish scaling behaviour at larger fleet sizes.

## 10. Cross-Feature Findings

**Workload-dependent performance.** Bottleneck was the most demanding hardware workload across several measures, combining the greatest execution overhead (+153.1%), additional stationary time (+43.8 s), and the lowest scheduling feasibility (79.4%). In simulation, these effects were distributed across different scenarios: Head-on had the greatest execution overhead (+96.9%), while Crossing had the greatest added stationary time (+16.3 s) and the only unrecovered classified conflict.

**Route-level variation.** Scenario averages conceal substantial differences between routes. In Crossing, execution-time changes ranged from +0.7 to +92.7 s in simulation and from −14.1 to +142.1 s on hardware. This variation demonstrates the importance of evaluating individual routes alongside scenario-level results.

**Stationary time and traffic conflicts.** Shared Lane recorded no classified conflicts on either platform, yet additional stationary time remained measurable (+14.2 s in simulation and +16.6 s on hardware). Conversely, some routes showed substantial execution overhead with relatively little added stationary time. Neither negotiation counts nor stationary duration alone fully characterises execution performance.

**Platform differences and measurement validity.** Simulation and hardware differed in execution overhead, negotiation outcomes, duration prediction errors, and planning growth. Their causes were not isolated. Simulation results are additionally conditioned on ground-truth arrival screening, while hardware lacks independent position validation.

## 11. Interpretation Scope

The findings describe performance under predefined routes, fixed initial placements, and one task per robot. All hardware conditions contain five retained repeats, while simulation N=3 contains three Bottleneck and two Head-on repeats. These unequal sample sizes limit direct comparisons between some scenario–platform conditions.

The benchmark uses `max_merge_waypoint_distance = 0.25 m` on both platforms. RMF-reported positions and task-completion states must be interpreted separately from physical position validation, particularly when assessing inter-robot separation.

All completion figures refer to retained repeats, not all collection attempts. No statistical significance or causal attribution is claimed, and N=3 robot-tasks within one repeat are dependent observations. Hardware bid-recording gaps affect planning and prediction metrics, while independent ground-truth validation is limited to simulation.

Further details are provided in [SYSTEM_UNDER_TEST.md](SYSTEM_UNDER_TEST.md), [SCENARIO_DESIGN.md](SCENARIO_DESIGN.md), [METRIC_DESIGN.md](METRIC_DESIGN.md), and [APPENDIX.md](APPENDIX.md), particularly Section A15 for simulation localisation and ground-truth arrival.
