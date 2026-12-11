# System Under Test

## 1. System Overview

The benchmark evaluates an Open-RMF-coordinated TurtleBot3 fleet in Gazebo simulation and on physical hardware, using N=1 baseline and N=3 concurrent-task configurations. Both platforms use ROS 2 Nav2, a custom fleet adapter, the same fleet profile, and a navigation graph with 9 waypoints and 18 directed lanes.

Scenario routes, initial robot placements, and lane closures are defined in [SCENARIO_DESIGN.md](SCENARIO_DESIGN.md).

## 2. Experimental Configuration

| Parameter | Configuration |
|---|---|
| Platforms | Gazebo simulation; physical TurtleBot3 fleet |
| Fleet sizes | N=1 (baseline); N=3 (concurrent workload) |
| Scenarios | Bottleneck, Crossing, Head-on, Shared Lane |
| Navigation graph | 9 waypoints; 18 directed lanes |
| RMF footprint / vicinity radius | 0.178 m / 0.450 m |
| Nav2 local controller | `dwb_core::DWBLocalPlanner` |
| Hardware command limits (observed) | Linear: 0.220 m/s; angular: 1.000 rad/s |
| `/scan` frequency (observed) | Simulation: 9.78–10.00 Hz; hardware: 8.99–11.38 Hz |
| `/fleet_states` frequency (observed) | Simulation: 9.89–10.00 Hz; hardware: 9.87–10.00 Hz |
| Task bid window | N=3: 5.0 s; N=1: 2.0 s |
| Waypoint merge radius | 0.25 m on both platforms |
| Simulation static map | 2D occupancy grid; 0.05 m resolution |

The simulation N=3 real-time factor ranged from 0.979 to 1.000 across the 15 retained repeats (mean 0.998).

Both platforms use `max_merge_waypoint_distance = 0.25 m`, matching the configured Nav2 goal tolerance rather than the RMF default of 0.001 m. This setting can cause robot poses near a waypoint to be reported at that waypoint, affecting the interpretation of RMF-based position measurements.

## 3. Navigation and Task Execution

Nav2 executes navigation goals, while the custom fleet adapter handles communication with Open-RMF, reports robot states, and forwards navigation commands. Following navigation failures, the adapter can request replanning and retry failed goals without a predefined retry limit.

Each N=3 repeat submits three tasks with robots initially placed at their predefined route starts. The retained workload assigns one task to each robot. Task auctions are processed sequentially, with dispatch queueing measured separately from task execution time.

The benchmark evaluates task dispatch, traffic coordination, and concurrent route execution under predefined workloads. Unconstrained task allocation and load balancing are outside its scope.

## 4. Dataset and Measurement

| Condition | Simulation | Hardware |
|---|---|---|
| N=3 repeats | 15 (Bottleneck: 3; Crossing: 5; Head-on: 2; Shared Lane: 5) | 20 (5 per scenario) |
| N=1 repeats | 58 (Bottleneck R2: 3; all other routes: 5) | 60 (5 per route) |
| Total retained repeats | 73 | 80 |

The dataset contains 153 retained repeats, comprising 103 simulation and 120 hardware robot-tasks. Each N=3 repeat contributes three robot-tasks, which are not statistically independent.

Retained repeats must satisfy recording-validity checks and the applicable execution criteria. In simulation, Gazebo ground truth is used to verify that each robot reaches within 1.0 m of its destination during the task window. N=3 repeats must also have all three tasks reported as completed by RMF. These criteria resulted in uneven N=3 simulation repeat counts, as detailed in [APPENDIX.md](APPENDIX.md), Section A15.

The recordings include task events, robot states, navigation signals, and traffic-coordination events. Feature-specific metrics are derived during post-processing.

Hardware planning-latency statistics are based on 43 of 60 N=3 task bids with matched records. The remaining 17 were not recorded because the recorder had not yet subscribed when the first bid notice was published, as detailed in Appendix A1.

Completion statistics apply only to retained repeats and do not represent success rates across all collection attempts. Gazebo ground-truth poses are available for simulation validation; no independent position reference is available for the physical robots.

## 5. Evaluation Limits

- **Task allocation:** Fixed initial placements and predefined routes favour the intended robot–task assignments. Allocation optimality and load balancing are not evaluated.
- **Fleet size:** Only N=1 and N=3 configurations are tested. Scalability beyond three robots is not established.
- **Simulation localisation:** The simulation navigates on a 2D occupancy map generated from a single horizontal scan plane. Differences between the mapped environment and the robot's sensor observations may affect localisation, but their contribution to the measured pose discrepancies was not independently quantified. Across retained simulation runs, the mean deviation between RMF-reported poses and Gazebo ground truth was 0.588 m per robot-task. These discrepancies limit the reliability of pose-based measurements.
- **Ground-truth arrival:** Simulation repeats are screened using a 1.0 m destination-distance criterion. The criterion left three retained N=3 repeats for Bottleneck and two for Head-on. Pose-estimation accuracy during navigation is not guaranteed by this arrival check.
- **Hardware validation:** RMF-reported task completion cannot independently confirm physical arrival without an external position reference.
- **Timing and data coverage:** Dispatch queueing is reported separately from execution duration. The N=1 and N=3 bid windows differ, and missing hardware bid records limit bid-dependent metrics.

Metric definitions and measurement rules are provided in [METRIC_DESIGN.md](METRIC_DESIGN.md). Benchmark results are reported in [RESULTS.md](RESULTS.md), with detailed statistics in [APPENDIX.md](APPENDIX.md).