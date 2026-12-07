

## `ExecutionInterface::isCommandTimedOut()`

<a id="iscommandtimedout-pseudocode"></a>

[contract:execution-watchdog](../../../EECE555x_Project_Diagrams/equations_reference/11_execution_interface/01_joint_level_control.md#contract:execution-watchdog) · [`exe` · proposed watchdog beside command forwarding](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-iscommandtimedout) · [`ExecutionInterface::isCommandTimedOut()`](../src/execution_interface.cpp#L233) · Exact · live execution relay.

Expire a forwarded command on clock rewind or when elapsed time on the selected clock exceeds the finite positive timeout.

## `ExecutionInterface::onWatchdog()`

<a id="onwatchdog-pseudocode"></a>

[contract:execution-watchdog](../../../EECE555x_Project_Diagrams/equations_reference/11_execution_interface/01_joint_level_control.md#contract:execution-watchdog) · [`exe` · proposed watchdog beside command forwarding](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-onwatchdog) · [`ExecutionInterface::onWatchdog()`](../src/execution_interface.cpp#L249) · Exact · live execution relay.

If already zeroed or still within the timeout, return. Otherwise publish damped-limp gains and zero effort, then latch the one-shot action.

## `ExecutionInterface::publishJointGains()`

<a id="publishjointgains-pseudocode"></a>

[contract:execution-effort-relay](../../../EECE555x_Project_Diagrams/equations_reference/11_execution_interface/01_joint_level_control.md#contract:execution-effort-relay) · [`exe` · proposed custom effort/velocity relay beside `pack`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-publishjointgains) · [`ExecutionInterface::publishJointGains()`](../src/execution_interface.cpp#L138) · Exact · live custom relay.

Publish the supplied rate vector with twelve zero proportional gains and twelve copies of the configured derivative gain.

## `ExecutionInterface::onWBCCommand()`

<a id="onwbccommand-pseudocode"></a>

[contract:execution-effort-relay](../../../EECE555x_Project_Diagrams/equations_reference/11_execution_interface/01_joint_level_control.md#contract:execution-effort-relay) · [`exe` · proposed custom effort/velocity relay beside `pack`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-onwbccommand) · [`ExecutionInterface::onWBCCommand()`](../src/execution_interface.cpp#L187) · Exact · live custom relay.

Read effort and joint-rate references from one fixed-length JointEffortCommand. Reject if either contains a nonfinite value. Publish gains, matching velocity and effort, then refresh the watchdog.
