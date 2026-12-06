

## `ExecutionInterface::isCommandTimedOut()`

<a id="iscommandtimedout-pseudocode"></a>

[contract:execution-watchdog](../../../EECE555x_Project_Diagrams/equations_reference/11_execution_interface/01_joint_level_control.md#contract:execution-watchdog) · [`exe` · proposed watchdog beside command forwarding](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-iscommandtimedout) · [`ExecutionInterface::isCommandTimedOut()`](../src/execution_interface.cpp#L233) · Exact · live execution relay.

Compare elapsed time on the selected clock to the configured timeout using strict greater-than.

## `ExecutionInterface::onWatchdog()`

<a id="onwatchdog-pseudocode"></a>

[contract:execution-watchdog](../../../EECE555x_Project_Diagrams/equations_reference/11_execution_interface/01_joint_level_control.md#contract:execution-watchdog) · [`exe` · proposed watchdog beside command forwarding](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-onwatchdog) · [`ExecutionInterface::onWatchdog()`](../src/execution_interface.cpp#L249) · Exact · live execution relay.

If already zeroed or still within the timeout, return. Otherwise publish damped-limp gains and zero effort, then latch the one-shot action.

## `ExecutionInterface::onVelocityReference()`

<a id="onvelocityreference-pseudocode"></a>

[contract:execution-effort-relay](../../../EECE555x_Project_Diagrams/equations_reference/11_execution_interface/01_joint_level_control.md#contract:execution-effort-relay) · [`exe` · proposed custom effort/velocity relay beside `pack`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-onvelocityreference) · [`ExecutionInterface::onVelocityReference()`](../src/execution_interface.cpp#L158) · Exact · live custom relay.

Check for twelve finite rates. Store the new valid rate vector for the next forwarded torque.

## `ExecutionInterface::publishJointGains()`

<a id="publishjointgains-pseudocode"></a>

[contract:execution-effort-relay](../../../EECE555x_Project_Diagrams/equations_reference/11_execution_interface/01_joint_level_control.md#contract:execution-effort-relay) · [`exe` · proposed custom effort/velocity relay beside `pack`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-publishjointgains) · [`ExecutionInterface::publishJointGains()`](../src/execution_interface.cpp#L138) · Exact · live custom relay.

Publish the supplied rate vector with twelve zero proportional gains and twelve copies of the configured derivative gain.

## `ExecutionInterface::onWBCCommand()`

<a id="onwbccommand-pseudocode"></a>

[contract:execution-effort-relay](../../../EECE555x_Project_Diagrams/equations_reference/11_execution_interface/01_joint_level_control.md#contract:execution-effort-relay) · [`exe` · proposed custom effort/velocity relay beside `pack`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-onwbccommand) · [`ExecutionInterface::onWBCCommand()`](../src/execution_interface.cpp#L187) · Exact · live custom relay.

Reject a malformed or nonfinite effort vector. Publish paired gains and velocity, consume the reference, forward effort, update the watchdog timestamp and clear its zero latch.
