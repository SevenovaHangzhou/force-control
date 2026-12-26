# Physical static source for the low-speed RPZ loop

The physical A10 profile remains a static gravity-compensated net-wrench
source. RPZ itself is a low-speed force-guided seating loop. For this workflow
we temporarily remove the requirement for dynamic or inertial qualification.
The RPZ adapter accepts the physical source when the selected configuration
contains:

```json
"admission": {"static_rpz_closed_loop": true}
```

This is an RPZ-scoped admission rule. It does not change the diagnostic flags
or promote the source to general dynamic admittance or collision-detection
qualification. `algorithm_qualified` and `closed_loop_eligible` therefore stay
false for the physical source. The net-wrench node still only publishes the
continuous gravity-compensated net wrench.

Both arm template families use this flag for the RPZ workflow. The 20 mm/s and
30 mm/s variants, including compensated, tilt and fast-lead variants, keep the
same admission behavior. `input_switch.enabled_on_start` remains false, so the
configuration change does not start motion by itself.

The adapter still requires the hard data gates. `la77.net.v1` must be current,
`net_valid`, `zero_valid`, `data_fresh`, `tool_model_matched` and source
validity must be true, the session zero and source sample must be fresh, the
A10 calibration and model hashes must match, and there must be one net-wrench
publisher. `pose_verified`, `coverage_supported`, `algorithm_qualified` and
`closed_loop_eligible` remain visible diagnostics, but they are not mandatory
for this explicitly selected low-speed static RPZ mode. If any hard gate fails
the adapter remains blocked. This change does not remove model, timestamp,
zero-bias, source validity, publisher uniqueness, or safety checks.

To roll back, set `static_rpz_closed_loop` to `false` in the selected runtime
configuration or deploy a template from before this change. The unit contract
test covers strict default rejection and explicit RPZ static admission.
