# Static physical profile test admission

The physical A10 profile remains a static gravity-compensated net-wrench
source. It does not claim inertial compensation or general dynamic closed-loop
qualification. An isolated RPZ test may explicitly admit this source with:

```json
"admission": {"allow_static_only_for_test": true}
```

The adapter still requires a current `la77.net.v1` diagnostic with
`net_valid`, `zero_valid`, `data_fresh`, `tool_model_matched`, and
`pose_verified` true, `READY`, an unexpired session zero, fresh source samples,
A10, matching calibration and model hashes, and one net-wrench publisher. The
source may report `static_only=True`, `algorithm_qualified=False`,
`closed_loop_eligible=False`, and `observation_only=True`.

This flag does not change diagnostic flags or claim dynamic/inertial
compensation. Configurations without the flag keep the strict gate. Set it back
to false or remove the section to roll back. The unit contract test covers both
default rejection and explicit test admission.
