# P01 releases

The primary release is `p01-locomotion-patrol`. E08 produces the first
independently loadable locomotion-policy payload under
`runs/P01/e08_policy/<BATCH_ID>/`:

```text
artifact/
  policy.pt              FP32 TorchScript policy
  manifest.json          interface, hashes, source, methods, thresholds
  fixed_samples.json     raw observations and reference outputs
  protocol.json          frozen capture protocol
  export-summary.json    export consistency result
evidence/
  independent-inference.json
  export.log
  inference.log
  experiment-metadata.txt
```

The large binary and run logs remain local and are not committed. A small copy
of the fixed regression set is versioned in `experiments/fixed_samples/`. A release bundle
must include the artifact directory, independent-inference report, this
repository commit, `interfaces/locomotion.md`, dependency versions, and known
limitations. Verify the SHA-256 values in `manifest.json` before deployment.

Loading only `policy.pt` is sufficient for inference, but not sufficient for a
safe robot release: the Gazebo/ROS adapter must also implement joint-name
mapping, 50 Hz state/history handling, controller gains and limits, input
freshness, safe stop, and integration tests.

The production release uses `configs/runtime/system.yaml` as the composition
root and `production.yaml` as the accepted-artifact manifest. The
`qrs_patrol_system` package adds raw/guarded topic contracts, health and
resource supervision, latched safe-stop, bounded recovery, and the formal
fault campaign. Component-specific values remain in the functional runtime,
localization, planner and perception files referenced by the root.
The accepted component batches are `20261016-r5` for locomotion/terrain and
`20261016-r6` for patrol. The current system-level acceptance batches are
`20261018-r1` for E16 fault recovery and `20261018-r1` for the E17 M0
four-scene campaign. Their conclusions are recorded in
[`docs/ACCEPTANCE.md`](../docs/ACCEPTANCE.md); they are intentionally not inserted into
`production.yaml`, because that manifest participates in the configuration
fingerprint evaluated by those same campaigns. This avoids circular
provenance while preserving the immutable evidence paths and configuration
hash in the acceptance document. The operational entry is:

```bash
make system
```

All runtime, build and diagnostic intermediates must remain under the
workspace-level `tmp/`; only formal evidence belongs under `runs/`.
