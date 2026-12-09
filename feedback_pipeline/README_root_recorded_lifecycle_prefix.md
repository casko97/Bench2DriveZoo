# Controlled route root with a recorded lifecycle prefix

`scripts/probe_root_recorded_lifecycle_prefix.py` combines the controlled route root and lifecycle-road adapter with the restricted lifecycle-plus-speed journal. On the source, the manually assembled root runs the triggerer, road subset, scenario sequence and criterion. The harness explicitly spawns a second traffic actor and later unregisters and destroys the first, updating the provider and road membership before each root tick. Lifecycle and road-speed calls are recorded in the same journal, before each acknowledged expert-control batch and world tick. The first root tick is inert for the road while the provider refreshes.

The target is a fresh episode. It replays the projected operations and compares actor and provider samples at each tick. The target root is not run during that replay: at the boundary the harness restores the supported triggerer, road membership and adapter, provider cache, scenario sequence, distance and timeout nodes, criterion and root state. Both roots then run before each of 80 world steps with the same scripted ego controls.

The probe also writes `source_root_observations.json`. It validates each sampled root status and adapter request against the projected journal's ordered active actors and speed calls, including the deliberately inert first road tick. This checks consistency of the harness's observations; it cannot detect mutations outside the recorded operation paths.

With `--replay-live-root`, a separately constructed controlled root also ticks during target prefix reconstruction. Its road-speed sink compares each request with the recorded journal before forwarding it once to Traffic Manager; missing, additional, reordered or different requests fail the run. The probe compares the root observations and supported boundary snapshots with the source, then separately restores a fresh root for the continuation. This still reuses the controlled route and trigger registry and does not intercept arbitrary background or worker operations.

Add `--continue-live-root` to continue the prefix-replayed root directly, preserving its provider cache and GameTime instead of restoring those values or building a second root. At the boundary the journal-checking sink is replaced with the normal live road-speed sink. This variant fails if any of the compared continuation observations differ or are missing.

In `outputs/feedback_closed_loop/root_lifecycle_live_continuation_20261208/`, all 60 prefix samples and live-root observations matched, including the 66 journal-checked speed requests. All compared observations over 80 continuation ticks matched without boundary restoration, and the controlled timeout event occurred at relative tick 24 in both runs. The source and target are still manually assembled controlled scenarios, not a reconstructed Bench2Drive event.

With `--synthetic-prefix-trigger --trigger-lookback-seconds 1.0`, the probe also buffers bounded immutable root-journal candidates at source ticks 21, 31, 41 and 51, then sends a synthetic lane callback at tick 55 through the existing trigger coordinator. The coordinator selects the latest candidate at least the requested time before the callback. Its artifact is named `selected_root_journal_candidate.json` and the saved event calls it a journal candidate: it contains the projected journal, root observations and supported boundary samples, not a simulator snapshot or a complete standalone replay recipe.

In `outputs/feedback_closed_loop/root_journal_synthetic_trigger_20261208/`, the synthetic callback selected tick 31, approximately 1.20 seconds before the callback. The probe still replayed the fixed 60-tick boundary and matched its 80-tick continuation. No real infraction was produced or reconstructed in that run.

With `--replay-selected-boundary --replay-live-root --continue-live-root`, the probe reloads the selected candidate, validates its digest and journal, reconstructs the recorded prefix up to that boundary, and compares its sampled actor/provider state and supported root snapshots. It then continues the same live root using the recorded source ego controls and journal-checked road-speed requests through the rest of the original prefix, followed by the controlled continuation. The callback is synthetic.

Current candidates also store the restricted Town02 bootstrap: weather, fixed-prop records, world identity, actor attributes, actor catalog and TM settings in the journal, plus the 13 route transforms and trigger registry. The target validates and reloads these fields, creates new route objects, and checks its assets and attributes.

For selected-boundary runs, `controlled_root_reconstruction_bundle.json` persists the selected candidate, complete controlled journal (including post-boundary controls and expected speed requests), source prefix and root observations, source continuation, final controlled state and restricted tree parameters. The bundle has a payload digest and validates that its candidate, journal, observations and trigger position agree. The capture probe reloads it for an in-process comparison. `scripts/reconstruct_controlled_root_bundle.py` also loads this bundle in a fresh process, creates a new episode and compares the selected boundary, recorded suffix and continuation with the saved source evidence.

In `outputs/feedback_closed_loop/root_bundle_fresh_process_20261208/`, a new process and server reconstructed the earlier `root_reconstruction_bundle_20261208` artifact. The selected tick 31 boundary and all 60 prefix samples matched, as did the supported final root snapshots and all 80 continuation observations. The source and reconstructed episode IDs differed. The controlled source used a synthetic callback; the target did not reproduce a real infraction.

For a GPU-rendered server, add `--record-cameras` to the capture probe and to the separate reconstruction command. The source and both replays spawn the same front and overhead RGB sensors after prefix tick 5, warm them up without extra world ticks, and capture from tick 11 onward. The bundle records this schedule and requires the same camera mode during separate reconstruction. Callback frame IDs, missing/conflicting callbacks, written image hashes and phases are recorded by `ControlledCameraCapture`; this is footage captured during simulation, not a sensor-state checkpoint.

In `outputs/feedback_closed_loop/root_camera_one_second_source_20261208/` and `outputs/feedback_closed_loop/root_camera_one_second_fresh_20261208/`, source and fresh-process reconstruction each captured 110 frames per camera. The H.264 `source_vs_reconstruction_annotated.mp4` in the latter directory places the selected boundary at 1.0 seconds and the synthetic source-only callback at 2.2 seconds. It shows the front cameras in the upper row and overhead cameras below, source on the left. The saved frame comparison found mean absolute RGB differences of 3.714 (front) and 0.023 (overhead) on a 0–255 scale; no frames were pixel-identical. Both captures had no duplicate callbacks for their target frames, and the sampled prefix and continuation states matched. The remaining footage after the selected boundary is approximately 4.45 seconds.

`scripts/render_controlled_root_comparison.py` produces the same kind of side-by-side video using positions derived from the validated bundle, reports and camera manifests instead of manually specified times. It checks matching bundle identifiers, successful reconstruction reports, target frame counts, the selected boundary and trigger frame associations, and 20 Hz timestamps. The existing camera comparison checks image hashes and phases and measures pixel differences before adding labels. The resulting JSON records marker positions, pixel statistics and input/report/manifest hashes. These checks do not prove independent capture-time alignment or authenticate the source images.

```sh
python scripts/render_controlled_root_comparison.py --bundle /path/to/controlled_root_reconstruction_bundle.json \
  --source /path/to/source-run --replay /path/to/fresh-process-run \
  --video /path/to/new-video.mp4 --output /path/to/new-comparison.json
```

The `verified_root_comparison.mp4` and `verified_root_comparison.json` artifacts in the fresh-process directory were generated with this command from the preceding source and reconstruction. The report-derived markers occur at frame indexes 20 and 44 (1.0 and 2.2 seconds).

For future PDM-Lite takeover experiments, `--record-policy-route` adds a separately generated dense GPS/world route to the controlled bundle. It is generated at the first source tick using the existing controlled route helper; it is not the short trigger route and is not a recovered Bench2Drive route. The in-process and separate-process reconstructors validate and align it to the ego at the selected boundary, without advancing the world, and export `policy_route.json` in the format expected by the isolated PDM worker. This step does not start PDM or capture its IMU input.

In `outputs/feedback_closed_loop/root_policy_route_source_20261208/` and `outputs/feedback_closed_loop/root_policy_route_fresh_20261208/`, both reconstructions loaded the same 111-point policy route and produced byte-identical route files. At the selected boundary the nearest route point was about 0.43 m from the ego with a 0.13-degree heading difference. The controlled boundary and the compared continuation still matched.

Add `--record-navigation` to a selected-boundary capture with `--record-policy-route` to attach the existing seeded GNSS/IMU sensors after tick 5 and capture their measurements and sampled speed from tick 6. The bundle records the exact navigation schedule, configuration and source samples. Both reconstructors attach the sensors on the same tick and require source/replay GPS values, IMU values and sampled speed to match at the selected boundary. These are frame-associated observations, not restored sensor internals or the leaderboard's threaded speedometer.

The separate reconstruction additionally accepts `--record-navigation --pdm-python /path/to/b2d_zoo-pdm-light.venv/bin/python`. It starts the existing isolated Garage worker, initializes it at the selected frame using the saved synthetic route and aligned IMU, records one proposed control in `pdm_boundary_proposal.json`, then closes the worker without applying that control. The remaining controlled replay continues with the original recorded ego controls. The worker's scenario state is explicitly empty and does not represent a recovered Bench2Drive scenario.

In `outputs/feedback_closed_loop/root_navigation_source_20261208/` and `outputs/feedback_closed_loop/root_pdm_boundary_probe_20261208/`, the source and fresh-process reconstruction matched the selected boundary's GPS, IMU and sampled speed. Each navigation recording contained 135 observations. PDM-Lite initialized and proposed throttle 1.0, brake 0.0 and steering about -0.027 at that frame; the proposal was not applied. The recorded-control prefix and 80-tick continuation still matched. This headless test did not combine navigation with RGB cameras or run a PDM-controlled rollout.

For a controlled alternative rollout, pass `--pdm-rollout-ticks 60` alongside `--pdm-python` and `--record-navigation` to `reconstruct_controlled_root_bundle.py`. After matching the selected boundary and its navigation sample, the command applies PDM controls for 60 synchronous ticks while the limited road adapter continues to update the background vehicle. It stores frame-associated IMU inputs, requested and next-frame observed controls, sampled vehicle physics, background-road observations and aligned source positions in `pdm_rollout.json`. A 6 m center-distance guard stops the experiment on a close approach; it is not collision validation. The synthetic callback is not injected in the PDM branch, and the worker's Garage scenario list remains empty.

The headless run `outputs/feedback_closed_loop/root_pdm_rollout_20261209/` completed 60 ticks with no requested/observed control mismatches. Ego displacement from the selected boundary was about 14.55 m under PDM versus 1.69 m in the scripted source; the largest sampled position difference was 12.86 m. These are trajectory differences, not preference labels or evidence of reproducing an infraction.

For footage, capture a new source bundle with `--record-policy-route --record-navigation --record-cameras`, and reconstruct it with those sensor flags plus the PDM options above. `scripts/render_controlled_root_pdm_comparison.py` aligns the source and PDM camera windows using the bundle, frame manifests and reports. In `outputs/feedback_closed_loop/root_pdm_camera_rollout_20261209/`, `source_vs_pdm_verified.mp4` shows one second before the selected boundary and three seconds afterward: scripted source on the left, reconstructed prefix followed by PDM-Lite on the right. The synthetic source-only callback is marked at 2.2 seconds. It contains actual CARLA camera footage, but reported frame IDs are not independently validated capture-time associations. It does not contain a VAD rollout, a real Bench2Drive event or a training-ready preference pair.

`scripts/export_controlled_root_pdm_pair.py` audits that controlled source and PDM rollout against their shared bundle, reports, navigation recordings and camera manifests. It checks the boundary, frame sequence, policy decisions against their IMU inputs, requested versus observed controls, aligned source positions and camera image digests. It packages the pre-boundary images and aligned post-boundary states, controls, navigation, route and content-addressed PNGs in a new directory. Its manifest explicitly marks the result ineligible for training: it contains no preference judgment, only two cameras, a synthetic trigger and a scripted source. The old bundle did not save source continuation controls, so those entries are `null` rather than inferred.

New selected-boundary captures also record every source continuation request and the corresponding next-frame CARLA control reading. Bundle validation checks their frame coverage and requires those readings to match the requests. The pair exporter uses these observations where present and continues to leave them empty for older bundles. The first 29 source controls in the example pair come from the recorded prefix's acknowledged command batches; the remaining 31 have next-frame readings. Neither form proves physics application.

For `outputs/feedback_closed_loop/root_pdm_paired_evidence_audited_20261209/`, the export contains 21 history frames, 60 paired ticks and 324 verified image artifacts. The source control is present for the 29 ticks retained in the recorded prefix and absent for the remaining 31 continuation ticks. The package is a controlled evidence artifact, not an open-loop dataset export or a preference label.

In `outputs/feedback_closed_loop/root_pdm_paired_complete_controls_20261209/`, a new rendered source and PDM run supplied all 60 source requests: 29 from the recorded prefix and 31 from the newly recorded continuation, with no missing source controls in the pair. All 60 source-continuation requests in the full bundle matched their next-frame readings, as did all 60 PDM requests. The package has 21 history frames and 324 verified image artifacts. A matching side-by-side video is `outputs/feedback_closed_loop/root_pdm_controls_20261209/source_vs_pdm.mp4`. The result remains ineligible for training for the reasons above.

```sh
python scripts/export_controlled_root_pdm_pair.py --bundle /path/to/controlled_root_reconstruction_bundle.json \
  --source /path/to/source-run --pdm /path/to/pdm-run --output-dir /path/to/new-pair
```

Camera frame IDs remain CARLA-reported associations; this experiment does not independently verify capture-time alignment or reconstruct sensor internals. It remains a controlled scenario with a synthetic trigger, recorded ego controls and no VAD/PDM rollout.

Run the separate-process check with the same local dependencies and a dedicated checkpoint-enabled server:

```sh
python scripts/reconstruct_controlled_root_bundle.py --bundle /path/to/controlled_root_reconstruction_bundle.json \
  --port 38000 --tm-port 8800 --confirm-dedicated-server --output-dir /path/to/new-output
```

The command reloads the world and creates and destroys actors. The bundle is scoped to the manually assembled controlled tree and recorded controls, not arbitrary Bench2Drive events or a complete simulator snapshot.

In `outputs/feedback_closed_loop/root_reconstruction_bundle_20261208/`, the saved bundle was reloaded and used in the existing capture/reconstruction process. The selected tick 31 boundary and all compared continuation observations matched, including the 29 recorded post-boundary prefix ticks and 80 later continuation ticks. The synthetic callback remains source-only.

In `outputs/feedback_closed_loop/root_selected_bootstrap_20261208/`, reconstruction loaded the selected candidate's bootstrap and 13 route points, matched the selected boundary 1.20 seconds before the callback, then matched all 29 recorded post-boundary prefix samples and the 80-tick controlled continuation.

In `outputs/feedback_closed_loop/root_selected_boundary_replay_20261208/`, the selected tick 31 was 1.20 seconds before the callback. Its sampled boundary and root snapshots matched, and the following 29 recorded-control ticks, including the callback's relative tick 24, matched the source samples. The subsequent 80 compared continuation ticks matched. The trigger itself is injected only in the source; the reconstructed run crosses its corresponding time without reproducing a real infraction or injecting a second callback.

In `outputs/feedback_closed_loop/root_lifecycle_live_replay_timeout_20261208/`, the live target root generated all 66 recorded speed requests in the expected order, including the seven two-actor ticks. Its 60 sampled root observations and supported triggerer, distance, timeout (relative to its clock), parallel, sequence, criterion and root boundary snapshots matched the source. The 60 sampled simulator prefix states and all compared observations in the 80-tick separately restored continuation also matched.

A further run on 2026-12-08, `outputs/feedback_closed_loop/root_lifecycle_evidence_retry_20261208/`, verified that the root was running for all 60 prefix ticks, with two road actors on ticks 6–12 and only `traffic_new` at the boundary. All 66 observed speed requests agreed with the journal. The 60 prefix samples and the compared root, road, provider and physics observations in all 80 continuation ticks matched.

In the Town02 run on 2026-12-08, `outputs/feedback_closed_loop/root_lifecycle_prefix_clean_20261208/`, all 60 sampled prefix states matched. The journal includes one spawn, one destruction and 66 road-speed calls, and source and replay captures independently project to the same journal. The 80 continuation samples matched for triggerer, vehicle physics, provider cache, scenario sequence, criterion and root status, and for background-road observations. Both branches emitted the controlled timeout criterion event at continuation frame 24. This is a deliberately constructed event, not a benchmark infraction. The expert moved about 6.07 m during the continuation.

The experiment manually synchronizes lifecycle, provider registration and synthetic road membership. It does not capture an actual Bench2Drive scenario worker, the full BackgroundBehavior, arbitrary Traffic Manager operations or internals, sensors, VAD/PDM state, or collisions. Exact sampled values do not prove equality of hidden state. Production checkpointing remains guarded; this is not evidence that an arbitrary benchmark event can be reconstructed.

Configure the local ScenarioRunner, leaderboard, checkpoint workspace scripts, CARLA Python agents and matching CARLA egg on `PYTHONPATH`, then run on a dedicated checkpoint-enabled server:

```sh
python scripts/probe_root_recorded_lifecycle_prefix.py --port 38000 --tm-port 8800 \
  --confirm-dedicated-server --output-dir /path/to/new-output
```

The probe reloads the world, creates and destroys actors, and drives the simulator. Inspect `report.json` and the saved source and replay observations; a completed process alone does not establish equivalence.
