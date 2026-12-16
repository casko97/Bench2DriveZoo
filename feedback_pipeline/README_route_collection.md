# Collecting pairs for many routes

`scripts/collect_route_pairs.py` works through a route list without supervision. For each route it records VAD until
its first failure, replays the route with a PDM-Lite takeover, checks the pair and exports both clips.

```bash
cp scripts/collection_settings.example.json ~/collection.json    # fill in this machine's paths
python scripts/collect_route_pairs.py --settings ~/collection.json \
    --routes $BENCH2DRIVE_ROOT/leaderboard/data/bench2drive220.xml --output OUT --dry-run   # remove --dry-run to start
```

- **Continue:** run the same command again. Finished routes are skipped, and a route continues after its last finished
  stage. Only `failed` routes are tried again.
- **Background work:** a route is checked and exported while the next one already drives, on the CPU and with low
  priority. At most one route waits. Its line is printed when it is finished, so the output can lag by one route.
- **Images:** saved as JPEG quality 20, like the dataset, and copied unchanged into the clips. The digest of the original
  pixels is kept, so every image is still checked against the trace. `--lossless` saves PNG instead, for debugging and
  for the older checkpoint tools that compare pixels.
- **Several GPUs:** start one process per GPU with the same `--output`, and its own `--shard 1/4` (`2/4`, ...), `--gpu`,
  `--port` and `--tm-port` (at least 100 apart). Recording and replay of a route always run on the same machine and GPU.
- **Several machines:** use separate outputs, or a shared file system that supports `flock`.
- **Order:** routes are grouped by town, so the town's files stay in the disk cache. CARLA is still restarted for every
  run: replay compares actor ids, which are only known to repeat in a fresh simulator.

| Result | Meaning |
| --- | --- |
| `accepted` | pair exported |
| `needs_correction` | valid event, but PDM drove unsafely or did not solve it; see `reason` |
| `rejected` | the replay was not the recorded situation; see `reason` |
| `no_event` | VAD finished without a failure |
| `unusable_event` | the failure came too early, or its window is incomplete |
| `failed` | technical problem; tried again by the next run |

A replay counts as the recorded situation if every actor is there and within 5 cm and 0.5 degrees (and similar limits for
speed and acceleration) in every frame. Only background traffic may exceed the limits other than 5 cm, and only before the
takeover frame. Actors are matched by spawn order: Town12 and Town13 load map objects while driving, which changes ids.
Rejected routes keep all their data.

Events with `needs_correction` are exported to `OUT/needs_correction`, never to `OUT/dataset`, and keep their whole
recording, so that a better correction can be tried later. `clips.json` and `pair/result.json` hold the label
(`unsafe`, `ineffective` or `no_takeover`) and each reason with its code and time after the takeover. Codes: `collision`, `contact`,
`near_miss` (under 0.3 m), `left_lane`, `left_route`, `red_light`, `stop_sign`, `reversed`, `no_progress`, `still_stuck`.
Label `no_takeover` means that PDM could not start from there, so only VAD's clip exists. Codes: `off_route` (3 m or more),
`wrong_direction` (over 45 degrees), `at_route_end`, `ambiguous_route`, `scenario_state` (PDM's state in an obstacle
scenario is unknown).

Output: `OUT/dataset` (loader root, `infos_meta.pkl`, `clips.json`), `OUT/summary.json`, and
`OUT/routes/ID/{status.json, *.log, recording, route_ID, clips}`. Raw images of finished routes are deleted unless
`--keep-raw` is given; traces, results and videos stay. The dataset contains links into `OUT/routes` and one absolute path,
so copy all of `OUT` and run `--combine-only` after moving it. The collection stops below `--min-free-gb`.

The settings must point to one CARLA build for both recording and replay. `OUT/routes/ID/recording.log` names the agent file
that was used; it must be the one in this checkout.
