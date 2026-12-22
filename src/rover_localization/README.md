# rover_localization

Keeps the robot localized on an old map in a hall where things were brought
in or taken away. Runs next to AMCL in navigation mode (`nav2.launch.py`).

## loc_keeper

Every 0.4 s (not while turning fast) the lidar scan is matched against the
localization map around where AMCL has the robot: an exhaustive search
±0.40 m, ±8°, then a fine one, on an exact distance field of the map's walls
(Felzenszwalb). A match is *trusted* only when enough points fit and the fit
drops when moved 10 cm or 2° in every direction (a long corridor, or a scan
that fits nothing, is not). Two agreeing trusted matches that disagree with
AMCL by more than 8 cm or 3° put AMCL there (`initialpose`, carried to the
latest odometry).

While the robot is well localized, the scans are also learned into the
**localization map**: the saved map plus things that stood still for a while
(about 10 s of looking), minus things that are gone. Walls the beams only
graze stay; people walking by are never learned. AMCL reads that map
(`map_localization`, `nav2_params.yaml`: `amcl.map_topic`); it is saved next
to the map as `<map>.localization.pgm/.yaml` and loaded again if the map is
the same.

Status on `localization/status` (JSON): `state` is `good`, `checking`,
`corrected`, `weak` (nothing to judge by) or `lost` (the scan fits nothing
near AMCL's pose for 6 s, or AMCL spread out with nothing pinned). The web
panel stops a trip when the robot is lost, finds it from the scan and goes on.

Commands on `localization/cmd`: `reset` (the saved map again), `save`.

## Tests

`colcon test --packages-select rover_localization`: the distance transform
against brute force; the matcher finding the robot where AMCL is off, not
pulled by new things in the hall, not trusting a corridor or a scan from
elsewhere; the localization map learning what was brought in and taken away,
keeping grazed walls, never learning someone walking by.
