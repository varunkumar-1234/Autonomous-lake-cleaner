# Sonar preflight and failure controls

This is analytical planning, not a tank test. The optional Ping360 vendor
specification gives a nominal 0.75 m minimum range and 2° horizontal by
25° vertical beam. Those are not plastic detection limits. A 100 L recipe
does not determine usable tank dimensions.

Suppose the head sits at 0.25 m in 0.50 m of water. Treating the nominal
vertical beam edges as rays, horizontal aim-line distance before surface
or bottom intersection is about 1.13 m at level and 0.90 m at +3° pitch.
Adding an illustrative 0.05 m clearance at both boundaries reduces these
to 0.90 m and 0.72 m. At +3° the modeled endpoint is then inside the
nominal minimum range. These numbers screen geometry only; side walls,
sidelobes, fixture echoes, slant range, temperature, and reverberation
are independent checks. Do not treat the model as a hard beam boundary.

Start with one sonar only. Before interpreting misses, compare empty and
fixture-only recordings, then move a known reflector between two surveyed
positions and confirm the peak moves accordingly; repeat the empty check.
Log real cavity dimensions, water depth, head immersion, tilt, sector and
acquisition time. In the digital raster, add two close returns with a weak
connecting bridge: a connected-component centroid can merge two targets
or shift between them. Pose correction does not unmerge connected cells.
Replay with one return, two separate returns, a bridge, and missing or
stale evidence. Do not count the bridge centroid as independent plastic
evidence or as grounds for dispatch.

A second head may not add independent evidence: its pulse can arrive while
the first listens and create an apparent contact. Only if a later approved
stationary bench already has a second head, compare A-only / both / A-only
with geometry and gains unchanged, verifying real acoustic timing if
making a timing claim. Packet timestamps alone are not that witness.
See [Blue Robotics](https://bluerobotics.com/store/sonars/imaging-sonars/ping360-sonar-r1-rp/)
and [Kongsberg's interference discussion](https://www.kongsberg.com/contentassets/1e171f0a51264694b7bd957d8d9da705/342435ab_k-sync_operator-manual.pdf#page=9).

The reproducible synthetic bridge tests cover split versus merged components,
a plausible RGB match that cannot change the acoustic material label, and
rejection when the full ray span fails the time gate. A permissive spatial
match near a merged centroid can be wrong despite plausible geometry. These
tests demonstrate the limitation; they do not implement deblending or test a
physical detector.
