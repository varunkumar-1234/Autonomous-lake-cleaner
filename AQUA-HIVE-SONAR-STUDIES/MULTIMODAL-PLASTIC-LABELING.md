# AQUA-HIVE: detect, associate, and label plastic

**Status: evaluation design and analytical example.** The existing adapter and
maps in this directory are a synthetic geometric study, not a trained
plastic detector, live sensor driver, or real-water result.

## Meaning of a label

- **Unknown acoustic contact:** sonar localizes an echo within its measurement
  uncertainty. Intensity, shape, and persistence alone do not establish
  composition. No usable camera view or a merged/ambiguous match is not evidence
  of absence. Retain sonar-only observations as unknown.
- **Visual plastic candidate:** a calibrated camera sees plastic-like appearance.
  A unique, time- and position-compatible sonar match can corroborate location,
  not the label. Record source frame and acquisition time, position/uncertainty,
  sensor provenance, and confidence. A missing or ambiguous match can leave
  an RGB-only candidate; it cannot upgrade the label. Keep this review-only.
- **Reference-confirmed plastic:** use a known reference item in a controlled
  test, or preserve the association from tracked contact to recovered specimen
  and obtain an appropriate independent material measurement such as ATR-FTIR.
  Verify weathered, mixed and coated pieces with a lab; do not claim polymer
  type or an in-water ground truth from RGB or sonar.

## Sonar – light and camera – sonar

The useful “sandwich” is a sequence of separate observations: ping A1, expose
RGB under ambient light or separately timed visible illumination, then ping A2.
Use the same sonar and try to revisit the same small sector. This is not a
single physical wave packet and does not make light penetrate opaque water.
Store the original camera frame and acoustic intensity/range/bearing raster.
Keep per-ray and RGB exposure timestamps on a calibrated common clock and log
the uncertainty. Host reply time is not emission time; range-bin sample period
is not the ray timestamp. The 3.42 s catalog sweep is for 360° at 1 m, not a
guaranteed revisit interval.

Project acoustic rays and camera detections independently into a common local
map, annotate matched regions on both native views, and overlay position with
uncertainty rather than blending unrelated pixels. Check the surveyed camera
and sonar mounts, horizontal and vertical support, and water-plane and pose
validity. Compare same-object tracks using a hard time/span limit, space and
motion gates, and one-to-one matches. Unobserved depth can make an underwater
echo overlap unrelated surface litter in map view; if no independent depth or
surface-support evidence can resolve this, retain ambiguity. Form a bracket
only from unique observations before and after exposure; a missing/reordered
or inconsistent ping cannot invent a match. A2 adds delay; set a bounded wait
and never make obstacle avoidance or a physical stop depend on it.

**Analytical example, not hardware timing:** If the same target is genuinely
seen at -0.25 and +0.25 s around a frame, with constant drift of 0.60 m/s,
using only the earlier unpropagated observation gives 0.15 m time-offset
bias. Ideal linear interpolation cancels that constant-velocity bias. With
0.40 m/s² constant acceleration the midpoint bias is 0.0125 m, and common
pose/calibration error is not canceled. A nominal 2° horizontal beam at 3 m
is about 0.105 m across, so the target may leave the beam; this example does
not establish same-bearing reacquisition or Ping360 latency.

## Imaging options to compare

| Combination | First useful role | What it cannot establish |
|---|---|---|
| Above-water RGB + removable polarizer, with and without sonar | First baseline for visible floating plastic-like items; test glare, clear film, foam, and algae lookalikes | RGB appearance can confuse vegetation or reflections with plastic; sonar match cannot prove material |
| Short-range underwater RGB + offset visible lighting, optionally polarized, with sonar cueing | Clear or moderately turbid small test lane; illumination can help contrast if backscatter is controlled | No claimed visibility in opaque water; absent images are unscorable |
| Above-water RGB + VIS/NIR or SWIR reflectance, then sonar localization if needed | Compare wet and dry floating samples under calibrated illumination with a reference panel | Optical signatures depend on water, wetness, glint, geometry and mixed materials; not an assumed submerged solution |
| Sonar + recovery + shore-side ATR-FTIR | Locate a contact where optics fail, link the recovered specimen to that observation, independently verify material | Slow, requires recovery and chain of custody; not a real-time autonomous polymer label |

## Evaluation before field claims

1. On identical held-out scenes compare RGB alone, sonar alone (unknown), a
   one-sided timestamped match, and the two-sided bracket. Compare at the same
   ping budget where feasible and also report the cost of an extra revisit. Add
   deliberately wrong-timed, missing-modality, same-position/different-depth,
   crossing decoy and weakly connected echo-pair controls. Do not use truth
   object IDs in inference.
2. Start with digital paired replays. For later physical work, first establish
   sufficient tank geometry and independent target positions. Run blanks,
   fixture-only references and paired sensor observations; hold gain/optics
   steady within each comparison. Use known wet plastic plus algae/weed,
   wood, foam, glass/metal and glare/empty negatives; separate background,
   target size and depth, turbidity, surface cover, motion and lighting.
3. Report contact localization error, same-object match precision/recall,
   wrong pairs, time to report, and abstention separately from plastic
   candidate precision/recall and false prompts per minute. Include missed
   and unscorable views in coverage reporting, with separate denominators
   for usable data and all planned passages. Hold out complete sessions,
   sites or physical items where possible. Report limits and uncertainty,
   not a universal concentration cutoff. Ask whether the extra optics or
   second ping helps on the same held-out conditions, not just one clip.

## Sources

- [Blue Robotics Ping360 specifications](https://bluerobotics.com/store/sonars/imaging-sonars/ping360-sonar-r1-rp/) and [protocol](https://docs.bluerobotics.com/ping-protocol/pingmessage-ping360/).
- [Clear underwater vision, Technion](https://cris.technion.ac.il/en/publications/clear-underwater-vision/): polarization as a visibility tool.
- [Controlled floating-debris VIS–SWIR study](https://www.mdpi.com/2072-4292/13/12/2335): spectra depend on scene and water conditions.
- [SWIR plastic-litter proof of concept](https://pubs.acs.org/doi/abs/10.1021/acs.est.8b02855): not a guarantee of submerged detection.
- [Comparative work on FTIR and Raman polymer identification](https://pmc.ncbi.nlm.nih.gov/articles/PMC7879947/): methods for separate material verification.
