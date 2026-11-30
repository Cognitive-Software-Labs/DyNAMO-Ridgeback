# Depth-source comparison

Status: **future work**, retained on 2026-11-30 without an implementation
schedule or agreed execution plan. These notes preserve the proposed scope
and open questions; they do not authorize implementation or experiments.

## Question and comparison arms

Compare depth results from three approaches on matched inputs:

1. The camera-provided, colour-aligned depth frame, called `stereoscopic` by
   the existing source interface.
2. Metric depth predicted from RGB by Depth Anything.
3. A mixed approach using both the depth frame and Depth Anything.

The mixed method is an unselected proposal. Its combination rule, treatment of
missing or conflicting readings, and implementation remain undecided. The
runtime currently exposes only the two individual sources; see the
[aligned-depth reference](../target_localization/aligned_depth.md).

Distinguish physical sensor depth, ideal simulator depth and any simulated
D455-like depth. The depth frame being compared is not automatically ground
truth. Keep the independent reference separate from all three approaches.

## Reference qualification and scenes

Verify geometric surface Z-depth at the same camera rays and image grid as RGB.
Account for actual surface positions, object thickness, camera pose, clipping,
metric units, pixel-centre conventions, alignment and synchronization. Target
origins, pelvis centres and ray lengths do not substitute for visible surface
Z-depth. Keep the robot level; tilt the test panels where needed.

Check the reference against independently calculated flat-panel geometry at
several distances, off-axis pixels, a tilted plane and a two-depth boundary.
Use ideal geometric depth for this check rather than a noisy stereo model.
Reference acceptance tolerances and uncertainty must be set before evaluating
the candidate approaches. A prior limited plane probe does not establish the
whole study's reference range or acquisition path.

Retain the proposed scene families:

| Family | Purpose |
|---|---|
| Single front-facing panels or objects at several distances | Scale, error and cutoff behaviour |
| Two objects side by side at different depths | Depth ordering and recovered separation |
| A near object partially occluding a farther object | Mixing of foreground/background and boundary behaviour |
| Progressively smaller depth gaps | Separation of nearby depth layers |
| Similar versus distinct colours and textures | Dependence on appearance |
| Arrangements near and across the named checkpoint's 20 m range | Behaviour near and beyond its declared output scale |

Multiple visible objects and partial occlusion remain part of the study.
Fully hidden surfaces have no visible pixels to score. Use analytic geometry
or validated simulator object identities for reference regions; do not obtain
them from the detector, segmenter or candidate depth outputs.

Exact scene IDs, distances, dimensions, appearances, occlusion fractions,
camera profile and backend coverage remain to be designed. A layout covering
the proposed far distances also needs suitable space and clipping. Hardware
coverage remains undecided; physical camera depth has measurement uncertainty.

## Paired inputs and evaluation

Freeze the model revision, preprocessing, calibration and acquisition settings.
Retain the matched RGB, raw aligned depth, validity information, independently
verified reference and full unthresholded metric predictions. Run Depth
Anything once per saved RGB frame; reuse those predictions for cutoff analysis.
Keep missing inputs explicit and retain the original recordings unchanged.

Compare the three approaches on a fixed reference-valid population. Report
missing output and rejected readings separately so selective rejection cannot
silently improve the error denominator. Evaluate:

- Absolute and relative depth error by reference-depth and predicted-depth bin.
- Retained fraction, accurate readings rejected and inaccurate readings retained;
  define accurate/inaccurate before evaluation.
- Object interiors, background and occlusion boundaries separately.
- Recovered depth gaps, ordering inversions, boundary displacement and transition
  width.
- Variation across independent scenes/frames, accounting for correlated pixels.

Define equivalent output/validity semantics for the mixed approach before its
comparison. No particular blending, replacement or fallback policy is selected.

## Monocular usable-range policy

The starting checkpoint is
`depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf`; pin its loaded revision
and verify its declared maximum when the study resumes. Retain the original
question about the current 0.9 fraction of that maximum: 18 m for this 20 m
checkpoint. Proposed fractions are 0.80, 0.85, 0.90, 0.95 and 1.00; these are
candidates, not an approved grid. Include the result with no extra rejection
below the model's declared maximum. Do not rescale predictions or change the checkpoint's
`max_depth` to implement a cutoff.

Evaluate error, retention, rejected accurate readings and admitted inaccurate
readings, including multi-object and boundary cases. A far surface predicted
too near can pass every upper-depth cutoff; report that limitation. Insufficient
evidence near the proposed boundary leaves the cutoff unvalidated.

Ordinary replay preserves the recorded source ceiling. Studying another ceiling
requires explicit source-policy analysis and derived provenance; increasing
the working estimator depth gate does not relax the frozen source ceiling.

## Decisions and completion

Before resuming, settle the mixed method, independent reference acceptance,
scene matrix, development/held-out groups, metric thresholds, selection rule,
backend/hardware coverage and required implementation. Preserve results for
all three arms and the cutoff candidates, including unfavourable outcomes,
with revisions, exact settings, input hashes and supported-domain limits.

The result should explain which depth policy is justified in the tested scope.
Any later change to a depth source or its validity policy requires reviewing
affected estimator results. This future study selects no current production
default.
