# Hall encoders and floor-grid measurements

The [physical experiments](hardware.md) used the original ASA controller. Maaz Qureshi conducted five trials per case. The reported spacing observations come from the final trial of each case. The earlier trials contribute to the reported completion and inter-robot collision counts.

## Point-to-point travel

The GM25-370 drive motors supplied Hall encoder readings for estimating travel. For an A-to-B check, the experimenter used a scale on the marked floor grid to measure the displacement of the same chassis center between its starting and ending positions. Cases 3 and 4 each covered more than 3.05 m. On a detour, path length can exceed straight-line displacement. Endpoint drift is the distance from the destination marker to the actual stopping position. The original summaries do not give paired encoder and grid distances for the same segment, so an encoder error percentage cannot be recovered from the spacing table.

## Formation spacing

1. Cover the flat floor with 18 × 24 in (45.72 × 60.96 cm) chart sheets. Mark a separate grid at 50 cm intervals in both directions.
2. Mark the initial centers, prescribed offsets and reference paths with a millimeter-graduated scale. Use the geometric center of each tracked chassis as the reference point.
3. At each sampled configuration, measure the straight-line distance between the two centers. In Case 1, use the three Beta robots on the floor. In the Y, use Alpha to Beta-1 for the front and Beta-1 to each rear follower for the branches.
4. Compute the absolute spacing deviation as `abs(measured spacing - target spacing)`. For example, the static front measurement of 31 cm gives a 1 cm deviation from 30 cm. The 58 cm rear reading gives a 2 cm deviation from 60 cm.
5. For drift at a reference position, measure the straight-line displacement between the prescribed marker and the observed chassis center.

Divide each absolute deviation by its target and multiply by 100. For the 30 cm front target, 31 cm and 28 cm correspond to 3.3% and 6.7%. For the 60 cm rear target, 58 cm, 54–55 cm and 55 cm correspond to 3.3%, 8.3–10.0% and 8.3%. The reported triangle deviation of at most 5 cm corresponds to at most 16.7% of 30 cm. These percentages summarize spacing in trial 5.

## Interpretation

A common translation preserves every inter-robot distance. A robot can also occupy the wrong bearing at the correct distance. Manual spacing, displacement from a floor marker and the simulated leader-relative slot error therefore describe distinct quantities.

The [reported measurements](hardware.md#results) are descriptive. Scale graduations do not establish measurement uncertainty. The available summaries do not provide continuous trajectories, a numerical series of marker displacements or run-to-run uncertainty estimates. The demonstration illustrates the tasks. All reported physical spacings were measured on the floor.

The [proposed follow-up tests](hardware_revision_protocol.md) are separate from the completed experiments.
