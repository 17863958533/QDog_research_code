# Corridor registration · Fig. 2(b)

From the repository root, run the following with Python and NumPy.

```sh
python -B evaluation/registration/check.py
python -B evaluation/registration/check.py --csv residuals.csv
```

The first command checks the coordinate transforms and summary statistics. The second also writes one row per live point, in acquisition order. The last two columns give the distances in meters for the empirical cumulative distributions in Fig. 2(b).

| Nearest-map distance | Before | After | Decrease |
| --- | ---: | ---: | ---: |
| Median | 4.56 cm | 4.07 cm | 10.8% |
| 90th percentile | 9.18 cm | 7.60 cm | 17.2% |

## Inputs and frames

The three PCD files come from the same known-start corridor model trial. The saved reference contains 6,131 points in `registered_input.pcd`. The live snapshot contains 3,009 points in `live_snapshot.pcd`. The recorded map in odometry coordinates, `registered_map.pcd`, provides a cross-check on the transform chain.

The matrices in [registration.json](data/registration.json) preserve the values in the registration record and the concurrent odometry transform. Each matrix maps column vectors from the frame named after `from` into the frame named before it. The direct live-to-odometry transform must agree with the composition through the saved frame.

For the baseline, the two local frames are overlaid at their initial origins. The accepted correction maps the live points into the saved frame with a translation of 9.2 mm and rotation of 0.99°. Both passes use all live points and independently find their nearest reference points in 3D. Percentages use the unrounded quantiles.

## Scope

This check replays the accepted transform. The registrar confirmed one of eight candidates with an overlap of 1.000 and a structural RMS residual of 6.99 cm. These values come from the recorded registration status, which lists 514 source and 849 target structure points. They describe a different point set from the full-snapshot statistics above. The subsequent FAST-LIO prior insertion timed out before a navigation goal was dispatched.
