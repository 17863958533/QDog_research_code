# Three-story building

Fig. 12 and Figs. S19–S20 combine a separate mapping pass with two console
recordings from the three-story simulation. Run from the repository root with
Python 3.8 or newer. No ROS installation or third-party package is required.

```sh
python -B evaluation/building/check.py
```

## Mapping pass

[building.pcd](data/building.pcd) is the archived binary XYZI cloud in local
map coordinates. The reader verifies its SHA-256 digest, counts the actual
binary records and checks the spatial bounds against [map.json](data/map.json).
The 0.10 m voxel size and gravity alignment come from the mapping metadata.

[keyframes.csv](data/keyframes.csv) contains the frame indices and base
translations from 77 stored poses. Among all pairs separated vertically by at
least 2 m, frames 175 and 310 have the smallest XY separation (0.033 m), with
2.203 m between their elevations. For the vertical section the script uses the
mean y of the two poses, displayed as −7.16 m, and includes points up to 0.65 m
on either side. The floor panels share the display bounds x = 0 to 14.5 m and
y = −9.5 to −0.05 m. All 74,803 original points are retained in the PCD.

## Navigation records

[goals.csv](data/goals.csv) records prescribed goals from the navigation console.
[screen_pixels.csv](data/screen_pixels.csv) contains the green trail pixels from
the two displayed frames. Pixel coordinates have no metric scale. The two
mission frames and the mapping-pass coordinates are kept separate.

| Recording | Goal frame | W1, W2 and W3 elevations (m) | Video timecode |
| --- | --- | --- | --- |
| 04, online mapping | odom | 0.000, 2.400, 4.800 | 08:52 |
| 05, saved map | map | 0.019, 2.399, 4.598 | 07:06 |

In the saved-map mission the W2 and W3 targets differ by 0.853 m horizontally
and 2.199 m vertically. The timecodes locate the original video frames, not
elapsed navigation times. The goal records and screen pixels do not establish
continuous metric trajectories, arrival errors or dwell times.

The source digests in `map.json` identify the original files before metadata
selection, translation extraction and CSV encoding normalization.
