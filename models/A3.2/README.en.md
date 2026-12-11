# A3.2 hand models

[简体中文](README.md)

| Model | Use | Contents |
| --- | --- | --- |
| [v1.2 shell baseline](shell/A3.2_v1.2/README.md) | Rendering, pose inspection, and kinematic integration. Each hand has 24 physical collision hulls in both formats. | Left and right URDF, MJCF, and paired 21-point annotations |
| [24149 identified model](shell/A3.2_v1.1_identified-24149/README.md) | Dynamics simulation and training. The `v1.1` portion of the directory name identifies its wrist-flange reference frame. | Left and right MJCF and paired 21-point annotations |

The `palm_link` origin in both sets is the wrist flange mounting face center. Landmark 0 is `[0, 0, 0]`. Match the hand side in the model and annotation paths and preserve relative mesh paths. For an existing workstation, scene, or example, keep the model and mounting transform validated by its release.

The [manifest](manifest.json) lists model entries, matching annotations, and SHA-256 hashes. After extracting the archive, run `sha256sum -c SHA256SUMS` from this directory to verify the files.
