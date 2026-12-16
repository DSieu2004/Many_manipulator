# Third-party assets

Project source code is licensed under [Apache-2.0](LICENSE). Downloaded third-party assets retain their own licenses.

- [MuJoCo 3.17.0](https://github.com/google-deepmind/mujoco/releases/tag/3.17.0): Apache-2.0; distributed release includes additional third-party notices. Installed locally under [.deps/mujoco-3.17.0/](.deps/mujoco-3.17.0/).
- [cuRoboV2 v0.8.0](https://github.com/NVlabs/curobo/tree/4ea77366ca48ee453e7df139e39fa6532af49f3b): Apache-2.0. Source is installed editable from [.deps/curobo-0.8.0/](.deps/curobo-0.8.0/), without upstream source edits. Its bundled robot assets retain their own licenses; this project generates planner geometry from the MuJoCo scene instead of using the bundled robot assets.
- [Universal Robots UR10e model](https://github.com/google-deepmind/mujoco_menagerie/tree/f3b6013629c7b94f8ee93fd977b161fa8350f9bc/universal_robots_ur10e): BSD-3-Clause, Copyright 2018 ROS Industrial Consortium. See [model license](src/dual_arm_mujoco/models/vendor/universal_robots_ur10e/LICENSE).
- [Robotiq 2F-85 model](https://github.com/google-deepmind/mujoco_menagerie/tree/f3b6013629c7b94f8ee93fd977b161fa8350f9bc/robotiq_2f85): BSD-2-Clause, Copyright 2013 ROS-Industrial. See [model license](src/dual_arm_mujoco/models/vendor/robotiq_2f85/LICENSE).

Both model directories are downloaded without source edits. The C++ build utility derives a composed UR10e model by changing its mesh directory, matching the Robotiq contact solver settings, adding a Robotiq model asset and attachment at the wrist flange, and removing the standalone light and six-joint home keyframe. This generated model retains the upstream asset licenses.
