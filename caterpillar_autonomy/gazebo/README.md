# CAC 2027 arena for Gazebo (Harmonic, ROS 2 Jazzy)

A digital copy of the arena in the CAC 2027 problem statement ([`docs/CAC 2027 PS Updated.pdf`](../../docs/CAC%202027%20PS%20Updated.pdf), summary and drawing in [`docs/CAC2027_BUILD_ANALYSIS.md`](../../docs/CAC2027_BUILD_ANALYSIS.md) section 2). Written 2026-12-07 on Windows: the generator and its output are tested there, **Gazebo has never opened these files yet** (section 5 is the checklist for your first Ubuntu run).

It is the arena only: no rover model, no sand physics. The rover and its ROS bridge come next.

## 1. What is in the world

| Part | How it is modelled |
|---|---|
| Arena 9 x 5 m, zones | Painted into the sand surface texture (`media/terrain_zones.png`): start 2 x 2 m top-left, construction 2 x 1.5 m bottom-left with the 1.25 x 0.9 m berm rectangle (red) and berm outline (green), obstacle zone 5.5 m, excavation zone 1.5 m. Painted on the mesh, not as floating panels, so a crater inside a zone stays visible. |
| Sand | Surface mesh `media/terrain.dae` (Collada, Z up, 5 cm grid, about 18,000 vertices, 1.8 MB) with **real crater depressions** (cosine bowl, `terrain.crater_depth_m`), plus a flat slab 5 cm under the deepest crater so nothing can fall through the mesh. Friction `terrain.sand_friction`. Sand depth 30 cm is not modelled as relief, only craters are. |
| Craters | 40-50 cm wide (rules: "up to 40-50 cm"), 15 cm deep (**CALIBRATE**: depth is not in the rules). A 2D LiDAR does not see them, a depth camera does. |
| Boulders | Static spheres 30-40 cm, 15 % buried (`rocks.embed_frac`). Static also in the excavation zone, where the rules allow moving them: pushing them is not simulated. |
| Frame | 4 low walls 30 cm high just outside the arena (`walls`, switch off with `enabled: false`). **Rules: walls must not be used for mapping, navigation or collision avoidance**; the frame only keeps the simulated rover in. Prove your sensors ignore it. |
| Start-zone tags | `tag36h11` ids 0, 1 on the west side and 2 on the north side of the start zone (rules: start zone only, at most 25 x 25 cm, below 60 cm). 25 cm tag on a 30 cm white plate on a post, top edge at 57.5 cm. Matte, non-glare. |
| Physics / plugins | DART, 2 ms step; Physics, UserCommands, SceneBroadcaster, Sensors (ogre2), Imu systems, ready for a rover with LiDAR, depth camera and IMU. No GPS, no magnetometer. |

Default layout = the drawing (9 rocks, 3 craters, positions read off the picture, in `arena_2027.yaml`). The document says positions change every run, so `--seed N` draws a random layout: nothing in the start or construction zone, 0.9 m between obstacles (the rover is 0.75 m wide), 35 cm from the frame, 3+ rocks and 3+ craters.

## 2. Files

| File | Role |
|---|---|
| `arena_2027.yaml` | **The input.** Dimensions, zones, berm, obstacles, tags, terrain numbers, the rules the layout is checked against, random-layout limits. Layout frame (origin top-left, y down) like `config/arena.yaml`. |
| `../tools/make_gazebo_world.py` | **The generator.** Reads the yaml, checks the rules, writes everything below. |
| `worlds/cac2027_arena.sdf` | The world (SDF 1.10). Generated, committed. |
| `worlds/cac2027_arena.layout.json` | The obstacle layout used and the seed (to reproduce a run). |
| `media/terrain.dae`, `terrain_zones.png`, `tag36h11_<id>.png` | Mesh and textures. Generated, committed. |
| `launch/arena.launch.py` | `ros2 launch` file through `ros_gz_sim`. |
| `../tests/test_gazebo_world.py` | 28 tests: rules, random layouts, frames, mesh, tag decode, committed world = generator output. |

**Do not edit the generated files by hand**: change `arena_2027.yaml` and re-run the generator (a test fails when the committed world is out of date).

## 3. Frames

Gazebo uses the stack's **internal frame**: x right, y up, z up, origin at the **bottom-left** corner of the arena, metres. The yaml is in the **layout frame** (origin top-left, y down, headings 0 = east, 90 = south) so it reads like the drawing; the generator converts (`y_gz = H - y_layout`). Start zone = x 0-2, y 3-5 in Gazebo. Same convention as `tools/make_world.py` for Webots, so poses mean the same in both.

## 4. Use

```bash
cd caterpillar_autonomy

# regenerate (needs numpy, PyYAML, OpenCV: the stack's requirements)
python3 tools/make_gazebo_world.py                  # the drawing's layout
python3 tools/make_gazebo_world.py --seed 7         # a random valid layout (same seed = same layout)
python3 tools/make_gazebo_world.py --check-only     # only check the layout and tags against the rules
python3 tools/make_gazebo_world.py --resolution 0.03   # smoother craters, bigger mesh

# open it
gz sdf --check gazebo/worlds/cac2027_arena.sdf      # validate the SDF
gz sim -r gazebo/worlds/cac2027_arena.sdf           # Gazebo alone
ros2 launch gazebo/launch/arena.launch.py           # through ros_gz_sim (ROS sourced; install with --with-gazebo)
ros2 launch gazebo/launch/arena.launch.py headless:=true

# tests (no Gazebo needed)
python3 -m unittest tests.test_gazebo_world
```

Install Gazebo with `bash ros/setup/install_ubuntu.sh --with-gazebo` (adds `ros-jazzy-ros-gz`, which brings Gazebo Harmonic). If you set `GZ_SIM_RESOURCE_PATH` yourself for plain `gz sim`, point it at this `gazebo/` folder (the world also uses paths relative to itself).

## 5. First-run checklist on Ubuntu (what has NOT been verified)

1. `gz sdf --check gazebo/worlds/cac2027_arena.sdf` prints `Valid`. If it complains about an element, tell me which: the SDF was written from the 1.10 spec without a validator.
2. The world opens and you see: sandy floor, coloured zones with labels, a red berm rectangle with a green outline in the bottom-left, grey spheres (rocks), a low frame, three tag boards in the top-left corner. If the floor is plain sand colour with no zones, the Collada texture was not picked up: regenerate with `--no-textures` to confirm the mesh itself is fine, and tell me (fallback: paint zones with thin boxes).
3. **Tag orientation.** Look at a tag board from the arena side: it must read as a normal (not mirrored) AprilTag, with the white plate around it. If it is mirrored, set `tags.flip_texture: true` in `arena_2027.yaml` and regenerate. Best proof: point the stack's tag detector at a Gazebo camera image later and check the decoded id.
4. **Craters are holes.** Insert a box above a crater (GUI: Resource Spawner, or `gz service`) and check it falls in and rests at the bottom; a box over flat sand must rest on the surface. Check the real-time factor stays near 1 with only the world loaded (a trimesh floor can be slow; if it is, raise `--resolution` or tell me).
5. The terrain must be Z up (craters go down, not sideways): the Collada declares `Z_UP`. If it looks rotated, tell me.
6. Colours look right under the sun light; the ogre2 render engine needs a working GPU driver (software rendering works but is slow).

## 6. Not modelled / limits

- **No sand physics.** Excavating, carrying and building the berm cannot be simulated here (a rigid mesh, no deformable sand, no particles). The mission's `excavate` / `dump` steps need a different approach (for example a kinematic stand-in) in a later phase.
- Crater depth, sand friction and rock burial are placeholders (`CALIBRATE`); the rules only give widths.
- Walls: present as a safety frame (see section 1). Sensor processing must not use them.
- No rover model, no `ros_gz_bridge` topics yet. Planned next: a 1.5 x 0.75 x 0.75 m skid-steer model with 2D LiDAR, depth camera, IMU (magnetometer off), bridged to the wrapper in `ros/`.
- AprilTag positions follow the rules (start zone, two sides) and differ from the 2026-style tags in `config/arena.yaml`. They are placeholders until the real frame is known.
