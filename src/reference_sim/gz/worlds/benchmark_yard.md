# Benchmark yard, fixture revision 1

`benchmark_yard.sdf` derives the ground, lighting, spherical coordinates and four static walls from `PX4/Tools/simulation/gz/worlds/walls.sdf` at the pinned Gazebo assets submodule carried by PX4 v1.18.0. It adds the upstream textured helipad, twelve parked upstream lawnmower models, and the project marker. `prepare_sim.py` makes the mower scenery static and removes its drive/sensor plugins; its visuals and collisions remain. The flying x500 is unchanged.

All scenery resolves from the Docker build's pinned assets. No mutable Fuel download is required at startup. This small mixed geometry/textured scene is a controlled reference for the starter, not a forest/city workload or a prediction for arbitrary later maps. Keep the clear takeoff/hover area and the fixture revision fixed when comparing graphics settings. Adding content creates a new fixture revision and requires a new baseline.
