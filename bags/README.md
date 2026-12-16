# bags

This folder contains bagfiles, that is, recordings of data broadcasted while the robot was running. These bagfiles can be replayed to test the system without needing to run the robot itself.

## integrated_demo
This bagfile is the entire system working together, mapping an area, detecting a person, and navigating to the location they are pointing at. It is recorded from our [main demo](https://www.youtube.com/watch?v=xITnVFbFyUQ).

This bagfile was too large to upload to GitHub, so it is compressed. Before replaying it, unzip it in place.

Once the bagfile is unzipped and the `zed_stereo.rviz` file is copied [as prescribed in the main README](https://github.com/Project-UNDERDOG/comprobo_final#rviz), run the following commands in separate terminals to replay the bagfile and visualize it in rviz:

```bash
pixi run rviz
pixi run ros2 bag play src/underdog_behaviors/bags/integrated_demo
```

## pathfinding_demo
This bagfile is a demonstration of the navigation system responding to a target point in a simulated environment. It is recorded from our [pathfinding demo](https://www.youtube.com/watch?v=cCvpJxUQLxU).

To replay this bagfile, run the following commands in separate terminals:

```bash
pixi run rviz-nav
pixi run ros2 bag play src/underdog_behaviors/bags/pathfinding_demo
```