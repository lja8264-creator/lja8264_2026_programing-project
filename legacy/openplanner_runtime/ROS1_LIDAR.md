# Runtime Manager Voxel Grid input

The installed ROS 1 VLP-16 driver receives MORAI UDP at 127.0.0.1:2368
(MORAI source port 2369) and decodes it directly into `/points_raw`.
It does not consume vehicle-status UDP 9094 or send control UDP 9093.
Do not run the ROS 2 LiDAR driver at the same time on UDP 2368.

Start Runtime Manager, then:

```bash
bash openplanner_runtime/run_ros1_lidar.sh
```

Runtime Manager: Sensing -> Points Downsampler -> voxel_grid_filter.
Set Points topic `/points_raw`, Voxel Leaf Size `0.2` (metres), then enable.
The running filter was configured to 0.2m and the installed default also updated;
the already-open settings dialog may still show its older 2.0m value, so correct
that field before applying/saving settings.

RViz config: `/home/autoware/shared_dir/morai-filtered-lidar.rviz`.
It displays `/filtered_points` in the sensor frame `velodyne` at 10 FPS.
This standalone view does not assume an unverified base_link-to-sensor transform.
Check the active MORAI sensor mounting position/orientation before displaying
the scans in the MGeo `map` frame or using them for localization/perception.

Actual verification: valid VLP-16 1206-byte packets received, 14754 input points,
approximately 6200 filtered points at 0.2m, reported filter time about 0.8ms.
