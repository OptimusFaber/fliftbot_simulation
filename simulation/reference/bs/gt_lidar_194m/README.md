# BS ground-truth occupancy grid

This map is the evaluation reference assembled from the real lidar runs. The
primary raster is the complete, horizontally aligned 30-minute run:

`ros-data/results/real/20261013/20261014_223406_163021_dephan_m360_bs_lowered_forks_30m`

The 15 October 12-minute run was used as a visual cross-check for the detailed
overlapping aisle geometry. Other real runs were compared to select the
complete coverage and reject the cropped/local-coordinate-only rasters.

- lidar height: approximately 1.94 m;
- resolution: 0.05 m/pixel;
- `map.pgm` is the ROS occupancy-grid source;
- `map.png` is a readable grayscale rendering of the same grid;
- the raster is already aligned horizontally in its own ROS map frame;
- `map.pgm` is the evaluation input, while `map.png` is a grayscale preview.
