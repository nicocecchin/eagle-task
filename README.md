# E‑Agle Formula Student Driverless Perception Task

This repository contains an experimental perception pipeline for the Formula Student Driverless task. So far, **Level 1** and **Level 2** are implemented using LiDAR (PCL). The code is written in modern C++ and uses the Point Cloud Library (PCL) for loading, preprocessing, clustering and visualization of `cones.pcd`.

## What has been implemented


### Level 1 - Load & Display

* The point cloud `cones.pcd` is loaded with `pcl::io::loadPCDFile` into a `pcl::PointCloud<pcl::PointXYZRGB>::Ptr`.
* A simple PCL visualizer (`pcl::visualization::PCLVisualizer`) shows the cloud with a coordinate frame and configurable point size.
* The code optionally normalizes point colors to provide a neutral visualization base.

![Level 1 result](docs/level1.png)


### Level 2 - Cone Detection (preprocessing + clustering)

Implemented pipeline (order):

1. **NaN removal** using `pcl::removeNaNFromPointCloud`.
2. **Iterative plane removal** with RANSAC (`pcl::SACSegmentation`) and `ExtractIndices` to strip large planar surfaces (e.g., ground or walls), leaving non-planar points likely to be objects/cones.
3. **Statistical Outlier Removal** (`pcl::StatisticalOutlierRemoval`) to reduce residual noise.
4. **KD-Tree + Euclidean Clustering** (`pcl::search::KdTree` + `pcl::EuclideanClusterExtraction`) to segment the remaining points into clusters; each cluster typically corresponds to an individual cone or object.
5. **Random color assignment** per cluster for easy visual differentiation in the viewer.

![Level 2 result](docs/level2.png)


### Level 3 - Cone classification

This level extends Level 2 by introducing **cone classification** using geometric model fitting.

**New Implementations:**

* **Synthetic cone model generation:** a 3D cone point cloud is programmatically created using `createCone()` and voxelized for uniform density.
* **Ground plane detection:** the RANSAC plane segmentation now stores the coefficients of the floor plane to estimate each cluster’s height above ground: this allows to discard clusters that are too high wrt the groung.
* **Cone validation with ICP:**

  * Each detected cluster is aligned with the cone model using **Iterative Closest Point (ICP)**.
  * If ICP converges and the **fitness score** is below a threshold (≈0.0035), the cluster is classified as a cone.
* **Visualization update:** classified cones are colored **red** in the point cloud for easy identification.

**Challenge faced:**
A first try for implementing cone classification was again the RANSAC algorithm using `pcl::SACMODEL_CONE`, but it revealed to be a challenge not worth the time, so it has been abandoned in favor of ICP.

**Key result:**
The pipeline now distinguishes cone-like clusters from generic obstacles by verifying geometric similarity with a reference cone model.

![Level 3 result](docs/level3.png)


### Level 4 - Track lines extraction

This level extends level 3 by adding **track lines extraction** using **RANSAC**

**New Implementations:**
* **RANSAC to find one side of the track**: using again the RANSAC algorithm, the cloud containing the cones centroids can be split, indentifying the two sides of the track.
* **Ordering the cones and show lines**: through nearest neighbor algorithm the cones in each side are ordered starting from the closest to the origin, then a set of lines are shown from one centroid to another.

**Key result:**
The pipeline now detects the sides of the tracks and shows the track borders.

![Level 4 result](docs/level4.png)

### Level 5 - Odometry
This level implements **visual odometry** to estimate the transformation between consecutive point cloud frames.

**New Implementations:**
* **Dual point cloud loading:** the system now accepts two PCD files as input (source and target frames) to perform frame-to-frame registration.
* **Voxel Grid downsampling** (`pcl::VoxelGrid`) with 0.02m leaf size to reduce computational cost while preserving geometric structure.
* **Statistical Outlier Removal** to eliminate noise and isolated points that could affect registration accuracy.
* **ICP registration** (`pcl::IterativeClosestPoint`):
  * Aligns the source frame to the target frame using point-to-point ICP.
  * Configured with optimized parameters: 50 max iterations, 0.1m correspondence distance, and convergence thresholds.
  * Returns a 4×4 transformation matrix (rotation + translation) representing the sensor's ego-motion.
* **Side-by-side visualization:**
  * **Left viewport (BEFORE):** shows misaligned clouds (source in red, target in cyan).
  * **Right viewport (AFTER):** shows aligned clouds (transformed source in green, target in cyan).
  * Displays fitness score and transformation quality metrics.

**Key result:**
The pipeline now estimates frame-to-frame transformations, enabling tracking of the vehicle's movement through the environment.

This was the final result for the task:

```
ICP has converged, score: 1.20885
Transformation matrix:
   0.999994 -0.00142365  0.00294651  0.00183095
 0.00142087    0.999999 0.000907195  -0.0109694
-0.00294773 -0.00090296    0.999995   0.0134926
          0           0           0           1
```

![Level 5 result](docs/level5.png)