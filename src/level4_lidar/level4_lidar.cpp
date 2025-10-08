#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/filter.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/visualization/pcl_visualizer.h>
#include <pcl/common/common.h>
#include <iostream>
#include <random>
#include <pcl/segmentation/sac_segmentation.h>
#include <Eigen/Dense>
#include <pcl/registration/icp.h>

#include <pcl/ModelCoefficients.h>
#include <pcl/features/normal_3d.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>

using namespace std;


pcl::PointCloud<pcl::PointXYZRGB>::Ptr createCone(float height=0.5f, float radius=0.15f, int rings=50, int sectors=60) {
    auto cloud = pcl::PointCloud<pcl::PointXYZRGB>::Ptr(new pcl::PointCloud<pcl::PointXYZRGB>());
    cloud->reserve(rings*sectors);
    for (int r = 0; r < rings; ++r) {
        float z = (float)r / (rings-1) * height;            // 0 .. height
        float rr = (1.0f - z/height) * radius;             // linear taper
        for (int s = 0; s < sectors; ++s) {
            float theta = 2.0f * M_PI * s / sectors;
            pcl::PointXYZRGB p;
            p.x = rr * cos(theta);
            p.y = rr * sin(theta);
            p.z = z;
            p.r = 255;  // Set color to red
            p.g = 0;
            p.b = 0;
            cloud->push_back(p);
        }
    }
    pcl::VoxelGrid<pcl::PointXYZRGB> vg;
    vg.setInputCloud(cloud);
    vg.setLeafSize(0.02f, 0.02f, 0.02f);
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr filtered_cone(new pcl::PointCloud<pcl::PointXYZRGB>);
    vg.filter(*filtered_cone);
    return filtered_cone;
}

void returnLine(pcl::ModelCoefficients::Ptr track_coefficients, pcl::PointXYZRGB &point_start, pcl::PointXYZRGB &point_end){
  point_start.x = track_coefficients->values[0] - track_coefficients->values[3]*10.0f;
  point_start.y = track_coefficients->values[1] - track_coefficients->values[4]*10.0f;
  point_start.z = track_coefficients->values[2] - track_coefficients->values[5]*10.0f;
  point_start.r = 0; point_start.g = 0; point_start.b = 255; // Blue color
  point_end.x = track_coefficients->values[0] + track_coefficients->values[3]*10.0f;
  point_end.y = track_coefficients->values[1] + track_coefficients->values[4]*10.0f;
  point_end.z = track_coefficients->values[2] + track_coefficients->values[5]*10.0f;
  point_end.r = 0; point_end.g = 0; point_end.b = 255; // Blue color

}

auto order_track_points = [](const pcl::PointCloud<pcl::PointXYZRGB>::Ptr& track_points) {
  std::vector<pcl::PointXYZRGB> ordered;
  if (track_points->empty()) return ordered;

  std::vector<bool> visited(track_points->size(), false);

  // Find the point closest to the origin (0,0,0)
  int start_idx = 0;
  float min_dist = std::numeric_limits<float>::max();
  for (size_t i = 0; i < track_points->size(); ++i) {
    float dist = track_points->points[i].x * track_points->points[i].x +
            track_points->points[i].y * track_points->points[i].y +
            track_points->points[i].z * track_points->points[i].z;
    if (dist < min_dist) {
      min_dist = dist;
      start_idx = i;
    }
  }

  ordered.push_back(track_points->points[start_idx]);
  visited[start_idx] = true;

  for (size_t count = 1; count < track_points->size(); ++count) {
    int last_idx = -1;
    for (size_t i = 0; i < track_points->size(); ++i) {
      if (visited[i] && (ordered.back().x == track_points->points[i].x) &&
        (ordered.back().y == track_points->points[i].y) &&
        (ordered.back().z == track_points->points[i].z)) {
        last_idx = i;
        break;
      }
    }
    float min_nn_dist = std::numeric_limits<float>::max();
    int next_idx = -1;
    for (size_t i = 0; i < track_points->size(); ++i) {
      if (!visited[i]) {
        float dx = track_points->points[i].x - ordered.back().x;
        float dy = track_points->points[i].y - ordered.back().y;
        float dz = track_points->points[i].z - ordered.back().z;
        float dist = dx*dx + dy*dy + dz*dz;
        if (dist < min_nn_dist) {
          min_nn_dist = dist;
          next_idx = i;
        }
      }
    }
    if (next_idx != -1) {
      ordered.push_back(track_points->points[next_idx]);
      visited[next_idx] = true;
    }
  }
  
  return ordered;
};

int main(int argc, char** argv) {
  string filename = "data/cones.pcd";
  if (argc > 1) filename = argv[1];

  // Load point cloud
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
  if (pcl::io::loadPCDFile<pcl::PointXYZRGB>(filename, *cloud) == -1) {
      cerr << "Error: unable to load " << filename << endl;
      return -1;
  }

  // Set all points to white
  for (auto& p : cloud->points) {
      p.r = 255;  
      p.g = 255;
      p.b = 255;  
  }
  cout << "Loaded " << cloud->points.size() << " points from file " << filename << endl;

  // Remove NaN points
  std::vector<int> indices;
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_no_nan(new pcl::PointCloud<pcl::PointXYZRGB>);
  pcl::removeNaNFromPointCloud(*cloud, *cloud_no_nan, indices);
  std::cout << "Dopo removeNaN: " << cloud_no_nan->size() << " punti\n";

  // Analyze the point cloud dimensions
  pcl::PointXYZRGB min_pt, max_pt;
  pcl::getMinMax3D(*cloud_no_nan, min_pt, max_pt);
  cout << "Point cloud bounds:" << endl;
  cout << "X: " << min_pt.x << " to " << max_pt.x << " (range: " << max_pt.x - min_pt.x << ")" << endl;
  cout << "Y: " << min_pt.y << " to " << max_pt.y << " (range: " << max_pt.y - min_pt.y << ")" << endl;
  cout << "Z: " << min_pt.z << " to " << max_pt.z << " (range: " << max_pt.z - min_pt.z << ")" << endl;

  // RANSAC Plane Segmentation
  pcl::SACSegmentation<pcl::PointXYZRGB> seg;
  seg.setOptimizeCoefficients(true);
  seg.setModelType(pcl::SACMODEL_PLANE);
  seg.setMethodType(pcl::SAC_RANSAC);
  seg.setDistanceThreshold(0.05);
  seg.setMaxIterations(1000);

  pcl::ExtractIndices<pcl::PointXYZRGB> extract;

  const int max_planes = 3;
  const int min_inliers = 100;
  int i = 0;
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_no_surfaces(new pcl::PointCloud<pcl::PointXYZRGB>);
  *cloud_no_surfaces = *cloud_no_nan;
  float floor_values[4] = {0.0, 0.0, 0.0, 0.0};

  for(i=0; i<max_planes; i++){
      pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
      pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);

      seg.setInputCloud(cloud_no_surfaces);
      seg.segment(*inliers, *coefficients);
      cout << "Inliers found: " << inliers->indices.size() << endl;
      cout << "Plane coefficients: " << coefficients->values[0] << " "
            << coefficients->values[1] << " "
            << coefficients->values[2] << " "
            << coefficients->values[3] << endl;
      
      // if is the floor, store its coefficients
      if (coefficients->values[0]<0.1 && coefficients->values[0]>-0.1 &&
          coefficients->values[1]<0.1 && coefficients->values[1]>-0.1 &&
          coefficients->values[2]>0.9 && coefficients->values[3]>0.0){
              floor_values[0] = coefficients->values[0];
              floor_values[1] = coefficients->values[1];
              floor_values[2] = coefficients->values[2];
              floor_values[3] = coefficients->values[3];
              cout << "Floor plane detected with coefficients: "
                    << floor_values[0] << " "
                    << floor_values[1] << " "
                    << floor_values[2] << " "
                    << floor_values[3] << endl;
      }

      if (inliers->indices.size() == 0){
          cout << "No plane found. " << endl;
          break;
      }
      if (inliers->indices.size() < min_inliers){
          cout << "Plane with too few inliers: " << inliers->indices.size() << endl;
          break;
      }
      
      extract.setInputCloud(cloud_no_surfaces);
      extract.setIndices(inliers);
      extract.setNegative(true);
      pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_temp(new pcl::PointCloud<pcl::PointXYZRGB>);
      extract.filter(*cloud_temp);
      cloud_no_surfaces.swap(cloud_temp);
  }

  // Remove statistical outliers
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZRGB>);
  pcl::StatisticalOutlierRemoval<pcl::PointXYZRGB> sor;
  sor.setInputCloud (cloud_no_surfaces);
  sor.setMeanK (20);
  sor.setStddevMulThresh (0.6);
  sor.filter (*cloud_filtered);
  cout << "Removed " << cloud_no_surfaces->size() - cloud_filtered->size() << " statistical outliers.\n";

  // KDTree for clustering
  pcl::search::KdTree<pcl::PointXYZRGB>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZRGB>);
  tree->setInputCloud(cloud_filtered);

  // Euclidean Cluster Extraction
  vector<pcl::PointIndices> cluster_indices;
  pcl::EuclideanClusterExtraction<pcl::PointXYZRGB> ec;
  ec.setClusterTolerance(0.15);
  ec.setMinClusterSize(10);
  ec.setMaxClusterSize(25000);
  ec.setSearchMethod(tree);
  ec.setInputCloud(cloud_filtered);
  ec.extract(cluster_indices);
  std::cout << "Number of clusters found: " << cluster_indices.size() << std::endl;

  // Assign semi-random colors to each cluster
  std::mt19937 rng;
  rng.seed(std::random_device()());
  std::uniform_int_distribution<int> dist(150, 255);

  pcl::PointCloud<pcl::PointXYZRGB>::Ptr final_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
  for (const auto& indices : cluster_indices) {
      uint8_t r = dist(rng);
      uint8_t g = dist(rng);
      uint8_t b = dist(rng);

      for (const auto& idx : indices.indices) {
          pcl::PointXYZRGB point = cloud_filtered->points[idx];
          point.r = r;
          point.g = g;
          point.b = b;
          final_cloud->points.push_back(point);
      }
  }

  // Prepare for cone detection
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr cone_blueprint(new pcl::PointCloud<pcl::PointXYZRGB>);
  *cone_blueprint = *createCone(0.4f, 0.10f, 10, 10); // Create a cone model
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr cones_centroids(new pcl::PointCloud<pcl::PointXYZRGB>);

  // centroid alignment
  for (const auto& indices : cluster_indices){
      pcl::PointCloud<pcl::PointXYZRGB>::Ptr cluster(new pcl::PointCloud<pcl::PointXYZRGB>);
      for (const auto& idx : indices.indices) {
          cluster->points.push_back(cloud_filtered->points[idx]);
      }

      // Compute centroids
      Eigen::Vector4f centroid_cluster;
      pcl::compute3DCentroid(*cluster, centroid_cluster);
      Eigen::Vector4f centroid_cone;
      pcl::compute3DCentroid(*cone_blueprint, centroid_cone);

      float dist_from_ground = fabs(centroid_cluster.x()*floor_values[0] +
                                    centroid_cluster.y()*floor_values[1] +
                                    centroid_cluster.z()*floor_values[2] +
                                    floor_values[3]) /
                                    sqrt(floor_values[0]*floor_values[0] +
                                        floor_values[1]*floor_values[1] +
                                        floor_values[2]*floor_values[2]);

      cout << "Cluster centroid coordinates: " << centroid_cluster.x() << " m, " << centroid_cluster.y() << " m, " << centroid_cluster.z() << " m, distance from ground plane: " << dist_from_ground << " m.\n";
                  
      if (dist_from_ground > 0.2f){
          std::cout << "Cluster too high from ground: " << dist_from_ground << " m. Skipping.\n";
          continue;
      }

      // Compute translation
      Eigen::Vector3f translation = centroid_cluster.head<3>() - centroid_cone.head<3>();

      // Apply translation to cone blueprint
      pcl::PointCloud<pcl::PointXYZRGB>::Ptr translated_cone(new pcl::PointCloud<pcl::PointXYZRGB>);
      for (const auto& p : cone_blueprint->points) {
          pcl::PointXYZRGB new_point = p; 
          new_point.x += translation.x();
          new_point.y += translation.y();
          new_point.z += translation.z();
          translated_cone->points.push_back(new_point);
      }

      // ICP alignment
      pcl::IterativeClosestPoint<pcl::PointXYZRGB, pcl::PointXYZRGB> icp;
      icp.setInputSource(translated_cone);
      icp.setInputTarget(cluster);
      pcl::PointCloud<pcl::PointXYZRGB> aligned_cone;
      icp.align(aligned_cone);
      std::cout << "ICP has " << (icp.hasConverged()?"converged":"not converged") << ", score: " << icp.getFitnessScore() << std::endl;
      
      if (icp.hasConverged() && icp.getFitnessScore() < 0.0035) { // Threshold for a good fit
          std::cout << "Cone detected with score: " << icp.getFitnessScore() << std::endl;
          // Color the aligned cone points in red
          for (auto& p : cluster->points) {
              p.r = 255; p.g = 0; p.b = 0; // Red color
              final_cloud->points.push_back(p);
          }
          // Add centroid point in green
          cones_centroids->points.push_back(pcl::PointXYZRGB(centroid_cluster.x(), centroid_cluster.y(), centroid_cluster.z(), 0, 255, 0));
      }
  }
  
  // Finding tracks between cones
  pcl::SACSegmentation<pcl::PointXYZRGB> track_seg;
  track_seg.setOptimizeCoefficients(true);
  track_seg.setModelType(pcl::SACMODEL_LINE);
  track_seg.setMethodType(pcl::SAC_RANSAC);
  track_seg.setDistanceThreshold(0.5);
  track_seg.setMaxIterations(1000);

  pcl::PointIndices::Ptr track_inliers(new pcl::PointIndices);
  pcl::ModelCoefficients::Ptr track_coefficients(new pcl::ModelCoefficients);
  track_seg.setInputCloud(cones_centroids);
  track_seg.segment(*track_inliers, *track_coefficients);
  cout << "Track line inliers found: " << track_inliers->indices.size() << endl;
  cout << "Track line coefficients: " << track_coefficients->values[0] << " "
        << track_coefficients->values[1] << " "
        << track_coefficients->values[2] << " "
        << track_coefficients->values[3] << " "
        << track_coefficients->values[4] << " "
        << track_coefficients->values[5] << endl;
  
  // creating a line for visualization
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr track_line(new pcl::PointCloud<pcl::PointXYZRGB>);
  pcl::PointXYZRGB point_middle, point_start, point_end;
  returnLine(track_coefficients, point_start, point_end);

  pcl::PointCloud<pcl::PointXYZRGB>::Ptr track_1(new pcl::PointCloud<pcl::PointXYZRGB>);
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr track_2(new pcl::PointCloud<pcl::PointXYZRGB>);

  for(auto& point : cones_centroids->points){
    // Check if the current point is in the track_inliers
    bool is_inlier = std::find(track_inliers->indices.begin(), track_inliers->indices.end(), &point - &cones_centroids->points[0]) != track_inliers->indices.end();
    if (is_inlier) {
      point.r = 0; point.g = 255; point.b = 0; // Green color
      track_1->points.push_back(point);
    } else {
      point.r = 255; point.g = 255; point.b = 0; // Yellow color
      track_2->points.push_back(point);
    }
  }

  // creates vectors with the two track points in order to fit a line to each of them
  std::vector<pcl::PointXYZRGB> track_order_1, track_order_2;

  if (track_1->points.size() >= 2) {
    track_order_1 = order_track_points(track_1);
  }
  if (track_2->points.size() >= 2) {
    track_order_2 = order_track_points(track_2);
  }

  // Visualization
  pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("PCL Viewer"));
  viewer->setBackgroundColor(0, 0, 0);
  viewer->addPointCloud<pcl::PointXYZRGB>(final_cloud, "sample cloud");
  
  // Add the cone cloud with a different name
  if (final_cloud->points.size() > 0) {
      viewer->addPointCloud<pcl::PointXYZRGB>(final_cloud, "cone cloud");
      viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 1, "cone cloud");
      viewer->addPointCloud<pcl::PointXYZRGB>(cones_centroids, "cone centroids cloud");
      viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 3, "cone centroids cloud");
      // viewer->addLine<pcl::PointXYZRGB>(point_start, point_end, 0.0, 0.0, 1.0, "track line");
      // viewer->setShapeRenderingProperties(pcl::visualization::PCL_VISUALIZER_LINE_WIDTH, 2, "track line");

      for (size_t i = 0; i < track_order_1.size() - 1; ++i) {
        std::string line_id = "track1_line_" + std::to_string(i);
        viewer->addLine<pcl::PointXYZRGB>(track_order_1[i], track_order_1[i + 1], 0.0, 1.0, 0.0, line_id);
        viewer->setShapeRenderingProperties(pcl::visualization::PCL_VISUALIZER_LINE_WIDTH, 2, line_id);
      }
      for (size_t i = 0; i < track_order_2.size() - 1; ++i) {
        std::string line_id = "track2_line_" + std::to_string(i);
        viewer->addLine<pcl::PointXYZRGB>(track_order_2[i], track_order_2[i + 1], 1.0, 1.0, 0.0, line_id);
        viewer->setShapeRenderingProperties(pcl::visualization::PCL_VISUALIZER_LINE_WIDTH, 2, line_id);
      }
  }
  
  viewer->addCoordinateSystem(1.0);
  viewer->initCameraParameters();

  while (!viewer->wasStopped()) {
      viewer->spinOnce(100);
  }
  return 0;
}

