#include <pcl/io/pcd_io.h>
#include <pcl/visualization/pcl_visualizer.h>
#include <pcl/point_types.h>
#include <iostream>

int main(int argc, char** argv){
  std::string file = argc>1 ? argv[1] : "data/cones.pcd";

  // Create a PointCloud pointer and load the PCD file
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGB>);

  if(pcl::io::loadPCDFile(file, *cloud) == -1){
    std::cerr << "Cannot read " << file << std::endl; return -1;
  }
  
  // Set all points to white
  for (auto& p : cloud->points) {
    p.r = 255;  
    p.g = 255;
    p.b = 255;  
  }

  // Output the number of points loaded
  std::cout << "Loaded " << cloud->points.size() << " points from " << file << std::endl;
  
  // Visualization
  pcl::visualization::PCLVisualizer viewer("viewer");
  viewer.addPointCloud<pcl::PointXYZRGB>(cloud, "cloud");
  viewer.setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, "cloud");
  viewer.addCoordinateSystem(1.0);
  viewer.initCameraParameters();
  while(!viewer.wasStopped()) viewer.spinOnce(100);
  return 0;
}
