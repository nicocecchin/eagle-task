#include <pcl/io/pcd_io.h>
#include <pcl/visualization/pcl_visualizer.h>
#include <pcl/point_types.h>
#include <iostream>

int main(int argc, char** argv){
  std::string file = argc>1 ? argv[1] : "data/cones.pcd";
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
  if(pcl::io::loadPCDFile(file, *cloud) == -1){
    std::cerr << "Cannot read " << file << std::endl; return -1;
  }
  std::cout << "Loaded " << cloud->points.size() << " points from " << file << std::endl;
  pcl::visualization::PCLVisualizer viewer("viewer");
  viewer.addPointCloud<pcl::PointXYZRGB>(cloud, "cloud");
  viewer.setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, "cloud");
  viewer.addCoordinateSystem(1.0);
  viewer.initCameraParameters();
  while(!viewer.wasStopped()) viewer.spinOnce(100);
  return 0;
}
