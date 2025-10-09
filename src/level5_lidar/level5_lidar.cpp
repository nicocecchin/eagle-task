#include <pcl/io/pcd_io.h>
#include <pcl/visualization/pcl_visualizer.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/registration/icp.h>
#include <iostream>

int main(int argc, char** argv){
  if(argc < 3){
      std::cerr << "Usage: " << argv[0] << " <source.pcd> <target.pcd>" << std::endl;
      return -1;
  }
  
  std::string file1 = argv[1];
  std::string file2 = argv[2];
  
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud1(new pcl::PointCloud<pcl::PointXYZRGB>);
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud2(new pcl::PointCloud<pcl::PointXYZRGB>);

  if(pcl::io::loadPCDFile(file1, *cloud1) == -1){
      std::cerr << "Cannot read " << file1 << std::endl; 
      return -1;
  }
  
  if(pcl::io::loadPCDFile(file2, *cloud2) == -1){
      std::cerr << "Cannot read " << file2 << std::endl; 
      return -1;
  }
  
  std::cout << "Before filtering: " << cloud1->points.size() << " and " << cloud2->points.size() << " points" << std::endl;
  
  // Downsampling
  pcl::VoxelGrid<pcl::PointXYZRGB> vg;
  vg.setLeafSize(0.02f, 0.02f, 0.02f);
  
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr filtered_cloud1(new pcl::PointCloud<pcl::PointXYZRGB>);
  vg.setInputCloud(cloud1);
  vg.filter(*filtered_cloud1);
  
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr filtered_cloud2(new pcl::PointCloud<pcl::PointXYZRGB>);
  vg.setInputCloud(cloud2);
  vg.filter(*filtered_cloud2);

  // Outlier removal
  pcl::StatisticalOutlierRemoval<pcl::PointXYZRGB> sor;
  sor.setMeanK(20);
  sor.setStddevMulThresh(0.6);
  
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_filtered1(new pcl::PointCloud<pcl::PointXYZRGB>);
  sor.setInputCloud(filtered_cloud1);
  sor.filter(*cloud_filtered1);
  
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_filtered2(new pcl::PointCloud<pcl::PointXYZRGB>);
  sor.setInputCloud(filtered_cloud2);
  sor.filter(*cloud_filtered2);
  
  std::cout << "After filtering: " << cloud_filtered1->points.size() << " and " << cloud_filtered2->points.size() << " points" << std::endl;

  // Keep original positions for "before" visualization
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud1_original(new pcl::PointCloud<pcl::PointXYZRGB>);
  *cloud1_original = *cloud_filtered1;

  // ICP
  pcl::IterativeClosestPoint<pcl::PointXYZRGB, pcl::PointXYZRGB> icp;
  icp.setInputSource(cloud_filtered1);
  icp.setInputTarget(cloud_filtered2);
  icp.setMaximumIterations(50);
  icp.setMaxCorrespondenceDistance(0.1);
  icp.setTransformationEpsilon(1e-8);
  icp.setEuclideanFitnessEpsilon(1);
  
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud1_aligned(new pcl::PointCloud<pcl::PointXYZRGB>);
  icp.align(*cloud1_aligned);
  
  std::cout << "\nICP has " << (icp.hasConverged()?"converged":"not converged") << ", score: " << icp.getFitnessScore() << std::endl;
  std::cout << "Transformation matrix:\n" << icp.getFinalTransformation() << std::endl;

  // Color coding for better visualization
  // BEFORE view: source=red, target=cyan
  for (auto& p : cloud1_original->points) {
      p.r = 255; p.g = 50; p.b = 50;  // Bright red
  }
  for (auto& p : cloud_filtered2->points) {
      p.r = 0; p.g = 255; p.b = 255;  // Cyan
  }
  
  // AFTER view: aligned source=green, target=cyan
  for (auto& p : cloud1_aligned->points) {
      p.r = 50; p.g = 255; p.b = 50;  // Bright green
  }

  // Create viewer with two viewports
  pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("ICP Odometry - Before & After"));
  
  // Viewport 1 (left): BEFORE alignment
  int v1(0);
  viewer->createViewPort(0.0, 0.0, 0.5, 1.0, v1);
  viewer->addText("BEFORE ICP", 10, 10, 20, 1, 1, 1, "v1_text", v1);
  viewer->addPointCloud<pcl::PointXYZRGB>(cloud1_original, "cloud1_before", v1);
  viewer->addPointCloud<pcl::PointXYZRGB>(cloud_filtered2, "cloud2_before", v1);
  viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, "cloud1_before", v1);
  viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, "cloud2_before", v1);
  viewer->addCoordinateSystem(0.3, "coord1", v1);
  
  // Viewport 2 (right): AFTER alignment
  int v2(0);
  viewer->createViewPort(0.5, 0.0, 1.0, 1.0, v2);
  viewer->addText("AFTER ICP (Aligned)", 10, 10, 20, 1, 1, 1, "v2_text", v2);
  viewer->addPointCloud<pcl::PointXYZRGB>(cloud1_aligned, "cloud1_after", v2);
  viewer->addPointCloud<pcl::PointXYZRGB>(cloud_filtered2, "cloud2_after", v2);
  viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, "cloud1_after", v2);
  viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, "cloud2_after", v2);
  viewer->addCoordinateSystem(0.3, "coord2", v2);

  // Add legend text
  std::stringstream ss;
  ss << "Red: Source | Cyan: Target";
  viewer->addText(ss.str(), 10, 30, 16, 1, 0.5, 0.5, "legend1", v1);
  
  ss.str("");
  ss << "Green: Aligned Source | Cyan: Target";
  viewer->addText(ss.str(), 10, 30, 16, 0.5, 1, 0.5, "legend2", v2);
  
  // Fitness score display
  ss.str("");
  ss << "Fitness Score: " << std::fixed << std::setprecision(6) << icp.getFitnessScore();
  viewer->addText(ss.str(), 10, 50, 16, 1, 1, 0, "fitness", v2);

  viewer->initCameraParameters();
  viewer->resetCamera();
  
  std::cout << "\n=== Visualization Guide ===" << std::endl;
  std::cout << "LEFT (Before):  Red=Source, Cyan=Target (misaligned)" << std::endl;
  std::cout << "RIGHT (After):  Green=Aligned Source, Cyan=Target (aligned)" << std::endl;
  std::cout << "\nTip: Use frames further apart (e.g., frame 0 & 10) for more dramatic results!" << std::endl;
  
  while(!viewer->wasStopped()) 
      viewer->spinOnce(100);
  
  return 0;
}