// #include <pcl/io/pcd_io.h>
// #include <pcl/point_types.h>
// #include <pcl/filters/voxel_grid.h>
// #include <pcl/filters/statistical_outlier_removal.h>
// #include <pcl/filters/extract_indices.h>
// #include <pcl/filters/passthrough.h>
// #include <pcl/filters/filter.h>
// #include <pcl/search/kdtree.h>
// #include <pcl/segmentation/extract_clusters.h>
// #include <pcl/visualization/pcl_visualizer.h>
// #include <pcl/common/common.h>
// #include <iostream>
// #include <random>
// #include <pcl/segmentation/sac_segmentation.h>
// #include <Eigen/Dense>

// #include <pcl/ModelCoefficients.h>
// #include <pcl/features/normal_3d.h>
// #include <pcl/sample_consensus/method_types.h>
// #include <pcl/sample_consensus/model_types.h>

// using namespace std;


// int main(int argc, char** argv) {
//     string filename = "data/cones.pcd";
//     if (argc > 1) filename = argv[1];

//     // Load point cloud
//     pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
//     if (pcl::io::loadPCDFile<pcl::PointXYZRGB>(filename, *cloud) == -1) {
//         cerr << "Error: unable to load " << filename << endl;
//         return -1;
//     }

//     // Set all points to white
//     for (auto& p : cloud->points) {
//         p.r = 255;  
//         p.g = 255;
//         p.b = 255;  
//     }
//     cout << "Loaded " << cloud->points.size() << " points from file " << filename << endl;

//     // Remove NaN points
//     std::vector<int> indices;
//     pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_no_nan(new pcl::PointCloud<pcl::PointXYZRGB>);
//     pcl::removeNaNFromPointCloud(*cloud, *cloud_no_nan, indices);
//     std::cout << "Dopo removeNaN: " << cloud_no_nan->size() << " punti\n";

//     // Analyze the point cloud dimensions
//     pcl::PointXYZRGB min_pt, max_pt;
//     pcl::getMinMax3D(*cloud_no_nan, min_pt, max_pt);
//     cout << "Point cloud bounds:" << endl;
//     cout << "X: " << min_pt.x << " to " << max_pt.x << " (range: " << max_pt.x - min_pt.x << ")" << endl;
//     cout << "Y: " << min_pt.y << " to " << max_pt.y << " (range: " << max_pt.y - min_pt.y << ")" << endl;
//     cout << "Z: " << min_pt.z << " to " << max_pt.z << " (range: " << max_pt.z - min_pt.z << ")" << endl;

//     // RANSAC Plane Segmentation
//     pcl::SACSegmentation<pcl::PointXYZRGB> seg;
//     seg.setOptimizeCoefficients(true);
//     seg.setModelType(pcl::SACMODEL_PLANE);
//     seg.setMethodType(pcl::SAC_RANSAC);
//     seg.setDistanceThreshold(0.05);
//     seg.setMaxIterations(1000);

//     pcl::ExtractIndices<pcl::PointXYZRGB> extract;

//     const int max_planes = 3;
//     const int min_inliers = 100;
//     int i = 0;
//     int planes_found = 0;
//     pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_no_surfaces(new pcl::PointCloud<pcl::PointXYZRGB>);
//     *cloud_no_surfaces = *cloud_no_nan;

//     for(i=0; i<10; i++){
//         pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
//         pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);

//         seg.setInputCloud(cloud_no_surfaces);
//         seg.segment(*inliers, *coefficients);

//         if (inliers->indices.size() == 0){
//             cout << "No plane found. " << endl;
//             break;
//         }
//         if (inliers->indices.size() < min_inliers){
//             cout << "Plane with too few inliers: " << inliers->indices.size() << endl;
//             break;
//         }
        
//         extract.setInputCloud(cloud_no_surfaces);
//         extract.setIndices(inliers);
//         extract.setNegative(true);
//         pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_temp(new pcl::PointCloud<pcl::PointXYZRGB>);
//         extract.filter(*cloud_temp);
//         cloud_no_surfaces.swap(cloud_temp);
//         planes_found++;

//         if (planes_found >= max_planes) {
//             cout << "Reached maximum number of planes to remove: " << max_planes << endl;
//             break;
//         }
//     }

//     // Remove statistical outliers
//     pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZRGB>);
//     pcl::StatisticalOutlierRemoval<pcl::PointXYZRGB> sor;
//     sor.setInputCloud (cloud_no_surfaces);
//     sor.setMeanK (20);
//     sor.setStddevMulThresh (0.4);
//     sor.filter (*cloud_filtered);
//     cout << "Removed " << cloud_no_surfaces->size() - cloud_filtered->size() << " statistical outliers.\n";

//     // KDTree for clustering
//     pcl::search::KdTree<pcl::PointXYZRGB>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZRGB>);
//     tree->setInputCloud(cloud_filtered);

//     // Euclidean Cluster Extraction
//     vector<pcl::PointIndices> cluster_indices;
//     pcl::EuclideanClusterExtraction<pcl::PointXYZRGB> ec;
//     ec.setClusterTolerance(0.10);
//     ec.setMinClusterSize(10);
//     ec.setMaxClusterSize(25000);
//     ec.setSearchMethod(tree);
//     ec.setInputCloud(cloud_filtered);
//     ec.extract(cluster_indices);
//     std::cout << "Number of clusters found: " << cluster_indices.size() << std::endl;

//     // Assign semi-random colors to each cluster
//     std::mt19937 rng;
//     rng.seed(std::random_device()());
//     std::uniform_int_distribution<int> dist(150, 255);

//     pcl::PointCloud<pcl::PointXYZRGB>::Ptr final_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
//     for (const auto& indices : cluster_indices) {
//         uint8_t r = dist(rng);
//         uint8_t g = dist(rng);
//         uint8_t b = dist(rng);

//         for (const auto& idx : indices.indices) {
//             pcl::PointXYZRGB point = cloud_filtered->points[idx];
//             point.r = r;
//             point.g = g;
//             point.b = b;
//             final_cloud->points.push_back(point);
//         }
//     }

//     // Cone model segmentation setup
//     pcl::PointCloud<pcl::Normal>::Ptr cloud_normals (new pcl::PointCloud<pcl::Normal>);
//     // pcl::ExtractIndices<pcl::Normal> extract_normals;
//     pcl::NormalEstimation<pcl::PointXYZRGB, pcl::Normal> ne;
    

//     pcl::SACSegmentationFromNormals<pcl::PointXYZRGB, pcl::Normal> seg2;
//     seg2.setOptimizeCoefficients (true);
//     seg2.setModelType (pcl::SACMODEL_CONE);
//     seg2.setMethodType (pcl::SAC_RANSAC);
//     seg2.setNormalDistanceWeight (0.1);
//     seg2.setMaxIterations (100);
//     seg2.setDistanceThreshold (0.1);
//     seg2.setRadiusLimits (0, 1.0);

//     // Create a separate cloud for detected cones
//     pcl::PointCloud<pcl::PointXYZRGB>::Ptr cone_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);

//     // For each cluster, attempt to fit a cone model
//     int cone_count = 0;
//     for (const auto& indices : cluster_indices) {
//         pcl::PointCloud<pcl::PointXYZRGB>::Ptr cluster_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
//         pcl::ExtractIndices<pcl::PointXYZRGB> extract_cluster;
//         pcl::PointIndices::Ptr cluster_indices_ptr(new pcl::PointIndices(indices));

//         if (cluster_indices_ptr->indices.size() < 10 || cluster_indices_ptr->indices.size() > 2000) {
//             std::cout << "Cluster too small or too large, skipping cone detection." << std::endl;
//             continue;
//         }

//         extract_cluster.setInputCloud(final_cloud);
//         extract_cluster.setIndices(cluster_indices_ptr);
//         extract_cluster.setNegative(false);
//         extract_cluster.filter(*cluster_cloud);

//         pcl::PointXYZRGB min_pt, max_pt;
//         pcl::getMinMax3D(*cluster_cloud, min_pt, max_pt);
        
//         float width = std::max(max_pt.x - min_pt.x, max_pt.y - min_pt.y);
//         float height = max_pt.z - min_pt.z;
        
//         // Cones should have reasonable height/width ratio
//         if (height < 0.4 || height > 0.8 || width > 0.5) {
//         // if (width/height < 2) {
//             std::cout << "Cluster dimensions: " << width << "x" << height << std::endl
//                       << "width/height ratio: " << width/height
//                       << " - skipped (geometry filter)" << std::endl;
//             continue;
//         }

//         // Estimate normals for the cluster
//         ne.setInputCloud(cluster_cloud);
//         ne.setKSearch(cluster_indices_ptr->indices.size());
//         ne.compute(*cloud_normals);

//         // extract_normals.setInputCloud(cloud_normals);
//         seg2.setInputNormals(cloud_normals);

//         seg2.setInputCloud (cluster_cloud);
//         pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
//         pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
//         seg2.segment (*inliers, *coefficients);

//         if (inliers->indices.size () == 0) {
//             std::cout << "Could not estimate a cone model for the given cluster." << std::endl;
//         }
//         else {
//             std::cout << "Cone model coefficients: ";
//             for (const auto& coeff : coefficients->values) {
//                 std::cout << coeff << " ";
//             }
//             std::cout << std::endl;
//             cone_count++;

//             // Add the cone points to the cone cloud (colored red for visibility)
//             for (const auto& idx : inliers->indices) {
//                 pcl::PointXYZRGB cone_point = cluster_cloud->points[idx];
//                 cone_point.r = 255;  // Red color for cones
//                 cone_point.g = 0;
//                 cone_point.b = 0;
//                 cone_cloud->points.push_back(cone_point);
//             }
//         }
      
//     }
//     std::cout << "Total cones detected: " << cone_count << std::endl;
//     std::cout << "Total cone points: " << cone_cloud->points.size() << std::endl;

    
//     // Visualization
//     pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("PCL Viewer"));
//     viewer->setBackgroundColor(0, 0, 0);
//     viewer->addPointCloud<pcl::PointXYZRGB>(final_cloud, "sample cloud");
    
//     // Add the cone cloud with a different name
//     if (cone_cloud->points.size() > 0) {
//         viewer->addPointCloud<pcl::PointXYZRGB>(cone_cloud, "cone cloud");
//         viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 3, "cone cloud");
//     }
    
//     viewer->addCoordinateSystem(1.0);
//     viewer->initCameraParameters();

//     while (!viewer->wasStopped()) {
//         viewer->spinOnce(100);
//     }
//     return 0;
// }
