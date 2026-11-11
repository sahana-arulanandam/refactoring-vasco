#include <rclcpp/rclcpp.hpp>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/segmentation/progressive_morphological_filter.h>


int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto opts = rclcpp::NodeOptions().allow_undeclared_parameters(true);
    auto node = std::make_shared<rclcpp::Node>("pcd_ground_remove_pmf", opts);

    std::string input = node->declare_parameter<std::string>("input_pcd", "");
    std::string output = node->declare_parameter<std::string>("output_pcd", "");

    RCLCPP_INFO(node->get_logger(), "Loading PCD: %s", input.c_str());

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
    if (pcl::io::loadPCDFile(input, *cloud) < 0)
    {
        RCLCPP_ERROR(node->get_logger(), "Failed to load PCD file.");
        rclcpp::shutdown();
        return 1;
    }

    RCLCPP_INFO(node->get_logger(), "Loaded %zu points", cloud->size());

    // Output containers
    pcl::PointCloud<pcl::PointXYZ>::Ptr ground(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::PointCloud<pcl::PointXYZ>::Ptr nonground(new pcl::PointCloud<pcl::PointXYZ>());

    // Progressive Morphological Filter
    pcl::ProgressiveMorphologicalFilter<pcl::PointXYZ> pmf;

    pmf.setInputCloud(cloud);
    pmf.setMaxWindowSize(20);       // default 20
    pmf.setSlope(1.0f);             // slope of terrain
    pmf.setInitialDistance(0.5f);   // initial height threshold
    pmf.setMaxDistance(3.0f);       // max allowed height difference
    pmf.setCellSize(1.0f);

    pcl::PointIndicesPtr ground_indices(new pcl::PointIndices());
    pmf.extract(ground_indices->indices);

    // Extract ground and non-ground
    for (size_t i = 0; i < cloud->size(); i++) {
        if (std::binary_search(ground_indices->indices.begin(),
                               ground_indices->indices.end(),
                               i))
        {
            ground->push_back((*cloud)[i]);
        }
        else
        {
            nonground->push_back((*cloud)[i]);
        }
    }

    RCLCPP_INFO(node->get_logger(),
                "Ground points: %zu | Non-ground: %zu",
                ground->size(), nonground->size());

    if (pcl::io::savePCDFileASCII(output, *nonground) < 0)
    {
        RCLCPP_ERROR(node->get_logger(), "Failed to save output PCD.");
        rclcpp::shutdown();
        return 1;
    }

    RCLCPP_INFO(node->get_logger(), "Saved filtered cloud: %s", output.c_str());

    rclcpp::shutdown();
    return 0;
}
