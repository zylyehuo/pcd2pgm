#include <ros/ros.h>
#include <nav_msgs/OccupancyGrid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <fstream>
#include <opencv2/opencv.hpp>

class PCDToPGMConverter {
private:
    std::string input_pcd_file_;
    std::string output_pgm_file_;
    std::string output_yaml_file_;
    double map_resolution_;
    double min_height_;
    double max_height_;
    double voxel_size_;

public:
    PCDToPGMConverter() : map_resolution_(0.05), min_height_(0.1), max_height_(2.0), voxel_size_(0.1) {}

    void setParameters(const std::string& input_file, const std::string& output_file, 
                      double resolution = 0.05, double min_z = 0.1, double max_z = 2.0) {
        input_pcd_file_ = input_file;
        output_pgm_file_ = output_file + ".pgm";
        output_yaml_file_ = output_file + ".yaml";
        map_resolution_ = resolution;
        min_height_ = min_z;
        max_height_ = max_z;
    }

    bool convert() {
        // 1. 加载PCD文件
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        if (pcl::io::loadPCDFile<pcl::PointXYZ>(input_pcd_file_, *cloud) == -1) {
            ROS_ERROR("Could not read PCD file: %s", input_pcd_file_.c_str());
            return false;
        }
        ROS_INFO("Loaded %lu points from PCD file", cloud->points.size());

        // 2. 高度滤波
        pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::PassThrough<pcl::PointXYZ> pass;
        pass.setInputCloud(cloud);
        pass.setFilterFieldName("z");
        pass.setFilterLimits(min_height_, max_height_);
        pass.filter(*filtered_cloud);
        ROS_INFO("After height filtering: %lu points", filtered_cloud->points.size());

        // 3. 体素滤波降采样
        pcl::PointCloud<pcl::PointXYZ>::Ptr downsampled_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::VoxelGrid<pcl::PointXYZ> voxel_grid;
        voxel_grid.setInputCloud(filtered_cloud);
        voxel_grid.setLeafSize(voxel_size_, voxel_size_, voxel_size_);
        voxel_grid.filter(*downsampled_cloud);
        ROS_INFO("After voxel filtering: %lu points", downsampled_cloud->points.size());

        // 4. 创建占据栅格地图
        return createOccupancyGrid(downsampled_cloud);
    }

private:
    bool createOccupancyGrid(const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud) {
        if (cloud->empty()) {
            ROS_ERROR("Cloud is empty after filtering");
            return false;
        }

        // 计算点云边界
        double min_x = std::numeric_limits<double>::max();
        double max_x = std::numeric_limits<double>::lowest();
        double min_y = std::numeric_limits<double>::max();
        double max_y = std::numeric_limits<double>::lowest();

        for (const auto& point : cloud->points) {
            if (point.x < min_x) min_x = point.x;
            if (point.x > max_x) max_x = point.x;
            if (point.y < min_y) min_y = point.y;
            if (point.y > max_y) max_y = point.y;
        }

        // 计算地图尺寸
        int width = std::ceil((max_x - min_x) / map_resolution_);
        int height = std::ceil((max_y - min_y) / map_resolution_);
        
        ROS_INFO("Map dimensions: %d x %d", width, height);
        ROS_INFO("Map bounds: x[%.2f, %.2f], y[%.2f, %.2f]", min_x, max_x, min_y, max_y);

        // 创建占据栅格
        cv::Mat occupancy_grid = cv::Mat::ones(height, width, CV_8UC1) * 255; // 初始化为空闲(255)

        // 将点云投影到栅格
        for (const auto& point : cloud->points) {
            int grid_x = std::floor((point.x - min_x) / map_resolution_);
            int grid_y = std::floor((point.y - min_y) / map_resolution_);
            
            if (grid_x >= 0 && grid_x < width && grid_y >= 0 && grid_y < height) {
                occupancy_grid.at<uchar>(height - 1 - grid_y, grid_x) = 0; // 占据设置为0
            }
        }

        // 保存PGM文件
        if (!cv::imwrite(output_pgm_file_, occupancy_grid)) {
            ROS_ERROR("Failed to save PGM file: %s", output_pgm_file_.c_str());
            return false;
        }

        // 保存YAML文件
        if (!saveYamlFile(min_x, min_y, width, height)) {
            return false;
        }

        ROS_INFO("Successfully converted PCD to PGM: %s", output_pgm_file_.c_str());
        return true;
    }

    bool saveYamlFile(double origin_x, double origin_y, int width, int height) {
        std::ofstream yaml_file(output_yaml_file_);
        if (!yaml_file.is_open()) {
            ROS_ERROR("Failed to create YAML file: %s", output_yaml_file_.c_str());
            return false;
        }

        std::string pgm_filename = output_pgm_file_.substr(output_pgm_file_.find_last_of("/") + 1);

        yaml_file << "image: " << pgm_filename << "\n";
        yaml_file << "resolution: " << map_resolution_ << "\n";
        yaml_file << "origin: [" << origin_x << ", " << origin_y << ", 0.0]\n";
        yaml_file << "negate: 0\n";
        yaml_file << "occupied_thresh: 0.65\n";
        yaml_file << "free_thresh: 0.196\n";

        yaml_file.close();
        ROS_INFO("YAML file saved: %s", output_yaml_file_.c_str());
        return true;
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "pcd_to_pgm_converter");
    
    if (argc < 3) {
        ROS_ERROR("Usage: rosrun pcd_to_pgm pcd_to_pgm_node <input.pcd> <output_prefix> [resolution] [min_z] [max_z]");
        ROS_ERROR("Example: rosrun pcd_to_pgm pcd_to_pgm_node /home/yehuo/pcd2pgm/pcd2pgm_ws/map/custom/drone_map_01.pcd /home/yehuo/pcd2pgm/pcd2pgm_ws/map/custom/drone_map_01 0.05 0.1 2.0");
        return 1;
    }

    std::string input_file = argv[1];
    std::string output_prefix = argv[2];
    double resolution = (argc > 3) ? std::atof(argv[3]) : 0.05;
    double min_z = (argc > 4) ? std::atof(argv[4]) : 0.1;
    double max_z = (argc > 5) ? std::atof(argv[5]) : 2.0;

    PCDToPGMConverter converter;
    converter.setParameters(input_file, output_prefix, resolution, min_z, max_z);
    
    if (converter.convert()) {
        ROS_INFO("Conversion completed successfully!");
    } else {
        ROS_ERROR("Conversion failed!");
        return 1;
    }

    return 0;
}
