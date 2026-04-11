// #include <ros/ros.h>
#include <algorithm>
#include <nav_msgs/Path.h>

#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>
#include <pcl/point_cloud.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/features/normal_3d.h>
#include <pcl/common/centroid.h>
#include <pcl/common/common.h>
#include <pcl/surface/mls.h>

#include <pcl/visualization/cloud_viewer.h>
#include <pcl/visualization/pcl_visualizer.h>
#include <sensor_msgs/PointCloud2.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <Eigen/Dense>
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/transform_broadcaster.h"

typedef pcl::PointXYZ PointType; // 可自己修改点云格式

ros::Publisher read_pcd_pub;
ros::Publisher pointCloud_pub;
ros::Publisher splineCloud_pub;
ros::Publisher pointnormal_pub;
ros::Publisher normals_marker_arrypub;
ros::Publisher path_pub;

std::string pcd_doc_path;
std::string output_frame_id;
std::string pointCloud_pubTopic;
std::string output_pcd_path;

double pass_x_min, pass_x_max, pass_y_min, pass_y_max, pass_z_min, pass_z_max;
double voxel_size;
int sor_nearby_number;
double sor_thresh_value;
double x_rotate_value, y_rotate_value, z_rotate_value;
double x_trans_value, y_trans_value, z_trans_value;
double t; // 切面厚度
double d; // 切面间距

// 角度制转弧度制
double rad(double d)
{
    return d * 3.1415926 / 180.0;
}

struct Spline
{
    std::vector<double> a, b, c, d, x;
};

// 三次样条插值的构建函数
Spline cubicSpline(pcl::PointCloud<PointType>::Ptr slicePoints)
{
    std::vector<double> x;
    std::vector<double> y;
    for (auto &slicePoint : slicePoints->points)
    {
        x.push_back(slicePoint.y);
        y.push_back(slicePoint.x);
    }
    int n = x.size() - 1;
    std::vector<double> a(y), b(n), d(n), h(n), alpha(n), l(n + 1), mu(n + 1), z(n + 1), c(n + 1);

    for (int i = 0; i < n; ++i)
    {
        h[i] = x[i + 1] - x[i];
    }

    for (int i = 1; i < n; ++i)
    {
        alpha[i] = (3.0 / h[i]) * (a[i + 1] - a[i]) - (3.0 / h[i - 1]) * (a[i] - a[i - 1]);
    }

    l[0] = 1.0;
    mu[0] = z[0] = 0.0;

    for (int i = 1; i < n; ++i)
    {
        l[i] = 2.0 * (x[i + 1] - x[i - 1]) - h[i - 1] * mu[i - 1];
        mu[i] = h[i] / l[i];
        z[i] = (alpha[i] - h[i - 1] * z[i - 1]) / l[i];
    }

    l[n] = 1.0;
    z[n] = c[n] = 0.0;

    for (int j = n - 1; j >= 0; --j)
    {
        c[j] = z[j] - mu[j] * c[j + 1];
        b[j] = (a[j + 1] - a[j]) / h[j] - h[j] * (c[j + 1] + 2.0 * c[j]) / 3.0;
        d[j] = (c[j + 1] - c[j]) / (3.0 * h[j]);
    }

    return {a, b, c, d, x};
}

// 使用三次样条插值计算值
double splineEval(const Spline &spline, double x_val)
{
    const auto &a = spline.a;
    const auto &b = spline.b;
    const auto &c = spline.c;
    const auto &d = spline.d;
    const auto &x = spline.x;

    int n = x.size() - 1;
    int i = n - 1;

    // 找到插值区间
    for (int j = 0; j < n; ++j)
    {
        if (x_val >= x[j] && x_val <= x[j + 1])
        {
            i = j;
            break;
        }
    }

    double dx = x_val - x[i];
    return a[i] + b[i] * dx + c[i] * dx * dx + d[i] * dx * dx * dx;
}

class PointGet
{
public:
    PointGet() {
        point_sub = nh_.subscribe("/image_point_pub", 1,
            &PointGet::PointCloudCallback, this);
    };
    ~PointGet() {};

    void PointCloudCallback(const sensor_msgs::PointCloud2::ConstPtr &msg);

private:
    ros::NodeHandle nh_;
    ros::Subscriber point_sub;
};
void PointGet::PointCloudCallback(const sensor_msgs::PointCloud2::ConstPtr &msg)
{
    pcl::PointCloud<PointType>::Ptr pcl_cloud_in(new pcl::PointCloud<PointType>);
    pcl::fromROSMsg(*msg, pcl_cloud_in);
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "read_pcd");
    ros::NodeHandle nh;

    /********************************参数初始化**********************************************/
    nh.param<double>("pass_x_min", pass_x_min, 1.0);
    nh.param<double>("pass_x_max", pass_x_max, 2.0);
    nh.param<double>("pass_y_min", pass_y_min, 1.0);
    nh.param<double>("pass_y_max", pass_y_max, 2.0);
    nh.param<double>("pass_z_min", pass_z_min, 1.0);
    nh.param<double>("pass_z_max", pass_z_max, 2.0);
    nh.param<double>("voxel_size", voxel_size, 0.01);
    nh.param<int>("sor_nearby_number", sor_nearby_number, 30);
    nh.param<double>("sor_thresh_value", sor_thresh_value, 1.0);
    nh.param<double>("x_rotate_value", x_rotate_value, 0.0);
    nh.param<double>("y_rotate_value", y_rotate_value, 0.0);
    nh.param<double>("z_rotate_value", z_rotate_value, 0.0);
    nh.param<double>("x_trans_value", x_trans_value, 0.0);
    nh.param<double>("y_trans_value", y_trans_value, 0.0);
    nh.param<double>("z_trans_value", z_trans_value, 0.0);
    nh.param<double>("t", t, 3.0);
    nh.param<double>("d", d, 3.0);

    nh.param<std::string>("output_frame_id", output_frame_id, "map");
    nh.param<std::string>("pcd_doc_path", pcd_doc_path, "./read_pcd/pcd/test.pcd");
    nh.param<std::string>("pointCloud_pubTopic", pointCloud_pubTopic, "/handle_point");
    nh.param<std::string>("output_pcd_path", output_pcd_path, "./read_pcd/pcd/output.pcd");
    /***************************************************************************************/

    read_pcd_pub = nh.advertise<sensor_msgs::PointCloud2>("/input_cloud", 10);        // PCD原始点云发布
    pointCloud_pub = nh.advertise<sensor_msgs::PointCloud2>(pointCloud_pubTopic, 10); // PCD处理之后点云发布
    splineCloud_pub = nh.advertise<sensor_msgs::PointCloud2>("/splinre_point", 10);
    pointnormal_pub = nh.advertise<visualization_msgs::Marker>("/normals_marker", 10);
    normals_marker_arrypub = nh.advertise<visualization_msgs::MarkerArray>("/normals_marker_arry", 10);
    path_pub = nh.advertise<nav_msgs::Path>("trajectory", 1, true);
    /********************************PCD点云获取**********************************************/
    pcl::PointCloud<PointType>::Ptr pcd_cloud_in(new pcl::PointCloud<PointType>);
    if (pcl::io::loadPCDFile<PointType>(pcd_doc_path, *pcd_cloud_in) == -1)
    {
        PCL_ERROR("Couldn't read file: %s \n", pcd_doc_path.c_str());
        return (-1);
    }

    float minY = 100000.0;
    float minZ = 100000.0;
    float maxZ = -1000000.0;

    for (auto &point : pcd_cloud_in->points)
        std::swap(point.y, point.z);

    for (auto &point : pcd_cloud_in->points)
        point.x = -point.x;

    for (auto &point : pcd_cloud_in->points)
    {
        if (point.y < minY)
            minY = point.y;
        if (point.z < minZ)
            minZ = point.z;
        if (point.z > maxZ)
            maxZ = point.z;
    }

    for (auto &point : pcd_cloud_in->points)
    {
        point.y -= minY;
        point.z -= minZ;
    }

    sensor_msgs::PointCloud2 input_cloud;
    pcl::toROSMsg(*pcd_cloud_in, input_cloud);
    input_cloud.header.frame_id = output_frame_id;

    for (auto &point : pcd_cloud_in->points)
    {
        std::cout << "point.x" << point.x << std::endl;
        std::cout << "point.y" << point.y << std::endl;
        std::cout << "point.z" << point.z << std::endl;
    }

    std::cout << "minZ:" << minZ - minZ << std::endl;
    std::cout << "maxZ:" << maxZ - minZ << std::endl;

    maxZ -= minZ;
    minZ -= minZ;
    // read_pcd_pub.publish(input_cloud);
    /****************************************************************************************/

    /********************************点云处理*************************************************/
    std::vector<pcl::PointCloud<pcl::PointNormal>::Ptr> normalsClouds;
    // std::vector<pcl::PointCloud<pcl::PointNormal>::Ptr> spline_clouds;
    pcl::PointCloud<pcl::PointNormal>::Ptr normalsCloud(new pcl::PointCloud<pcl::PointNormal>);
    pcl::PointCloud<PointType>::Ptr handle_cloud(new pcl::PointCloud<PointType>);
    pcl::PointCloud<PointType>::Ptr filtered_cloud(new pcl::PointCloud<PointType>);
    pcl::PointCloud<PointType>::Ptr filtered_clouds(new pcl::PointCloud<PointType>);
    pcl::PointCloud<PointType>::Ptr viewer_clouds(new pcl::PointCloud<PointType>);
    // pcl::PointCloud<PointType>::Ptr spline_cloud(new pcl::PointCloud<PointType>);
    pcl::PointCloud<pcl::PointNormal>::Ptr spline_clouds(new pcl::PointCloud<pcl::PointNormal>);

    pcl::PointXYZ minPt, maxPt;

    int n = static_cast<int>((maxZ - minZ) / d); // 切片数量
    std::cout << "maxZ - minZ:" << (maxZ - minZ) / d << std::endl;
    std::cout << "n:" << n << std::endl;
    std::vector<pcl::PointCloud<PointType>::Ptr> slices;

    double delta = minZ + d / 2.;
    if ((maxZ - minZ) / d > n)
        n += 1;

    for (size_t pcd_num = 0; pcd_num < n; ++pcd_num)
    {
        // // 计算点云质心
        // Eigen::Vector4f centroid;
        // pcl::compute3DCentroid(*pcd_cloud_in, centroid);
        // Eigen::Matrix3f covariance_matrix;
        // // 计算点云协方差
        // pcl::computeCovarianceMatrix(*pcd_cloud_in, centroid, covariance_matrix);
        // pcl::computeCovarianceMatrixNormalized(*pcd_cloud_in, centroid, covariance_matrix);
        // std::cout << "covariance_matrix:" << covariance_matrix << std::endl;

        //  直通滤波器 X 轴滤波
        pcl::PointCloud<PointType>::Ptr filter_x(new pcl::PointCloud<PointType>);
        pcl::PassThrough<PointType> ptx;
        ptx.setInputCloud(pcd_cloud_in);             // 输入点云
        ptx.setFilterFieldName("x");                 // 对x轴进行操作
        ptx.setFilterLimits(pass_x_min, pass_x_max); // 设置直通滤波器操作范围
        // ptx.setFilterLimitsNegative(true);              //设置保留范围内，还是过滤掉范围内
        ptx.filter(*filter_x); // 执行滤波，过滤结果保存在filter_x

        //  直通滤波器 Y 轴滤波
        pcl::PointCloud<PointType>::Ptr filter_y(new pcl::PointCloud<PointType>);
        pcl::PassThrough<PointType> pty;
        pty.setInputCloud(filter_x);                 // 输入点云
        pty.setFilterFieldName("y");                 // 对y轴进行操作
        pty.setFilterLimits(pass_y_min, pass_y_max); // 设置直通滤波器操作范围
        // pty.setFilterLimitsNegative(false);          // 设置保留范围内，还是过滤掉范围内
        pty.filter(*filter_y); // 执行滤波，过滤结果保存在filter_y

        std::cout << "minZ + pcd_num * d:" << minZ + pcd_num * d << std::endl;
        std::cout << "minZ + pcd_num * d + t:" << minZ + pcd_num * d + t << std::endl;
        //  直通滤波器 Z 轴滤波
        pcl::PointCloud<PointType>::Ptr filter_z(new pcl::PointCloud<PointType>);
        pcl::PassThrough<PointType> ptz;
        ptz.setInputCloud(filter_y); // 输入点云
        ptz.setFilterFieldName("z"); // 对z轴进行操作
        // ptz.setFilterLimits(pass_z_min + (pcd_num * 4), pass_z_max + (pcd_num * 4)); // 设置直通滤波器操作范围
        ptz.setFilterLimits(minZ + pcd_num * d, minZ + pcd_num * d + t); // 设置直通滤波器操作范围
        // ptz.setFilterLimitsNegative(true);              //设置保留范围内，还是过滤掉范围内
        ptz.filter(*filter_z); // 执行滤波，过滤结果保存在filter_z

        //  体素降采样
        pcl::PointCloud<PointType>::Ptr vox_cloud(new pcl::PointCloud<PointType>);
        pcl::VoxelGrid<PointType> vox_grid;
        vox_grid.setInputCloud(filter_z);
        vox_grid.setLeafSize(1, 1, voxel_size); // 设置滤波时创建的体素立方体(m)
        vox_grid.filter(*vox_cloud);

        // //  statisticalOutlierRemoval滤波器移除离群点
        pcl::StatisticalOutlierRemoval<PointType> sor;
        sor.setInputCloud(vox_cloud);
        sor.setMeanK(sor_nearby_number);          // 设置在进行统计时考虑查询点临近点数
        sor.setStddevMulThresh(sor_thresh_value); // 设置判断是否为离群点的阀值
        sor.filter(*filtered_cloud);
        // // // Y轴排序
        sort(filtered_cloud->points.begin(), filtered_cloud->points.end(),
             [&](PointType &pt_1, PointType &pt_2) -> bool
             {
                 return pt_1.y < pt_2.y;
             });

        pcl::PointCloud<pcl::PointNormal> mls_points;
        // mls对象
        pcl::MovingLeastSquares<PointType, pcl::PointNormal> mls;
        pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>());

        mls.setComputeNormals(true);
        mls.setInputCloud(filtered_cloud);
        mls.setPolynomialFit(true); // 设置为true则在平滑过程中采用多项式拟合来提高精度
        mls.setPolynomialOrder(2);  // MLS拟合的阶数，默认是2
        mls.setSearchMethod(tree);
        mls.setSearchRadius(4.0); // 搜索半径
        mls.process(mls_points);

        normalsCloud = mls_points.makeShared();
        // pcl::getMinMax3D(*filtered_cloud, minPt, maxPt);
        // double averageZ;
        std::cout << "normalsCloud.size():" << normalsCloud->points.size() << std::endl;
        std::cout << "filtered_cloud.size():" << filtered_cloud->points.size() << std::endl;

        for (size_t i = 0; i < filtered_cloud->points.size(); ++i)
        {
            // averageZ += filtered_cloud->points[i].z;
            filtered_clouds->points.push_back(filtered_cloud->points[i]);
            if (pcd_num % 2 == 0)
            {
                normalsCloud->points[i].x = filtered_cloud->points[filtered_cloud->points.size() - 1 - i].x;
                normalsCloud->points[i].y = filtered_cloud->points[filtered_cloud->points.size() - 1 - i].y;
                normalsCloud->points[i].z = filtered_cloud->points[filtered_cloud->points.size() - 1 - i].z;
            }
            else
            {
                normalsCloud->points[i].x = filtered_cloud->points[i].x;
                normalsCloud->points[i].y = filtered_cloud->points[i].y;
                normalsCloud->points[i].z = filtered_cloud->points[i].z;
            }
        }

        slices.push_back(filtered_cloud);

        delta = minZ + d / 2 + pcd_num * d;
        std::cout << "delta:" << delta << std::endl;
        // pcl::PointCloud<PointType>::Ptr N1(new pcl::PointCloud<PointType>);
        // pcl::PointCloud<PointType>::Ptr N2(new pcl::PointCloud<PointType>);
        pcl::PointCloud<pcl::PointNormal>::Ptr N1(new pcl::PointCloud<pcl::PointNormal>);
        pcl::PointCloud<pcl::PointNormal>::Ptr N2(new pcl::PointCloud<pcl::PointNormal>);
        pcl::PointCloud<pcl::PointNormal>::Ptr P_up(new pcl::PointCloud<pcl::PointNormal>);
        pcl::PointCloud<pcl::PointNormal>::Ptr P_down(new pcl::PointCloud<pcl::PointNormal>);
        // pcl::PointCloud<PointType>::Ptr P_up(new pcl::PointCloud<PointType>);
        // pcl::PointCloud<PointType>::Ptr P_down(new pcl::PointCloud<PointType>);
        for (auto &point : normalsCloud->points)
        {

            if (point.z > delta)
                N1->points.push_back(point);
            else
                N2->points.push_back(point);
        }

        // for (auto it = N1->points.begin(); it != N1->points.end();)
        for (auto &pn1 : N1->points)
        {
            pcl::KdTreeFLANN<pcl::PointNormal> kdtree;
            if (N2->points.empty())
                continue;
            kdtree.setInputCloud(N2);

            std::vector<int> pointIdxNKNSearch(1);
            std::vector<float> pointNKNSquaredDistance(1);

            if (kdtree.nearestKSearch(pn1, 1, pointIdxNKNSearch, pointNKNSquaredDistance) > 0)
            {
                pcl::PointNormal pn2 = N2->points[pointIdxNKNSearch[0]];
                pcl::KdTreeFLANN<pcl::PointNormal> kdtree_prime;
                kdtree_prime.setInputCloud(N1);
                std::vector<int> pointIdxNKNSearch_prime(1);
                std::vector<float> pointNKNSquaredDistance_prime(1);
                if (kdtree_prime.nearestKSearch(pn2, 1, pointIdxNKNSearch_prime, pointNKNSquaredDistance_prime) > 0)
                {
                    if (pn1.x == N1->points[pointIdxNKNSearch_prime[0]].x &&
                        pn1.y == N1->points[pointIdxNKNSearch_prime[0]].y &&
                        pn1.z == N1->points[pointIdxNKNSearch_prime[0]].z)
                    {
                        P_up->points.push_back(pn1);
                        P_down->points.push_back(pn2);
                    }
                    else
                    {
                        // N1->points.erase(N1->points.begin() + pointIdxNKNSearch_prime[0]);
                    }
                }
            }
        }
        pcl::PointCloud<pcl::PointNormal>::Ptr spline_cloud(new pcl::PointCloud<pcl::PointNormal>);
        for (size_t i = 0; i < P_up->points.size(); i++)
        {
            pcl::PointNormal intersection;
            PointType viewer_point;
            intersection.x = ((delta - P_down->points[i].z) / (P_up->points[i].z - P_down->points[i].z)) * (P_up->points[i].x - P_down->points[i].x) + P_down->points[i].x;
            intersection.y = ((delta - P_down->points[i].z) / (P_up->points[i].z - P_down->points[i].z)) * (P_up->points[i].y - P_down->points[i].y) + P_down->points[i].y;
            intersection.z = delta;
            viewer_point.x = intersection.x;
            viewer_point.y = intersection.y;
            viewer_point.z = intersection.z;
            intersection.normal_x = (P_up->points[i].normal_x + P_down->points[i].normal_x) / 2.;
            intersection.normal_y = (P_up->points[i].normal_y + P_down->points[i].normal_y) / 2.;
            intersection.normal_z = (P_up->points[i].normal_z + P_down->points[i].normal_z) / 2.;
            viewer_clouds->points.push_back(viewer_point);
            spline_cloud->points.push_back(intersection);
            spline_clouds->points.push_back(intersection);
        }
        normalsClouds.push_back(spline_cloud);
        delta += d;
        // averageZ = averageZ / filtered_cloud->points.size();
        // // // // Y轴排序
        // // sort(filtered_cloud->points.begin(), filtered_cloud->points.end(),
        // //  [&](PointType &pt_1, PointType &pt_2) -> bool
        // //  {
        // //     return pt_1.y < pt_2.y;
        // //  });

        // //  for(size_t i =0; i<filtered_cloud->points.size();i++)
        // //  {
        // //     std::cout<<"filtered_cloud->points:"<<filtered_cloud->points[i].y<<std::endl;
        // //  }
        // // 三样条插值

        // Spline spline = cubicSpline(filtered_cloud);

        // float h = ((maxPt.y ) - (minPt.y)) / 100.0;
        // double start_point = (minPt.y);
        // pcl::PointCloud<PointType>::Ptr new_spline_cloud(new pcl::PointCloud<PointType>);
        // for (size_t i = 0; i < 100; ++i)
        // {
        //     PointType spline_point;
        //     spline_point.x = splineEval(spline, start_point);
        //     spline_point.y = start_point;
        //     spline_point.z = averageZ;
        //     start_point += h;
        //     new_spline_cloud->points.push_back(spline_point);
        //     spline_cloud->points.push_back(spline_point);
        // }

        // // // 在给定的x值上计算插值
        // // double x_val = 2.5;
        // // double y_val = splineEval(spline, x_val);

        // // cout << "在 x = " << x_val << " 时的插值 y = " << y_val << endl;
        // // 法向量
        // // pcl::PointCloud<pcl::PointNormal>::Ptr normals(new pcl::PointCloud<pcl::PointNormal>)
        // // std::vector<int> normalsIndicesSlice1;
        // // 计算法向量
        // // pcl::NormalEstimation<PointType, pcl::PointNormal> nest;
        // pcl::PointCloud<pcl::PointNormal> mls_points;
        // // mls对象
        // pcl::MovingLeastSquares<PointType, pcl::PointNormal> mls;
        // pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>());

        // mls.setComputeNormals(true);
        // mls.setInputCloud(new_spline_cloud);
        // mls.setPolynomialFit(true); // 设置为true则在平滑过程中采用多项式拟合来提高精度
        // mls.setPolynomialOrder(2);  // MLS拟合的阶数，默认是2
        // mls.setSearchMethod(tree);
        // mls.setSearchRadius(2.0); // 搜索半径
        // mls.process(mls_points);

        // normalsCloud = mls_points.makeShared();

        // // // nest.setInputCloud(spline_cloud);

        // // // nest.setSearchMethod(tree);
        // // // // nest.setRadiusSearch(4); // 设置搜索半径
        // // // nest.setKSearch(50);
        // // // pcl::PointCloud<pcl::PointNormal>::Ptr normalsCloud(new pcl::PointCloud<pcl::PointNormal>);
        // // // nest.compute(*normalsCloud);

        // for (size_t i = 0; i < new_spline_cloud->points.size(); ++i)
        // { // 生成时只生成了法向量，没有将原始点云信息拷贝，为了显示需要复制原信息
        //     // 也可用其他方法进行连接，如：pcl::concatenateFields
        //     if(pcd_num%2 ==0)
        //     {
        //     normalsCloud->points[i].x = new_spline_cloud->points[new_spline_cloud->points.size()-1-i].x;
        //     normalsCloud->points[i].y = new_spline_cloud->points[new_spline_cloud->points.size()-1-i].y;
        //     normalsCloud->points[i].z = new_spline_cloud->points[new_spline_cloud->points.size()-1-i].z;
        //     }
        //     else
        //     {
        //     normalsCloud->points[i].x = new_spline_cloud->points[i].x;
        //     normalsCloud->points[i].y = new_spline_cloud->points[i].y;
        //     normalsCloud->points[i].z = new_spline_cloud->points[i].z;
        //     }
        //     // else if(pcd_num == 2)
        //     // {
        //     // normalsCloud->points[i].x = new_spline_cloud->points[new_spline_cloud->points.size()-1-i].x;
        //     // normalsCloud->points[i].y = new_spline_cloud->points[new_spline_cloud->points.size()-1-i].y;
        //     // normalsCloud->points[i].z = new_spline_cloud->points[new_spline_cloud->points.size()-1-i].z;
        //     // }
        //     // else if (pcd_num == 3)
        //     // {
        //     // normalsCloud->points[i].x = new_spline_cloud->points[i].x;
        //     // normalsCloud->points[i].y = new_spline_cloud->points[i].y;
        //     // normalsCloud->points[i].z = new_spline_cloud->points[i].z;
        //     // }

        // }

        // // for (size_t i = 0; i < filtered_cloud->points.size(); ++i)
        // // { // 生成时只生成了法向量，没有将原始点云信息拷贝，为了显示需要复制原信息
        // //     // 也可用其他方法进行连接，如：pcl::concatenateFields
        // //     normalsCloud->points[i].x = filtered_cloud->points[i].x;
        // //     normalsCloud->points[i].y = filtered_cloud->points[i].y;
        // //     normalsCloud->points[i].z = filtered_cloud->points[i].z;
        // // }
        // normalsClouds.push_back(normalsCloud);
    }

    // double delta = minZ + d / 2.;

    // for (auto &slice : slices)
    // {
    // std::cout<<"delta:"<<delta<<std::endl;
    // pcl::PointCloud<PointType>::Ptr N1(new pcl::PointCloud<PointType>);
    // pcl::PointCloud<PointType>::Ptr N2(new pcl::PointCloud<PointType>);
    // for (auto &point : slice->points)
    // {
    //     if (point.z > delta)
    //         N1->points.push_back(point);
    //     else
    //         N2->points.push_back(point);
    // }
    // delta += d;
    // // for (auto it = N1->points.begin(); it != N1->points.end();)
    // for (auto &pn1 : N1->points)
    // {
    //     pcl::KdTreeFLANN<PointType> kdtree;
    //     if (N2->points.empty())
    //         continue;
    //     kdtree.setInputCloud(N2);

    //     std::vector<int> pointIdxNKNSearch(1);
    //     std::vector<float> pointNKNSquaredDistance(1);

    //     if (kdtree.nearestKSearch(pn1, 1, pointIdxNKNSearch, pointNKNSquaredDistance) > 0)
    //     {
    //         PointType pn2 = N2->points[pointIdxNKNSearch[0]];
    //         pcl::KdTreeFLANN<PointType> kdtree_prime;
    //         kdtree_prime.setInputCloud(N1);
    //         std::vector<int> pointIdxNKNSearch_prime(1);
    //         std::vector<float> pointNKNSquaredDistance_prime(1);
    //         if (kdtree_prime.nearestKSearch(pn2, 1, pointIdxNKNSearch_prime, pointNKNSquaredDistance_prime) > 0)
    //         {
    //             if (pn1.x == N1->points[pointIdxNKNSearch_prime[0]].x &
    //                 pn1.y == N1->points[pointIdxNKNSearch_prime[0]].y &
    //                 pn1.z == N1->points[pointIdxNKNSearch_prime[0]].z)
    //             {
    //                 P_up->points.push_back(pn1);
    //                 P_down->points.push_back(pn2);
    //             }
    //             else
    //             {
    //                // N1->points.erase(N1->points.begin() + pointIdxNKNSearch_prime[0]);
    //             }
    //         }
    //         std::cout<<"pn2:"<<pn2.z<<std::endl;
    //     }

    // }

    // }

    // //  statisticalOutlierRemoval滤波器移除离群点
    // pcl::PointCloud<PointType>::Ptr filtered_cloud(new pcl::PointCloud<PointType>);
    // pcl::StatisticalOutlierRemoval<PointType> sor;
    // sor.setInputCloud(vox_cloud);
    // sor.setMeanK(sor_nearby_number);                            //设置在进行统计时考虑查询点临近点数
    // sor.setStddevMulThresh(sor_thresh_value);                   //设置判断是否为离群点的阀值
    // sor.filter(*filtered_cloud);

    // //  点云旋转和平移操作
    // for(int i = 0; i < filtered_cloud->points.size(); i++)
    // {
    //     PointType new_point;
    //     double rx_x,rx_y,rx_z,ry_x,ry_y,ry_z,rz_x,rz_y,rz_z;

    //     double px = filtered_cloud->points[i].x;
    //     double py = filtered_cloud->points[i].y;
    //     double pz = filtered_cloud->points[i].z;
    //     //double pi = filtered_cloud->points[i].intensity;

    //     //  点云绕 X 旋转
    //     rx_x = px;
    //     rx_y = cos(rad(x_rotate_value))*py + (-sin(rad(x_rotate_value)))*pz;
    //     rx_z = sin(rad(x_rotate_value))*py + cos(rad(x_rotate_value))*pz;

    //     //  点云绕 Y 旋转
    //     ry_x = cos(rad(y_rotate_value))*rx_x + (-sin(rad(y_rotate_value)))*rx_z;
    //     ry_y = rx_y;
    //     ry_z = sin(rad(y_rotate_value))*rx_x + cos(rad(y_rotate_value))*rx_z;

    //     //  点云绕 Z 旋转
    //     rz_x = cos(rad(z_rotate_value))*ry_x + (-sin(rad(z_rotate_value)))*ry_y;
    //     rz_y = sin(rad(z_rotate_value))*ry_x + cos(rad(z_rotate_value))*ry_y;
    //     rz_z = ry_z;

    //     //  点云整体平移
    //     new_point.x = rz_x + x_trans_value;
    //     new_point.y = rz_y + y_trans_value;
    //     new_point.z = rz_z + z_trans_value;

    //     //new_point.intensity = pi;
    //     handle_cloud->points.push_back(new_point);
    // }
    /****************************************************************************************/

    /********************************点云处理后发布并保存为新点云*********************************/

    sensor_msgs::PointCloud2 output_cloud;
    sensor_msgs::PointCloud2 spline_output_cloud;
    pcl::toROSMsg(*filtered_clouds, output_cloud);
    pcl::toROSMsg(*spline_clouds, spline_output_cloud);
    output_cloud.header.frame_id = output_frame_id;
    spline_output_cloud.header.frame_id = output_frame_id;
    // pointCloud_pub.publish(output_cloud);

    // pcl::io::savePCDFileBinary(output_pcd_path, *spline_cloud); // 保存为新的PCD点云
    /****************************************************************************************/
    // 法线可视化
    // 可视化点云和法向量
    boost::shared_ptr<pcl::visualization::PCLVisualizer> viewer(new pcl::visualization::PCLVisualizer("Point Cloud Viewer"));
    viewer->setBackgroundColor(0, 0, 0);
    viewer->addPointCloud<pcl::PointXYZ>(viewer_clouds, "point_cloud");

    ros::Rate loop_rate(6);
    int id = 0;
    while (ros::ok())
    {

        // 设置法向量可视化参数
        viewer->addPointCloudNormals<pcl::PointXYZ, pcl::PointNormal>(viewer_clouds, spline_clouds, 1, 0.8, "normals"); // 第4个参数是每个法向量的间隔，第5个参数是法向量的长度比例因子
        viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_LINE_WIDTH, 3, "normals");
        viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_COLOR, 1.0, 0.0, 0.0, "normals"); // 设置法向量颜色为红色
                                                                                                                      // while (!viewer->wasStopped())
                                                                                                                      // {
        viewer->spinOnce(100);
        // }

        read_pcd_pub.publish(input_cloud);
        pointCloud_pub.publish(output_cloud);
        splineCloud_pub.publish(spline_output_cloud);
        tf2::Quaternion Quaternion_;
        visualization_msgs::Marker marker;
        visualization_msgs::MarkerArray markerArray;
        nav_msgs::Path path;
        for (auto &normalsCloud : normalsClouds)
        {
            if (normalsCloud->points.size() > 0)
            {

                marker.ns = "normals";
                marker.type = visualization_msgs::Marker::ARROW;
                marker.action = 0;
                // marker.pose.orientation.w = 1.0;
                marker.scale.x = 0.1;
                marker.scale.y = 0.1;
                marker.scale.z = 0.1;
                marker.color.a = 1.0;
                marker.color.r = 1.0;
                marker.color.g = 0.0;
                marker.color.b = 0.0;
                marker.lifetime = ros::Duration();

                path.header.stamp = ros::Time::now();
                path.header.frame_id = "map";
                std::vector<Eigen::Vector3d> normals;

                normals.clear();
                normals.reserve(normalsCloud->points.size());

                for (const auto &normal : normalsCloud->points)
                {
                    normals.emplace_back(normal.normal_x, normal.normal_y, normal.normal_z);
                }

                for (size_t i = 0; i < normalsCloud->points.size(); ++i)
                {
                    geometry_msgs::Point start, end;
                    geometry_msgs::PoseStamped this_pose_stamped;
                    // start.x = filtered_cloud->points[i].x;
                    // start.y = filtered_cloud->points[i].y;
                    // start.z = filtered_cloud->points[i].z;
                    // marker.pose.position.x = filtered_cloud->points[i].x;
                    // marker.pose.position.y = filtered_cloud->points[i].y;
                    // marker.pose.position.z = filtered_cloud->points[i].z;
                    // end.x = start.x + normals[i](0) ;
                    // end.y = start.y + normals[i](1) ;
                    // end.z = start.z + normals[i](2) ;
                    end.x = normalsCloud->points[i].x;
                    end.y = normalsCloud->points[i].y;
                    end.z = normalsCloud->points[i].z;
                    marker.pose.position.x = normalsCloud->points[i].x;
                    marker.pose.position.y = normalsCloud->points[i].y;
                    marker.pose.position.z = normalsCloud->points[i].z;
                    start.x = end.x - normals[i](0);
                    start.y = end.y - normals[i](1);
                    start.z = end.z - normals[i](2);
                    std::cout << "start:" << start << std::endl;
                    std::cout << "end:" << end << std::endl;
                    std::cout << "minZ:" << minZ << std::endl;
                    std::cout << "maxZ:" << maxZ << std::endl;
                    std::cout << "minPt:" << minPt << std::endl;
                    std::cout << "maxPt:" << maxPt << std::endl;
                    std::cout << "normalsClouds.size():" << normalsClouds.size() << std::endl;
                    double yaw = atan2((end.y - start.y), (end.x - start.x));
                    double pitch = atan2((end.z - start.z), (end.x - start.x));
                    Quaternion_.setRPY(0, -pitch, yaw);
                    std::cout << "-pitch:" << -pitch << std::endl;
                    std::cout << "yaw:" << yaw << std::endl;
                    marker.pose.orientation.x = Quaternion_.x();
                    marker.pose.orientation.y = Quaternion_.y();
                    marker.pose.orientation.z = Quaternion_.z();
                    marker.pose.orientation.w = Quaternion_.w();

                    marker.header.frame_id = "map";
                    marker.header.stamp = ros::Time::now();
                    marker.id = id;

                    this_pose_stamped.pose.position.x = start.x;
                    this_pose_stamped.pose.position.y = start.y;
                    this_pose_stamped.pose.position.z = start.z;

                    this_pose_stamped.pose.orientation.x = Quaternion_.x();
                    this_pose_stamped.pose.orientation.y = Quaternion_.y();
                    this_pose_stamped.pose.orientation.z = Quaternion_.z();
                    this_pose_stamped.pose.orientation.w = Quaternion_.w();
                    this_pose_stamped.header.frame_id = "map";
                    this_pose_stamped.header.stamp = ros::Time::now();
                    // marker.points.push_back(start);
                    // marker.points.push_back(end);
                    markerArray.markers.push_back(marker);
                    path.poses.push_back(this_pose_stamped);
                    id++;
                }
            }
        }
        normals_marker_arrypub.publish(markerArray);
        path_pub.publish(path);
        ros::spinOnce();

        loop_rate.sleep();
    }

    return 0;
}
