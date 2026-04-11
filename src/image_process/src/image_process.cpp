#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.h>
#include <sensor_msgs/PointCloud2.h>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/opencv.hpp>
// PCL 库
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/features/normal_3d.h>
#include <pcl/common/centroid.h>
#include <pcl/common/common.h>
#include <pcl/surface/mls.h>

static const std::string OPENCV_WINDOW = "Image window";
#define BUFFER_SIZE 1
volatile unsigned int prdIdx = 0;
volatile unsigned int csmIdx = 0;
// 相机内参
const double camera_factor = 1000; // 定义一个double类型的常变量（它的值不准修改）
const double camera_cx = 345.71588;
const double camera_cy = 261.25336;
const double camera_fx = 506.11931;
const double camera_fy = 510.46307;
typedef pcl::PointXYZ PointType; // 可自己修改点云格式
bool find_box = false;

cv::Rect rect;

class ImageConverter
{
  ros::NodeHandle nh_;
  image_transport::ImageTransport it_;
  image_transport::Subscriber image_sub_;
  image_transport::Subscriber depth_image_sub_;
  image_transport::Publisher image_pub_;
  ros::Publisher image_point_pub;

public:
  ImageConverter() : nh_(""), it_(nh_)
  {
    // Subscrive to input video feed and publish output video feed
    image_sub_ = it_.subscribe("/camera/rgb/image_raw", 1,
                               &ImageConverter::imageCb, this);
    depth_image_sub_ = it_.subscribe("/camera/depth/image_raw", 1,
                                     &ImageConverter::imageDepth, this);
    image_pub_ = it_.advertise("/image_converter/output_video", 1);
    image_point_pub = nh_.advertise<sensor_msgs::PointCloud2>("/image_point_pub", 1); // PCD处理之后点云发布

    // cv::namedWindow(OPENCV_WINDOW);
  }

  ~ImageConverter()
  {
    // cv::destroyWindow(OPENCV_WINDOW);
  }

  void imageCb(const sensor_msgs::ImageConstPtr &msg);
  void imageDepth(const sensor_msgs::ImageConstPtr &msg);
};

void ImageConverter::imageDepth(const sensor_msgs::ImageConstPtr &msg)
{

  // while (prdIdx - csmIdx == 0);
  cv_bridge::CvImagePtr cv_depth_ptr;
  try
  {
    cv_depth_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::TYPE_16UC1);
  }
  catch (cv_bridge::Exception &e)
  {
    ROS_ERROR("cv_bridge exception: %s", e.what());
    return;
  }
  ++csmIdx;
  cv::Mat depth_image;
  cv_depth_ptr->image.copyTo(depth_image);
  // std::cout << "depth_image.cols:" << depth_image.cols << std::endl;
  // std::cout << "depth_image.rows:" << depth_image.rows << std::endl;
  // cv::imshow("depth_image", depth_image);
  // cv::waitKey(1);
  pcl::PointCloud<PointType>::Ptr image_cloud(new pcl::PointCloud<PointType>);
  // 遍历深度图
  if (find_box)
  {
    for (int m = rect.tl().y; m < rect.br().y; m++)
    {
      if (m > 400)
        break;
      for (int n = rect.tl().x; n < rect.br().x; n++)
      {
        // 获取深度图中(m,n)处的值
        // cv::Mat的ptr函数会返回指向该图像第m行数据的头指针。然后加上位移n后，这个指针指向的数据就是我们需要读取的数据.
        ushort d = depth_image.ptr<ushort>(m)[n];
        // d 可能没有值，若如此，跳过此点
        if (d == 0)
          continue;
        // d 存在值，则向点云增加一个点
        PointType p;

        // 计算这个点的空间坐标
        // p.z = double(d) / camera_factor;
        // p.x = (n - camera_cx) * p.z / camera_fx;
        // p.y = (m - camera_cy) * p.z / camera_fy;
        p.x = double(d) / camera_factor;
        p.y = -(n - camera_cx) * p.x / camera_fx;
        p.z = -(m - camera_cy) * p.x / camera_fy;
        p.x = p.x;
        // // 从rgb图像中获取它的颜色
        // // rgb是三通道的BGR格式图，所以按下面的顺序获取颜色
        // p.b = rgb.ptr<uchar>(m)[n*3];
        // p.g = rgb.ptr<uchar>(m)[n*3+1];
        // p.r = rgb.ptr<uchar>(m)[n*3+2];

        // 把p加入到点云中
        image_cloud->points.push_back(p);
      }
    }
    sensor_msgs::PointCloud2 output_image_cloud;
    pcl::toROSMsg(*image_cloud, output_image_cloud);
    output_image_cloud.header.frame_id = "camera_link";
    image_point_pub.publish(output_image_cloud);
    ROS_INFO("image_point_pub NOW!!!");
  }
  else
    ROS_WARN("image_point_pub WARING!!!");
}
void ImageConverter::imageCb(const sensor_msgs::ImageConstPtr &msg)
{
  // while (prdIdx - csmIdx >= BUFFER_SIZE);
  cv_bridge::CvImagePtr cv_ptr;
  try
  {
    cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
  }
  catch (cv_bridge::Exception &e)
  {
    ROS_ERROR("cv_bridge exception: %s", e.what());
    return;
  }

  // Draw an example circle on the video stream
  // if (cv_ptr->image.rows > 60 && cv_ptr->image.cols > 60)
  //   cv::circle(cv_ptr->image, cv::Point(50, 50), 10, CV_RGB(255, 0, 0));
  cv::Mat image;
  cv_ptr->image.copyTo(image);
  // Update GUI Window
  // image.convertTo(image, CV_32F); //类型转换之后再相乘
  // std::cout<<"image.cols:"<<image.cols<<std::endl;
  // std::cout<<"image.rows:"<<image.rows<<std::endl;
  cv::Mat gray, dst;
  cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);            // 先转为灰度图
  cv::threshold(gray, dst, 80, 120, cv::THRESH_BINARY_INV); // 反二值化阈值处理
  // cv::imshow("THRESH_BINARY_INV", dst);

  // cv::Mat hsvImage,dstImage1,dstImage2;
  // cv::cvtColor(image, hsvImage, cv::COLOR_BGR2HSV);//转换为HSV图
  // inRange(hsvImage, cv::Scalar(0, 0, 0), cv::Scalar(180, 255, 46), dst);//二值化图像，阈值为红色域
  // inRange(hsvImage, cv::Scalar(0, 0, 46), cv::Scalar(180, 43, 220), dstImage2);//二值化图像，阈值为红色域
  // cv::add(dstImage1, dstImage2, dst);
  // cv::imshow("HSV", dst);
  cv::Mat dstImage;
  cv::Mat element = getStructuringElement(cv::MORPH_RECT, cv::Size(7, 7));
  // cv::morphologyEx(dst, dstImage, cv::MORPH_OPEN, element);
  cv::dilate(dst, dstImage, element);

  // cv::imshow("morphologyEx", dstImage);

  std::vector<std::vector<cv::Point>> contours; // 轮廓数组
  std::vector<cv::Vec4i> hierarchy;             // 一个参数
  find_box = false;
  // 提取所有轮廓并建立网状轮廓结构
  cv::findContours(dstImage, contours, hierarchy, cv::RETR_TREE, cv::CHAIN_APPROX_NONE, cv::Point(0, 0));

  int contour[10000] = {0};
  for (size_t i = 0; i < contours.size(); i++) // 遍历检测的所有轮廓
  {
    float box_area = cv::contourArea(contours[i]);

    if (box_area < 15000.0 || box_area > 80000.0)
      continue;
    if (hierarchy[i][3] != -1 && // 有内嵌轮廓，说明是一个父轮廓
        hierarchy[i][2] == -1 && // 无子轮廓
        hierarchy[i][1] == -1 && // 无并列轮廓
        hierarchy[i][0] == -1)
    {
      contour[hierarchy[i][3]]++; // 对该父轮廓进行记录
      // std::cout << "box_area:" << box_area << std::endl;
    }
  }

  for (size_t j = 0; j < contours.size(); j++) // 再次遍历所有轮廓
  {
    if (contour[j] == 1) // 如果某轮廓对应数组的值为1，说明只要一个内嵌轮廓
    {
      int num = hierarchy[j][2];                            // 记录该轮廓的内嵌轮廓
                                                            // std::cout<<"1"<<std::endl;
      cv::RotatedRect box = cv::minAreaRect(contours[num]); // 包含该轮廓所有点
      // std::cout<<"box.size.height:"<<box.size.height<<std::endl;
      // std::cout<<"box.size.width:"<<box.size.width<<std::endl;

      float box_length = std::max(box.size.height, box.size.width);
      float box_width = std::min(box.size.height, box.size.width);
      float box_ratio = box_length / box_width;
      // std::cout << "box_ratio:" << box_ratio << std::endl;
      if (box_ratio > 2.0 || box_ratio < 1.0)
        continue;
      else
        find_box = true;

      cv::Point2f vertex[4];
      box.points(vertex); // 将左下角，左上角，右上角，右下角存入点集

      rect = cv::boundingRect(contours[num]);
      // std::cout << "rect.tl().y:" << rect.tl().y << std::endl;
      // std::cout << "rect.br().y:" << rect.br().y << std::endl;
      cv::rectangle(cv_ptr->image, rect, cv::Scalar(0, 255, 0), 2, 8, 0);
      for (int i = 0; i < 4; i++)
      {
        cv::line(cv_ptr->image, vertex[i], vertex[(i + 1) % 4], cv::Scalar(255, 0, 0), 2, cv::LINE_AA); // 画线
        cv::circle(cv_ptr->image, vertex[i], 2, cv::Scalar(0, 0, 255));
      }
      // center = (vertex[0] + vertex[2]) / 2; //返回中心坐标
      // cv::putText(image, "target", vertex[0], cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(255, 255, 0)); // 打印字体
    }
  }
  ++prdIdx;
  // cv::imshow(OPENCV_WINDOW, cv_ptr->image);
  // cv::waitKey(1);
  //  Output modified video stream
  image_pub_.publish(cv_ptr->toImageMsg());
}

int main(int argc, char **argv)
{
  ros::init(argc, argv, "image_process");
  ImageConverter ic;
  ros::Rate rate(0.5);
  //ros::AsyncSpinner spinner(1);
  //spinner.start();
  while (ros::ok())
  {
    ros::spinOnce();
    rate.sleep();
  }
  //spinner.stop();
  ros::shutdown();
  return 0;
}
