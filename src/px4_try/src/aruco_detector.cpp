#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <opencv2/opencv.hpp>  //opencv的总头文件
#include <opencv2/aruco.hpp>   //opencv的拓展文件,主要负责视觉定位
#include <memory>

using sensor_msgs::msg::Image;

class ArucoDetector : public rclcpp::Node
{
public:
    ArucoDetector() : Node("aruco_detector")
    {
        // 话题和内参都做成参数：前视相机和下视相机分辨率/焦距不同，
        // 写死的话换一个相机就得改代码重编译。
        image_topic_ = declare_parameter<std::string>("image_topic", "/camera/image_raw");
        frame_id_    = declare_parameter<std::string>("frame_id", "camera_link");
        fx_          = declare_parameter<double>("fx", 277.191);
        cx_          = declare_parameter<double>("cx", 160.5);
        cy_          = declare_parameter<double>("cy", 120.5);

        detector_sub_ = create_subscription<Image>(
            image_topic_, rclcpp::SensorDataQoS(),
            std::bind(&ArucoDetector::on_image, this, std::placeholders::_1)
        );
        pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/aruco/pose", 10);
        RCLCPP_INFO(this->get_logger(), "订阅 %s  fx=%.3f cx=%.1f cy=%.1f  frame=%s",
                    image_topic_.c_str(), fx_, cx_, cy_, frame_id_.c_str());
    }
private:
    void on_image(const Image::SharedPtr msg)
    {
        cv::Mat image(msg->height,msg->width, CV_8UC3,
                      const_cast<unsigned char*>(msg->data.data()),
                    msg->step); //表示图像和矩阵的核心数据结构 , 本质是Matrix矩阵二维数组,存储数据
        if(msg->encoding == "rgb8")
        {
            cv::cvtColor(image, image, cv::COLOR_RGB2BGR);
        }
        auto dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
        auto params = cv::aruco::DetectorParameters::create();
        // 320x240 的相机下,0.4 米的标记在 2 米外只有 56 像素,默认的 7 解码必失败。
        // 实测 18 是分界线,18 以上稳定,取 25 留余量。
        params->adaptiveThreshConstant = 25;
        std::vector<int> ids;
        std::vector<std::vector<cv::Point2f>> corners;
        cv::aruco::detectMarkers(image, dictionary, corners, ids, params);
        if(ids.empty())
        {
            // 临时诊断:区分"没收到图像"和"收到图像但看不到标记"
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "收到图像 %dx%d %s,但未检测到标记",
                                 msg->width, msg->height, msg->encoding.c_str());
            if(++miss_ % 30 == 0)
                cv::imwrite("/tmp/aruco_miss.png", image);   // 存一帧,便于事后看画面
        }
        if(!ids.empty())
        {
            // 标记自身坐标系下的四个角。顺序必须和 detectMarkers 返回的 corners[0] 一致:
            // 左上 -> 右上 -> 右下 -> 左下。顺序错了 solvePnP 会给出翻转的位姿。
            const float S = 0.40f;
            std::vector<cv::Point3f> obj_pts = {
                {-S/2,  S/2, 0.0f},
                { S/2,  S/2, 0.0f},
                { S/2, -S/2, 0.0f},
                {-S/2, -S/2, 0.0f}
            };

            // 相机内参,从参数里来,畸变全 0
            cv::Mat K = (cv::Mat_<double>(3, 3) << fx_, 0.0, cx_,
                                                   0.0, fx_, cy_,
                                                   0.0, 0.0, 1.0);
            cv::Mat D = cv::Mat::zeros(5, 1, CV_64F);

            cv::Mat rvec, tvec;
            bool ok = cv::solvePnP(obj_pts, corners[0], K, D, rvec, tvec,
                                   false, cv::SOLVEPNP_IPPE_SQUARE);

            if(!ok)
            {
                RCLCPP_WARN(get_logger(), "solvePnP 失败");
            }
            else
            {
                // ---- 光学系 -> camera_link ----
                // 光学系: +Z 前 / +X 右 / +Y 下
                // link  : +X 前 / +Y 左 / +Z 上
                // L2O 把 link 下的向量变到光学系,所以反过来要左乘它的转置
                const cv::Matx33d L2O( 0, -1,  0,
                                       0,  0, -1,
                                       1,  0,  0);

                cv::Matx33d R_opt;                       // 标记 -> 光学系
                cv::Rodrigues(rvec, R_opt);

                cv::Matx33d R_link = L2O.t() * R_opt;    // 标记 -> camera_link
                cv::Vec3d   t_link = L2O.t() * cv::Vec3d(tvec.at<double>(0),
                                                         tvec.at<double>(1),
                                                         tvec.at<double>(2));

                // 旋转矩阵转四元数
                tf2::Matrix3x3 m(R_link(0,0), R_link(0,1), R_link(0,2),
                                 R_link(1,0), R_link(1,1), R_link(1,2),
                                 R_link(2,0), R_link(2,1), R_link(2,2));
                tf2::Quaternion q;
                m.getRotation(q);

                geometry_msgs::msg::PoseStamped out;
                out.header.stamp = msg->header.stamp;   // 用图像时间戳,不是 now()
                out.header.frame_id = frame_id_;
                out.pose.position.x = t_link[0];
                out.pose.position.y = t_link[1];
                out.pose.position.z = t_link[2];
                out.pose.orientation.x = q.x();
                out.pose.orientation.y = q.y();
                out.pose.orientation.z = q.z();
                out.pose.orientation.w = q.w();
                pose_pub_->publish(out);

                // 相机 30Hz,全打会刷屏,每 30 帧打一次(约 1 秒)
                if(++count_ % 30 == 0)
                {
                    RCLCPP_INFO(get_logger(),
                                "id=%d  t_opt=(%.3f,%.3f,%.3f)  t_link=(%.3f,%.3f,%.3f)  "
                                "q=(%.2f,%.2f,%.2f,%.2f)",
                                ids[0],
                                tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2),
                                t_link[0], t_link[1], t_link[2],
                                q.x(), q.y(), q.z(), q.w());
                }
            }
        }
    }
    rclcpp::Subscription<Image>::SharedPtr detector_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
    std::string image_topic_;
    std::string frame_id_;
    double fx_ = 277.191;
    double cx_ = 160.5;
    double cy_ = 120.5;
    int count_ = 0;
    int miss_ = 0;
};
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ArucoDetector>());
    rclcpp::shutdown();
    return 0;
}