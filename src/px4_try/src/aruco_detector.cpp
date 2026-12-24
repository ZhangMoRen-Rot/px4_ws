#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <opencv2/opencv.hpp>  //opencv的总头文件
#include <opencv2/aruco.hpp>   //opencv的拓展文件,主要负责视觉定位
#include <opencv2/objdetect/aruco2.hpp>   // fractal marker 检测（vendored 在 third_party/aruco2）
#include <cstdio>              // snprintf
#include <cmath>               // std::isfinite
#include <cstdlib>             // std::system / getenv
#include <algorithm>
#include <memory>
#include <string>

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

        // 丢失帧存盘目录。用参数暴露,换机器/换路径不用重编译。
        miss_dir_ = declare_parameter<std::string>("miss_dir",
                                                   std::string(getenv("HOME")) + "/px4_ws/analysis/miss");
        // 目录不存在就建(mkdir -p 的等价物),失败就退回当前目录,不让节点起不来
        std::string cmd = "mkdir -p '" + miss_dir_ + "'";
        if(std::system(cmd.c_str()) != 0)
        {
            RCLCPP_WARN(get_logger(), "无法创建 %s,丢失帧改存当前目录", miss_dir_.c_str());
            miss_dir_ = ".";
        }
        RCLCPP_INFO(get_logger(), "丢失帧存到 %s (连续丢失时保留前 %d 帧 + 最后 1 帧)",
                    miss_dir_.c_str(), kKeepMissFrames);

        // ===== 位姿合理性闸门 =====
        // solvePnP 在标记很小、被边缘裁切、或角点拟合退化时会给出物理上不可能的
        // 解。实测 1206_1416 那次飞行里,/aruco/pose 出现过深度 39.24m、横向 -18.88m
        // 的野值(真实值都在 3.6m / 0m 附近),单帧跳变最大 41m。
        // 这类野值本身比例不高(0.1%),但它对差分会造成灾难:
        // 一次 41m 的跳变除以 68ms 就是 600 m/s,足以把任何速度估计器瞬间带飞,
        // 而且下游 kMaxVel=0.5 的限幅只能压幅值、压不住方向,污染会一直传下去。
        // 所以在检测器出口就把它们挡掉,不进入话题。
        // 多尺度板要能跟到贴近板面(约 0.1m),所以下限降到 0.05m。
        min_depth_ = declare_parameter<double>("min_marker_depth", 0.05);
        max_depth_ = declare_parameter<double>("max_marker_depth", 10.0);
        // 横向偏移上限(m)。深度正常但横向离谱的情况同样存在:
        // 实测 1206_1416 第 1 帧是 (深度 39.24, 横向 -18.88),深度闸门能拦;
        // 但如果出现 (深度 3.5, 横向 18.9) 这种,就只剩横向能判。
        // 下视相机在半视场 32.5 度、深度 10m 时横向最多 6.4m,
        // 取 5m 留足余量,正常飞行(横向 <1m)绝不会误伤。
        max_lateral_ = declare_parameter<double>("max_marker_lateral", 5.0);
        // 重投影误差上限(像素)。角点检测质量差时这个值会明显变大,
        // 是最直接的"这个解可不可信"判据。8px 对 640x480 是宽松但有效的阈值。
        max_reproj_err_ = declare_parameter<double>("max_reproj_error", 8.0);

        RCLCPP_INFO(this->get_logger(), "订阅 %s  fx=%.3f cx=%.1f cy=%.1f  frame=%s",
                    image_topic_.c_str(), fx_, cx_, cy_, frame_id_.c_str());
        RCLCPP_INFO(this->get_logger(),
                    "位姿闸门: 深度 [%.2f, %.1f] m, 横向 < %.1f m, 重投影误差 < %.1f px",
                    min_depth_, max_depth_, max_lateral_, max_reproj_err_);
    }
private:
    // 诊断用:把丢失帧存盘。滚动保留最近 kKeepMissFrames 张,
    // 文件名带序号,所以能看出"连续丢了多久"以及"最后丢的时候画面什么样"。
    // 存到 ~/px4_ws/analysis/miss/ 而不是 /tmp ——/tmp 重启会清,而且这个沙箱里
    // /tmp 跟外面不是同一个目录,事后找不到。
    void save_miss_frame(const cv::Mat& image)
    {
        ++miss_;
        if(miss_ <= kKeepMissFrames)
        {
            // 前 kKeepMissFrames 帧逐个存,能看到丢失是怎么开始的
            char path[512];
            snprintf(path, sizeof(path), "%s/miss_%03d.png",
                     miss_dir_.c_str(), miss_);
            cv::imwrite(path, image);
        }
        else
        {
            // 之后只更新"最后一张",避免几十秒的丢失把磁盘写满
            char path[512];
            snprintf(path, sizeof(path), "%s/miss_last.png", miss_dir_.c_str());
            cv::imwrite(path, image);
        }
    }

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

        // ===== 检测参数调优 =====
        // 历史:原来 adaptiveThreshConstant=25,是为了 320x240 相机下 0.4m 标记
        // 在 2m 外只有 56 像素的极端情况调的。但当前相机是 640x480,标记有 80 像素左右,
        // 25 过于激进 —— 自适应阈值会把标记内部也切碎,导致四边形检测失败。
        // 实测丢帧率 44%(间隔>100ms),但从保存的失败帧看标记完整清晰、并未出视野,
        // 所以问题在参数而非几何。改回 OpenCV 默认的 7。

        // 角点精化暂时关闭。
        // 曾开启 CORNER_REFINE_SUBPIX 想压掉位姿跳变,但实测检测率反而下降:
        // 失败帧里标记完整清晰、居中、约 70 像素,却检不出来 —— 排除了几何原因。
        // 亚像素精化在标记较小时(角点邻域细节有限)容易迭代不收敛,
        // MinAccuracy=0.01 又很严格,不收敛就整帧失败。
        // 先回到 CORNER_REFINE_NONE,确认检测率恢复后再考虑用别的办法提高精度。
        params->cornerRefinementMethod = cv::aruco::CORNER_REFINE_NONE;

        // 多边形拟合精度放宽。默认 0.03 表示允许的偏差是周长的 3%,
        // 边缘稍有锯齿就拟合失败。放宽到 0.1 能提高检出率(代价是角点精度略降,
        // 但下面开了亚像素精化,两者互补)。
        params->polygonalApproxAccuracyRate = 0.1;

        // 放宽最小周长限制。默认 0.03 是"标记周长占图像短边至少 3%",
        // 对远景小标记过于严格。降到 0.01 让更小的候选也能进入后续流程。
        params->minMarkerPerimeterRate = 0.01;

        // 反色标记检测:关掉。
        //
        // 这里曾经开着,注释写的是"Gazebo 渲染出来的画面里标记是反色的"。
        // 这个判断是错的 —— 贴图本身一直是标准极性,我核对过它和 PX4 官方
        // land_pad 的贴图 md5 完全相同(6cab70d9b0...),6x6 位阵与
        // drawMarker(DICT_4X4_50, 0) 逐位吻合。
        //
        // 真正的原因是旧贴图四周有 48px 白边(黑框只占 79.9%)。距离一远,
        // 黑框边缘在自适应阈值下糊掉,而白边和沥青的对比度始终很强,
        // 于是 detectInvertedMarker 改用白边当外框 —— 能解出 ID,但角点
        // 落在白边外沿,尺度从 0.40m 变成 0.539m,PnP 距离误差 -26%。
        //
        // 现在贴图已重做为无白边标准 ArUco,实测 normal 模式在 1.0~4.0m
        // 七个高度各 30 帧全部检出,不需要反色兜底。
        // 关掉它还有个好处:不会再把白边/反色轮廓误当成标记,
        // 减少一类静默的位姿错误。
        params->detectInvertedMarker = false;

        // 自适应阈值常数:用 OpenCV 默认的 7。
        //
        // 原注释说"改成 7 后检测率大幅下降,18 以上稳定,恢复 25"。
        // 实测(无白边贴图,1.0/1.5/2.0/2.5/3.0/3.5/4.0m 各 30 帧):
        //     C= 7  -> 100% 100% 100% 100% 100% 100% 100%
        //     C=10  -> 100% 100% 100% 100% 100% 100% 100%
        //     C=20  -> 100% 100% 100% 100% 100% 100% 100%
        //     C=25  ->   0% 100% 100%   0%   0% 100% 100%   <- 多个高度直接归零
        // 也就是说 25 才是那个不稳定的值,7~20 全程稳定。当初"7 不行"
        // 的结论是在带白边的旧贴图上得出的,不能推广到现在。
        params->adaptiveThreshConstant = 7;

        // ===== 自适应阈值窗口:保持 OpenCV 默认 =====
        // 默认 3/23/10,内部会对窗口 3、13、23 各跑一遍完整的二值化+轮廓检测。
        //
        // 曾经试图把它收窄到单一窗口 7 来提速 3 倍,结果检测彻底失效
        // (频率掉到 3Hz,存下来的失败帧是全黑图)。原因是:
        // 自适应阈值的窗口是"邻域大小",标记在画面里约 80 像素,
        // 7x7 的窗口只能看到标记内部的一小块,根本无法区分黑白模块边界。
        // 窗口需要接近标记尺寸量级(20+)才能正确二值化。
        //
        // 结论:这个参数不能凭"减少计算次数"的直觉去调,它直接决定能否检测到。
        params->adaptiveThreshWinSizeMin = 3;
        params->adaptiveThreshWinSizeMax = 23;
        params->adaptiveThreshWinSizeStep = 10;

        std::vector<int> ids;
        std::vector<std::vector<cv::Point2f>> corners;
        cv::aruco::detectMarkers(image, dictionary, corners, ids, params);

        // ===== 混合板布局 =====
        // 板面 0.5x0.5m，板坐标 +x 朝车头、+y 朝左，原点在板中心：
        // - 后部标准 ArUco ID0：0.26m，负责高空/远距离；四角 0.055m marker 帮助中空；
        // - 前部 FRACTAL_4L_6：面板 0.23m，中心 x=+0.13m，靠近低空相机视野中心，
        //   外框被裁掉一部分时仍可用内部子 marker 的角点反推整个板中心位姿。
        // 必须与 assets/aruco_pad/materials/scripts/board_layout.json 以及
        // aruco_marker_hybrid.png 贴图保持一致。
        struct MarkerSpec
        {
            int id;
            float size;   // 边长 m
            float cx, cy; // marker 中心在板坐标下的位置 m
        };
        static const std::vector<MarkerSpec> kBoardMarkers = {
            {0, 0.260f, -0.110f,  0.000f},  // 高空主 marker
            {4, 0.055f,  0.215f,  0.215f},  // 四角小 marker: 中空增加几何约束
            {5, 0.055f,  0.215f, -0.215f},
            {6, 0.055f, -0.215f,  0.215f},
            {7, 0.055f, -0.215f, -0.215f},
        };
        constexpr bool kUseFractal = true;
        constexpr float kFractalPanelSize = 0.23f;
        constexpr float kFractalCx = 0.130f;
        constexpr float kFractalCy = 0.0f;
        // f4.png (FRACTAL_4L_6, bitSize=20) 2720px 中，外框黑边占 2400px。
        constexpr float kFractalOuterSize = kFractalPanelSize * (2400.0f / 2720.0f);

        auto findSpec = [&](int id) -> const MarkerSpec*
        {
            for(const auto& m : kBoardMarkers)
            {
                if(m.id == id) return &m;
            }
            return nullptr;
        };

        struct SeenMarker
        {
            const MarkerSpec* spec;
            std::vector<cv::Point2f> corners;
        };
        std::vector<SeenMarker> seen;
        for(size_t i = 0; i < ids.size(); ++i)
        {
            const MarkerSpec* spec = findSpec(ids[i]);
            if(spec == nullptr)
            {
                continue; // 不是本板的 marker,忽略
            }
            seen.push_back({spec, corners[i]});
        }

        // fractal 检测：转换到板坐标系下的所有可见内外角点
        std::vector<cv::Point3f> frac_obj;
        std::vector<cv::Point2f> frac_img;
        std::vector<cv::aruco2::FractalMarker> fractals;
        if(kUseFractal) fractals = cv::aruco2::detectFractals(image, cv::aruco2::FRACTAL_4L_6);
        if(!fractals.empty())
        {
            size_t best = 0;
            for(size_t i = 1; i < fractals.size(); ++i)
            {
                if(cv::contourArea(fractals[i].corners) > cv::contourArea(fractals[best].corners)) best = i;
            }
            cv::Mat obj_m, img_m;
            cv::aruco2::getSolvePnpPoints(fractals[best], obj_m, img_m, kFractalOuterSize);
            int npts = std::min(obj_m.rows, img_m.rows);
            if(npts >= 4 && obj_m.type() == CV_32FC3 && img_m.type() == CV_32FC2)
            {
                for(int i = 0; i < npts; ++i)
                {
                    cv::Vec3f p = obj_m.at<cv::Vec3f>(i, 0);
                    cv::Vec2f q = img_m.at<cv::Vec2f>(i, 0);
                    if(!std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2]) ||
                       !std::isfinite(q[0]) || !std::isfinite(q[1])) continue;
                    frac_obj.emplace_back(p[0] + kFractalCx, p[1] + kFractalCy, p[2]);
                    frac_img.emplace_back(q[0], q[1]);
                }
                if(frac_obj.size() < 4)
                {
                    frac_obj.clear();
                    frac_img.clear();
                }
            }
        }

        if(seen.empty() && frac_obj.empty())
        {
            // 临时诊断:区分"没收到图像"和"收到图像但看不到标记"
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "收到图像 %dx%d %s,但未检测到本板标记",
                                 msg->width, msg->height, msg->encoding.c_str());
            save_miss_frame(image);
        }
        if(!seen.empty() || !frac_obj.empty())
        {
            if(miss_ > 0)
            {
                RCLCPP_INFO(get_logger(), "标记恢复,本次共连续丢失 %d 帧(约 %.1f s)",
                            miss_, miss_ / 15.0);
                miss_ = 0;
            }

            // 相机内参,从参数里来,畸变全 0
            cv::Mat K = (cv::Mat_<double>(3, 3) << fx_, 0.0, cx_,
                                                   0.0, fx_, cy_,
                                                   0.0, 0.0, 1.0);
            cv::Mat D = cv::Mat::zeros(5, 1, CV_64F);

            // 板坐标系下标准 marker 四角顺序: detectMarkers 返回
            // 左上, 右上, 右下, 左下; 贴图里上方对应板坐标 +y。
            auto markerObjPts = [](const MarkerSpec& m) -> std::vector<cv::Point3f>
            {
                const float h = m.size * 0.5f;
                return {
                    {m.cx - h, m.cy + h, 0.0f},
                    {m.cx + h, m.cy + h, 0.0f},
                    {m.cx + h, m.cy - h, 0.0f},
                    {m.cx - h, m.cy - h, 0.0f}
                };
            };
            // 以 marker 自身中心为原点的点,给 IPPE_SQUARE 求初始位姿
            auto markerCenteredPts = [](const MarkerSpec& m) -> std::vector<cv::Point3f>
            {
                const float h = m.size * 0.5f;
                return {
                    {-h,  h, 0.0f}, { h,  h, 0.0f},
                    { h, -h, 0.0f}, {-h, -h, 0.0f}
                };
            };

            auto allFinite = [](const cv::Mat& m) -> bool
            {
                if(m.empty()) return false;
                for(int r = 0; r < m.rows; ++r)
                    for(int c = 0; c < m.cols; ++c)
                        if(!std::isfinite(m.at<double>(r, c))) return false;
                return true;
            };

            // 1) 优先用标准 marker 的 IPPE_SQUARE 求初值（按轮廓面积从大到小）；
            //    若标准 marker 没检出或失败，再用 fractal 角点直接初始化板位姿。
            std::vector<size_t> order(seen.size());
            for(size_t i = 0; i < order.size(); ++i) order[i] = i;
            std::sort(order.begin(), order.end(), [&](size_t a, size_t b)
            {
                return cv::contourArea(seen[a].corners) >
                       cv::contourArea(seen[b].corners);
            });
            cv::Mat rvec, tvec;
            bool init_ok = false;
            int primary_id = -1;
            for(size_t idx : order)
            {
                const MarkerSpec& cand = *seen[idx].spec;
                cv::Mat r_try, t_try;
                bool ok = cv::solvePnP(markerCenteredPts(cand), seen[idx].corners,
                                       K, D, r_try, t_try, false,
                                       cv::SOLVEPNP_IPPE_SQUARE);
                if(ok && allFinite(r_try) && allFinite(t_try))
                {
                    cv::Matx33d R_m;
                    cv::Rodrigues(r_try, R_m);
                    cv::Vec3d p_mb(cand.cx, cand.cy, 0.0);
                    cv::Vec3d t_b(t_try.at<double>(0),
                                  t_try.at<double>(1),
                                  t_try.at<double>(2));
                    t_b -= R_m * p_mb;
                    cv::Matx33d R_b = R_m;
                    cv::Rodrigues(R_b, rvec);
                    tvec = (cv::Mat_<double>(3, 1) << t_b[0], t_b[1], t_b[2]);
                    primary_id = cand.id;
                    init_ok = true;
                    break;
                }
            }
            if(!init_ok && !frac_obj.empty())
            {
                cv::Mat r_try, t_try;
                bool ok = cv::solvePnP(frac_obj, frac_img, K, D, r_try, t_try,
                                       false, cv::SOLVEPNP_ITERATIVE);
                if(ok && allFinite(r_try) && allFinite(t_try))
                {
                    rvec = r_try;
                    tvec = t_try;
                    primary_id = -1;   // 表示 fractal
                    init_ok = true;
                }
            }
            if(!init_ok)
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                     "solvePnP 初始位姿失败(标准 marker 与 fractal 均失败)");
            }
            else
            {
                // 2) 标准 marker 四角 + 可见 fractal 内外角点联合 PnP 精化，
                //    并逐组剔除重投影误差过大的离群组。
                std::vector<SeenMarker> used = seen;
                bool use_frac = !frac_obj.empty();
                while(true)
                {
                    std::vector<cv::Point3f> obj_all;
                    std::vector<cv::Point2f> img_all;
                    for(const auto& sm : used)
                    {
                        auto pts = markerObjPts(*sm.spec);
                        obj_all.insert(obj_all.end(), pts.begin(), pts.end());
                        img_all.insert(img_all.end(), sm.corners.begin(), sm.corners.end());
                    }
                    if(use_frac)
                    {
                        obj_all.insert(obj_all.end(), frac_obj.begin(), frac_obj.end());
                        img_all.insert(img_all.end(), frac_img.begin(), frac_img.end());
                    }
                    cv::Mat r_prev = rvec.clone(), t_prev = tvec.clone();
                    cv::Mat r_guess = rvec.clone(), t_guess = tvec.clone();
                    bool refined = cv::solvePnP(obj_all, img_all, K, D,
                                                r_guess, t_guess, true,
                                                cv::SOLVEPNP_ITERATIVE);
                    if(refined && allFinite(r_guess) && allFinite(t_guess))
                    {
                        rvec = r_guess;
                        tvec = t_guess;
                    }
                    else
                    {
                        rvec = r_prev;
                        tvec = t_prev;
                    }

                    // 逐组重投影：标准 marker 每组 4 点，fractal 作为一组。
                    if(used.size() + (use_frac ? 1 : 0) > 1)
                    {
                        double worst = -1.0;
                        int worst_kind = -1;   // 0=标准 marker, 1=fractal
                        size_t worst_i = 0;
                        for(size_t i = 0; i < used.size(); ++i)
                        {
                            auto obj_i = markerObjPts(*used[i].spec);
                            std::vector<cv::Point2f> reproj;
                            cv::projectPoints(obj_i, rvec, tvec, K, D, reproj);
                            double e = 0.0;
                            for(size_t k = 0; k < reproj.size(); ++k)
                                e += cv::norm(reproj[k] - used[i].corners[k]);
                            e /= static_cast<double>(reproj.size());
                            if(e > worst) { worst = e; worst_kind = 0; worst_i = i; }
                        }
                        if(use_frac)
                        {
                            std::vector<cv::Point2f> reproj;
                            cv::projectPoints(frac_obj, rvec, tvec, K, D, reproj);
                            double e = 0.0;
                            for(size_t k = 0; k < reproj.size(); ++k)
                                e += cv::norm(reproj[k] - frac_img[k]);
                            e /= static_cast<double>(reproj.size());
                            if(e > worst) { worst = e; worst_kind = 1; }
                        }
                        if(worst > max_reproj_err_)
                        {
                            if(worst_kind == 0)
                                used.erase(used.begin() + static_cast<long>(worst_i));
                            else
                                use_frac = false;
                            if(used.empty() && !use_frac) break;
                            continue;
                        }
                    }
                    break;
                }

                if(used.empty() && !use_frac)
                {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                         "所有 marker 重投影超限,本帧跳过");
                }
                else
                {
                    // 最终对所有实际使用的角点算平均重投影误差。
                    std::vector<cv::Point3f> obj_final;
                    std::vector<cv::Point2f> img_final;
                    for(const auto& sm : used)
                    {
                        auto pts = markerObjPts(*sm.spec);
                        obj_final.insert(obj_final.end(), pts.begin(), pts.end());
                        img_final.insert(img_final.end(), sm.corners.begin(), sm.corners.end());
                    }
                    if(use_frac)
                    {
                        obj_final.insert(obj_final.end(), frac_obj.begin(), frac_obj.end());
                        img_final.insert(img_final.end(), frac_img.begin(), frac_img.end());
                    }
                    double reproj_err = 0.0;
                    {
                        std::vector<cv::Point2f> reproj;
                        cv::projectPoints(obj_final, rvec, tvec, K, D, reproj);
                        for(size_t k = 0; k < reproj.size(); ++k)
                            reproj_err += cv::norm(reproj[k] - img_final[k]);
                        reproj_err /= static_cast<double>(reproj.size());
                    }

                    // ---- 闸门 1: 板中心深度必须在物理合理区间 ----
                    const double depth = tvec.at<double>(2);
                    const double lateral = std::hypot(tvec.at<double>(0), tvec.at<double>(1));
                    bool reject = false;
                    const char* why = nullptr;
                    if(!std::isfinite(depth) || !std::isfinite(lateral) ||
                       !std::isfinite(reproj_err) || !allFinite(rvec) || !allFinite(tvec))
                    {
                        reject = true;
                        why = "数值非有限";
                    }
                    else if(depth < min_depth_ || depth > max_depth_)
                    {
                        reject = true;
                        why = "深度超范围";
                    }
                    if(!reject && lateral > max_lateral_)
                    {
                        reject = true;
                        why = "横向超范围";
                    }
                    if(!reject && reproj_err > max_reproj_err_)
                    {
                        reject = true;
                        why = "重投影误差过大";
                    }

                    if(reject)
                    {
                        ++reject_;
                        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                            "丢弃野值(%s): 深度=%.2fm 累计丢弃 %d 帧",
                            why, depth, reject_);
                    }
                    else
                    {
                        // ---- 光学系 -> camera_link ----
                        // 光学系: +Z 前 / +X 右 / +Y 下
                        // link  : +X 前 / +Y 左 / +Z 上
                        const cv::Matx33d L2O( 0, -1,  0,
                                               0,  0, -1,
                                               1,  0,  0);
                        cv::Matx33d R_opt;                       // 板 -> 光学系
                        cv::Rodrigues(rvec, R_opt);
                        cv::Matx33d R_link = L2O.t() * R_opt;    // 板 -> camera_link
                        cv::Vec3d   t_link = L2O.t() * cv::Vec3d(tvec.at<double>(0),
                                                                 tvec.at<double>(1),
                                                                 tvec.at<double>(2));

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

                        if(++count_ % 30 == 0)
                        {
                            RCLCPP_INFO(get_logger(),
                                        "groups=%zu standard=%zu frac_pts=%zu primary_id=%d reproj=%.2fpx "
                                        "t_link=(%.3f,%.3f,%.3f) q=(%.2f,%.2f,%.2f,%.2f)",
                                        used.size() + (use_frac ? 1u : 0u),
                                        used.size(), use_frac ? frac_obj.size() : 0u,
                                        primary_id, reproj_err,
                                        t_link[0], t_link[1], t_link[2],
                                        q.x(), q.y(), q.z(), q.w());
                        }
                    }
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
    static constexpr int kKeepMissFrames = 20;   // 连续丢失时逐个保留前 20 帧
    std::string miss_dir_;                       // 丢失帧存盘目录
    double min_depth_ = 0.2;                     // 位姿闸门:最小可信深度(m)
    double max_depth_ = 10.0;                    // 位姿闸门:最大可信深度(m)
    double max_lateral_ = 5.0;                   // 位姿闸门:横向偏移上限(m)
    double max_reproj_err_ = 8.0;                // 位姿闸门:重投影误差上限(px)
    int reject_ = 0;                             // 被闸门挡掉的帧数,用于统计
};
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ArucoDetector>());
    rclcpp::shutdown();
    return 0;
}