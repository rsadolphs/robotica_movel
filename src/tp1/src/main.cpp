#include <iostream>
#include <pthread.h>
#include <atomic>
#include <unistd.h>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <QApplication>
#include <QHBoxLayout>
#include <QLabel>
#include <QMainWindow>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>
#include <QWindow>

#include "Action.h"
#include "Perception.h"
#include "Utils.h"
#include "graphics.hpp"
#include "Mapping.hpp"

using std::placeholders::_1;
using namespace std::chrono_literals;
std::atomic<char> pressedKey{'x'};

class NavigationNode : public rclcpp::Node
{
  public:
    NavigationNode(Action &action, Perception &perception)
        : Node("navigation_p3dx"), action_(action), perception_(perception)
    {
      pub_twist = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 1);
      sub_laserscan = this->create_subscription<sensor_msgs::msg::LaserScan>("/laser_scan", 100,
                                                                            std::bind(&Perception::receiveLaser, &perception, _1));
      sub_sonar = this->create_subscription<sensor_msgs::msg::PointCloud2>("/sonar", 100,
                                                                          std::bind(&Perception::receiveSonar, &perception, _1));
      sub_pose = this->create_subscription<nav_msgs::msg::Odometry>("/pose", 100,
                                                                    std::bind(&Perception::recievePose, &perception, _1));
      timer_ = this->create_wall_timer(100ms, std::bind(&NavigationNode::timer_callback, this));
    }

  private:
    void timer_callback()
    {
      // Get latest sensor readings
      std::vector<float> lasers = perception_.getLatestLaserRanges();
      std::vector<float> sonars = perception_.getLatestSonarRanges();
      std::vector<float> pose = perception_.getLatestPose();
      std::cout << "Read " << lasers.size() << " laser measurements" << std::endl;
      std::cout << "Read " << sonars.size() << " sonar measurements" << std::endl;
      std::cout << "Read " << pose.size() << " pose measurements" << std::endl;

      if (sonars.size() < 16 || pose.size() < 3)
      {
        pub_twist->publish(geometry_msgs::msg::Twist{});
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "Waiting for pose and 16 sonar readings before controlling the robot");
        return;
      }

      // Get keyboard input
      char ch = pressedKey.load(std::memory_order_relaxed);
      MotionControl mc = action_.handlePressedKey(ch);
      std::cout << mc.mode << ' ' << mc.direction << std::endl;

      // Compute next action
      if (mc.mode == MANUAL)
      {
        action_.manualRobotMotion(mc.direction, sonars, pose);
      }
      else if (mc.mode == WANDER)
      {
        action_.avoidObstacles(lasers, sonars, pose);
      }
      else if (mc.mode == FARFROMWALLS)
      {
        action_.keepAsFarthestAsPossibleFromWalls(lasers, sonars);
      }
      else if (mc.mode == FOLLOWWALLS)
      {
        action_.followTheWalls(lasers, sonars, pose);
      }
      else if (mc.mode == GRAFOS)
      {
        action_.avoidObstacles(lasers, sonars, pose);
      }

      action_.correctVelocitiesIfInvalid();

      // Publish robot motion
      geometry_msgs::msg::Twist twistROS;
      twistROS.linear.x = action_.getLinearVelocity();
      twistROS.angular.z = action_.getAngularVelocity();
      pub_twist->publish(twistROS);
      std::cout << "Published linVel " << twistROS.linear.x << " angVel " << twistROS.angular.z << std::endl;
    }

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_twist;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_laserscan;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_sonar;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_pose;

    Action &action_;
    Perception &perception_;
};

class NavigationWindow : public QMainWindow
{
  public:
    NavigationWindow()
    {
      setWindowTitle("Mapas e Grafo de Navegacao");
      resize(1100, 850);

      auto *centralWidget = new QWidget(this);
      auto *mainLayout = new QVBoxLayout(centralWidget);
      auto *controlsLayout = new QHBoxLayout();
      auto *startButton = new QPushButton("Start", centralWidget);
      auto *pauseButton = new QPushButton("Pause", centralWidget);
      statusLabel_ = new QLabel("Modo grafo pausado", centralWidget);
      controlsLayout->addWidget(startButton);
      controlsLayout->addWidget(pauseButton);
      controlsLayout->addWidget(statusLabel_);
      controlsLayout->addStretch();
      mainLayout->addLayout(controlsLayout);

      auto *viewHost = new QWidget(centralWidget);
      viewLayout_ = new QVBoxLayout(viewHost);
      viewLayout_->setContentsMargins(0, 0, 0, 0);
      mainLayout->addWidget(viewHost, 1);
      setCentralWidget(centralWidget);

      connect(startButton, &QPushButton::clicked, this, [this]
      {
        pressedKey.store('5', std::memory_order_relaxed);
        statusLabel_->setText("Modo grafo iniciado");
      });
      connect(pauseButton, &QPushButton::clicked, this, [this]
      {
        pressedKey.store('x', std::memory_order_relaxed);
        statusLabel_->setText("Modo grafo pausado");
      });

      const unsigned long nativeWindowId = initializeGraphicsWindow();
      if (nativeWindowId == 0)
      {
        statusLabel_->setText("Falha ao iniciar a visualizacao");
        return;
      }

      QWindow *graphicsWindow = QWindow::fromWinId(static_cast<WId>(nativeWindowId));
      if (!graphicsWindow)
      {
        shutdownGraphicsWindow();
        statusLabel_->setText("Nao foi possivel incorporar a visualizacao");
        return;
      }

      graphicsWindow->setFlags(Qt::FramelessWindowHint);
      auto *container = QWidget::createWindowContainer(graphicsWindow, viewHost);
      container->setMinimumSize(640, 480);
      viewLayout_->addWidget(container);
      showGraphicsWindow();

      renderTimer_ = new QTimer(this);
      connect(renderTimer_, &QTimer::timeout, this, [this]
      {
        if (!rclcpp::ok())
        {
          QApplication::quit();
          return;
        }
        renderGraphicsFrame();
      });
      renderTimer_->start(16);
    }

    ~NavigationWindow() override
    {
      if (renderTimer_)
        renderTimer_->stop();
      shutdownGraphicsWindow();
    }

  private:
    QLabel *statusLabel_ = nullptr;
    QVBoxLayout *viewLayout_ = nullptr;
    QTimer *renderTimer_ = nullptr;
};

void *keyboardThreadFunction(void *arg)
{
  while (pressedKey.load(std::memory_order_relaxed) != 27)
  {
    const char key = getCharWithoutWaitingENTER();
    pressedKey.store(key, std::memory_order_relaxed);
    std::cout << "PressedKey: " << key << std::endl;
  }

  std::cout << "Ending: " << pressedKey.load(std::memory_order_relaxed) << std::endl;
  // exit(0); // force exit

  return NULL;
}

void *mainThreadFunction(void *arg)
{
  Action action;
  Perception perception;

  std::shared_ptr<NavigationNode> nh = std::make_shared<NavigationNode>(action, perception);
  rclcpp::spin(nh);

  return NULL;
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  qputenv("QT_QPA_PLATFORM", "xcb");
  int qtArgumentCount = 1;
  char *qtArguments[] = {argv[0], nullptr};
  QApplication application(qtArgumentCount, qtArguments);

  pthread_t mainThread, mappingThread;

  pthread_create(&(mainThread), NULL, mainThreadFunction, NULL);
  if (isatty(STDIN_FILENO))
  {
    pthread_t keyboardThread;
    pthread_create(&(keyboardThread), NULL, keyboardThreadFunction, NULL);
    pthread_detach(keyboardThread);
  }
  pthread_create(&(mappingThread), NULL, mappingThreadFunction, NULL);

  NavigationWindow window;
  window.show();
  const int result = application.exec();

  rclcpp::shutdown();
  pthread_join(mainThread, 0);
  pthread_join(mappingThread, 0);

  return result;
}
