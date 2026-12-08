#include <iostream>
#include <pthread.h>
#include <atomic>
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <unistd.h>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <QApplication>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QMainWindow>
#include <QPushButton>
#include <QSpinBox>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>
#include <QWindow>
#include <QString>

#include "Action.h"
#include "Perception.h"
#include "Utils.h"
#include "graphics.hpp"
#include "Mapping.hpp"
#include "NavigationGraph.hpp"

using std::placeholders::_1;
using namespace std::chrono_literals;
std::atomic<char> pressedKey{'x'};
std::atomic<std::int64_t> movementTimeNanoseconds{0};
std::atomic<bool> explorationCompleted{false};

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
      const auto controlTime = std::chrono::steady_clock::now();
      if (lastCommandMoving_)
      {
        const auto elapsed =
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                controlTime - lastControlTime_).count();
        if (elapsed > 0)
            movementTimeNanoseconds.fetch_add(
                elapsed, std::memory_order_relaxed);
      }
      lastControlTime_ = controlTime;

      // Get latest sensor readings
      const LaserScanSnapshot laserScan = perception_.getLatestLaserScan();
      std::vector<float> lasers = perception_.getLatestLaserRanges();
      std::vector<float> sonars = perception_.getLatestSonarRanges();
      std::vector<float> pose = perception_.getLatestPose();
      setLaserScanForMapping(
          laserScan.ranges, laserScan.angleMin, laserScan.angleIncrement,
          laserScan.rangeMin, laserScan.rangeMax,
          laserScan.timestampNanoseconds);
      std::cout << "Read " << lasers.size() << " laser measurements" << std::endl;
      std::cout << "Read " << sonars.size() << " sonar measurements" << std::endl;
      std::cout << "Read " << pose.size() << " pose measurements" << std::endl;

      if (sonars.size() < 16 || pose.size() < 3)
      {
        pub_twist->publish(geometry_msgs::msg::Twist{});
        lastCommandMoving_ = false;
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "Waiting for pose and 16 sonar readings before controlling the robot");
        return;
      }

      // Get keyboard input
      char ch = pressedKey.load(std::memory_order_relaxed);
      if ((ch >= '1' && ch <= '5') ||
          ch == 'w' || ch == 'W' || ch == 'a' || ch == 'A' ||
          ch == 's' || ch == 'S' || ch == 'd' || ch == 'D')
        lockMapCellSize();
      MotionControl mc = action_.handlePressedKey(ch);
      std::cout << mc.mode << ' ' << mc.direction << std::endl;

      if (mc.mode == WANDER)
      {
        const std::shared_ptr<const NavigationGraph> graph =
            getNavigationGraphSnapshot();
        const bool graphIsCurrent =
            graph->inputRevision != 0 &&
            graph->inputRevision == getGraphInputRevision();
        const bool hasFrontiers = std::any_of(
            graph->nodes.begin(), graph->nodes.end(),
            [](const GraphNode& node)
            {
              return node.type == GraphNodeType::Frontier ||
                     node.type == GraphNodeType::Loop;
            });
        if (graphIsCurrent && !graph->skeleton.empty() && !hasFrontiers &&
            graph->inputRevision == getGraphInputRevision())
        {
          pressedKey.store('x', std::memory_order_relaxed);
          explorationCompleted.store(true, std::memory_order_relaxed);
          pub_twist->publish(geometry_msgs::msg::Twist{});
          lastCommandMoving_ = false;
          return;
        }
      }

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
      lastCommandMoving_ =
          twistROS.linear.x != 0.0 || twistROS.angular.z != 0.0;
      std::cout << "Published linVel " << twistROS.linear.x << " angVel " << twistROS.angular.z << std::endl;
    }

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_twist;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_laserscan;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_sonar;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_pose;

    Action &action_;
    Perception &perception_;
    std::chrono::steady_clock::time_point lastControlTime_ =
        std::chrono::steady_clock::now();
    bool lastCommandMoving_ = false;
};

class NavigationWindow : public QMainWindow
{
  public:
    NavigationWindow()
    {
      setWindowTitle("Mapas e Grafo de Navegacao");
      resize(1360, 850);

      auto *centralWidget = new QWidget(this);
      auto *mainLayout = new QVBoxLayout(centralWidget);
      auto *contentLayout = new QHBoxLayout();

      auto *viewHost = new QWidget(centralWidget);
      viewLayout_ = new QVBoxLayout(viewHost);
      viewLayout_->setContentsMargins(0, 0, 0, 0);
      contentLayout->addWidget(viewHost, 1);

      auto *settingsPanel = new QWidget(centralWidget);
      settingsPanel->setMinimumWidth(255);
      settingsPanel->setMaximumWidth(285);
      auto *settingsLayout = new QVBoxLayout(settingsPanel);

      auto *navigationGroup = new QGroupBox("Movimentacao", settingsPanel);
      auto *navigationLayout = new QVBoxLayout(navigationGroup);
      modeCombo_ = new QComboBox(navigationGroup);
      modeCombo_->addItem("Manual", static_cast<int>('1'));
      modeCombo_->addItem("Explorar obstaculos", static_cast<int>('2'));
      modeCombo_->addItem("Afastar das paredes", static_cast<int>('3'));
      modeCombo_->addItem("Seguir paredes", static_cast<int>('4'));
      modeCombo_->addItem("Grafos", static_cast<int>('5'));
      modeCombo_->setCurrentIndex(4);
      navigationLayout->addWidget(new QLabel("Modo", navigationGroup));
      navigationLayout->addWidget(modeCombo_);

      auto *navigationButtons = new QHBoxLayout();
      auto *startButton = new QPushButton("Start", navigationGroup);
      auto *pauseButton = new QPushButton("Pause", navigationGroup);
      navigationButtons->addWidget(startButton);
      navigationButtons->addWidget(pauseButton);
      navigationLayout->addLayout(navigationButtons);
      statusLabel_ = new QLabel("Pausado", navigationGroup);
      statusLabel_->setWordWrap(true);
      navigationLayout->addWidget(statusLabel_);
      movementTimeLabel_ =
          new QLabel("Tempo em movimento: 00:00:00", navigationGroup);
      navigationLayout->addWidget(movementTimeLabel_);
      settingsLayout->addWidget(navigationGroup);

      auto *mapGroup = new QGroupBox("Mapa e grafo", settingsPanel);
      auto *mapForm = new QFormLayout(mapGroup);
      mapCellSizeSpinner_ = new QSpinBox(mapGroup);
      mapCellSizeSpinner_->setRange(100, 500);
      mapCellSizeSpinner_->setSingleStep(10);
      mapCellSizeSpinner_->setSuffix(" mm");
      mapCellSizeSpinner_->setValue(getMapCellSizeMillimeters());
      mapCellSizeSpinner_->setEnabled(!isMapCellSizeLocked());
      mapCellSizeSpinner_->setToolTip(
          "A resolucao so pode ser alterada antes do primeiro Start.");
      frontierClusterSpinner_ = new QSpinBox(mapGroup);
      frontierClusterSpinner_->setRange(1, 1000000);
      frontierClusterSpinner_->setValue(
          static_cast<int>(getMinimumFrontierClusterSize()));
      passageCellsSpinner_ = new QSpinBox(mapGroup);
      passageCellsSpinner_->setRange(2, 4);
      passageCellsSpinner_->setValue(getMinimumPassageCells());
      connectorMergeDistanceSpinner_ = new QSpinBox(mapGroup);
      connectorMergeDistanceSpinner_->setRange(0, 100);
      connectorMergeDistanceSpinner_->setSingleStep(1);
      connectorMergeDistanceSpinner_->setSuffix(" celulas");
      connectorMergeDistanceSpinner_->setValue(
          getConnectorMergeDistanceCells());
      connectorMergeDistanceSpinner_->setToolTip(
          "Funde juncoes e curvas proximas; juncoes prevalecem sobre curvas. "
          "Zero desativa a fusao.");
      mapForm->addRow("Celula", mapCellSizeSpinner_);
      mapForm->addRow("Min. cluster", frontierClusterSpinner_);
      mapForm->addRow("Min. passagem", passageCellsSpinner_);
      mapForm->addRow("Dist. fusao", connectorMergeDistanceSpinner_);
      settingsLayout->addWidget(mapGroup);

      auto *classificationGroup =
          new QGroupBox("Classificacao das celulas", settingsPanel);
      auto *classificationForm = new QFormLayout(classificationGroup);
      const CellClassificationThresholds thresholds =
          getCellClassificationThresholds();
      freeThresholdSpinner_ = new QDoubleSpinBox(classificationGroup);
      freeThresholdSpinner_->setDecimals(1);
      freeThresholdSpinner_->setRange(0.0, 14.9);
      freeThresholdSpinner_->setSingleStep(0.1);
      freeThresholdSpinner_->setValue(thresholds.freeBelow);
      occupiedThresholdSpinner_ = new QDoubleSpinBox(classificationGroup);
      occupiedThresholdSpinner_->setDecimals(1);
      occupiedThresholdSpinner_->setRange(0.1, 15.0);
      occupiedThresholdSpinner_->setSingleStep(0.1);
      occupiedThresholdSpinner_->setValue(thresholds.occupiedFrom);
      freeThresholdSpinner_->setMaximum(thresholds.occupiedFrom - 0.1);
      occupiedThresholdSpinner_->setMinimum(thresholds.freeBelow + 0.1);
      uncertainRangeLabel_ = new QLabel(classificationGroup);
      updateUncertainRangeLabel();
      classificationForm->addRow("Livre <", freeThresholdSpinner_);
      classificationForm->addRow("Ocupado >=", occupiedThresholdSpinner_);
      classificationForm->addRow("Incerto", uncertainRangeLabel_);
      settingsLayout->addWidget(classificationGroup);
      settingsLayout->addStretch();
      contentLayout->addWidget(settingsPanel);
      mainLayout->addLayout(contentLayout, 1);
      setCentralWidget(centralWidget);

      connect(startButton, &QPushButton::clicked, this, [this]
      {
        const char modeKey = static_cast<char>(
            modeCombo_->currentData().toInt());
        pressedKey.store(modeKey, std::memory_order_relaxed);
        explorationCompleted.store(false, std::memory_order_relaxed);
        lockMapCellSize();
        running_ = true;
        mapCellSizeSpinner_->setEnabled(false);
        statusLabel_->setText(
            QString("Ativo: %1").arg(modeCombo_->currentText()));
      });
      connect(pauseButton, &QPushButton::clicked, this, [this]
      {
        pressedKey.store('x', std::memory_order_relaxed);
        explorationCompleted.store(false, std::memory_order_relaxed);
        running_ = false;
        statusLabel_->setText("Pausado");
      });
      connect(
          modeCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
          this, [this](int)
          {
            if (!running_)
              return;
            pressedKey.store(
                static_cast<char>(modeCombo_->currentData().toInt()),
                std::memory_order_relaxed);
            explorationCompleted.store(false, std::memory_order_relaxed);
            statusLabel_->setText(
                QString("Ativo: %1").arg(modeCombo_->currentText()));
          });
      connect(mapCellSizeSpinner_, QOverload<int>::of(&QSpinBox::valueChanged),
              this, [](int value)
              {
                setMapCellSizeMillimeters(value);
              });
      connect(frontierClusterSpinner_,
              QOverload<int>::of(&QSpinBox::valueChanged),
              this, [](int value)
              {
                setMinimumFrontierClusterSize(
                    static_cast<std::size_t>(value));
              });
      connect(passageCellsSpinner_,
              QOverload<int>::of(&QSpinBox::valueChanged),
              this, [](int value)
              {
                setMinimumPassageCells(value);
              });
      connect(connectorMergeDistanceSpinner_,
              QOverload<int>::of(&QSpinBox::valueChanged),
              this, [](int value)
              {
                setConnectorMergeDistanceCells(value);
              });

      const auto applyCellThresholds = [this]
      {
        if (setCellClassificationThresholds(
                static_cast<float>(freeThresholdSpinner_->value()),
                static_cast<float>(occupiedThresholdSpinner_->value())))
            updateUncertainRangeLabel();
      };
      connect(freeThresholdSpinner_,
              QOverload<double>::of(&QDoubleSpinBox::valueChanged),
              this, [this, applyCellThresholds](double value)
              {
                occupiedThresholdSpinner_->setMinimum(value + 0.1);
                applyCellThresholds();
              });
      connect(occupiedThresholdSpinner_,
              QOverload<double>::of(&QDoubleSpinBox::valueChanged),
              this, [this, applyCellThresholds](double value)
              {
                freeThresholdSpinner_->setMaximum(value - 0.1);
                applyCellThresholds();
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
        if (explorationCompleted.exchange(false, std::memory_order_relaxed))
        {
          running_ = false;
          statusLabel_->setText("Exploracao concluida: sem fronteiras.");
        }
        mapCellSizeSpinner_->setEnabled(!isMapCellSizeLocked());
        updateMovementTimeLabel();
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
    void updateMovementTimeLabel()
    {
      const std::int64_t totalSeconds =
          movementTimeNanoseconds.load(std::memory_order_relaxed) /
          1000000000;
      if (totalSeconds == lastDisplayedMovementSeconds_)
        return;

      lastDisplayedMovementSeconds_ = totalSeconds;
      const std::int64_t hours = totalSeconds / 3600;
      const int minutes = static_cast<int>((totalSeconds / 60) % 60);
      const int seconds = static_cast<int>(totalSeconds % 60);
      movementTimeLabel_->setText(
          QString("Tempo em movimento: %1:%2:%3")
              .arg(static_cast<qlonglong>(hours), 2, 10, QChar('0'))
              .arg(minutes, 2, 10, QChar('0'))
              .arg(seconds, 2, 10, QChar('0')));
    }

    void updateUncertainRangeLabel()
    {
      uncertainRangeLabel_->setText(
          QString("[%1, %2)")
              .arg(freeThresholdSpinner_->value(), 0, 'f', 1)
              .arg(occupiedThresholdSpinner_->value(), 0, 'f', 1));
    }

    QLabel *statusLabel_ = nullptr;
    QLabel *movementTimeLabel_ = nullptr;
    QLabel *uncertainRangeLabel_ = nullptr;
    QComboBox *modeCombo_ = nullptr;
    QSpinBox *mapCellSizeSpinner_ = nullptr;
    QSpinBox *frontierClusterSpinner_ = nullptr;
    QSpinBox *passageCellsSpinner_ = nullptr;
    QSpinBox *connectorMergeDistanceSpinner_ = nullptr;
    QDoubleSpinBox *freeThresholdSpinner_ = nullptr;
    QDoubleSpinBox *occupiedThresholdSpinner_ = nullptr;
    QVBoxLayout *viewLayout_ = nullptr;
    QTimer *renderTimer_ = nullptr;
    bool running_ = false;
    std::int64_t lastDisplayedMovementSeconds_ = -1;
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
