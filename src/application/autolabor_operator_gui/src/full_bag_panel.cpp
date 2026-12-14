#include <autolabor_operator_gui/full_bag_panel.h>

#include <ros/package.h>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QGridLayout>
#include <QLabel>
#include <QProcessEnvironment>
#include <QPushButton>

#include <csignal>
#include <unistd.h>

namespace autolabor_operator_gui
{
namespace
{
QString timeText(qint64 ms)
{
  const auto seconds = ms / 1000;
  return QStringLiteral("%1:%2:%3").arg(seconds / 3600, 2, 10, QLatin1Char('0'))
      .arg(seconds / 60 % 60, 2, 10, QLatin1Char('0')).arg(seconds % 60, 2, 10, QLatin1Char('0'));
}

QString sizeText(qint64 bytes)
{
  return bytes < 1000000000LL
      ? QStringLiteral("%1 MB").arg(bytes / 1.e6, 0, 'f', 1)
      : QStringLiteral("%1 GB").arg(bytes / 1.e9, 0, 'f', 2);
}
}

FullBagPanel::FullBagPanel(QWidget* parent)
  : QGroupBox(QStringLiteral("FOD-102 现场录包"), parent)
{
  auto* layout = new QGridLayout(this);
  layout->setHorizontalSpacing(16);
  layout->setVerticalSpacing(10);
  start_ = new QPushButton(QStringLiteral("开始完整录包"), this);
  stop_ = new QPushButton(QStringLiteral("停止完整录包"), this);
  start_->setObjectName(QStringLiteral("startFullBag"));
  stop_->setObjectName(QStringLiteral("stopFullBag"));
  for (auto* button : {start_, stop_})
    button->setMinimumSize(184, 54);
  setStyleSheet(QStringLiteral(
      "QPushButton#startFullBag:enabled {background:#14684f; border-color:#23ad85;}"
      "QPushButton#stopFullBag:enabled {background:#903e46; border-color:#dc626c;}"
      "QLabel {background:transparent;}"));
  state_ = new QLabel(this);
  progress_ = new QLabel(this);
  path_ = new QLabel(this);
  path_->setTextFormat(Qt::PlainText);
  path_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  path_->setWordWrap(true);
  path_->setStyleSheet(QStringLiteral("color:#b0c4d8; font-size:12pt;"));
  layout->addWidget(start_, 0, 0);
  layout->addWidget(stop_, 0, 1);
  layout->addWidget(state_, 0, 2);
  layout->addWidget(progress_, 0, 3, Qt::AlignRight);
  layout->setColumnStretch(3, 1);
  layout->addWidget(path_, 1, 0, 1, 4);
  connect(start_, &QPushButton::clicked, this, &FullBagPanel::start);
  connect(stop_, &QPushButton::clicked, this, &FullBagPanel::stop);
  connect(&writer_, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished),
          this, &FullBagPanel::finish);
  connect(&writer_, &QProcess::errorOccurred, this, [this](QProcess::ProcessError error) {
    if (error == QProcess::FailedToStart)
      fail(QStringLiteral("无法启动录包进程，%1").arg(writer_.errorString()));
  });
  render();
}

bool FullBagPanel::busy() const
{
  return stage_ == Stage::Starting || stage_ == Stage::Recording || stage_ == Stage::Saving;
}

void FullBagPanel::start()
{
  if (!online_ || mode1_ || busy() || writer_.state() != QProcess::NotRunning)
    return;
  file_.clear();
  error_.clear();
  progress_->clear();
  const QString package = QString::fromStdString(ros::package::getPath("autolabor_operator_gui"));
  const QDir workspace(QDir::cleanPath(package + "/../../.."));
  const QString script = workspace.filePath("scripts/record_rosbag.sh");
  const QString topics = package + "/config/fod102_recovery_topics.txt";
  if (package.isEmpty() || !QFileInfo(script).isExecutable() || !QFileInfo(topics).isReadable())
    return fail(QStringLiteral("找不到录包脚本或 102 话题清单"));

  const auto base = qEnvironmentVariable("BAG_DIR");
  QDir root(base.isEmpty() ? workspace.filePath("log/field_captures") : base);
  root.makeAbsolute();
  if (!root.mkpath("."))
    return fail(QStringLiteral("无法创建目录 %1").arg(root.path()));

  // Reserve a new session atomically. Never overwrite a previous .bag or .bag.active.
  const auto now = QDateTime::currentDateTime();
  QString stamp = now.toString("yyyyMMdd_HHmmss");
  if (!root.mkdir(stamp))
  {
    stamp = now.toString("yyyyMMdd_HHmmss_zzz");
    if (!root.mkdir(stamp))
      return fail(QStringLiteral("无法新建录包目录 %1").arg(root.filePath(stamp)));
  }
  const QDir session(root.filePath(stamp));
  if (!session.mkdir("bags") || !QFile::copy(topics, session.filePath("topics.txt")))
    return fail(QStringLiteral("无法写入录包目录 %1").arg(session.path()));

  const QString directory = session.filePath("bags");
  file_ = QDir(directory).filePath(stamp + ".bag");
  auto env = QProcessEnvironment::systemEnvironment();
  env.insert("BAG_DIR", directory);
  env.insert("BAG_PREFIX", stamp);
  env.insert("BAG_TOPICS_FILE", session.filePath("topics.txt"));
  env.insert("BAG_NODE_NAME", "field_fod_record_" + stamp + "_" + QString::number(::getpid()));
  env.insert("SPLIT_SIZE_MB", "0");
  env.insert("COMPRESSION", "none");
  env.insert("BAG_BUFFER_MB", "512");
  writer_.setProcessEnvironment(env);
  writer_.setWorkingDirectory(workspace.path());
  writer_.setProcessChannelMode(QProcess::MergedChannels);
  writer_.setStandardOutputFile(session.filePath("recorder.log"));
  stage_ = Stage::Starting;
  interrupted_ = false;
  clock_.start();
  render();
  Q_EMIT operationEvent(QStringLiteral("正在启动完整录包  %1").arg(file_), false);
  writer_.start(script, QStringList{QStringLiteral("custom")});
}

void FullBagPanel::stop()
{
  if (!busy() || stage_ == Stage::Saving)
    return;
  duration_ms_ = stage_ == Stage::Recording ? clock_.elapsed() : 0;
  stage_ = Stage::Saving;
  render();
  Q_EMIT operationEvent(QStringLiteral("正在保存完整录包，请等待文件写入完成"), false);
  requestInterrupt();
}

void FullBagPanel::requestInterrupt()
{
  if (interrupted_ || writer_.state() != QProcess::Running)
    return;
  // The custom launcher execs the C++ writer. A very early stop must wait for
  // the writer's signal handler instead of interrupting the setup shell.
  if (!QFileInfo::exists(file_ + ".active") && clock_.elapsed() < 15000)
    return;
  const qint64 pid = writer_.processId();
  if (pid > 0 && ::kill(static_cast<pid_t>(pid), SIGINT) == 0)
    interrupted_ = true;
}

void FullBagPanel::refresh(bool online, bool mode1)
{
  online_ = online;
  mode1_ = mode1;
  if (stage_ == Stage::Starting && QFileInfo::exists(file_ + ".active"))
  {
    stage_ = Stage::Recording;
    clock_.restart();
    Q_EMIT operationEvent(QStringLiteral("完整录包已开始  %1").arg(file_), false);
  }
  if (stage_ == Stage::Saving)
    requestInterrupt();
  render();
}

void FullBagPanel::fail(const QString& reason)
{
  stage_ = Stage::Error;
  error_ = reason;
  render();
  Q_EMIT operationEvent(QStringLiteral("完整录包异常  %1").arg(reason), true);
  Q_EMIT settled();
}

void FullBagPanel::finish(int code, QProcess::ExitStatus exit)
{
  const QFileInfo file(file_);
  if (exit != QProcess::NormalExit || code != 0 || !file.exists() || file.size() <= 0 ||
      QFileInfo::exists(file_ + ".active") || stage_ != Stage::Saving)
  {
    fail(QStringLiteral("录包异常结束（%1），请检查 %2 下的文件和 recorder.log")
             .arg(code).arg(QDir::cleanPath(file.absolutePath() + "/..")));
    return;
  }
  stage_ = Stage::Saved;
  progress_->setText(timeText(duration_ms_) + "   ·   " + sizeText(file.size()));
  render();
  Q_EMIT operationEvent(QStringLiteral("完整录包已保存  %1").arg(file_), false);
  Q_EMIT settled();
}

CardStatus FullBagPanel::status() const
{
  switch (stage_)
  {
    case Stage::Starting: return {Health::Warning, QStringLiteral("启动中"), QStringLiteral("完整录包")};
    case Stage::Recording: return {Health::Good, QStringLiteral("录制中"), timeText(clock_.elapsed())};
    case Stage::Saving: return {Health::Warning, QStringLiteral("保存中"), QStringLiteral("正在写盘")};
    case Stage::Error: return {Health::Bad, QStringLiteral("异常"), QStringLiteral("查看日志")};
    case Stage::Saved: return {Health::Idle, QStringLiteral("已保存"), QStringLiteral("完整录包")};
    default: return {Health::Idle, QStringLiteral("未录制"), online_ ? QStringLiteral("可随时启动") : QStringLiteral("等待 ROS")};
  }
}

void FullBagPanel::render()
{
  start_->setEnabled(online_ && !mode1_ && !busy());
  stop_->setEnabled(stage_ == Stage::Starting || stage_ == Stage::Recording);
  const auto card = status();
  state_->setText(mode1_ ? QStringLiteral("测试页正在录包") :
      !online_ && stage_ == Stage::Idle ? QStringLiteral("等待 ROS") : card.state);
  if (stage_ == Stage::Recording)
    progress_->setText(card.detail + "   ·   " + sizeText(QFileInfo(file_ + ".active").size()));
  if (stage_ == Stage::Error)
    path_->setText(error_);
  else if (file_.isEmpty())
    path_->setText(QStringLiteral("按开始时间命名，记录 ZED 压缩视频、识别与回收、RTK、平台消息、导航及底盘反馈"));
  else
    path_->setText(file_);
}
}
