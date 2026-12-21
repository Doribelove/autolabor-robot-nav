#pragma once

#include <QJsonArray>
#include <QJsonObject>
#include <QWidget>

class QLabel;
class QPushButton;
class QTreeWidget;

namespace autolabor_operator_gui
{
class CancelFodRow : public QWidget
{
public:
  explicit CancelFodRow(QWidget* parent = nullptr);
  QPushButton* button() const { return button_; }
  void refresh(const QJsonObject& platform, bool fresh, bool request_pending, double session_start_ns);
  QJsonObject takeSelection();
  void requestFailed() { submitted_ = {}; }

private:
  QPushButton* button_;
  QLabel* status_;
  QJsonObject current_, pressed_, submitted_;
};

class ReturnHomeRow : public QWidget
{
public:
  explicit ReturnHomeRow(QWidget* parent = nullptr);
  QPushButton* button() const { return button_; }
  void refresh(const QJsonObject& platform, bool fresh, bool request_pending, const QString& distance);

private:
  QPushButton* button_;
  QLabel* status_;
};

class PlatformTaskView : public QWidget
{
public:
  explicit PlatformTaskView(const QString& initial_text, QWidget* parent = nullptr);
  void showRecovery(const QJsonObject& platform, bool fresh);
  QJsonObject editPendingQueue();
  void receiveRecoveryMessage(const QJsonObject& packet, double session_start_ns);
  void receiveDetectorReport(const QJsonObject& packet, double session_start_ns);
  void setPosition(bool fresh, double latitude, double longitude);

protected:
  void showEvent(QShowEvent* event) override;

private:
  void showTasks(const QJsonArray& tasks, const QString& summary);
  void refreshDistances();

  QLabel* summary_;
  QLabel* latest_;
  double latest_ns_ = 0.0;
  QTreeWidget* tree_;
  QJsonArray tasks_;
  QJsonObject recovery_queue_;
  bool fresh_fix_ = false;
  double latitude_ = 0.0;
  double longitude_ = 0.0;
};
}
