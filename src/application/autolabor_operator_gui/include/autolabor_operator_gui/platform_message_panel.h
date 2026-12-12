#pragma once

#include <QGroupBox>

class QComboBox;
class QJsonObject;
class QLabel;
class QPlainTextEdit;

namespace autolabor_operator_gui
{
QString platformFodLabel(const QJsonObject& point);
QString platformHeartbeatText(const QJsonObject& heartbeat);
QString platformTargetDistance(const QJsonObject& point, bool fresh_fix, double latitude, double longitude);

class PlatformMessagePanel : public QGroupBox
{
public:
  explicit PlatformMessagePanel(double session_start_ns, QWidget* parent = nullptr);
  void receive(const QJsonObject& packet);

private:
  const double session_start_ns_;
  QLabel* latest_;
  QLabel* result_;
  QComboBox* history_;
  QPlainTextEdit* original_;
};

}  // namespace autolabor_operator_gui
