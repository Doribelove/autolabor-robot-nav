#pragma once

#include <autolabor_operator_gui/status_view.h>
#include <QElapsedTimer>
#include <QGroupBox>
#include <QProcess>

class QLabel;
class QPushButton;

namespace autolabor_operator_gui
{
class FullBagPanel : public QGroupBox
{
  Q_OBJECT
public:
  explicit FullBagPanel(QWidget* parent = nullptr);
  bool busy() const;
  void refresh(bool online, bool mode1);
  void stop();
  CardStatus status() const;

Q_SIGNALS:
  void operationEvent(const QString& message, bool warning);
  void settled();

private:
  enum class Stage { Idle, Starting, Recording, Saving, Saved, Error };
  void start();
  void requestInterrupt();
  void finish(int code, QProcess::ExitStatus exit);
  void fail(const QString& reason);
  void render();

  QPushButton* start_;
  QPushButton* stop_;
  QLabel* state_;
  QLabel* progress_;
  QLabel* path_;
  QProcess writer_;
  QElapsedTimer clock_;
  qint64 duration_ms_ = 0;
  Stage stage_ = Stage::Idle;
  QString file_;
  QString error_;
  bool online_ = false;
  bool mode1_ = false;
  bool interrupted_ = false;
};
}
