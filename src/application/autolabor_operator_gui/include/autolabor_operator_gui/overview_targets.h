#pragma once

#include <QJsonObject>
#include <QString>
#include <QVector>

namespace autolabor_operator_gui
{
struct OverviewTarget
{
  enum Kind { Active, Queued, Selected };
  Kind kind;
  double latitude;
  double longitude;
  int order;
  QString id;
};

// The caller provides only fresh platform status and current-session selections.
QVector<OverviewTarget> overviewTargets(const QJsonObject& platform,
                                        const QJsonObject& selectedGroup,
                                        const QJsonObject& manualPoint);
}
