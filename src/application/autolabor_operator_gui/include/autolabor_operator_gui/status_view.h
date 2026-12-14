#pragma once

#include <QJsonObject>
#include <QString>

namespace autolabor_operator_gui
{
enum class Health { Idle, Good, Warning, Limited, Bad };

struct CardStatus
{
  Health health;
  QString state;
  QString detail;
};

CardStatus rabbitStatus(const QJsonObject& platform, bool platformReceived, bool platformFresh,
                        bool legacyReceived, bool legacyFresh, bool legacyConnected, qint64 nowMs);

struct GnssStatus
{
  Health health = Health::Idle;
  QString state;
  QString detail;
  QString satellites = QStringLiteral("--");
  QString correctionAge = QStringLiteral("--");
  int qualityCode = -1;
};

// The position solution comes from GGA. The dual-antenna heading has its own status.
GnssStatus gnssStatus(const QJsonObject& gga, double ggaAge, double rosNow,
                      bool fixReceived, bool fixCurrent, bool fixValid);
}
