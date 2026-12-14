#pragma once

#include <QImage>
#include <QJsonObject>
#include <QString>

namespace autolabor_operator_gui
{
struct PickupNotice
{
  QString text;
  bool review = false;
  bool attention = false;
};

// Pass an empty object for each missing or expired stream.
PickupNotice pickupNotice(const QJsonObject& mode, const QJsonObject& visual,
                          const QJsonObject& task);

bool needsRawReview(const QJsonObject& mode);
struct ReviewPreview
{
  QImage image;
  QString source;
};
ReviewPreview reviewPreview(const QImage& raw, double raw_age, const QImage& debug,
                            double debug_age, double elapsed);
}
