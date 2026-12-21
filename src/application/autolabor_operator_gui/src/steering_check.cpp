#include <autolabor_operator_gui/steering_check.h>
#include <autolabor_canbus_driver/m2_twist_steering.h>

#include <QStringList>
#include <algorithm>
#include <cmath>

namespace autolabor_operator_gui
{
namespace
{
using State = SteeringState;
constexpr double kFreshSeconds = 0.6;
constexpr double kRadians = 3.14159265358979323846 / 180.0;
// FOD-102 geometry. These values only estimate steering for the display.
constexpr double kWheelbase = 0.65;
constexpr double kMaxAngle = 28.0;

QString angleText(double degrees)
{
  if (std::abs(degrees) < 0.05)
    return QStringLiteral("0.0°");
  return (degrees > 0 ? QStringLiteral("左") : QStringLiteral("右")) +
         QString::number(std::abs(degrees), 'f', 1) + QStringLiteral("°");
}
}  // namespace

SteeringResult SteeringCheck::report(SteeringResult result, double now)
{
  // Log once per alert. A lost signal or a transient must never count as recovery.
  if (result.health != Health::Good)
    goodSince_ = -1;
  if (result.health == Health::Bad || result.health == Health::Warning)
  {
    result.logEvent = lastAlert_ != result.state;
    lastAlert_ = result.state;
  }
  else if (result.health == Health::Good && lastAlert_ != State::Waiting)
  {
    if (goodSince_ < 0)
      goodSince_ = now;
    if (now - goodSince_ >= 1.0)
    {
      result.logEvent = true;
      lastAlert_ = State::Waiting;
      goodSince_ = -1;
    }
    else
    {
      result.state = State::Observing;
      result.health = Health::Idle;
      result.title.prepend(QStringLiteral("复核中 · "));
      result.detail.prepend(QStringLiteral("复核中  |  "));
    }
  }
  return result;
}

SteeringResult SteeringCheck::evaluate(const SteeringInput& in, double now)
{
  const bool gap = previous_ < 0 || now < previous_ || now - previous_ > kFreshSeconds;
  previous_ = now;
  if (gap)
    goodSince_ = -1;

  QStringList missing;
  bool invalid = false;
  const auto check = [&](const SteeringSample& sample, const QString& label, bool valid = true) {
    if (sample.stamp < 0)
      missing << label;
    else if (!valid || !std::isfinite(sample.value) || !std::isfinite(sample.stamp) ||
             !(now >= sample.stamp && now - sample.stamp <= kFreshSeconds))
    {
      invalid = true;
      missing << label;
    }
  };
  check(in.angle, QStringLiteral("前轮转角"), std::abs(in.angle.value) < 90);
  check(in.left, QStringLiteral("左轮速"));
  check(in.right, QStringLiteral("右轮速"));
  check(in.linear, QStringLiteral("速度指令"), std::isfinite(in.angular));
  if (!missing.isEmpty())
  {
    candidate_ = State::Waiting;
    return report({invalid ? State::Unavailable : State::Waiting,
                   invalid ? Health::Warning : Health::Idle,
                   invalid ? QStringLiteral("数据异常") : QStringLiteral("等待数据"),
                   QStringLiteral("暂不能判断，缺少有效的") + missing.join(QStringLiteral("、"))}, now);
  }

  const double actual = in.angle.value;
  const double speed = (in.left.value + in.right.value) * 0.5;
  const double expected = autolabor_driver::twist_to_front_steering(
      in.linear.value, in.angular, kWheelbase, kMaxAngle * kRadians) / kRadians;
  const double error = actual - expected;
  const bool moving = std::max(std::abs(in.left.value), std::abs(in.right.value)) >= 0.05;
  const bool stoppedCommand = std::abs(in.linear.value) <= 1e-4;
  const bool opposed = (speed >= 0.05 && in.linear.value < -0.01) ||
                       (speed <= -0.05 && in.linear.value > 0.01);

  State state;
  QString label, hint;
  double delay = 0;
  int direction = 0;
  if (moving && (stoppedCommand || opposed))
  {
    // The remote can drive independently of /cmd_vel. Do not infer a steering
    // fault by treating a zero ROS command as a known remote steering request.
    const bool strong = std::abs(actual) >= 15;
    state = strong ? State::SustainedTurn : (opposed ? State::Opposed : State::CheckControl);
    direction = strong ? (actual > 0 ? 1 : -1) : 0;
    // Allow the wheels to coast down after a normal stop.
    delay = strong ? 4.0 : (opposed ? 1.0 : 2.5);
    label = strong ? QStringLiteral("持续偏转") :
            opposed ? QStringLiteral("行驶方向相反") : QStringLiteral("核对遥控");
    hint = opposed ? QStringLiteral("轮速与指令反向，请核对遥控和控制来源")
                   : QStringLiteral("自动速度为零但车轮在动，请核对遥控和控制来源");
  }
  else if (stoppedCommand && expected == 0)
  {
    const bool offset = std::abs(actual) >= 3;
    state = offset ? State::OffCenter : State::Centered;
    direction = offset ? (actual > 0 ? 1 : -1) : 0;
    delay = offset ? 2.0 : 0;
    label = offset ? QStringLiteral("反馈未回正") : QStringLiteral("反馈居中");
    hint = offset ? QStringLiteral("请核对前轮位置和遥控回中")
                  : QStringLiteral("停车时只检查转角反馈，行驶后再检查跟随");
  }
  else
  {
    const bool mismatch = std::abs(error) >= 10;
    direction = mismatch ? (error > 0 ? 1 : -1) : 0;
    if (!moving)
    {
      // The M2 can pre-position the wheels before the chassis starts rolling.
      state = mismatch ? State::StoppedMismatch : State::Prepositioning;
      delay = mismatch ? 2.5 : 0;
      label = mismatch ? QStringLiteral("静止转角不符") : QStringLiteral("等待起步");
    }
    else
    {
      state = mismatch ? State::Mismatch : State::Tracking;
      delay = mismatch ? 1.5 : 0;
      label = mismatch ? QStringLiteral("转向偏差大") : QStringLiteral("转向跟随");
    }
    hint = QStringLiteral("指令估算 %1，偏差 %2°").arg(angleText(expected)).arg(std::abs(error), 0, 'f', 1);
  }

  if (gap || state != candidate_ || direction != direction_)
    since_ = now;
  candidate_ = state;
  direction_ = direction;
  const double elapsed = now - since_;
  const bool pending = elapsed < delay;
  Health health = Health::Good;
  if (pending || state == State::Prepositioning)
    health = Health::Idle;
  else if (state == State::Mismatch)
    health = Health::Bad;
  else if (delay > 0)
    health = Health::Warning;
  if (pending)
    label = QStringLiteral("观察中");
  auto title = label + QStringLiteral(" · ") + angleText(actual);
  auto detail = QStringLiteral("%1  |  %2  |  指令 %3 m/s，左右轮 %4 / %5 m/s")
      .arg(title, hint).arg(in.linear.value, 0, 'f', 2)
      .arg(in.left.value, 0, 'f', 2).arg(in.right.value, 0, 'f', 2);
  if (!pending && delay > 0)
    detail += QStringLiteral("  |  持续 %1 秒").arg(elapsed, 0, 'f', 1);
  if (health == Health::Bad)
    title = QStringLiteral("%1 · 指令估算%2 / 反馈%3").arg(label, angleText(expected), angleText(actual));
  return report({pending ? State::Observing : state, health, title, detail}, now);
}
}  // namespace autolabor_operator_gui
