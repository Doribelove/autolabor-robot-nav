#include <autolabor_operator_gui/steering_check.h>
#include <QtTest>
#include <limits>

using namespace autolabor_operator_gui;
using State = SteeringState;

namespace
{
SteeringInput sample(double now, double angle, double wheels = 0, double cmd = 0, double omega = 0)
{
  return {{angle, now}, {wheels, now}, {wheels, now}, {cmd, now}, omega};
}
}  // namespace

class SteeringCheckTest : public QObject
{
  Q_OBJECT
private slots:
  void parkingAndStableRecovery()
  {
    SteeringCheck check;
    QCOMPARE(check.evaluate({}, 0).state, State::Waiting);
    for (double t = 0; t < 2.0; t += .25)
      QCOMPARE(check.evaluate(sample(t, 13.34), t).state, State::Observing);
    auto result = check.evaluate(sample(2.0, 13.34), 2.0);
    QCOMPARE(result.state, State::OffCenter);
    QCOMPARE(result.health, Health::Warning);
    QVERIFY(result.title.contains(QStringLiteral("左13.3°")));
    QVERIFY(result.logEvent);
    QVERIFY(!check.evaluate(sample(2.25, 13.34), 2.25).logEvent);
    for (double t = 2.5; t < 3.5; t += .25)
      QCOMPARE(check.evaluate(sample(t, 0), t).state, State::Observing);
    result = check.evaluate(sample(3.5, -0.1), 3.5);
    QCOMPARE(result.state, State::Centered);
    QVERIFY(result.logEvent);
    QVERIFY(!check.evaluate(sample(3.75, 0), 3.75).logEvent);
  }

  void wrongSteeringAndStraightCommand()
  {
    for (double omega : {-0.7, 0.0})
    {
      SteeringCheck check;
      for (double t = 0; t < 1.5; t += .25)
        QCOMPARE(check.evaluate(sample(t, 13.34, .8, .83, omega), t).state, State::Observing);
      const auto result = check.evaluate(sample(1.5, 13.34, .8, .83, omega), 1.5);
      QCOMPARE(result.state, State::Mismatch);
      QCOMPARE(result.health, Health::Bad);
      QVERIFY(result.logEvent);
      if (omega < 0)
        QVERIFY(result.detail.contains(QStringLiteral("右")));
    }
  }

  void reverseSignAndTurnLag()
  {
    SteeringCheck check;
    for (double t = 0; t <= 3; t += .25)
    {
      const double v = t < 1 ? .5 : -.5;
      const auto result = check.evaluate(sample(t, t < 1.75 ? 28 : -28, v, v, .7), t);
      QVERIFY(!result.logEvent);
      QCOMPARE(result.state, t >= 1 && t < 1.75 ? State::Observing : State::Tracking);
    }
  }

  void externalTurnAndCoasting()
  {
    SteeringCheck check;
    for (double t = 0; t < 2; t += .25)
      QVERIFY(!check.evaluate(sample(t, 0, .12), t).logEvent);
    for (double t = 2; t < 6; t += .25)
      QVERIFY(!check.evaluate(sample(t, -28.13, .3), t).logEvent);
    const auto result = check.evaluate(sample(6, -28.13, .3), 6);
    QCOMPARE(result.state, State::SustainedTurn);
    QCOMPARE(result.health, Health::Warning);
    QVERIFY(result.title.contains(QStringLiteral("右28.1°")));
    QVERIFY(result.logEvent);
  }

  void wheelDirectionDisagreesOrStopped()
  {
    for (double wheels : {-.5, 0.0})
    {
      SteeringCheck check;
      SteeringResult r{};
      for (double t = 0; t <= 3; t += .25)
        r = check.evaluate(sample(t, 13.34, wheels, 1, -.7), t);
      QCOMPARE(r.state, wheels < 0 ? State::Opposed : State::StoppedMismatch);
      QCOMPARE(r.health, Health::Warning);
    }
  }

  void prepositioningAndDifferentControlSources()
  {
    SteeringCheck check;
    for (double t = 0; t < 4; t += .25)
      QCOMPARE(check.evaluate(sample(t, 12, 0, .21, .07), t).state, State::Prepositioning);
    // The coasting interval must not count as time travelling the wrong way.
    for (double t = 4; t < 6; t += .25)
      QVERIFY(!check.evaluate(sample(t, 0, -.12), t).logEvent);
    QCOMPARE(check.evaluate(sample(6, 0, -.3, 1), 6).state, State::Observing);
    for (double t = 6.25; t < 7; t += .25)
      QVERIFY(!check.evaluate(sample(t, 0, -.3, 1), t).logEvent);
    QCOMPARE(check.evaluate(sample(7, 0, -.3, 1), 7).state, State::Opposed);
  }

  void staleOrInvalidData()
  {
    SteeringCheck check;
    for (auto field : {&SteeringInput::angle, &SteeringInput::left, &SteeringInput::right,
                       &SteeringInput::linear})
    {
      auto in = sample(1, 0);
      (in.*field).stamp = 0;
      QCOMPARE(check.evaluate(in, 1).state, State::Unavailable);
      (in.*field).stamp = 1;
      (in.*field).value = std::numeric_limits<double>::quiet_NaN();
      QCOMPARE(check.evaluate(in, 1).state, State::Unavailable);
    }
    auto invalid = sample(1, 0);
    invalid.angular = std::numeric_limits<double>::infinity();
    QCOMPARE(check.evaluate(invalid, 1).state, State::Unavailable);
    QCOMPARE(check.evaluate(sample(1, 0), .5).state, State::Unavailable);
    QCOMPARE(check.evaluate(sample(1, 100), 1).state, State::Unavailable);
    QVERIFY(!check.evaluate({}, 1.25).logEvent);
  }

  void gapAndChangingSideRestartDebounce()
  {
    SteeringCheck check;
    for (double t : {0., .5, 1., 3., 3.5, 4., 4.25, 4.75, 5., 1.})
      QCOMPARE(check.evaluate(sample(t, t < 4.25 ? -18 : 18, .4, .4), t).state, State::Observing);
  }
};
QTEST_APPLESS_MAIN(SteeringCheckTest)
#include "test_steering_check.moc"
