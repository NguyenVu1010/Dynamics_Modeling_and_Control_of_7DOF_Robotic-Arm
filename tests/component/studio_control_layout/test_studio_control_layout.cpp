// Control tab layout (feature studio-control-layout): the joint and TCP pages carry column
// headers, the readouts say "—" until the first live sample, the goal fields have no spin
// arrows (the jog buttons step) and are right aligned, and the jog buttons are narrow.

#include <QAbstractSpinBox>
#include <QApplication>
#include <QCoreApplication>
#include <QLabel>
#include <QPushButton>
#include <QString>
#include <QStringList>
#include <QWidget>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "main_window.hpp"
#include "theme.hpp"

namespace fs = std::filesystem;
using cobot::studio::MainWindow;

namespace {

const fs::path kRepo = COBOT_REPO_DIR;
const fs::path kOutput = fs::path(COBOT_TEST_OUTPUT_DIR) / "studio_control_layout";
constexpr int kJogMaxWidth = 48;
const QString kDash = QString::fromUtf8("—");

class StudioControlLayout : public ::testing::Test {
 protected:
  void SetUp() override {
    auto* app = qobject_cast<QApplication*>(QCoreApplication::instance());
    ASSERT_NE(app, nullptr);
    ASSERT_TRUE(cobot::studio::apply_theme(*app));
    fs::remove_all(kOutput);
    fs::create_directories(kOutput / "work");
    window_ = std::make_unique<MainWindow>(kRepo / "config", kOutput / "work");
    window_->resize(1400, 900);
    window_->show();
    QCoreApplication::processEvents();
  }

  template <typename T>
  T* child(const QString& name) const {
    return window_->findChild<T*>(name);
  }

  // The texts of the labels marked columnHeader=true on a page, in creation order.
  QStringList headers(const char* page) const {
    QStringList texts;
    auto* p = child<QWidget>(QString::fromLatin1(page));
    if (p == nullptr) {
      return texts;
    }
    for (QLabel* l : p->findChildren<QLabel*>()) {
      if (l->property("columnHeader").toBool()) {
        texts << l->text();
      }
    }
    return texts;
  }

  void expect_row(const std::string& suffix, const char* value, const char* goal) const {
    const QString n = QString::fromStdString(suffix);
    auto* v = child<QLabel>(QString::fromLatin1(value) + n);
    ASSERT_NE(v, nullptr) << value << suffix;
    EXPECT_EQ(v->text(), kDash) << value << suffix;
    EXPECT_TRUE(v->property("readout").toBool()) << value << suffix;
    EXPECT_TRUE(v->alignment() & Qt::AlignRight) << value << suffix;
    auto* g = child<QAbstractSpinBox>(QString::fromLatin1(goal) + n);
    ASSERT_NE(g, nullptr) << goal << suffix;
    EXPECT_EQ(g->buttonSymbols(), QAbstractSpinBox::NoButtons) << goal << suffix;
    EXPECT_TRUE(g->alignment() & Qt::AlignRight) << goal << suffix;
    for (const char* jog : {"jogMinus_", "jogPlus_"}) {
      auto* b = child<QPushButton>(QString::fromLatin1(jog) + n);
      ASSERT_NE(b, nullptr) << jog << suffix;
      EXPECT_LE(b->maximumWidth(), kJogMaxWidth) << jog << suffix;
    }
  }

  std::unique_ptr<MainWindow> window_;
};

TEST_F(StudioControlLayout, JointPageHasHeadersDashReadoutsAndPlainGoals) {
  EXPECT_EQ(
      headers("jointPage"),
      (QStringList{QStringLiteral("Current"), QStringLiteral("Jog"), QStringLiteral("Goal")}));
  for (int j = 1; j <= 7; ++j) {
    expect_row(std::to_string(j), "jointValue_", "jointGoal_");
  }
}

TEST_F(StudioControlLayout, TcpPageHasHeadersDashReadoutsAndPlainGoals) {
  EXPECT_EQ(
      headers("tcpPage"),
      (QStringList{QStringLiteral("Current"), QStringLiteral("Jog"), QStringLiteral("Goal")}));
  for (const char* axis : {"x", "y", "z", "rx", "ry", "rz"}) {
    expect_row(axis, "tcpValue_", "tcpGoal_");
  }
}

}  // namespace
