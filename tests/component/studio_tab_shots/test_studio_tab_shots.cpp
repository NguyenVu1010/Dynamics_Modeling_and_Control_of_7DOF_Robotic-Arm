// save_tab_screenshots (feature studio-tab-shots): one PNG per tab after Configuration, in tab
// order, named tab-<title>.png; the selected tab is restored.

#include <QApplication>
#include <QCoreApplication>
#include <QImage>
#include <QString>
#include <QStringList>
#include <QTabWidget>
#include <cstdio>
#include <filesystem>
#include <memory>

#include <gtest/gtest.h>

#include "main_window.hpp"
#include "screenshots.hpp"
#include "theme.hpp"

namespace fs = std::filesystem;
using cobot::studio::MainWindow;

namespace {

const fs::path kRepo = COBOT_REPO_DIR;
const fs::path kOutput = fs::path(COBOT_TEST_OUTPUT_DIR) / "studio_tab_shots";

// More than one colour in the image: a blank grab is a single colour.
bool has_content(const QImage& image) {
  const QRgb first = image.pixel(0, 0);
  for (int y = 0; y < image.height(); y += 7) {
    for (int x = 0; x < image.width(); x += 7) {
      if (image.pixel(x, y) != first) {
        return true;
      }
    }
  }
  return false;
}

class StudioTabShots : public ::testing::Test {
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

  std::unique_ptr<MainWindow> window_;
};

TEST_F(StudioTabShots, OnePngPerTabAfterConfiguration) {
  auto* tabs = window_->findChild<QTabWidget*>(QStringLiteral("tabs"));
  ASSERT_NE(tabs, nullptr);
  ASSERT_EQ(tabs->count(), 4);
  tabs->setCurrentIndex(2);
  const QStringList files = cobot::studio::save_tab_screenshots(
      *window_, QString::fromStdString((kOutput / "shots").string()));
  const QStringList expected = {QStringLiteral("tab-control.png"),
                                QStringLiteral("tab-tracking.png"),
                                QStringLiteral("tab-verification.png")};
  ASSERT_EQ(files.size(), expected.size());
  for (int i = 0; i < expected.size(); ++i) {
    EXPECT_EQ(QString::fromStdString(fs::path(files.at(i).toStdString()).filename().string()),
              expected.at(i));
    const QImage image(files.at(i));
    ASSERT_FALSE(image.isNull()) << files.at(i).toStdString();
    EXPECT_EQ(image.size(), window_->size()) << files.at(i).toStdString();
    EXPECT_TRUE(has_content(image)) << files.at(i).toStdString();
  }
  EXPECT_EQ(tabs->currentIndex(), 2);
}

TEST_F(StudioTabShots, UnwritableDirectoryGivesNoFiles) {
  // A regular file where the directory should be: nothing can be written under it.
  const fs::path blocker = kOutput / "blocker";
  {
    std::FILE* f = std::fopen(blocker.string().c_str(), "w");
    ASSERT_NE(f, nullptr);
    std::fclose(f);
  }
  const QStringList files = cobot::studio::save_tab_screenshots(
      *window_, QString::fromStdString((blocker / "shots").string()));
  EXPECT_TRUE(files.isEmpty());
}

}  // namespace
