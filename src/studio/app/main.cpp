#include <QApplication>
#include <QComboBox>
#include <QCommandLineParser>
#include <QStandardPaths>
#include <cstdio>
#include <filesystem>

#include "main_window.hpp"
#include "screenshots.hpp"
#include "theme.hpp"

// cobot_studio [--config-dir <dir>] [--work-dir <dir>] [--bridge <name>] [--screenshot-dir <dir>]
// [--base <pair>]
// (feature studio-app, ADR-021; --bridge: feature studio-control, region /cobot_<name>;
// --screenshot-dir: feature studio-shots, saves the Configuration pages and the other tabs as PNG
// and exits, works with QT_QPA_PLATFORM=offscreen).
int main(int argc, char** argv) {
  QApplication app(argc, argv);
  QApplication::setApplicationName(QStringLiteral("cobot_studio"));
  if (!cobot::studio::apply_theme(app)) {
    std::fputs("cobot_studio: theme resources missing, using the default Qt style\n", stderr);
  }
  QCommandLineParser parser;
  parser.setApplicationDescription(QApplication::tr("Configuration and tracking studio"));
  parser.addHelpOption();
  const QCommandLineOption config_dir(
      QStringLiteral("config-dir"),
      QApplication::tr("Directory holding default.yaml and imperfections/."),
      QStringLiteral("dir"),
      QStringLiteral(COBOT_REPO_DIR "/config"));
  const QCommandLineOption work_dir(
      QStringLiteral("work-dir"),
      QApplication::tr("Directory of the materialised runs."),
      QStringLiteral("dir"),
      QStandardPaths::writableLocation(QStandardPaths::CacheLocation) + QStringLiteral("/runs"));
  const QCommandLineOption bridge(
      QStringLiteral("bridge"),
      QApplication::tr("Studio bridge of the controller (region /cobot_<name>)."),
      QStringLiteral("name"),
      QStringLiteral("cobot_controller"));
  parser.addOption(config_dir);
  parser.addOption(work_dir);
  parser.addOption(bridge);
  const QCommandLineOption screenshot_dir(
      QStringLiteral("screenshot-dir"),
      QApplication::tr(
          "Save the Configuration pages and the other tabs as PNG files into <dir> and exit."),
      QStringLiteral("dir"));
  parser.addOption(screenshot_dir);
  const QCommandLineOption base(
      QStringLiteral("base"),
      QApplication::tr("Base pair selected at start (e.g. budget_xarm7)."),
      QStringLiteral("name"));
  parser.addOption(base);
  parser.process(app);
  cobot::studio::MainWindow window(parser.value(config_dir).toStdString(),
                                   parser.value(work_dir).toStdString(),
                                   parser.value(bridge).toStdString());
  if (parser.isSet(base)) {
    auto* combo = window.findChild<QComboBox*>(QStringLiteral("baseCombo"));
    const int index = combo != nullptr ? combo->findText(parser.value(base)) : -1;
    if (index < 0) {
      std::fprintf(stderr, "cobot_studio: unknown base pair %s\n", qPrintable(parser.value(base)));
      return 1;
    }
    combo->setCurrentIndex(index);
  }
  if (parser.isSet(screenshot_dir)) {
    constexpr int kShotWidth = 1400;
    constexpr int kShotHeight = 900;
    window.resize(kShotWidth, kShotHeight);
    window.show();
    QStringList files = cobot::studio::save_screenshots(window, parser.value(screenshot_dir));
    const QStringList tab_files =
        cobot::studio::save_tab_screenshots(window, parser.value(screenshot_dir));
    if (files.isEmpty() || tab_files.isEmpty()) {
      files.clear();
    } else {
      files << tab_files;
    }
    for (const QString& f : files) {
      std::fprintf(stdout, "%s\n", qPrintable(f));
    }
    if (files.isEmpty()) {
      std::fputs("cobot_studio: could not write the screenshots\n", stderr);
      return 1;
    }
    return 0;
  }
  window.show();
  return QApplication::exec();
}
