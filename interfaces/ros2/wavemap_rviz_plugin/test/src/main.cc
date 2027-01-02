#include <QApplication>
#include <gtest/gtest.h>

int main(int argc, char** argv) {
  // Let Qt create widgets on machines without a screen
  qputenv("QT_QPA_PLATFORM", "offscreen");
  QApplication app(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
