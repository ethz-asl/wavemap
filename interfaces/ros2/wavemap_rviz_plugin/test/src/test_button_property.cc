#include <memory>

#include <QPushButton>
#include <QStyleOptionViewItem>
#include <gtest/gtest.h>
#include <rviz_common/properties/property.hpp>

#include "wavemap_rviz_plugin/utils/button_property.h"

namespace wavemap::rviz_plugin {
class ButtonPropertyTest : public QObject, public ::testing::Test {
  Q_OBJECT
 protected:
  rviz_common::properties::Property root_;
  ButtonProperty property_{
      "Name", "Label", "Description", &root_, SLOT(clickedCallback()), this};
  int num_clicks_ = 0;

 protected Q_SLOTS:  // NOLINT
  void clickedCallback() { ++num_clicks_; }
};

TEST_F(ButtonPropertyTest, CallSlotWhenClicked) {
  const std::unique_ptr<QWidget> editor(property_.createEditor(nullptr, {}));
  auto* button = dynamic_cast<QPushButton*>(editor.get());
  ASSERT_NE(button, nullptr);
  EXPECT_EQ(button->text(), "Label");
  EXPECT_EQ(num_clicks_, 0);
  button->click();
  EXPECT_EQ(num_clicks_, 1);
}

TEST_F(ButtonPropertyTest, KeepTextWhenEditorCloses) {
  property_.setText("Text");
  // Qt passes the button's state to the property when the user deselects it
  root_.childAt(0)->setValue(false);
  EXPECT_EQ(property_.getValue().toString(), "Text");
  property_.resetText();
  EXPECT_EQ(property_.getValue().toString(), "Label");
}
}  // namespace wavemap::rviz_plugin

#include "test_button_property.moc"
