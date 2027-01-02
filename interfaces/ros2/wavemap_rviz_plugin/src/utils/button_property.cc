#include "wavemap_rviz_plugin/utils/button_property.h"

#include <QPushButton>

namespace wavemap::rviz_plugin {
ButtonProperty::ButtonProperty(const QString& name, const QString& label,
                               const QString& description,
                               rviz_common::properties::Property* parent,
                               const char* clicked_slot, QObject* receiver,
                               std::optional<QColor> color)
    : Property(name, label, description, parent),
      label_(label),
      clicked_slot_(clicked_slot),
      receiver_(receiver),
      color_(color) {
  // Don't save the text in Rviz's config file
  setShouldBeSaved(false);
}

QWidget* ButtonProperty::createEditor(QWidget* parent,
                                      const QStyleOptionViewItem& /*option*/) {
  auto* button = new QPushButton(label_, parent);
  if (color_) {
    QPalette palette = button->palette();
    palette.setColor(QPalette::Button, color_.value());
    button->setAutoFillBackground(true);
    button->setPalette(palette);
  }
  QObject::connect(button, SIGNAL(clicked()), receiver_, clicked_slot_);
  return button;
}
}  // namespace wavemap::rviz_plugin
