#ifndef WAVEMAP_RVIZ_PLUGIN_UTILS_BUTTON_PROPERTY_H_
#define WAVEMAP_RVIZ_PLUGIN_UTILS_BUTTON_PROPERTY_H_

#include <optional>

#include <QColor>
#include <rviz_common/properties/property.hpp>

namespace wavemap::rviz_plugin {
/**
 * A property that turns into a button when the user selects it.
 */
class ButtonProperty : public rviz_common::properties::Property {
  Q_OBJECT
 public:  // NOLINT
  /**
   * @param label The text on the button.
   * @param clicked_slot The receiver's slot to call when the button is clicked.
   */
  ButtonProperty(const QString& name, const QString& label,
                 const QString& description,
                 rviz_common::properties::Property* parent,
                 const char* clicked_slot, QObject* receiver,
                 std::optional<QColor> color = std::nullopt);

  QWidget* createEditor(QWidget* parent,
                        const QStyleOptionViewItem& option) override;

  //! Set the text that is shown while the button isn't selected.
  void setText(const QString& text) { Property::setValue(text); }
  void resetText() { setText(label_); }

  // NOTE: Qt writes the button's state to the property when the user is done
  //       editing it. We ignore it, as it would overwrite the text.
  bool setValue(const QVariant& /*value*/) override { return false; }

 private:
  const QString label_;
  const char* const clicked_slot_;
  QObject* const receiver_;
  const std::optional<QColor> color_;
};
}  // namespace wavemap::rviz_plugin

#endif  // WAVEMAP_RVIZ_PLUGIN_UTILS_BUTTON_PROPERTY_H_
