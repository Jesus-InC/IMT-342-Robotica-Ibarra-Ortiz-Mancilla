#include "widget_trayectoria.hpp"
#include <QApplication>
#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QJsonArray>
#include <QPushButton>
#include <QSpinBox>
#include <cassert>

int main(int argc, char ** argv)
{
  QApplication app(argc, argv);
  irb120_rviz_panel::WidgetTrayectoria widget;
  auto * pinza = widget.findChild<QCheckBox *>();
  auto * rampa = widget.findChild<QDoubleSpinBox *>();
  auto * muestras = widget.findChild<QSpinBox *>();
  assert(pinza && rampa && muestras && !pinza->isChecked());
  QPushButton * calcular = nullptr;
  QPushButton * ejecutar = nullptr;
  for (auto * boton : widget.findChildren<QPushButton *>()) {
    if (boton->text().contains("Calcular")) calcular = boton;
    if (boton->text().contains("MoveAbsJ")) ejecutar = boton;
  }
  assert(calcular && ejecutar);
  bool llamado = false;
  QObject::connect(&widget, &irb120_rviz_panel::WidgetTrayectoria::planificar,
    [&](double r, int n, bool p) {llamado = r == .25 && n == 51 && !p;});
  widget.habilitar(true, true);
  assert(!ejecutar->isEnabled());
  calcular->click();
  assert(llamado);
  QJsonArray tiempos;
  for (int i = 0; i < 51; ++i) tiempos.append(i * .1);
  QJsonObject plan{{"rampa_s", .25}, {"pinza", false}, {"t_s", tiempos}};
  widget.actualizar(QJsonObject{{"plan", plan}});
  assert(ejecutar->isEnabled());
  pinza->setChecked(true);
  assert(!ejecutar->isEnabled());
  pinza->setChecked(false);
  assert(ejecutar->isEnabled());
  muestras->setValue(50);
  assert(!ejecutar->isEnabled());
  muestras->setValue(51);
  rampa->setValue(.3);
  assert(!ejecutar->isEnabled());
  widget.habilitar(true, false);
  rampa->setValue(.25);
  assert(!ejecutar->isEnabled());
  widget.show();
  app.processEvents();
  return 0;
}
