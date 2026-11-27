#pragma once

#include <QJsonObject>
#include <QWidget>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QSpinBox;

namespace irb120_rviz_panel
{
class GraficaTrayectoria;

class WidgetTrayectoria : public QWidget
{
  Q_OBJECT
public:
  explicit WidgetTrayectoria(QWidget * padre = nullptr);
  void actualizar(const QJsonObject & estado);
  void habilitar(bool puedePlanificar, bool puedeEjecutar);

signals:
  void planificar(double rampa, int muestras, bool pinza);
  void ejecutar();

private:
  QDoubleSpinBox * rampa_;
  QSpinBox * muestras_;
  QCheckBox * pinza_;
  QComboBox * variable_;
  QPushButton * calcular_;
  QPushButton * ejecutar_;
  QLabel * estado_;
  QLabel * resumen_;
  GraficaTrayectoria * grafica_;
  void actualizarEjecucion();
  QJsonObject plan_;
  bool ejecucionPermitida_ = false;
};
}
