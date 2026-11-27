#pragma once

#include <QJsonArray>
#include <QJsonObject>
#include <QWidget>

class QLabel;
class QPushButton;
class QTableWidget;

namespace irb120_rviz_panel
{
class WidgetRuta : public QWidget
{
  Q_OBJECT

public:
  explicit WidgetRuta(QWidget * padre = nullptr);
  void actualizar(const QJsonObject & estado);
  void habilitar(bool editar, bool guardarMedida, bool guardarObjetivo, bool ejecutar, bool cancelar);
  void mostrarErrorOrden(const QString & mensaje);

signals:
  void ordenar(const QString & accion, const QJsonObject & cuerpo);
  void ejecutar();

private:
  void actualizarBotones();
  void ordenarFila(const QString & accion, int delta = 0);

  QTableWidget * tabla_;
  QLabel * modo_;
  QLabel * estado_;
  QLabel * error_;
  QLabel * errorOrden_;
  QPushButton * medida_;
  QPushButton * objetivo_;
  QPushButton * previsualizar_;
  QPushButton * quitar_;
  QPushButton * subir_;
  QPushButton * bajar_;
  QPushButton * limpiar_;
  QPushButton * ejecutar_;
  QPushButton * cancelar_;
  QJsonArray puntos_;
  bool editar_ = false;
};
}  // namespace irb120_rviz_panel
