// Bloque «Ángulos J1–J6»: medido, objetivo (casilla + deslizador) y cambio por eje.
#pragma once

#include <QBitArray>
#include <QDoubleSpinBox>
#include <QJsonObject>
#include <QLabel>
#include <QPushButton>
#include <QSlider>
#include <QTimer>
#include <QVector>
#include <QWidget>

namespace irb120_rviz_panel
{

class WidgetEjes : public QWidget
{
  Q_OBJECT

public:
  static constexpr int EJES = 6;
  static constexpr double ESCALA = 100.0;  // deslizador y casilla en centésimas de grado

  explicit WidgetEjes(QWidget * padre = nullptr);
  void actualizar(const QJsonObject & estado, bool objetivoPendiente = false);
  bool usuarioEditando() const;
  void setMedidaReciente(bool reciente);
  void cancelarEdicion();
  QVector<double> objetivo() const;
  QVector<double> medido() const {return medido_;}
  bool objetivoDisponible() const {return limitesPuestos_ && objetivoPuesto_;}
  void ponerObjetivo(const QVector<double> & valores);
  void setBloqueado(bool bloqueado);
  void habilitarEnvioEjes(bool habilitado);
  void sinConexion();

signals:
  void edicionLocal();
  void enviarEje(int eje);
  // Tras 150 ms sin más cambios del usuario.
  void objetivoEditado(const QVector<double> & valores);

private:
  void editado(int eje, double valor, bool desdeDeslizador);
  void actualizarLimites(const QJsonArray & limites);
  void pintarCambios();

  QVector<QLabel *> medidos_;
  QVector<QDoubleSpinBox *> casillas_;
  QVector<QSlider *> deslizadores_;
  QVector<QLabel *> cambios_;
  QVector<QPushButton *> enviar_;
  QVector<double> medido_;
  QTimer rebote_;
  QBitArray textoEditado_{EJES};
  bool limitesPuestos_ = false;
  bool objetivoPuesto_ = false;
  bool medidaReciente_ = false;
};

}  // namespace irb120_rviz_panel
