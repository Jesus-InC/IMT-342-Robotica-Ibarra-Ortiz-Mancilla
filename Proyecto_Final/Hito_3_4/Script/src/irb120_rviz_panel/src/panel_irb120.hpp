// Panel de RViz «IRB 120»: compone estado, ejes, pose e IK, y las acciones de envío.
// Todo pasa por el nodo irb120_panel_rws (./brazo.sh panel): este panel no habla con el robot.
#pragma once

#include <QCheckBox>
#include <QComboBox>
#include <QElapsedTimer>
#include <QHash>
#include <QJsonObject>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSlider>
#include <QTimer>
#include <QWidget>

#include <rviz_common/panel.hpp>

namespace irb120_rviz_panel
{

class ClienteRos;
class WidgetEjes;
class WidgetEstado;
class WidgetPose;
class WidgetRuta;
class WidgetVerificacion;
class WidgetTrayectoria;

class PanelIRB120 : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit PanelIRB120(QWidget * padre = nullptr);
  ~PanelIRB120() override;
  void onInitialize() override;

private:
  struct Pendiente
  {
    int id;
    QString accion;
    QElapsedTimer reloj;
  };

  QWidget * construirVelocidad();
  QWidget * construirAcciones();
  void confirmarPlan();
  void confirmarRuta();
  void planificar(double rampa, int muestras, bool pinza);
  void actualizarPendientes(const QJsonObject & estado);
  void actualizarVelocidad();
  bool pendiente(const QString & campo) const;
  bool celdaPermiteEnvio() const;
  bool medicionReciente() const;
  bool puedePlanificar() const;
  bool planVigente() const;
  bool rutaEditable() const;
  bool rutaEjecutable() const;
  void recibir(const QJsonObject & estado);
  void vigilar();
  void habilitar();
  bool objetivoSincronizado() const;
  bool envioHabilitado() const;
  bool ramaLista() const;
  void confirmarEnvio(bool desdeRama = false);
  void confirmarEje(int eje);
  void confirmarTerminar();
  void orden(const QString & accion, const QJsonObject & cuerpo = {});

  ClienteRos * ros_ = nullptr;
  WidgetEstado * estado_;
  WidgetEjes * ejes_;
  WidgetPose * pose_;
  WidgetVerificacion * verificacion_;
  WidgetTrayectoria * trayectoria_;
  WidgetRuta * ruta_;
  QComboBox * paso_;
  QPushButton * posCero_;
  QPushButton * posReposo_;
  QPushButton * enviar_;
  QPushButton * sincronizar_;
  QPushButton * cancelar_;
  QPushButton * terminar_;
  QLabel * progreso_;
  QLabel * error_;
  QPlainTextEdit * registro_;
  QLabel * puntoFk_;
  QLabel * tcpMedido_;
  QLabel * tcpObjetivo_;
  QLabel * errorFk_;
  QLabel * errorLlegadaTitulo_;
  QLabel * errorLlegada_;
  QLabel * velocidadLectura_;
  QSlider * velocidad_;
  QCheckBox * seguimiento_;
  QTimer vigilancia_;
  QElapsedTimer ultimoEstado_;
  QJsonObject ultimo_;
  QHash<QString, Pendiente> pendientes_;
  int planSolicitado_ = -1;
  bool conectado_ = false;
  bool estabaOcupado_ = false;
};

}  // namespace irb120_rviz_panel
