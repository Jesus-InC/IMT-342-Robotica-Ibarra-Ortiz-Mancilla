#include "panel_irb120.hpp"

#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QMessageBox>
#include <QScrollArea>
#include <QScrollBar>
#include <QSignalBlocker>
#include <QTabWidget>
#include <QVBoxLayout>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

#include <algorithm>
#include <cmath>

#include "cliente_ros.hpp"
#include "json_util.hpp"
#include "widget_ejes.hpp"
#include "widget_estado.hpp"
#include "widget_pose.hpp"
#include "widget_ruta.hpp"
#include "widget_trayectoria.hpp"
#include "widget_verificacion.hpp"

namespace irb120_rviz_panel
{

namespace
{
QGroupBox * grupo(const QString & titulo, QWidget * cuerpo)
{
  auto * caja = new QGroupBox(titulo);
  auto * capa = new QVBoxLayout(caja);
  capa->setContentsMargins(6, 6, 6, 6);
  capa->addWidget(cuerpo);
  return caja;
}

QScrollArea * paginaDesplazable(QWidget * cuerpo)
{
  auto * pagina = new QScrollArea;
  pagina->setWidgetResizable(true);
  pagina->setFrameShape(QFrame::NoFrame);
  pagina->setWidget(cuerpo);
  return pagina;
}

QString campoOrden(const QString & accion)
{
  if (accion == QStringLiteral("objetivo") || accion == QStringLiteral("rama") ||
      accion == QStringLiteral("posicion") || accion == QStringLiteral("sincronizar") ||
      accion == QStringLiteral("ik"))
  {
    return QStringLiteral("objetivo");
  }
  if (accion == QStringLiteral("enviar") || accion == QStringLiteral("enviar_eje") ||
      accion == QStringLiteral("ejecutar_plan") || accion == QStringLiteral("ruta_ejecutar"))
  {
    return QStringLiteral("movimiento");
  }
  if (accion.startsWith(QStringLiteral("ruta_"))) {
    return QStringLiteral("ruta");
  }
  return accion;
}

QString textoPose(const QJsonObject & estado, const char * campo)
{
  const auto pose = seis(estado.value(campo));
  if (pose.isEmpty()) {
    return QStringLiteral("—");
  }
  return QString::asprintf("X %.1f · Y %.1f · Z %.1f mm\nRoll %.1f° · Pitch %.1f° · Yaw %.1f°",
           pose[0], pose[1], pose[2], pose[3], pose[4], pose[5]);
}

QString textoError(const QJsonObject & error)
{
  const auto posicion = error.value("pos_mm");
  const auto orientacion = error.value("rot_deg");
  if (!posicion.isDouble() || !orientacion.isDouble()) {
    return QStringLiteral("Sin lectura");
  }
  return QStringLiteral("%1 mm · %2°").arg(posicion.toDouble(), 0, 'f', 3)
         .arg(orientacion.toDouble(), 0, 'f', 3);
}
}  // namespace

PanelIRB120::PanelIRB120(QWidget * padre)
: rviz_common::Panel(padre)
{
  setObjectName(QStringLiteral("panelIRB120"));
  setStyleSheet(QStringLiteral(
      "#panelIRB120, #panelIRB120 QScrollArea, #panelIRB120 QTabWidget::pane "
      "{ background:#faf5ec; color:#392b22; }"
      "#panelIRB120 QLabel, #panelIRB120 QCheckBox { color:#392b22; }"
      "#panelIRB120 QGroupBox { background:#fffcf6; border:1px solid #dccbb7; "
      "border-radius:6px; margin-top:9px; padding-top:4px; font-weight:bold; }"
      "#panelIRB120 QGroupBox::title { subcontrol-origin:margin; left:8px; padding:0 4px; }"
      "#panelIRB120 QTabBar::tab { background:#eee1d2; color:#513728; padding:5px 8px; }"
      "#panelIRB120 QTabBar::tab:selected { background:#fff9ee; border-bottom:2px solid #a64b29; }"
      "#panelIRB120 QPushButton, #panelIRB120 QComboBox, #panelIRB120 QDoubleSpinBox "
      "{ background:#fffdf8; color:#392b22; border:1px solid #c9b49e; border-radius:4px; padding:3px; }"
      "#panelIRB120 QPushButton:hover { background:#f5e7d6; }"
      "#panelIRB120 QPushButton:disabled, #panelIRB120 QComboBox:disabled, "
      "#panelIRB120 QDoubleSpinBox:disabled { color:#76685f; background:#efe7dd; }"
      "#panelIRB120 QPushButton:focus, #panelIRB120 QDoubleSpinBox:focus "
      "{ border:2px solid #a64b29; padding:2px; }"
      "#panelIRB120 QTableWidget, #panelIRB120 QPlainTextEdit "
      "{ background:#fffdf8; color:#392b22; selection-background-color:#974529; selection-color:white; }"));
  setMinimumWidth(468);
  estado_ = new WidgetEstado;
  ejes_ = new WidgetEjes;
  pose_ = new WidgetPose;
  verificacion_ = new WidgetVerificacion;
  trayectoria_ = new WidgetTrayectoria;
  ruta_ = new WidgetRuta;

  auto * raiz = new QVBoxLayout(this);
  raiz->setContentsMargins(6, 6, 6, 6);
  raiz->setSpacing(6);
  raiz->addWidget(grupo(QStringLiteral("Estado del robot"), estado_));
  raiz->addWidget(grupo(QStringLiteral("Control común"), construirVelocidad()));
  auto * pestanas = new QTabWidget;
  pestanas->setDocumentMode(true);
  pestanas->setUsesScrollButtons(true);
  raiz->addWidget(pestanas, 1);
  auto * contenido = new QWidget;
  auto * capa = new QVBoxLayout(contenido);
  capa->setContentsMargins(4, 4, 4, 4);
  capa->addWidget(ejes_);
  auto * tcp = new QWidget;
  auto * lectura = new QFormLayout(tcp);
  lectura->setContentsMargins(0, 0, 0, 0);
  puntoFk_ = new QLabel(QStringLiteral("—"));
  tcpMedido_ = new QLabel(QStringLiteral("—"));
  tcpObjetivo_ = new QLabel(QStringLiteral("—"));
  tcpMedido_->setWordWrap(true);
  tcpObjetivo_->setWordWrap(true);
  lectura->addRow(QStringLiteral("Punto de referencia"), puntoFk_);
  lectura->addRow(QStringLiteral("Medido"), tcpMedido_);
  lectura->addRow(QStringLiteral("Objetivo"), tcpObjetivo_);
  errorFk_ = new QLabel(QStringLiteral("Sin lectura"));
  errorLlegadaTitulo_ = new QLabel(QStringLiteral("TCP objetivo ↔ medido"));
  errorLlegada_ = new QLabel(QStringLiteral("Sin lectura"));
  errorFk_->setWordWrap(true);
  errorLlegada_->setWordWrap(true);
  lectura->addRow(QStringLiteral("Brida DH ↔ robtarget ABB"), errorFk_);
  lectura->addRow(errorLlegadaTitulo_, errorLlegada_);
  capa->addWidget(grupo(QStringLiteral("Cinemática directa respecto a la base"), tcp));
  capa->addWidget(construirAcciones());
  auto * parar = new QLabel(QStringLiteral(
      "<b>Para detener el robot:</b> soltar el habilitador, Stop o paro de emergencia. "
      "«Cancelar» solo evita las órdenes siguientes."));
  parar->setWordWrap(true);
  parar->setStyleSheet(QStringLiteral(
      "border-left:4px solid #b91c1c; padding:4px 6px; background:rgba(185,28,28,0.08);"));
  capa->addWidget(parar);
  capa->addStretch(1);
  pestanas->addTab(paginaDesplazable(contenido), QStringLiteral("Directa"));
  pestanas->addTab(paginaDesplazable(pose_), QStringLiteral("Inversa"));
  pestanas->addTab(paginaDesplazable(trayectoria_), QStringLiteral("Trayectoria"));
  pestanas->addTab(paginaDesplazable(ruta_), QStringLiteral("Ruta"));
  pestanas->addTab(paginaDesplazable(verificacion_), QStringLiteral("Verificación"));
  registro_ = new QPlainTextEdit;
  registro_->setReadOnly(true);
  registro_->setMaximumBlockCount(300);
  registro_->setMinimumHeight(110);
  registro_->setFont(QFont(QStringLiteral("Monospace"), 8));
  pestanas->addTab(registro_, QStringLiteral("Registro"));

  connect(ejes_, &WidgetEjes::edicionLocal, this, [this]() {
      tcpObjetivo_->setText(objetivoSincronizado() ?
        textoPose(ultimo_, "pose_objetivo") : QStringLiteral("Calculando…"));
      habilitar();
    });
  connect(ejes_, &WidgetEjes::objetivoEditado, this, [this](const QVector<double> & q) {
      orden(QStringLiteral("objetivo"), {{QStringLiteral("q"), arreglo(q)}});
    });
  connect(ejes_, &WidgetEjes::enviarEje, this, &PanelIRB120::confirmarEje);
  connect(pose_, &WidgetPose::herramientaElegida, this, [this](const QString & h) {
      orden(QStringLiteral("herramienta"), {{QStringLiteral("valor"), h}});
    });
  connect(pose_, &WidgetPose::calcular, this, [this](const QVector<double> & p) {
      orden(QStringLiteral("ik"), {{QStringLiteral("pose"), arreglo(p)}});
    });
  connect(pose_, &WidgetPose::usarRama, this, [this](const QVector<double> & q) {
      const auto calculo = ultimo_.value("ik").toObject().value("id");
      if (q.size() != 6 || !calculo.isDouble()) {
        return;
      }
      ejes_->cancelarEdicion();
      ejes_->ponerObjetivo(q);
      tcpObjetivo_->setText(QStringLiteral("Calculando…"));
      habilitar();
      orden(QStringLiteral("rama"), {{QStringLiteral("q"), arreglo(q)}, {QStringLiteral("calculo"), calculo}});
    });
  connect(pose_, &WidgetPose::seleccionCambio, this, &PanelIRB120::habilitar);
  connect(pose_, &WidgetPose::enviarRama, this, [this]() {confirmarEnvio(true);});
  connect(trayectoria_, &WidgetTrayectoria::planificar, this, &PanelIRB120::planificar);
  connect(trayectoria_, &WidgetTrayectoria::ejecutar, this, &PanelIRB120::confirmarPlan);
  connect(ruta_, &WidgetRuta::ordenar, this, &PanelIRB120::orden);
  connect(ruta_, &WidgetRuta::ejecutar, this, &PanelIRB120::confirmarRuta);
  vigilancia_.setInterval(250);
  connect(&vigilancia_, &QTimer::timeout, this, &PanelIRB120::vigilar);
  habilitar();
}

PanelIRB120::~PanelIRB120() = default;

QWidget * PanelIRB120::construirVelocidad()
{
  auto * caja = new QWidget;
  auto * capa = new QVBoxLayout(caja);
  capa->setContentsMargins(0, 0, 0, 0);
  auto * velocidadFila = new QHBoxLayout();
  velocidad_ = new QSlider(Qt::Horizontal);
  velocidad_->setObjectName(QStringLiteral("velocidadPct"));
  velocidad_->setAccessibleName(QStringLiteral("Velocidad máxima V4 en porcentaje"));
  velocidad_->setRange(1, 8);
  velocidad_->setToolTip(QStringLiteral("Velocidad global de directa, inversa, trayectoria, ruta y puntero 3D."));
  velocidad_->setSingleStep(1);
  velocidad_->setPageStep(1);
  velocidad_->setTracking(false);
  velocidad_->setTickPosition(QSlider::TicksBelow);
  velocidad_->setTickInterval(1);
  velocidadLectura_ = new QLabel(QStringLiteral("—"));
  velocidadLectura_->setMinimumWidth(
    velocidadLectura_->fontMetrics().horizontalAdvance(QStringLiteral("100 % · pendiente")));
  velocidadFila->addWidget(new QLabel(QStringLiteral("Velocidad global")));
  velocidadFila->addWidget(velocidad_, 1);
  velocidadFila->addWidget(velocidadLectura_);
  capa->addLayout(velocidadFila);
  seguimiento_ = new QCheckBox(QStringLiteral("Seguir el puntero 3D"));
  seguimiento_->setToolTip(QStringLiteral("Al soltar el marcador 3D se envía la postura verificada."));
  connect(velocidad_, &QSlider::sliderPressed, this, &PanelIRB120::habilitar);
  connect(velocidad_, &QSlider::sliderMoved, this, [this](int valor) {
      velocidadLectura_->setText(QStringLiteral("%1 %").arg(valor));
    });
  connect(velocidad_, &QSlider::sliderReleased, this, &PanelIRB120::habilitar);
  connect(velocidad_, &QSlider::valueChanged, this, [this](int valor) {
      if (velocidad_->isEnabled()) {
        orden(QStringLiteral("velocidad"), {{QStringLiteral("valor"), valor}});
      }
    });
  connect(seguimiento_, &QCheckBox::clicked, this, [this](bool valor) {
      if (seguimiento_->isEnabled()) {
        orden(QStringLiteral("seguimiento"), {{QStringLiteral("valor"), valor}});
      }
    });
  auto * filaComun = new QHBoxLayout;
  cancelar_ = new QPushButton(QStringLiteral("Cancelar próximos tramos"));
  cancelar_->setToolTip(QStringLiteral(
      "Para detener el movimiento en curso, usa Stop o el paro de emergencia del controlador."));
  filaComun->addWidget(seguimiento_, 1);
  filaComun->addWidget(cancelar_);
  capa->addLayout(filaComun);
  progreso_ = new QLabel;
  progreso_->setWordWrap(true);
  progreso_->hide();
  error_ = new QLabel;
  error_->setStyleSheet(QStringLiteral("color:#b91c1c;"));
  error_->setWordWrap(true);
  error_->hide();
  capa->addWidget(progreso_);
  capa->addWidget(error_);
  connect(cancelar_, &QPushButton::clicked, this, [this]() {orden(QStringLiteral("cancelar"));});
  return caja;
}

QWidget * PanelIRB120::construirAcciones()
{
  auto * caja = new QWidget;
  auto * capa = new QVBoxLayout(caja);
  capa->setContentsMargins(0, 0, 0, 0);
  auto * filaPos = new QHBoxLayout();
  posCero_ = new QPushButton(QStringLiteral("Posición 0 (calibración)"));
  posReposo_ = new QPushButton(QStringLiteral("Reposo (J5 30°)"));
  filaPos->addWidget(posCero_);
  filaPos->addWidget(posReposo_);
  capa->addLayout(filaPos);
  auto * fila1 = new QHBoxLayout();
  enviar_ = new QPushButton(QStringLiteral("Enviar objetivo J1–J6"));
  enviar_->setStyleSheet(QStringLiteral(
      "QPushButton{background:#c2410c; color:white; font-weight:bold; padding:6px 12px;}"
      "QPushButton:disabled{background:#9ca3af; color:#eee;}"));
  paso_ = new QComboBox;
  paso_->setToolTip(QStringLiteral("Paso máx. por orden"));
  for (int paso : {5, 10, 20, 40}) {
    paso_->addItem(QStringLiteral("Tramo máx. %1°").arg(paso), paso);
  }
  fila1->addWidget(enviar_, 1);
  fila1->addWidget(paso_);
  capa->addLayout(fila1);
  auto * fila2 = new QHBoxLayout();
  sincronizar_ = new QPushButton(QStringLiteral("Copiar postura actual"));
  fila2->addWidget(sincronizar_);
  capa->addLayout(fila2);
  terminar_ = new QPushButton(QStringLiteral("Terminar ServidorPC en el robot"));
  capa->addWidget(terminar_);
  connect(enviar_, &QPushButton::clicked, this, [this]() {confirmarEnvio();});
  connect(posCero_, &QPushButton::clicked, this, [this]() {
      orden(QStringLiteral("posicion"), {{QStringLiteral("valor"), QStringLiteral("cero")}});
    });
  connect(posReposo_, &QPushButton::clicked, this, [this]() {
      orden(QStringLiteral("posicion"), {{QStringLiteral("valor"), QStringLiteral("reposo")}});
    });
  connect(sincronizar_, &QPushButton::clicked, this, [this]() {orden(QStringLiteral("sincronizar"));});
  connect(terminar_, &QPushButton::clicked, this, &PanelIRB120::confirmarTerminar);
  connect(paso_, QOverload<int>::of(&QComboBox::activated), this, [this](int i) {
      orden(QStringLiteral("paso"), {{QStringLiteral("valor"), paso_->itemData(i).toDouble()}});
    });
  return grupo(QStringLiteral("Acciones"), caja);
}

void PanelIRB120::onInitialize()
{
  auto nodo = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  ros_ = new ClienteRos(nodo, this);
  connect(ros_, &ClienteRos::estadoRecibido, this, &PanelIRB120::recibir);
  vigilancia_.start();
}

void PanelIRB120::orden(const QString & accion, const QJsonObject & cuerpo)
{
  if (ros_ == nullptr || !conectado_) {
    return;
  }
  Pendiente espera{ros_->enviar(accion, cuerpo), accion, QElapsedTimer()};
  espera.reloj.start();
  pendientes_.insert(campoOrden(accion), espera);
  if (accion == QStringLiteral("planificar")) {
    planSolicitado_ = espera.id;
  }
  if (accion.startsWith(QStringLiteral("ruta_")) || accion == QStringLiteral("cancelar")) {
    ruta_->mostrarErrorOrden({});
  }
  error_->hide();
  actualizarVelocidad();
  habilitar();
}

bool PanelIRB120::pendiente(const QString & campo) const
{
  return pendientes_.contains(campo);
}

void PanelIRB120::actualizarPendientes(const QJsonObject & estado)
{
  const auto respuesta = estado.value("respuesta").toObject();
  const bool procesando = estado.value("orden_en_curso").isObject();
  const int id = respuesta.value("id").toInt(-1);
  const QString accion = respuesta.value("accion").toString();
  auto it = pendientes_.begin();
  while (it != pendientes_.end()) {
    const bool confirmado = it->id == id && accion == it->accion && ros_->esPropio(respuesta);
    if (!confirmado && procesando) {
      it->reloj.restart();
      ++it;
      continue;
    }
    const bool caduco = it->reloj.hasExpired(4000);
    if (!confirmado && !caduco) {
      ++it;
      continue;
    }
    if (!confirmado || !respuesta.value("ok").toBool()) {
      const auto mensaje = confirmado ? respuesta.value("error").toString() :
        QStringLiteral("Sin confirmación de «%1».").arg(it->accion);
      error_->setText(mensaje);
      error_->show();
      if (it->accion.startsWith(QStringLiteral("ruta_")) || it->accion == QStringLiteral("cancelar")) {
        ruta_->mostrarErrorOrden(mensaje);
      }
      if (it->id == planSolicitado_) {
        planSolicitado_ = -1;
      }
    }
    it = pendientes_.erase(it);
  }
}

void PanelIRB120::actualizarVelocidad()
{
  const int remoto = ultimo_.value("velocidad_pct").toInt(-1);
  const int maximo = std::clamp(ultimo_.value("velocidad_max_pct").toInt(8), 1, 100);
  const bool disponible = remoto >= 1 && remoto <= maximo;
  const bool espera = pendiente(QStringLiteral("velocidad"));
  if (velocidad_->isSliderDown()) {
    return;
  }
  {
    const QSignalBlocker bloqueo(velocidad_);
    if (velocidad_->maximum() != maximo) {
      velocidad_->setMaximum(maximo);
      velocidad_->setTickInterval(maximo <= 10 ? 1 : 10);
      velocidad_->setPageStep(maximo <= 10 ? 1 : 5);
    }
    if (!espera && disponible) velocidad_->setValue(remoto);
  }
  velocidadLectura_->setText(espera ? QStringLiteral("%1 % · pendiente").arg(velocidad_->value()) :
    disponible ? QStringLiteral("%1 %").arg(remoto) : QStringLiteral("—"));
}

bool PanelIRB120::medicionReciente() const
{
  const double edad = ultimo_.value("edad_s").toDouble(-1.0);
  return conectado_ && edad >= 0 && edad + ultimoEstado_.elapsed() / 1000.0 <= 3.0 &&
         ejes_->medido().size() == 6;
}

bool PanelIRB120::celdaPermiteEnvio() const
{
  return ultimo_.value("simulado").toBool() ||
         ultimo_.value("celda").toObject().value("configurada").toBool();
}

bool PanelIRB120::puedePlanificar() const
{
  const int velocidad = ultimo_.value("velocidad_pct").toInt();
  return medicionReciente() && objetivoSincronizado() && velocidad >= 1 && velocidad <= velocidad_->maximum() &&
         !velocidad_->isSliderDown() && !ultimo_.value("ocupado").toBool() &&
         !ultimo_.value("plan_calculando").toBool() && !pendiente(QStringLiteral("velocidad")) &&
         !pendiente(QStringLiteral("movimiento")) && !pendiente(QStringLiteral("planificar")) &&
         !pendiente(QStringLiteral("herramienta")) && !pendiente(QStringLiteral("ruta"));
}

bool PanelIRB120::planVigente() const
{
  if (!puedePlanificar() || !envioHabilitado() || !ros_ || planSolicitado_ < 0)
  {
    return false;
  }
  const auto plan = ultimo_.value("plan").toObject();
  const auto inicio = seis(plan.value("q0_deg"));
  const auto destino = seis(plan.value("qf_deg"));
  const auto punto = ultimo_.value("herramienta").toString();
  return (punto == QStringLiteral("brida") || punto == QStringLiteral("tcp")) &&
         plan.value("herramienta").toString() == punto &&
         plan.value("id").toInt(-1) == planSolicitado_ &&
         plan.value("cliente").toString() == ros_->cliente() &&
         inicio.size() == 6 && destino.size() == 6 &&
         plan.value("velocidad_pct") == ultimo_.value("velocidad_pct") &&
         plan.value("bloqueo_celda").isString() && plan.value("bloqueo_celda").toString().isEmpty() &&
         cambioMaximo(inicio, ejes_->medido()) <= 0.02 &&
         cambioMaximo(destino, seis(ultimo_.value("objetivo"))) <= 0.02;
}

void PanelIRB120::planificar(double rampa, int muestras, bool pinza)
{
  if (puedePlanificar()) {
    orden(QStringLiteral("planificar"), {
      {QStringLiteral("q"), ultimo_.value("objetivo")}, {QStringLiteral("rampa_s"), rampa},
      {QStringLiteral("muestras"), muestras}, {QStringLiteral("pinza"), pinza}});
  }
}

void PanelIRB120::confirmarPlan()
{
  if (!planVigente()) {
    return;
  }
  const auto plan = ultimo_.value("plan").toObject();
  const int id = plan.value("id").toInt();
  const auto inicio = seis(plan.value("q0_deg"));
  const auto destino = seis(plan.value("qf_deg"));
  QString detalle = QStringLiteral("Velocidad global %1 %. Confirma el destino de cada eje.\n\n")
    .arg(plan.value("velocidad_pct").toInt());
  for (int i = 0; i < 6; ++i) {
    detalle += QStringLiteral("J%1   %2° → %3°\n").arg(i + 1)
      .arg(inicio[i], 0, 'f', 2).arg(destino[i], 0, 'f', 2);
  }
  const auto eleccion = QMessageBox::question(this, QStringLiteral("Ejecutar trayectoria"), detalle,
      QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel);
  if (eleccion == QMessageBox::Yes && planVigente() &&
    ultimo_.value("plan").toObject().value("id").toInt() == id)
  {
    orden(QStringLiteral("ejecutar_plan"), {{QStringLiteral("calculo"), id}});
  }
}

bool PanelIRB120::rutaEditable() const
{
  if (!conectado_ || ultimo_.value("ocupado").toBool() || pendiente(QStringLiteral("ruta")) ||
    pendiente(QStringLiteral("movimiento")) || pendiente(QStringLiteral("objetivo")))
  {
    return false;
  }
  const auto ruta = ultimo_.value("ruta").toObject();
  const auto fase = ruta.value("estado").toString();
  return ruta.value("revision").isDouble() &&
         fase != QStringLiteral("validando") && fase != QStringLiteral("ejecutando");
}

bool PanelIRB120::rutaEjecutable() const
{
  const auto ruta = ultimo_.value("ruta").toObject();
  const int velocidad = ultimo_.value("velocidad_pct").toInt();
  return rutaEditable() && ruta.value("puntos").toArray().size() >= 2 && medicionReciente() &&
         celdaPermiteEnvio() && ultimo_.value("listo").toBool() &&
         !ultimo_.value("seguimiento").toBool() && !velocidad_->isSliderDown() &&
         velocidad >= 1 && velocidad <= velocidad_->maximum() &&
         !pendiente(QStringLiteral("velocidad")) && !pendiente(QStringLiteral("paso")) &&
         !pendiente(QStringLiteral("herramienta")) && !pendiente(QStringLiteral("seguimiento")) &&
         !pendiente(QStringLiteral("planificar"));
}

void PanelIRB120::confirmarRuta()
{
  if (!rutaEjecutable()) {
    return;
  }
  const auto ruta = ultimo_.value("ruta").toObject();
  const auto revision = ruta.value("revision");
  const auto puntos = ruta.value("puntos").toArray();
  const auto medido = ejes_->medido();
  const auto postura = ultimo_.value("medido");
  const auto paso = ultimo_.value("paso");
  const auto herramienta = ultimo_.value("herramienta");
  const auto velocidad = ultimo_.value("velocidad_pct");
  const bool simulado = ultimo_.value("simulado").toBool();
  const auto detalle = QStringLiteral(
      "Se validará el recorrido desde la postura actual y se recorrerán %1 puntos en orden "
      "a una velocidad global de %2 %.\n\n")
    .arg(puntos.size()).arg(velocidad.toInt()) +
    (simulado ? QStringLiteral("El gemelo interpolará las posturas guardadas.") :
      QStringLiteral("El IRC5 se detendrá al completar cada tramo. Cancelar evita los tramos pendientes."));
  const auto titulo = simulado ? QStringLiteral("Simular ruta") : QStringLiteral("Ejecutar ruta en el robot");
  QMessageBox caja(QMessageBox::Question, titulo, detalle, QMessageBox::Cancel, this);
  auto * ejecutar = caja.addButton(simulado ? QStringLiteral("Simular") : QStringLiteral("Ejecutar"),
      QMessageBox::AcceptRole);
  caja.setDefaultButton(QMessageBox::Cancel);
  caja.exec();
  if (caja.clickedButton() == ejecutar && rutaEjecutable() &&
    ultimo_.value("ruta").toObject().value("revision") == revision &&
    ultimo_.value("ruta").toObject().value("puntos").toArray() == puntos &&
    ultimo_.value("simulado").toBool() == simulado && ultimo_.value("velocidad_pct") == velocidad &&
    ultimo_.value("paso") == paso && ultimo_.value("herramienta") == herramienta &&
    cambioMaximo(medido, ejes_->medido()) <= 0.02)
  {
    orden(QStringLiteral("ruta_ejecutar"), {{QStringLiteral("revision"), revision},
      {QStringLiteral("medido"), postura}, {QStringLiteral("velocidad_pct"), velocidad},
      {QStringLiteral("paso"), paso}});
  }
}

void PanelIRB120::recibir(const QJsonObject & e)
{
  ultimoEstado_.start();
  conectado_ = true;
  ultimo_ = e;
  actualizarPendientes(e);
  estado_->actualizar(e);
  ejes_->actualizar(e, pendiente(QStringLiteral("objetivo")));
  trayectoria_->actualizar(e);
  ruta_->actualizar(e);
  const auto punto = e.value("herramienta").toString();
  puntoFk_->setText(punto == QStringLiteral("brida") ? QStringLiteral("Brida (tool0)") :
    punto == QStringLiteral("tcp") ? QStringLiteral("TCP de referencia · 150 mm") :
    QStringLiteral("—"));
  tcpMedido_->setText(textoPose(e, "pose_medida"));
  tcpObjetivo_->setText(!ejes_->objetivoDisponible() ? QStringLiteral("—") :
    objetivoSincronizado() ? textoPose(e, "pose_objetivo") :
    QStringLiteral("Calculando…"));
  auto estadoPose = e;
  const auto ik = e.value("ik").toObject();
  if ((ros_ && !ros_->esPropio(ik)) || pendiente(QStringLiteral("herramienta"))) {
    estadoPose.remove("ik");
  }
  if (pendiente(QStringLiteral("herramienta"))) {
    estadoPose.remove("herramienta");
    estadoPose.remove("pose_medida");
    estadoPose.remove("pose_objetivo");
  }
  pose_->actualizar(estadoPose);
  verificacion_->actualizar(e);
  const auto verificacion = e.value("verificacion").toObject();
  const auto controlador = verificacion.value("controlador").toObject();
  const auto llegada = verificacion.value("robot").toObject();
  const QString fuente = controlador.value("fuente").toString();
  errorFk_->setText(controlador.value("valida").toBool() ?
    textoError(controlador) + (e.value("simulado").toBool() ? QStringLiteral(" (simulado)") : QString()) :
    QStringLiteral("Sin lectura válida"));
  errorFk_->setToolTip(fuente);
  const bool usaBrida = verificacion.value("herramienta").toString() == QStringLiteral("brida");
  errorLlegadaTitulo_->setText(usaBrida ? QStringLiteral("Brida objetivo ↔ medida") :
    QStringLiteral("TCP objetivo ↔ medido"));
  // El backend también descarta como postura actual las medidas de más de 3 s.
  const double edad = e.value("edad_s").toDouble(-1.0);
  const bool reciente = edad >= 0.0 && edad <= 3.0;
  errorLlegada_->setText(!reciente ? QStringLiteral("Sin lectura reciente") :
    objetivoSincronizado() ? textoError(llegada) : QStringLiteral("Calculando…"));
  aplicarEstilo(errorFk_, controlador.value("valida").toBool() && !controlador.value("ok").toBool() ?
    QStringLiteral("color:#9b271b; font-weight:bold;") : QString());
  aplicarEstilo(errorLlegada_, reciente && objetivoSincronizado() && !llegada.isEmpty() &&
    !llegada.value("ok").toBool() ? QStringLiteral("color:#9b271b; font-weight:bold;") : QString());
  actualizarVelocidad();
  if (!pendiente(QStringLiteral("seguimiento"))) {
    seguimiento_->setChecked(e.value("seguimiento").toBool());
  }
  const bool ocupado = e.value("ocupado").toBool();
  if (estabaOcupado_ && !ocupado) {
    verificacion_->resaltarLlegada();
  }
  estabaOcupado_ = ocupado;
  const int pasoMax = static_cast<int>(std::lround(e.value("paso_max").toDouble(40)));
  for (int i = paso_->count() - 1; i >= 0; --i) {
    if (paso_->itemData(i).toInt() > pasoMax && paso_->count() > 1) {
      paso_->removeItem(i);
    }
  }
  const int paso = static_cast<int>(std::lround(e.value("paso").toDouble(5)));
  const int indice = paso_->findData(paso);
  if (indice >= 0 && !paso_->view()->isVisible() && !pendiente(QStringLiteral("paso"))) {
    paso_->setCurrentIndex(indice);
  }
  const auto ordenActiva = e.value("orden_en_curso").toObject();
  const auto progreso = e.value("progreso").toString();
  progreso_->setText(progreso.isEmpty() && !ordenActiva.isEmpty() ?
    QStringLiteral("Procesando «%1»…").arg(ordenActiva.value("accion").toString()) : progreso);
  progreso_->setVisible(!progreso_->text().isEmpty());
  QStringList lineas;
  for (const auto & linea : e.value("registro").toArray()) {
    lineas << linea.toString();
  }
  const QString texto = lineas.join('\n');
  if (registro_->toPlainText() != texto) {
    registro_->setPlainText(texto);
    registro_->verticalScrollBar()->setValue(registro_->verticalScrollBar()->maximum());
  }
  habilitar();
}

void PanelIRB120::vigilar()
{
  if (conectado_ && ultimoEstado_.isValid() && ultimoEstado_.elapsed() > 2000) {
    conectado_ = false;
    pendientes_.clear();
    planSolicitado_ = -1;
    trayectoria_->actualizar({});
    ruta_->actualizar({});
    ruta_->mostrarErrorOrden({});
    pose_->actualizar({});
    estado_->sinConexion();
    ejes_->sinConexion();
    verificacion_->sinConexion();
    puntoFk_->setText(QStringLiteral("—"));
    tcpMedido_->setText(QStringLiteral("—"));
    tcpObjetivo_->setText(QStringLiteral("—"));
    errorFk_->setText(QStringLiteral("Sin lectura"));
    errorLlegada_->setText(QStringLiteral("Sin lectura"));
    velocidadLectura_->setText(QStringLiteral("—"));
    seguimiento_->setChecked(false);
    progreso_->hide();
  } else if (conectado_ && !medicionReciente()) {
    ejes_->setMedidaReciente(false);
    errorLlegada_->setText(QStringLiteral("Sin lectura reciente"));
    aplicarEstilo(errorLlegada_, QString());
  }
  habilitar();
}

bool PanelIRB120::objetivoSincronizado() const
{
  const auto objetivoRemoto = seis(ultimo_.value("objetivo"));
  return !pendiente(QStringLiteral("objetivo")) && !ejes_->usuarioEditando() &&
         ejes_->objetivoDisponible() && !objetivoRemoto.isEmpty() &&
         cambioMaximo(ejes_->objetivo(), objetivoRemoto) <= 0.00500001;
}

bool PanelIRB120::envioHabilitado() const
{
  return medicionReciente() && celdaPermiteEnvio() && ultimo_.value("listo").toBool() &&
         !ultimo_.value("ocupado").toBool() && !velocidad_->isSliderDown() &&
         ultimo_.value("velocidad_pct").toInt() >= 1 &&
         ultimo_.value("velocidad_pct").toInt() <= velocidad_->maximum() &&
         !pendiente(QStringLiteral("velocidad")) && !pendiente(QStringLiteral("paso")) &&
         !pendiente(QStringLiteral("herramienta")) && !pendiente(QStringLiteral("movimiento")) &&
         !pendiente(QStringLiteral("ruta")) &&
         objetivoSincronizado() && verificacion_->envioPermitido();
}

bool PanelIRB120::ramaLista() const
{
  const auto rama = pose_->ramaSeleccionada();
  return envioHabilitado() && !rama.isEmpty() && rama == seis(ultimo_.value("objetivo")) &&
         ultimo_.value("verificacion").toObject().value("origen").toString() == QStringLiteral("ik");
}

void PanelIRB120::habilitar()
{
  const bool ocupado = ultimo_.value("ocupado").toBool();
  const QVector<double> medido = ejes_->medido();
  const bool hayCambio = !medido.isEmpty() && cambioMaximo(ejes_->objetivo(), medido) >= 0.02;
  ejes_->setBloqueado(!conectado_ || ocupado);
  pose_->setBloqueado(!conectado_ || ocupado || pendiente(QStringLiteral("herramienta")));
  trayectoria_->habilitar(puedePlanificar(), planVigente());
  const auto faseRuta = ultimo_.value("ruta").toObject().value("estado").toString();
  const bool rutaActiva = faseRuta == QStringLiteral("validando") || faseRuta == QStringLiteral("ejecutando");
  const bool editarRuta = rutaEditable();
  const auto verificacion = ultimo_.value("verificacion").toObject();
  const bool guardarObjetivo = editarRuta && objetivoSincronizado() &&
    !pendiente(QStringLiteral("herramienta")) && verificacion.value("alcanzable").toBool() &&
    (!celdaPermiteEnvio() || verificacion_->envioPermitido());
  ruta_->habilitar(editarRuta, editarRuta && medicionReciente(), guardarObjetivo, rutaEjecutable(),
    conectado_ && rutaActiva && !pendiente(QStringLiteral("cancelar")));
  velocidad_->setEnabled(conectado_ && !ocupado && ultimo_.value("velocidad_editable").toBool());
  seguimiento_->setEnabled(conectado_ && ultimo_.value("seguimiento").isBool() &&
    !pendiente(QStringLiteral("seguimiento")) &&
    (ultimo_.value("seguimiento").toBool() || (medicionReciente() && celdaPermiteEnvio() &&
    !ocupado && !pendiente(QStringLiteral("velocidad")) && !velocidad_->isSliderDown() &&
    ultimo_.value("listo").toBool())));
  const bool permitido = verificacion_->envioPermitido();
  const bool puedeEnviar = envioHabilitado();
  pose_->setEnvioRama(hayCambio && ramaLista());
  enviar_->setEnabled(puedeEnviar && hayCambio);
  ejes_->habilitarEnvioEjes(puedeEnviar);
  enviar_->setToolTip(!conectado_ ? QStringLiteral("Sin conexión con irb120_panel_rws") :
    ocupado ? QStringLiteral("Hay un envío en curso") :
    !ultimo_.value("listo").toBool() ? QStringLiteral("El robot no está listo (ver FALTA)") :
    !medicionReciente() ? QStringLiteral("Hace falta una postura medida reciente") :
    pendiente(QStringLiteral("velocidad")) || velocidad_->isSliderDown() ?
      QStringLiteral("Esperando la confirmación de velocidad") :
    !objetivoSincronizado() ? QStringLiteral("Esperando la verificación de este objetivo") :
    !permitido ? QStringLiteral("Envío bloqueado: %1").arg(verificacion_->motivo()) :
    !hayCambio ? QStringLiteral("El objetivo coincide con la postura actual") : QString());
  sincronizar_->setEnabled(medicionReciente() && !ocupado);
  cancelar_->setEnabled(conectado_ && ocupado && !pendiente(QStringLiteral("cancelar")));
  terminar_->setEnabled(conectado_ && !ocupado);
  paso_->setEnabled(conectado_ && !ocupado);
  posCero_->setEnabled(conectado_ && !ocupado);
  posReposo_->setEnabled(conectado_ && !ocupado);
  const QJsonObject posiciones = ultimo_.value("posiciones").toObject();
  const auto angulos = [&posiciones](const QString & clave, const QString & defecto) {
      const QJsonArray a = posiciones.value(clave).toArray();
      if (a.size() != 6) {
        return defecto;
      }
      QStringList v;
      for (const auto & x : a) {
        v << QString::number(x.toDouble(), 'f', 1);
      }
      return QStringLiteral("J1..J6 = ") + v.join(QStringLiteral(", ")) + QStringLiteral("°");
    };
  posCero_->setToolTip(QStringLiteral("Objetivo en vista previa (no envía): ") +
    angulos(QStringLiteral("cero"), QStringLiteral("todos los ejes 0°")));
  posReposo_->setToolTip(QStringLiteral("Objetivo en vista previa (no envía): ") +
    angulos(QStringLiteral("reposo"), QStringLiteral("J5 30°, resto 0°")));
}

void PanelIRB120::confirmarEnvio(bool desdeRama)
{
  const QVector<double> medido = ejes_->medido();
  const QVector<double> objetivo = seis(ultimo_.value("objetivo"));
  if (!envioHabilitado() || (desdeRama && !ramaLista()) || medido.size() != 6 || objetivo.size() != 6) {
    return;
  }
  const auto calculo = ultimo_.value("ik").toObject().value("id");
  const int rama = pose_->numeroRama();
  const double paso = ultimo_.value("paso_objetivo").toDouble(ultimo_.value("paso").toDouble(5));
  const int velocidad = ultimo_.value("velocidad_pct").toInt();
  const double mayor = cambioMaximo(objetivo, medido);
  const int ordenes = std::max(1, static_cast<int>(std::ceil((mayor - 0.05) / paso)));
  QString tabla = QStringLiteral("<table cellspacing='4'><tr><th></th><th>Medido</th><th></th>"
      "<th>Objetivo</th><th>Cambio</th></tr>");
  for (int i = 0; i < 6; ++i) {
    const double cambio = objetivo[i] - medido[i];
    tabla += QString::asprintf("<tr><td><b>J%d</b></td><td align='right'>%.2f°</td><td>→</td>"
        "<td align='right'>%.2f°</td><td align='right'>%s</td></tr>", i + 1, medido[i], objetivo[i],
        std::abs(cambio) < 0.005 ? "" : QString::asprintf("%+.2f°", cambio).toUtf8().constData());
  }
  tabla += QStringLiteral("</table><p>Cambio mayor: %1°. Se enviará en %2 orden(es) de como máximo %3° "
      "por eje. Valores en grados.</p>").arg(mayor, 0, 'f', 2).arg(ordenes).arg(paso);
  tabla += verificacion_->resumenHtml();
  const auto titulo = desdeRama ? QStringLiteral("¿Enviar al robot la rama %1?").arg(rama) :
    QStringLiteral("¿Enviar este objetivo al robot?");
  QMessageBox caja(QMessageBox::Question, titulo, tabla, QMessageBox::Cancel, this);
  caja.setTextFormat(Qt::RichText);
  QPushButton * si = caja.addButton(QStringLiteral("Enviar"), QMessageBox::AcceptRole);
  caja.setDefaultButton(QMessageBox::Cancel);
  caja.exec();
  if (caja.clickedButton() == si && envioHabilitado() &&
    (!desdeRama || (ramaLista() && pose_->numeroRama() == rama &&
    ultimo_.value("ik").toObject().value("id") == calculo)) &&
    seis(ultimo_.value("objetivo")) == objetivo && ejes_->medido().size() == 6 &&
    ultimo_.value("paso_objetivo").toDouble(ultimo_.value("paso").toDouble(5)) == paso &&
    ultimo_.value("velocidad_pct").toInt() == velocidad &&
    cambioMaximo(medido, ejes_->medido()) <= 0.02)
  {
    orden(QStringLiteral("enviar"), {{QStringLiteral("q"), arreglo(objetivo)}});
  }
}

void PanelIRB120::confirmarEje(int eje)
{
  const auto medido = ejes_->medido();
  const auto objetivo = ejes_->objetivo();
  if (!envioHabilitado() || medido.size() != 6 || eje < 1 || eje > 6) {
    return;
  }
  const double valor = objetivo[eje - 1];
  const auto respuesta = QMessageBox::question(this, QStringLiteral("Enviar solo J%1").arg(eje),
      QStringLiteral("J%1: %2° → %3°. El controlador volverá a leer las otras cinco articulaciones "
      "antes de enviar la orden.").arg(eje).arg(medido[eje - 1], 0, 'f', 2).arg(valor, 0, 'f', 2),
      QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel);
  if (respuesta == QMessageBox::Yes && envioHabilitado() && ejes_->objetivo()[eje - 1] == valor &&
    cambioMaximo(medido, ejes_->medido()) <= 0.02) {
    orden(QStringLiteral("enviar_eje"), {{QStringLiteral("eje"), eje}, {QStringLiteral("valor"), valor}});
  }
}

void PanelIRB120::confirmarTerminar()
{
  const auto respuesta = QMessageBox::question(this, QStringLiteral("Terminar ServidorPC"),
      QStringLiteral("¿Terminar ServidorPC en el robot? Después habrá que arrancarlo de nuevo "
      "en el FlexPendant."), QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
  if (respuesta == QMessageBox::Yes) {
    orden(QStringLiteral("terminar"));
  }
}

}  // namespace irb120_rviz_panel

PLUGINLIB_EXPORT_CLASS(irb120_rviz_panel::PanelIRB120, rviz_common::Panel)
