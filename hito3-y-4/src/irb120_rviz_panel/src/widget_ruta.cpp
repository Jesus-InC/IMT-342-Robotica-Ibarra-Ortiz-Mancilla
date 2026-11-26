#include "widget_ruta.hpp"

#include <QHeaderView>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QSignalBlocker>
#include <QTableWidget>
#include <QVBoxLayout>

#include <algorithm>

#include "json_util.hpp"

namespace irb120_rviz_panel
{
WidgetRuta::WidgetRuta(QWidget * padre)
: QWidget(padre)
{
  auto * layout = new QVBoxLayout(this);
  auto * instruccion = new QLabel(tr(
      "Guarda la postura medida o el objetivo de la vista previa. Selecciona una fila para "
      "reordenarla, previsualizarla o quitarla. La ruta se conserva al cerrar el panel."));
  instruccion->setWordWrap(true);
  layout->addWidget(instruccion);
  modo_ = new QLabel;
  modo_->setWordWrap(true);
  layout->addWidget(modo_);

  auto * captura = new QHBoxLayout;
  medida_ = new QPushButton(tr("Guardar postura medida"));
  objetivo_ = new QPushButton(tr("Guardar objetivo"));
  captura->addWidget(medida_);
  captura->addWidget(objetivo_);
  layout->addLayout(captura);

  tabla_ = new QTableWidget(0, 6);
  tabla_->setHorizontalHeaderLabels({tr("J1 (°)"), tr("J2 (°)"), tr("J3 (°)"),
      tr("J4 (°)"), tr("J5 (°)"), tr("J6 (°)")});
  tabla_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
  tabla_->setSelectionBehavior(QAbstractItemView::SelectRows);
  tabla_->setSelectionMode(QAbstractItemView::SingleSelection);
  tabla_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  tabla_->setMinimumHeight(155);
  layout->addWidget(tabla_, 1);

  auto * edicion = new QHBoxLayout;
  previsualizar_ = new QPushButton(tr("Previsualizar"));
  subir_ = new QPushButton(tr("Subir"));
  bajar_ = new QPushButton(tr("Bajar"));
  quitar_ = new QPushButton(tr("Quitar"));
  limpiar_ = new QPushButton(tr("Vaciar ruta"));
  for (auto * boton : {previsualizar_, subir_, bajar_, quitar_, limpiar_}) {
    edicion->addWidget(boton);
  }
  layout->addLayout(edicion);

  estado_ = new QLabel;
  estado_->setWordWrap(true);
  layout->addWidget(estado_);
  error_ = new QLabel;
  error_->setTextFormat(Qt::PlainText);
  error_->setWordWrap(true);
  error_->setStyleSheet(QStringLiteral("color:#9b271b; font-weight:bold;"));
  layout->addWidget(error_);
  errorOrden_ = new QLabel;
  errorOrden_->setTextFormat(Qt::PlainText);
  errorOrden_->setWordWrap(true);
  errorOrden_->setStyleSheet(error_->styleSheet());
  errorOrden_->hide();
  layout->addWidget(errorOrden_);

  auto * acciones = new QHBoxLayout;
  ejecutar_ = new QPushButton(tr("Ejecutar ruta…"));
  cancelar_ = new QPushButton(tr("Cancelar próximos tramos"));
  cancelar_->setToolTip(tr("Para detener un movimiento físico en curso, usa el Stop del controlador."));
  acciones->addWidget(ejecutar_);
  acciones->addWidget(cancelar_);
  layout->addLayout(acciones);

  connect(medida_, &QPushButton::clicked, this, [this]() {
      emit ordenar(QStringLiteral("ruta_agregar"), {{QStringLiteral("fuente"), QStringLiteral("medida")}});
    });
  connect(objetivo_, &QPushButton::clicked, this, [this]() {
      emit ordenar(QStringLiteral("ruta_agregar"), {{QStringLiteral("fuente"), QStringLiteral("objetivo")}});
    });
  connect(previsualizar_, &QPushButton::clicked, this,
    [this]() {ordenarFila(QStringLiteral("ruta_previsualizar"));});
  connect(quitar_, &QPushButton::clicked, this, [this]() {ordenarFila(QStringLiteral("ruta_quitar"));});
  connect(subir_, &QPushButton::clicked, this, [this]() {ordenarFila(QStringLiteral("ruta_mover"), -1);});
  connect(bajar_, &QPushButton::clicked, this, [this]() {ordenarFila(QStringLiteral("ruta_mover"), 1);});
  connect(limpiar_, &QPushButton::clicked, this, [this]() {emit ordenar(QStringLiteral("ruta_limpiar"), {});});
  connect(ejecutar_, &QPushButton::clicked, this, &WidgetRuta::ejecutar);
  connect(cancelar_, &QPushButton::clicked, this, [this]() {emit ordenar(QStringLiteral("cancelar"), {});});
  connect(tabla_, &QTableWidget::itemSelectionChanged, this, &WidgetRuta::actualizarBotones);
  actualizar({});
  habilitar(false, false, false, false, false);
}

void WidgetRuta::ordenarFila(const QString & accion, int delta)
{
  const int fila = tabla_->currentRow();
  if (!editar_ || fila < 0 || fila >= tabla_->rowCount()) {
    return;
  }
  QJsonObject cuerpo{{QStringLiteral("indice"), fila}};
  if (delta != 0) {
    cuerpo.insert(QStringLiteral("delta"), delta);
  }
  emit ordenar(accion, cuerpo);
}

void WidgetRuta::actualizar(const QJsonObject & estado)
{
  const auto ruta = estado.value("ruta").toObject();
  const auto puntos = ruta.value("puntos").toArray();
  if (puntos != puntos_) {
    const QSignalBlocker bloqueo(tabla_);
    const int previa = tabla_->currentRow();
    puntos_ = puntos;
    tabla_->setRowCount(puntos_.size());
    for (int fila = 0; fila < puntos_.size(); ++fila) {
      const auto q = seis(puntos_.at(fila));
      for (int eje = 0; eje < 6; ++eje) {
        auto * item = new QTableWidgetItem(
          q.size() == 6 ? QString::number(q[eje], 'f', 3) : QStringLiteral("—"));
        item->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
        tabla_->setItem(fila, eje, item);
      }
    }
    if (!puntos_.isEmpty()) {
      tabla_->selectRow(std::clamp(previa, 0, puntos_.size() - 1));
    }
  }

  auto detalle = ruta.isEmpty() ? QString() : estado.value("simulado").toBool() ?
    tr("Simulación · interpola suavemente entre las posturas guardadas.") :
    tr("Robot físico · recorre las posturas en orden y se detiene al completar cada tramo.");
  if (estado.value("seguimiento").toBool()) {
    detalle += tr(" Desactiva «Seguir el puntero 3D» para ejecutar la ruta.");
  }
  if (modo_->text() != detalle) {
    modo_->setText(detalle);
  }
  const auto fase = ruta.value("estado").toString();
  const int indice = ruta.value("indice").toInt(-1);
  QString mensaje = ruta.isEmpty() ? tr("Sin datos de la ruta.") :
    tr("%1 puntos guardados.").arg(puntos_.size());
  if (fase == QStringLiteral("validando")) {
    mensaje = tr("Validando el recorrido completo…");
  } else if (fase == QStringLiteral("ejecutando")) {
    mensaje = indice >= 0 ? tr("Punto %1 de %2").arg(indice + 1).arg(puntos_.size()) :
      tr("Ejecutando ruta…");
  } else if (fase == QStringLiteral("completa")) {
    mensaje = tr("Ruta completada.");
  } else if (fase == QStringLiteral("cancelada")) {
    mensaje = tr("Ruta cancelada.");
  } else if (fase == QStringLiteral("bloqueada")) {
    mensaje = tr("Ruta bloqueada.");
  }
  if (estado_->text() != mensaje) {
    estado_->setText(mensaje);
  }
  const auto error = ruta.value("error").toString();
  error_->setText(error);
  error_->setVisible(!error.isEmpty());
  actualizarBotones();
}

void WidgetRuta::mostrarErrorOrden(const QString & mensaje)
{
  errorOrden_->setText(mensaje);
  errorOrden_->setVisible(!mensaje.isEmpty());
}

void WidgetRuta::habilitar(bool editar, bool guardarMedida, bool guardarObjetivo, bool ejecutar, bool cancelar)
{
  editar_ = editar;
  medida_->setEnabled(guardarMedida);
  objetivo_->setEnabled(guardarObjetivo);
  ejecutar_->setEnabled(ejecutar);
  cancelar_->setEnabled(cancelar);
  actualizarBotones();
}

void WidgetRuta::actualizarBotones()
{
  const int fila = tabla_->currentRow();
  const bool seleccion = editar_ && fila >= 0 && fila < tabla_->rowCount();
  previsualizar_->setEnabled(seleccion);
  quitar_->setEnabled(seleccion);
  subir_->setEnabled(seleccion && fila > 0);
  bajar_->setEnabled(seleccion && fila + 1 < tabla_->rowCount());
  limpiar_->setEnabled(editar_ && tabla_->rowCount() > 0);
}
}  // namespace irb120_rviz_panel
