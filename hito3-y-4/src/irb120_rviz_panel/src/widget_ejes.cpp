#include "widget_ejes.hpp"

#include <QGridLayout>
#include <QJsonArray>
#include <QLineEdit>
#include <QSignalBlocker>

#include <cmath>
#include <limits>

#include "json_util.hpp"

namespace irb120_rviz_panel
{

WidgetEjes::WidgetEjes(QWidget * padre)
: QWidget(padre)
{
  auto * rejilla = new QGridLayout(this);
  rejilla->setContentsMargins(0, 0, 0, 0);
  rejilla->setHorizontalSpacing(6);
  rejilla->setVerticalSpacing(2);
  const QStringList cabecera = {QString(), QStringLiteral("Medido"), QStringLiteral("Objetivo (°)"),
    QString(), QStringLiteral("Δ"), QString()};
  for (int c = 0; c < cabecera.size(); ++c) {
    auto * titulo = new QLabel(cabecera[c]);
    titulo->setStyleSheet(QStringLiteral("color:gray; font-size:small;"));
    rejilla->addWidget(titulo, 0, c);
  }
  for (int i = 0; i < EJES; ++i) {
    auto * nombre = new QLabel(QStringLiteral("<b>J%1</b>").arg(i + 1));
    auto * medido = new QLabel(QStringLiteral("—"));
    medido->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    medido->setMinimumWidth(52);
    auto * casilla = new QDoubleSpinBox;
    casilla->setDecimals(2);
    casilla->setSingleStep(0.5);
    casilla->setSuffix(QStringLiteral("°"));
    casilla->setKeyboardTracking(false);
    casilla->setObjectName(QStringLiteral("angulo_objetivo_%1").arg(i + 1));
    casilla->setAccessibleName(QStringLiteral("Ángulo objetivo J%1 en grados").arg(i + 1));
    casilla->setMinimumWidth(76);
    auto * deslizador = new QSlider(Qt::Horizontal);
    deslizador->setObjectName(QStringLiteral("deslizador_objetivo_%1").arg(i + 1));
    deslizador->setAccessibleName(QStringLiteral("Deslizador J%1 en grados").arg(i + 1));
    deslizador->setSingleStep(10);
    deslizador->setTracking(false);
    deslizador->setPageStep(100);
    deslizador->setMinimumWidth(120);
    auto * cambio = new QLabel;
    cambio->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    cambio->setMinimumWidth(48);
    auto * solo = new QPushButton(QStringLiteral("Solo J%1").arg(i + 1));
    solo->setToolTip(QStringLiteral("Enviar únicamente el ángulo objetivo de J%1").arg(i + 1));
    rejilla->addWidget(nombre, i + 1, 0);
    rejilla->addWidget(medido, i + 1, 1);
    rejilla->addWidget(casilla, i + 1, 2);
    rejilla->addWidget(deslizador, i + 1, 3);
    rejilla->addWidget(cambio, i + 1, 4);
    rejilla->addWidget(solo, i + 1, 5);
    medidos_.append(medido);
    casillas_.append(casilla);
    deslizadores_.append(deslizador);
    cambios_.append(cambio);
    enviar_.append(solo);
    connect(casilla, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
      [this, i](double v) {editado(i, v, false);});
    connect(deslizador, &QSlider::sliderPressed, this, &WidgetEjes::edicionLocal);
    connect(deslizador, &QSlider::sliderMoved, this, [this, i](int v) {
      const QSignalBlocker bloqueo(casillas_[i]);
      casillas_[i]->setValue(v / ESCALA);
      pintarCambios();
    });
    connect(deslizador, &QSlider::sliderReleased, this, &WidgetEjes::edicionLocal);
    auto * entrada = casilla->findChild<QLineEdit *>();
    connect(entrada, &QLineEdit::textEdited, this, [this, i]() {
      textoEditado_.setBit(i);
      emit edicionLocal();
    });
    connect(casilla, &QDoubleSpinBox::editingFinished, this, [this, i]() {
      textoEditado_.clearBit(i);
      emit edicionLocal();
    });
    connect(deslizador, &QSlider::valueChanged, this,
      [this, i](int v) {editado(i, v / ESCALA, true);});
    connect(solo, &QPushButton::clicked, this, [this, i]() {emit enviarEje(i + 1);});
  }
  rejilla->setColumnStretch(3, 1);
  rebote_.setSingleShot(true);
  rebote_.setInterval(150);
  connect(&rebote_, &QTimer::timeout, this, [this]() {emit objetivoEditado(objetivo());});
}

void WidgetEjes::editado(int eje, double valor, bool desdeDeslizador)
{
  if (desdeDeslizador) {
    const QSignalBlocker bloqueo(casillas_[eje]);
    casillas_[eje]->setValue(valor);
  } else {
    const QSignalBlocker bloqueo(deslizadores_[eje]);
    deslizadores_[eje]->setValue(static_cast<int>(std::lround(valor * ESCALA)));
  }
  pintarCambios();
  rebote_.start();
  emit edicionLocal();
}

bool WidgetEjes::usuarioEditando() const
{
  if (rebote_.isActive()) {
    return true;
  }
  if (textoEditado_.count(true) > 0) {
    return true;
  }
  for (const auto * deslizador : deslizadores_) {
    if (deslizador->isSliderDown()) {
      return true;
    }
  }
  return false;
}

QVector<double> WidgetEjes::objetivo() const
{
  QVector<double> valores;
  for (const auto * casilla : casillas_) {
    valores.append(casilla->value());
  }
  return valores;
}

void WidgetEjes::ponerObjetivo(const QVector<double> & valores)
{
  if (!limitesPuestos_ || valores.size() != EJES) {
    return;
  }
  for (int i = 0; i < EJES; ++i) {
    const QSignalBlocker b1(casillas_[i]);
    const QSignalBlocker b2(deslizadores_[i]);
    casillas_[i]->setValue(valores[i]);
    deslizadores_[i]->setValue(static_cast<int>(std::lround(casillas_[i]->value() * ESCALA)));
  }
  objetivoPuesto_ = true;
  pintarCambios();
}

void WidgetEjes::actualizarLimites(const QJsonArray & limites)
{
  limitesPuestos_ = limites.size() == EJES;
  if (!limitesPuestos_) {
    return;
  }
  QVector<QPair<int, int>> rangos;
  for (const auto & limite : limites) {
    const QJsonArray par = limite.toArray();
    if (par.size() != 2 || !par[0].isDouble() || !par[1].isDouble()) {
      limitesPuestos_ = false;
      return;
    }
    const double minimo = std::ceil(par[0].toDouble() * ESCALA - 1e-8);
    const double maximo = std::floor(par[1].toDouble() * ESCALA + 1e-8);
    if (!std::isfinite(minimo) || !std::isfinite(maximo) || minimo > maximo ||
      minimo < std::numeric_limits<int>::min() || maximo > std::numeric_limits<int>::max())
    {
      limitesPuestos_ = false;
      return;
    }
    rangos.append({static_cast<int>(minimo), static_cast<int>(maximo)});
  }
  for (int i = 0; i < EJES; ++i) {
    const auto [minimo, maximo] = rangos[i];
    if (deslizadores_[i]->minimum() == minimo && deslizadores_[i]->maximum() == maximo &&
      casillas_[i]->minimum() == minimo / ESCALA && casillas_[i]->maximum() == maximo / ESCALA)
    {
      continue;
    }
    const QSignalBlocker b1(casillas_[i]);
    const QSignalBlocker b2(deslizadores_[i]);
    casillas_[i]->setRange(minimo / ESCALA, maximo / ESCALA);
    const QString intervalo = QStringLiteral("J%1: %2° … %3°").arg(i + 1).arg(minimo / ESCALA).arg(maximo / ESCALA);
    casillas_[i]->setToolTip(intervalo);
    deslizadores_[i]->setToolTip(intervalo);
    deslizadores_[i]->setRange(minimo, maximo);
    deslizadores_[i]->setValue(static_cast<int>(std::lround(casillas_[i]->value() * ESCALA)));
  }
}

void WidgetEjes::actualizar(const QJsonObject & estado, bool objetivoPendiente)
{
  actualizarLimites(estado.value("limites").toArray());
  medido_ = seis(estado.value("medido"));
  const double edad = estado.value("edad_s").toDouble(-1);
  setMedidaReciente(edad >= 0 && edad <= 3 && !medido_.isEmpty());
  // El objetivo también cambia desde los marcadores 3D o la cinemática inversa.
  const QVector<double> remoto = seis(estado.value("objetivo"));
  if (!objetivoPendiente && !usuarioEditando() && !remoto.isEmpty() &&
    (!objetivoPuesto_ || cambioMaximo(remoto, objetivo()) > 0.00500001))
  {
    ponerObjetivo(remoto);
  }
  if (remoto.isEmpty() && !objetivoPendiente && !usuarioEditando()) {
    objetivoPuesto_ = false;
  }
  pintarCambios();
}

void WidgetEjes::setMedidaReciente(bool reciente)
{
  medidaReciente_ = reciente;
  for (int i = 0; i < EJES; ++i) {
    const bool antigua = !medido_.isEmpty() && !reciente;
    medidos_[i]->setText(medido_.isEmpty() ? QStringLiteral("—") :
      QString::number(medido_[i], 'f', 3) + QStringLiteral("°"));
    aplicarEstilo(medidos_[i], antigua ? QStringLiteral("color:#76685f; font-style:italic;") : QString());
    medidos_[i]->setToolTip(antigua ? QStringLiteral("Última lectura disponible, hace más de 3 s") : QString());
  }
  pintarCambios();
}

void WidgetEjes::pintarCambios()
{
  for (int i = 0; i < EJES; ++i) {
    if (!medidaReciente_) {
      cambios_[i]->setText(QString());
      continue;
    }
    const double cambio = casillas_[i]->value() - medido_[i];
    const bool hay = std::abs(cambio) >= 0.005;
    cambios_[i]->setText(hay ? QString::asprintf("%+.2f°", cambio) : QString());
    aplicarEstilo(cambios_[i], hay ? QStringLiteral("color:#c2410c; font-weight:bold;") : QString());
  }
}

void WidgetEjes::setBloqueado(bool bloqueado)
{
  const bool editable = !bloqueado && limitesPuestos_ && objetivoPuesto_;
  for (int i = 0; i < EJES; ++i) {
    casillas_[i]->setEnabled(editable);
    deslizadores_[i]->setEnabled(editable);
  }
}

void WidgetEjes::habilitarEnvioEjes(bool habilitado)
{
  for (int i = 0; i < EJES; ++i) {
    enviar_[i]->setEnabled(habilitado && limitesPuestos_ && objetivoPuesto_ && medidaReciente_ &&
      std::abs(medido_[i] - casillas_[i]->value()) >= 0.02);
  }
}

void WidgetEjes::cancelarEdicion()
{
  rebote_.stop();
  textoEditado_.fill(false);
}

void WidgetEjes::sinConexion()
{
  cancelarEdicion();
  objetivoPuesto_ = false;
  actualizar(QJsonObject());
}

}  // namespace irb120_rviz_panel
