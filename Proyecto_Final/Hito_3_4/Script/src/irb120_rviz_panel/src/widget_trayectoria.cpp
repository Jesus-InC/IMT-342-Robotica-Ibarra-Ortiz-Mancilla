#include "widget_trayectoria.hpp"

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QLabel>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QSpinBox>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>

namespace irb120_rviz_panel
{
class GraficaTrayectoria : public QWidget
{
public:
  explicit GraficaTrayectoria(QWidget * padre) : QWidget(padre) {setMinimumHeight(220);}
  void cambiarPlan(const QJsonObject & p) {plan_ = p; update();}
  void cambiarVariable(int v) {variable_ = v; update();}
protected:
  void paintEvent(QPaintEvent *) override
  {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(), palette().base());
    const QRectF area(65, 16, std::max(1, width() - 82), std::max(1, height() - 62));
    p.setPen(palette().text().color());
    if (plan_.isEmpty()) {
      p.drawText(rect(), Qt::AlignCenter, tr("Calcule una trayectoria para ver la simulación."));
      return;
    }
    const char * claves[] = {"q_deg", "dq_deg_s", "ddq_deg_s2", "torque_nm", "torque_1r_j2_nm", "sigma_min"};
    const QString unidades[] = {tr("°"), tr("°/s"), tr("°/s²"), tr("N·m"), tr("N·m"), tr("escala mixta")};
    const QJsonArray tiempos = plan_.value("t_s").toArray();
    const QJsonArray datos = plan_.value(claves[variable_]).toArray();
    const int n = std::min(tiempos.size(), datos.size());
    const int series = variable_ < 4 ? 6 : 1;
    double ymin = 0, ymax = 0, tmax = 0;
    bool hay = false;
    for (int i = 0; i < n; ++i) {
      tmax = std::max(tmax, tiempos[i].toDouble());
      const QJsonArray fila = datos[i].toArray();
      for (int j = 0; j < series; ++j) {
        const QJsonValue valor = series == 1 && variable_ >= 4 ? datos[i] : (j < fila.size() ? fila.at(j) : QJsonValue());
        if (!valor.isDouble() || !std::isfinite(valor.toDouble())) continue;
        const double v = valor.toDouble();
        if (!hay) {ymin = ymax = v; hay = true;} else {ymin = std::min(ymin, v); ymax = std::max(ymax, v);}
      }
    }
    if (!hay) {p.drawText(rect(), Qt::AlignCenter, tr("No hay datos para esta variable.")); return;}
    if (std::abs(ymax - ymin) < 1e-12) {ymin -= 1; ymax += 1;}
    else {const double margen = (ymax - ymin) * .05; ymin -= margen; ymax += margen;}
    p.setPen(QPen(palette().mid().color(), 1));
    p.drawRect(area);
    for (int k = 0; k <= 4; ++k) {
      const double y = area.bottom() - area.height() * k / 4.;
      p.drawLine(QPointF(area.left(), y), QPointF(area.right(), y));
      p.setPen(palette().text().color());
      p.drawText(QRectF(0, y - 9, 59, 18), Qt::AlignRight | Qt::AlignVCenter, QString::number(ymin + (ymax - ymin) * k / 4., 'g', 4));
      p.setPen(QPen(palette().mid().color(), 1));
    }
    const QColor colores[] = {QColor("#e05252"), QColor("#3688d4"), QColor("#35a166"), QColor("#bd70cc"), QColor("#db922e"), QColor("#2ba4aa")};
    p.save(); p.setClipRect(area.adjusted(-1, -1, 1, 1));
    for (int j = 0; j < series; ++j) {
      QPainterPath camino; bool iniciado = false;
      for (int i = 0; i < n; ++i) {
        const QJsonValue v = variable_ >= 4 ? datos[i] : (j < datos[i].toArray().size() ? datos[i].toArray().at(j) : QJsonValue());
        if (!v.isDouble() || !tiempos[i].isDouble() || !std::isfinite(v.toDouble())) {iniciado = false; continue;}
        const double x = area.left() + (tmax > 0 ? tiempos[i].toDouble() / tmax : 0) * area.width();
        const double y = area.bottom() - (v.toDouble() - ymin) / (ymax - ymin) * area.height();
        if (!iniciado) {camino.moveTo(x, y); iniciado = true;} else camino.lineTo(x, y);
      }
      p.setPen(QPen(colores[j], 2)); p.drawPath(camino);
    }
    p.restore();
    p.setPen(palette().text().color());
    p.drawText(QRectF(area.left(), area.bottom() + 4, area.width(), 18), Qt::AlignCenter, tr("Tiempo simulado (s) · %1").arg(unidades[variable_]));
    p.drawText(QRectF(area.left(), area.bottom() + 23, area.width(), 16), Qt::AlignRight, QString::number(tmax, 'g', 4) + " s");
    if (series == 6) {
      for (int j = 0; j < 6; ++j) {
        p.setPen(colores[j]);
        p.drawText(QRectF(area.left() + j * area.width() / 6, area.top() + 2, area.width() / 6, 16), Qt::AlignCenter, QString("J%1").arg(j + 1));
      }
    }
  }
private:
  QJsonObject plan_;
  int variable_ = 1;
};

WidgetTrayectoria::WidgetTrayectoria(QWidget * padre) : QWidget(padre)
{
  auto * layout = new QVBoxLayout(this);
  auto * aviso = new QLabel(tr("Perfil trapezoidal y torque estimado. El IRC5 calcula sus propias rampas para MoveAbsJ."));
  aviso->setWordWrap(true); layout->addWidget(aviso);
  auto * controles = new QHBoxLayout;
  rampa_ = new QDoubleSpinBox; rampa_->setRange(.01, 10.); rampa_->setDecimals(2); rampa_->setValue(.25); rampa_->setSuffix(tr(" s"));
  muestras_ = new QSpinBox; muestras_->setRange(4, 501); muestras_->setValue(51);
  pinza_ = new QCheckBox(tr("Modelar pinza")); pinza_->setChecked(false);
  calcular_ = new QPushButton(tr("Calcular trayectoria"));
  controles->addWidget(new QLabel(tr("Rampa máx."))); controles->addWidget(rampa_);
  controles->addWidget(new QLabel(tr("Muestras:"))); controles->addWidget(muestras_);
  controles->addWidget(pinza_); controles->addWidget(calcular_); layout->addLayout(controles);
  estado_ = new QLabel(tr("El cálculo usa la postura medida y el destino seleccionado en el panel.")); estado_->setWordWrap(true); layout->addWidget(estado_);
  variable_ = new QComboBox;
  variable_->addItems({tr("Posición q (°)"), tr("Velocidad dq (°/s)"), tr("Aceleración ddq (°/s²)"), tr("Torque 6R (N·m)"), tr("Torque J2 modelo 1R (N·m)"), tr("Sigma mínimo del Jacobiano (escala mixta)")});
  variable_->setCurrentIndex(1);
  layout->addWidget(variable_);
  grafica_ = new GraficaTrayectoria(this); layout->addWidget(grafica_, 1);
  resumen_ = new QLabel; resumen_->setWordWrap(true); layout->addWidget(resumen_);
  ejecutar_ = new QPushButton(tr("Enviar destino simulado a MoveAbsJ…")); ejecutar_->setEnabled(false); layout->addWidget(ejecutar_);
  connect(rampa_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this]() {actualizarEjecucion();});
  connect(muestras_, QOverload<int>::of(&QSpinBox::valueChanged), this, [this]() {actualizarEjecucion();});
  connect(pinza_, &QCheckBox::toggled, this, [this]() {actualizarEjecucion();});
  connect(calcular_, &QPushButton::clicked, this, [this]() {emit planificar(rampa_->value(), muestras_->value(), pinza_->isChecked());});
  connect(ejecutar_, &QPushButton::clicked, this, &WidgetTrayectoria::ejecutar);
  connect(variable_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int i) {grafica_->cambiarVariable(i);});
}

void WidgetTrayectoria::habilitar(bool puedePlanificar, bool puedeEjecutar)
{
  calcular_->setEnabled(puedePlanificar);
  ejecucionPermitida_ = puedeEjecutar;
  actualizarEjecucion();
}

void WidgetTrayectoria::actualizarEjecucion()
{
  const bool coincide = !plan_.isEmpty() &&
    std::abs(plan_.value("rampa_s").toDouble() - rampa_->value()) < 1e-6 &&
    plan_.value("t_s").toArray().size() == muestras_->value() &&
    plan_.value("pinza").toBool() == pinza_->isChecked();
  ejecutar_->setEnabled(ejecucionPermitida_ && coincide);
}

void WidgetTrayectoria::actualizar(const QJsonObject & estado)
{
  const QJsonObject plan = estado.value("plan").toObject();
  if (plan != plan_) {
    plan_ = plan; grafica_->cambiarPlan(plan_); actualizarEjecucion();
    QStringList picos;
    const auto valores = plan_.value("pico_torque_nm").toArray();
    for (int i = 0; i < valores.size(); ++i) picos << QString("J%1: %2").arg(i + 1).arg(valores[i].toDouble(), 0, 'f', 2);
    resumen_->setText(plan_.isEmpty() ? QString() :
      tr("Duración %1 s · Rampa %2 s · Crucero %3 s\nPicos absolutos de torque 6R (N·m)\n%4")
      .arg(plan_.value("duracion_s").toDouble(), 0, 'g', 4)
      .arg(plan_.value("mezcla_s").toDouble(), 0, 'g', 4)
      .arg(plan_.value("crucero_s").toDouble(), 0, 'g', 4)
      .arg(picos.join("  ·  ")));
  }
  QString texto;
  if (estado.value("plan_calculando").toBool()) texto = tr("Calculando trayectoria…");
  else if (!estado.value("plan_error").toString().isEmpty()) texto = tr("Error: %1").arg(estado.value("plan_error").toString());
  else if (!plan_.value("bloqueo_celda").toString().isEmpty()) texto = tr("Ejecución bloqueada: %1").arg(plan_.value("bloqueo_celda").toString());
  else if (!plan_.isEmpty()) texto = tr("Simulación calculada. El envío del destino requiere confirmación.");
  else texto = tr("El cálculo usa la postura medida y el destino seleccionado en el panel.");
  if (estado_->text() != texto) estado_->setText(texto);
}
}
