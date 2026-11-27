#include "widget_estado.hpp"

#include <QGridLayout>
#include <QJsonArray>
#include <QVBoxLayout>

#include "json_util.hpp"

namespace irb120_rviz_panel
{

WidgetEstado::WidgetEstado(QWidget * padre)
: QWidget(padre)
{
  auto * caja = new QVBoxLayout(this);
  caja->setContentsMargins(0, 0, 0, 0);
  simulado_ = new QLabel(QStringLiteral("SIMULADO · sin robot"));
  simulado_->setStyleSheet(QStringLiteral(
      "background:#f59e0b; color:#111; font-weight:bold; padding:3px 8px; border-radius:4px;"));
  simulado_->hide();
  caja->addWidget(simulado_);

  detallesControlador_ = new QWidget(this);
  auto * formulario = new QGridLayout(detallesControlador_);
  formulario->setContentsMargins(0, 0, 0, 0);
  formulario->setVerticalSpacing(2);
  modo_ = new QLabel;
  motores_ = new QLabel;
  rapid_ = new QLabel;
  servidor_ = new QLabel;
  modulo_ = new QLabel;
  ultimo_ = new QLabel;
  const QStringList rotulos = {QStringLiteral("Modo"), QStringLiteral("Motores"),
    QStringLiteral("RAPID"), QStringLiteral("ServidorPC"), QStringLiteral("Módulo")};
  const QVector<QLabel *> valores = {modo_, motores_, rapid_, servidor_, modulo_};
  for (int i = 0; i < rotulos.size(); ++i) {
    const int fila = i / 2;
    const int columna = (i % 2) * 2;
    formulario->addWidget(new QLabel(rotulos[i]), fila, columna);
    formulario->addWidget(valores[i], fila, columna + 1, 1, i == 4 ? 3 : 1);
  }
  ultimo_->setWordWrap(true);
  formulario->addWidget(new QLabel(QStringLiteral("Último")), 3, 0);
  formulario->addWidget(ultimo_, 3, 1, 1, 3);
  caja->addWidget(detallesControlador_);

  faltas_ = new QLabel;
  faltas_->setWordWrap(true);
  faltas_->setTextFormat(Qt::RichText);
  caja->addWidget(faltas_);
  celda_ = new QLabel;
  celda_->setWordWrap(true);
  caja->addWidget(celda_);
  nota_ = new QLabel(QStringLiteral(
      "El panel físico requiere AUTO y ServidorPC activo."));
  nota_->setWordWrap(true);
  nota_->setStyleSheet(QStringLiteral("color:#b45309;"));
  nota_->hide();
  caja->addWidget(nota_);
  sinConexion();
}

void WidgetEstado::pintar(QLabel * etiqueta, const QString & valor, bool bien)
{
  etiqueta->setText(valor);
  aplicarEstilo(etiqueta, bien ? QStringLiteral("color:#15803d; font-weight:bold;") :
    QStringLiteral("color:#b91c1c; font-weight:bold;"));
}

void WidgetEstado::actualizar(const QJsonObject & e)
{
  const bool simulado = e.value("simulado").toBool();
  const auto celda = e.value("celda").toObject();
  const bool medida = celda.value("configurada").toBool();
  celda_->setVisible(!celda.isEmpty() && (simulado || medida));
  celda_->setText(medida ? QStringLiteral("Celda medida") : QStringLiteral("Celda sin medir"));
  celda_->setToolTip(celda.value("detalle").toString());
  simulado_->setVisible(simulado);
  detallesControlador_->setVisible(!simulado);
  const QString modo = texto(e.value("modo"));
  const QString motores = texto(e.value("motores"));
  const QString rapid = texto(e.value("rapid"));
  QString nombreModo = modo;
  if (modo == "MANR") {
    nombreModo = QStringLiteral("Manual reducido");
  } else if (modo == "MANF") {
    nombreModo = QStringLiteral("Manual 100 %");
  } else if (modo == "AUTO") {
    nombreModo = QStringLiteral("Automático");
  }
  pintar(modo_, nombreModo, modo == "AUTO" || modo == "SIMULADO");
  pintar(motores_, motores == "motoron" ? QStringLiteral("ON") : motores, motores == "motoron");
  pintar(rapid_, rapid == "running" ? QStringLiteral("en ejecución") : rapid, rapid == "running");
  const bool activo = e.value("servidor_activo").toBool();
  pintar(servidor_, activo ? QStringLiteral("activo") : QStringLiteral("inactivo"), activo);
  const QString modulo = texto(e.value("modulo"));
  pintar(modulo_, modulo, modulo != "no_verificado" && modulo != "—");
  ultimo_->setText(texto(e.value("ultimo")));

  const QJsonArray faltas = e.value("faltas").toArray();
  if (e.value("ocupado").toBool()) {
    QString texto = QStringLiteral("<span style='color:#c2410c; font-weight:bold;'>Moviendo: ") +
      e.value("progreso").toString().toHtmlEscaped() + QStringLiteral("</span>");
    if (rapid != "running") {
      texto += QStringLiteral(
          "<br><span style='color:#b91c1c; font-weight:bold;'>RAPID detenido durante el movimiento. "
          "Revisar la orden pendiente y el puntero en el FlexPendant.</span>");
    }
    faltas_->setText(texto);
  } else if (faltas.isEmpty() && e.value("listo").toBool()) {
    faltas_->setText(QStringLiteral(
        "<span style='color:#15803d; font-weight:bold;'>Listo para recibir órdenes.</span>"));
  } else if (faltas.isEmpty()) {
    faltas_->setText(QStringLiteral("Esperando estado del controlador."));
  } else {
    QString html = QStringLiteral("<span style='color:#b91c1c;'><b>FALTA:</b><ul style='margin:0;'>");
    for (const auto & falta : faltas) {
      html += QStringLiteral("<li>") + falta.toString().toHtmlEscaped() + QStringLiteral("</li>");
    }
    faltas_->setText(html + QStringLiteral("</ul></span>"));
  }
  nota_->setVisible(modo == "MANR" && motores != "motoron");
}

void WidgetEstado::sinConexion()
{
  simulado_->hide();
  celda_->hide();
  detallesControlador_->hide();
  nota_->hide();
  for (QLabel * etiqueta : {modo_, motores_, rapid_, servidor_, modulo_, ultimo_}) {
    etiqueta->setText(QStringLiteral("—"));
    etiqueta->setStyleSheet(QString());
  }
  faltas_->setText(QStringLiteral(
      "<span style='color:#b91c1c; font-weight:bold;'>Sin conexión con irb120_panel_rws "
      "(¿está abierto el panel FK?)</span>"));
}

}  // namespace irb120_rviz_panel
