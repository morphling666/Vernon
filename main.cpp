#include "mainwindow.h"

#include <MyOpenGLWidget.h>
#include <QApplication>
#include "logger/logger.h"

using namespace std;

int main(int argc, char *argv[]) {
    QApplication a(argc, argv);
    // dark style sheet
    QFile style_sheet("./theme/dark/darkstyle.qss");
    // light style sheet
    // QFile style_sheet("./theme/light/lightstyle.qss");
    if (!style_sheet.exists()) {
        Vernon::VERNON_LOG(Vernon::WARNING) << "Unable to set stylesheet, file not found" << endl;
    }
    else {
        style_sheet.open(QFile::ReadOnly | QFile::Text);
        QTextStream ts(&style_sheet);
        qApp->setStyleSheet(ts.readAll());
    }
    QSurfaceFormat format;
    format.setDepthBufferSize(32);
    format.setMajorVersion(3);
    format.setMinorVersion(2);
    format.setProfile(QSurfaceFormat::CoreProfile);
    QSurfaceFormat::setDefaultFormat(format);

    MainWindow w;
    w.showMaximized();
    // w.show();
    return a.exec();
}
