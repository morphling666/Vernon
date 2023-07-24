#include <QApplication>
#include <QFile>
#include <filesystem>
//#include "editor/main_editor.h"
//#include "editor/main_editor_viewer.h"
#include "editor/main_editor_window.h"
#include "env.h"
#include "logger/logger.h"

using namespace std;

int main(int argc, char *argv[]) {
    QSurfaceFormat format;
    format.setDepthBufferSize(32);
    format.setMajorVersion(3);
    format.setMinorVersion(3);
    format.setProfile(QSurfaceFormat::CoreProfile);
    QSurfaceFormat::setDefaultFormat(format);
    QApplication::setAttribute(Qt::AA_ShareOpenGLContexts);
    QApplication a(argc, argv);
    // get Vernon base address
    Vernon::getVernonBaseAddressFromExecutionPath(filesystem::current_path());
    // dark style sheet
    QString dir(Vernon::vernon_base_dir.c_str());
    QFile style_sheet(dir + "theme/dark/darkstyle.qss");
    // light style sheet
    // QFile style_sheet("./theme/light/lightstyle.qss");
    if (!style_sheet.exists()) {
        Vernon::VERNON_LOG(Vernon::WARNING) << "Unable to set stylesheet, file not found" << endl;
    } else {
        style_sheet.open(QFile::ReadOnly | QFile::Text);
        QTextStream ts(&style_sheet);
        qApp->setStyleSheet(ts.readAll());
    }

    //    MainEditor w;
    //    // maximized window
    //    w.showMaximized();
    MainEditorWindow w;
    w.showMaximized();
    return a.exec();
}
