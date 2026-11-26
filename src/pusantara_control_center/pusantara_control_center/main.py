import sys
from PyQt5.QtWidgets import QApplication
from .ui.main_window import ControlCenter

def main():
    app=QApplication(sys.argv)
    app.setApplicationName("PUSANTARA Control Center")
    app.setOrganizationName("PUSANTARA")
    window=ControlCenter()
    window.show()
    return app.exec_()

if __name__=="__main__":
    raise SystemExit(main())
