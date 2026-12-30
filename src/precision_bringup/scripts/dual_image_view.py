#!/usr/bin/env python3
"""Place the standard rqt ImageView plugin for single-camera inspection or dual SITL."""
import sys

from rqt_gui.main import Main


class Viewer(Main):
    def __init__(self, topic, panel, both):
        super().__init__(settings_filename="dual_" + panel)
        self.topic, self.panel, self.both = topic, panel, both

    def create_application(self, argv):
        app = super().create_application(argv)
        from python_qt_binding.QtCore import QTimer
        from python_qt_binding.QtGui import QCursor
        from python_qt_binding.QtWidgets import QMainWindow

        def place():
            windows = [w for w in app.topLevelWidgets() if isinstance(w, QMainWindow) and w.isVisible()]
            if not windows:
                return
            window = windows[0]
            screen = app.screenAt(QCursor.pos()) or app.primaryScreen()
            area = screen.availableGeometry()
            if self.panel == "inspection":
                # The default ImageView window can leave less than 100 px for the picture.
                width = min(1120, int(area.width() * .9))
                height = min(int(area.height() * .87), int(width * .75) + 108)
                window.resize(width, height)
                window.move(area.center() - window.rect().center())
                window.setWindowTitle("ArUco  |  " + self.topic)
                return
            vehicle, mode = self.panel.split("_")
            cols = 2 if self.both else 1
            height = max(240, min(630, area.height()//2 - 46))
            width = min(int((height-90)*848/480), int(area.width()*.60)//cols-18)
            height = min(height, int(width*480/848)+100)
            x = area.right() - width - 12
            y = area.top() + 34
            if self.both and mode == "raw":
                x -= width + 12
            if vehicle == "uav2":
                y += height+44
            window.setGeometry(x, y, width, height)
            window.setWindowTitle(vehicle.upper()+" / "+("RGB" if mode == "raw" else "ArUco"))
            print("[rqt] %s %dx%d" % (self.panel, width, height), flush=True)

        QTimer.singleShot(800, place)
        return app


def arguments(parser):
    parser.add_argument("topic", nargs="?")


if __name__ == "__main__":
    # roslaunch adds __name and __log remappings after the positional arguments.
    topic, pane, group = sys.argv[1:4]
    sys.exit(Viewer(topic, pane, group == "both").main(
        [sys.argv[0], topic], standalone="rqt_image_view/ImageView", plugin_argument_provider=arguments))
