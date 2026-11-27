
# ============================================================
# Version v1.2
# ============================================================
# Changelog (from v1.1):
# - Removed dependency on data_fixed.csv; now reads data.csv directly
# - Added sanity check: verifies column count and warns about empty/malformed rows
# - Kept legends, control panel, and descriptive commands from v1.1
# - Default plot ranges unchanged (YPR ±180, Accel ±20, Quaternion ±0.2)
# ============================================================

import sys
import numpy as np
import pandas as pd

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QHBoxLayout, QVBoxLayout,
    QShortcut, QDialog, QFormLayout, QLineEdit, QLabel
)
from PyQt5.QtGui import QKeySequence
from PyQt5.QtCore import QTimer

import pyqtgraph as pg
import pyqtgraph.opengl as gl
from scipy.spatial.transform import Rotation as R


class ControlPanel(QDialog):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Control Panel")
        layout = QFormLayout(self)

        self.cmd_input = QLineEdit()
        self.cmd_input.setPlaceholderText("Enter command (e.g., speed100, window200)")
        layout.addRow(QLabel("Command:"), self.cmd_input)

        self.cmd_input.returnPressed.connect(lambda: parent.apply_command(self.cmd_input.text()))


class Oscilloscope3DApp(QMainWindow):
    def __init__(self, filename, window_size=50, playback_speed=1.0):
        super().__init__()
        self.setWindowTitle("Oscilloscope + 3D Orientation")
        self.window_size = window_size
        self.playback_speed = playback_speed

        # --- Data ---
        df = self.load_and_clean(filename)
        self.ax = df["dr_ax_avg"].values
        self.ay = df["dr_ay_avg"].values
        self.az = df["dr_az_avg"].values
        self.qw = df["dr_qw_avg"].values
        self.qx = df["dr_qx_avg"].values
        self.qy = df["dr_qy_avg"].values
        self.qz = df["dr_qz_avg"].values
        self.DT = df["dr_DT"].values

        quats = self.sanitize_quaternions(self.qx, self.qy, self.qz, self.qw)
        rot = R.from_quat(quats)
        euler = rot.as_euler('zyx', degrees=True)
        self.yaw = euler[:, 0]
        self.pitch = euler[:, 1]
        self.roll = euler[:, 2]

        # --- Precompute orientation vectors (+X rotated by quaternion) ---
        self.orientation_vectors = rot.apply([1, 0, 0])

        # --- UI layout ---
        central = QWidget()
        self.setCentralWidget(central)
        layout = QHBoxLayout(central)

        left_col = QVBoxLayout()
        layout.addLayout(left_col, stretch=2)

        # YPR plot
        self.plot_ypr = pg.PlotWidget(title="Yaw / Pitch / Roll (last N samples)")
        self.plot_ypr.addLegend()
        self.plot_ypr.setXRange(0, self.window_size)
        self.plot_ypr.setYRange(-180, 180)
        self.curve_yaw = self.plot_ypr.plot(pen=pg.mkPen('y', width=2), name="Yaw")
        self.curve_pitch = self.plot_ypr.plot(pen=pg.mkPen('c', width=2), name="Pitch")
        self.curve_roll = self.plot_ypr.plot(pen=pg.mkPen('m', width=2), name="Roll")
        left_col.addWidget(self.plot_ypr)

        # Acceleration plot
        self.plot_acc = pg.PlotWidget(title="Acceleration (last N samples)")
        self.plot_acc.addLegend()
        self.plot_acc.setXRange(0, self.window_size)
        self.plot_acc.setYRange(-20, 20)
        self.curve_ax = self.plot_acc.plot(pen=pg.mkPen('r', width=2), name="ax")
        self.curve_ay = self.plot_acc.plot(pen=pg.mkPen('g', width=2), name="ay")
        self.curve_az = self.plot_acc.plot(pen=pg.mkPen('b', width=2), name="az")
        left_col.addWidget(self.plot_acc)

        # Quaternion components (qw shifted by -1)
        self.plot_quat = pg.PlotWidget(title="Quaternion components (qw - 1)")
        self.plot_quat.addLegend()
        self.plot_quat.setXRange(0, self.window_size)
        self.plot_quat.setYRange(-0.2, 0.2)
        self.curve_qw = self.plot_quat.plot(pen=pg.mkPen('w', width=2), name="qw-1")
        self.curve_qx = self.plot_quat.plot(pen=pg.mkPen('r', width=2), name="qx")
        self.curve_qy = self.plot_quat.plot(pen=pg.mkPen('g', width=2), name="qy")
        self.curve_qz = self.plot_quat.plot(pen=pg.mkPen('b', width=2), name="qz")
        left_col.addWidget(self.plot_quat)

        # 3D orientation arrow
        self.view3d = gl.GLViewWidget()
        self.view3d.setCameraPosition(distance=3.0)
        layout.addWidget(self.view3d, stretch=1)

        grid = gl.GLGridItem()
        grid.rotate(90, 1, 0, 0)
        grid.scale(0.5, 0.5, 0.5)
        self.view3d.addItem(grid)

        self.arrow = gl.GLLinePlotItem(
            pos=np.array([[0, 0, 0], [1, 0, 0]]),
            color=(1, 0, 0, 1),
            width=3,
            mode='lines'
        )
        self.view3d.addItem(self.arrow)

        # --- Playback state ---
        self.i = 0
        self.paused = False

        # Spacebar pause/resume
        QShortcut(QKeySequence("Space"), self, activated=self.toggle_pause)

        # Timer
        self.timer = QTimer()
        self.timer.timeout.connect(self.step)
        self.schedule_next_tick()

        # Separate control panel window
        self.ctrl_panel = ControlPanel(self)
        self.ctrl_panel.show()

    # ----- Data loading / cleaning -----
    def load_and_clean(self, filename):
        expected_cols = [
            "dr_mark_data","dr_brake_real","dr_ax_raw_avg","dr_ay_raw_avg","dr_az_raw_avg",
            "dr_ax_avg","dr_ay_avg","dr_az_avg","dr_qw_avg","dr_qx_avg","dr_qy_avg","dr_qz_avg",
            "dr_timestamp","dr_DT","dr_all_cal","dr_mark_event","extra"
        ]

        df = pd.read_csv(filename, names=expected_cols, header=0)

        # Drop the trailing empty column
        df = df.drop(columns=["extra"]).reset_index(drop=True)

        # Sanity check
        if df.shape[1] != len(expected_cols) - 1:
            print(f"Warning: CSV has {df.shape[1]} usable columns, expected {len(expected_cols)-1}")

        bad_rows = df[df.isnull().all(axis=1)]
        if not bad_rows.empty:
            print(f"Warning: {len(bad_rows)} completely empty rows found")

        # Convert numeric columns
        numeric_cols = [
            "dr_ax_raw_avg","dr_ay_raw_avg","dr_az_raw_avg",
            "dr_ax_avg","dr_ay_avg","dr_az_avg",
            "dr_qw_avg","dr_qx_avg","dr_qy_avg","dr_qz_avg",
            "dr_timestamp","dr_DT","dr_all_cal"
        ]
        for col in numeric_cols:
            df[col] = df[col].astype(str).str.strip()
            df[col] = pd.to_numeric(df[col], errors="coerce")

        df = df.dropna(subset=["dr_DT","dr_qw_avg","dr_qx_avg","dr_qy_avg","dr_qz_avg"]).reset_index(drop=True)
        print(f"Rows loaded: {len(df)}")
        return df


    def sanitize_quaternions(self, qx, qy, qz, qw):
        quats = np.column_stack((qx, qy, qz, qw))
        quats = np.nan_to_num(quats, nan=0.0)
        norms = np.linalg.norm(quats, axis=1)
        for k in range(len(quats)):
            if norms[k] < 1e-6:
                quats[k] = quats[k - 1] if k > 0 else np.array([0, 0, 0, 1])
        quats = quats / np.linalg.norm(quats, axis=1)[:, None]
        return quats

    # ----- Controls / commands -----
    def toggle_pause(self):
        self.paused = not self.paused
        print("Paused" if self.paused else "Resumed")
        if not self.paused:
            self.schedule_next_tick()
        else:
            self.timer.stop()

    def schedule_next_tick(self):
        if self.i >= len(self.DT):
            return
        ms = max(1, int(1000 * self.DT[self.i] / self.playback_speed))
        self.timer.start(ms)

    def apply_command(self, text):
        cmd = text.strip().lower()
        if not cmd:
            return
        if cmd.startswith("speed"):
            try:
                val = float(cmd[5:])
                self.playback_speed = max(0.001, val)
                print(f"Playback speed set to {self.playback_speed}x")
                self.schedule_next_tick()
            except ValueError:
                print("Invalid speed. Use speed<number>, e.g., speed100")
        elif cmd.startswith("window"):
            try:
                val = int(cmd[6:])
                self.window_size = max(5, val)
                self.plot_ypr.setXRange(0, self.window_size)
                self.plot_acc.setXRange(0, self.window_size)
                self.plot_quat.setXRange(0, self.window_size)
                print(f"Window size set to {self.window_size} samples")
            except ValueError:
                print("Invalid window. Use window<number>, e.g., window200")
        else:
            print("Unknown command. Try speed<number> or window<number>")

    # ----- Playback -----
    def step(self):
        if self.paused:
            return
        if self.i >= len(self.DT):
            self.timer.stop()
            return

        start = max(0, self.i - self.window_size + 1)
        idx = np.arange(start, self.i + 1) - start

        # YPR
        self.curve_yaw.setData(idx, self.yaw[start:self.i + 1])
        self.curve_pitch.setData(idx, self.pitch[start:self.i + 1])
        self.curve_roll.setData(idx, self.roll[start:self.i + 1])

        # Accel
        self.curve_ax.setData(idx, self.ax[start:self.i + 1])
        self.curve_ay.setData(idx, self.ay[start:self.i + 1])
        self.curve_az.setData(idx, self.az[start:self.i + 1])

        # Quaternion components (qw shifted by -1)
        self.curve_qw.setData(idx, (self.qw[start:self.i + 1] - 1.0))
        self.curve_qx.setData(idx, self.qx[start:self.i + 1])
        self.curve_qy.setData(idx, self.qy[start:self.i + 1])
        self.curve_qz.setData(idx, self.qz[start:self.i + 1])

        # 3D arrow
        vec = self.orientation_vectors[self.i]
        self.arrow.setData(pos=np.array([[0, 0, 0], vec], dtype=float))

        self.i += 1
        self.schedule_next_tick()


def main():
    filename = r"D:\Projects\data.csv"
    window_size = 50
    playback_speed = 1.0

    app = QApplication(sys.argv)
    win = Oscilloscope3DApp(filename,
                            window_size=window_size,
                            playback_speed=playback_speed)
    win.resize(1400, 850)
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()






# # ============================================================
# # Version v1.1
# # ============================================================
# # Changelog (from v1.0):
# # - File check: if data_fixed.csv already exists, skip remaking it
# # - Legends added to YPR, Accel, and Quaternion plots
# # - Separate control panel window with descriptive commands:
# #       speed<number>  → playback speed (e.g., speed100)
# #       window<number> → oscilloscope window size (e.g., window200)
# # - Default plot ranges unchanged (YPR ±180, Accel ±20, Quaternion ±0.2)
# # - CSV reading behavior kept identical to v1.0 (no encoding changes)
# # ============================================================

# import sys
# import os
# import numpy as np
# import pandas as pd

# from PyQt5.QtWidgets import (
#     QApplication, QMainWindow, QWidget, QHBoxLayout, QVBoxLayout,
#     QShortcut, QDialog, QFormLayout, QLineEdit, QLabel
# )
# from PyQt5.QtGui import QKeySequence
# from PyQt5.QtCore import QTimer

# import pyqtgraph as pg
# import pyqtgraph.opengl as gl
# from scipy.spatial.transform import Rotation as R


# class ControlPanel(QDialog):
#     def __init__(self, parent=None):
#         super().__init__(parent)
#         self.setWindowTitle("Control Panel")
#         layout = QFormLayout(self)

#         self.cmd_input = QLineEdit()
#         self.cmd_input.setPlaceholderText("Enter command (e.g., speed100, window200)")
#         layout.addRow(QLabel("Command:"), self.cmd_input)

#         self.cmd_input.returnPressed.connect(lambda: parent.apply_command(self.cmd_input.text()))


# class Oscilloscope3DApp(QMainWindow):
#     def __init__(self, filename, fixed_file, window_size=50, playback_speed=1.0):
#         super().__init__()
#         self.setWindowTitle("Oscilloscope + 3D Orientation")
#         self.window_size = window_size
#         self.playback_speed = playback_speed

#         # --- Data ---
#         df = self.load_and_clean(filename, fixed_file)
#         self.ax = df["dr_ax_avg"].values
#         self.ay = df["dr_ay_avg"].values
#         self.az = df["dr_az_avg"].values
#         self.qw = df["dr_qw_avg"].values
#         self.qx = df["dr_qx_avg"].values
#         self.qy = df["dr_qy_avg"].values
#         self.qz = df["dr_qz_avg"].values
#         self.DT = df["dr_DT"].values

#         quats = self.sanitize_quaternions(self.qx, self.qy, self.qz, self.qw)
#         rot = R.from_quat(quats)
#         euler = rot.as_euler('zyx', degrees=True)
#         self.yaw = euler[:, 0]
#         self.pitch = euler[:, 1]
#         self.roll = euler[:, 2]

#         # --- Precompute orientation vectors (+X rotated by quaternion) ---
#         self.orientation_vectors = rot.apply([1, 0, 0])

#         # --- UI layout ---
#         central = QWidget()
#         self.setCentralWidget(central)
#         layout = QHBoxLayout(central)

#         left_col = QVBoxLayout()
#         layout.addLayout(left_col, stretch=2)

#         # YPR plot
#         self.plot_ypr = pg.PlotWidget(title="Yaw / Pitch / Roll (last N samples)")
#         self.plot_ypr.addLegend()
#         self.plot_ypr.setXRange(0, self.window_size)
#         self.plot_ypr.setYRange(-180, 180)
#         self.curve_yaw = self.plot_ypr.plot(pen=pg.mkPen('y', width=2), name="Yaw")
#         self.curve_pitch = self.plot_ypr.plot(pen=pg.mkPen('c', width=2), name="Pitch")
#         self.curve_roll = self.plot_ypr.plot(pen=pg.mkPen('m', width=2), name="Roll")
#         left_col.addWidget(self.plot_ypr)

#         # Acceleration plot
#         self.plot_acc = pg.PlotWidget(title="Acceleration (last N samples)")
#         self.plot_acc.addLegend()
#         self.plot_acc.setXRange(0, self.window_size)
#         self.plot_acc.setYRange(-20, 20)
#         self.curve_ax = self.plot_acc.plot(pen=pg.mkPen('r', width=2), name="ax")
#         self.curve_ay = self.plot_acc.plot(pen=pg.mkPen('g', width=2), name="ay")
#         self.curve_az = self.plot_acc.plot(pen=pg.mkPen('b', width=2), name="az")
#         left_col.addWidget(self.plot_acc)

#         # Quaternion components (qw shifted by -1)
#         self.plot_quat = pg.PlotWidget(title="Quaternion components (qw - 1)")
#         self.plot_quat.addLegend()
#         self.plot_quat.setXRange(0, self.window_size)
#         self.plot_quat.setYRange(-0.2, 0.2)
#         self.curve_qw = self.plot_quat.plot(pen=pg.mkPen('w', width=2), name="qw-1")
#         self.curve_qx = self.plot_quat.plot(pen=pg.mkPen('r', width=2), name="qx")
#         self.curve_qy = self.plot_quat.plot(pen=pg.mkPen('g', width=2), name="qy")
#         self.curve_qz = self.plot_quat.plot(pen=pg.mkPen('b', width=2), name="qz")
#         left_col.addWidget(self.plot_quat)

#         # 3D orientation arrow
#         self.view3d = gl.GLViewWidget()
#         self.view3d.setCameraPosition(distance=3.0)
#         layout.addWidget(self.view3d, stretch=1)

#         grid = gl.GLGridItem()
#         grid.rotate(90, 1, 0, 0)
#         grid.scale(0.5, 0.5, 0.5)
#         self.view3d.addItem(grid)

#         self.arrow = gl.GLLinePlotItem(
#             pos=np.array([[0, 0, 0], [1, 0, 0]]),
#             color=(1, 0, 0, 1),
#             width=3,
#             mode='lines'
#         )
#         self.view3d.addItem(self.arrow)

#         # --- Playback state ---
#         self.i = 0
#         self.paused = False

#         # Spacebar pause/resume
#         QShortcut(QKeySequence("Space"), self, activated=self.toggle_pause)

#         # Timer
#         self.timer = QTimer()
#         self.timer.timeout.connect(self.step)
#         self.schedule_next_tick()

#         # Separate control panel window
#         self.ctrl_panel = ControlPanel(self)
#         self.ctrl_panel.show()

#     # ----- Data loading / cleaning -----
#     def load_and_clean(self, filename, fixed_file):
#         if os.path.exists(fixed_file):
#             print(f"{fixed_file} already exists; skipping remake.")
#         else:
#             expected_fields = 16
#             with open(filename, "r") as f_in, open(fixed_file, "w") as f_out:
#                 for line in f_in:
#                     stripped = line.rstrip("\n")
#                     fields = stripped.split(",")
#                     if len(fields) == expected_fields:
#                         fields.append("")
#                     elif len(fields) < expected_fields:
#                         fields += [""] * (expected_fields - len(fields))
#                     elif len(fields) > expected_fields + 1:
#                         fields = fields[:expected_fields + 1]
#                     f_out.write(",".join(fields) + "\n")

#         colnames = [
#             "dr_mark_data", "dr_brake_real", "dr_ax_raw_avg", "dr_ay_raw_avg", "dr_az_raw_avg",
#             "dr_ax_avg", "dr_ay_avg", "dr_az_avg", "dr_qw_avg", "dr_qx_avg", "dr_qy_avg", "dr_qz_avg",
#             "dr_timestamp", "dr_DT", "dr_all_cal", "dr_mark_event", "extra"
#         ]
#         df = pd.read_csv(fixed_file, header=None, names=colnames)
#         df = df.drop(columns=["extra"]).reset_index(drop=True)

#         numeric_cols = [
#             "dr_ax_raw_avg", "dr_ay_raw_avg", "dr_az_raw_avg",
#             "dr_ax_avg", "dr_ay_avg", "dr_az_avg",
#             "dr_qw_avg", "dr_qx_avg", "dr_qy_avg", "dr_qz_avg",
#             "dr_timestamp", "dr_DT", "dr_all_cal"
#         ]
#         for col in numeric_cols:
#             df[col] = df[col].astype(str).str.strip()
#             df[col] = pd.to_numeric(df[col], errors="coerce")

#         df = df.dropna(subset=["dr_DT", "dr_qw_avg", "dr_qx_avg", "dr_qy_avg", "dr_qz_avg"]).reset_index(drop=True)
#         print(f"Rows loaded: {len(df)}")
#         return df

#     def sanitize_quaternions(self, qx, qy, qz, qw):
#         quats = np.column_stack((qx, qy, qz, qw))
#         quats = np.nan_to_num(quats, nan=0.0)
#         norms = np.linalg.norm(quats, axis=1)
#         for k in range(len(quats)):
#             if norms[k] < 1e-6:
#                 quats[k] = quats[k - 1] if k > 0 else np.array([0, 0, 0, 1])
#         quats = quats / np.linalg.norm(quats, axis=1)[:, None]
#         return quats

#     # ----- Controls / commands -----
#     def toggle_pause(self):
#         self.paused = not self.paused
#         print("Paused" if self.paused else "Resumed")
#         if not self.paused:
#             self.schedule_next_tick()
#         else:
#             self.timer.stop()

#     def schedule_next_tick(self):
#         if self.i >= len(self.DT):
#             return
#         ms = max(1, int(1000 * self.DT[self.i] / self.playback_speed))
#         self.timer.start(ms)

#     def apply_command(self, text):
#         cmd = text.strip().lower()
#         if not cmd:
#             return
#         if cmd.startswith("speed"):
#             try:
#                 val = float(cmd[5:])
#                 self.playback_speed = max(0.001, val)
#                 print(f"Playback speed set to {self.playback_speed}x")
#                 self.schedule_next_tick()
#             except ValueError:
#                 print("Invalid speed. Use speed<number>, e.g., speed100")
#         elif cmd.startswith("window"):
#             try:
#                 val = int(cmd[6:])
#                 self.window_size = max(5, val)
#                 self.plot_ypr.setXRange(0, self.window_size)
#                 self.plot_acc.setXRange(0, self.window_size)
#                 self.plot_quat.setXRange(0, self.window_size)
#                 print(f"Window size set to {self.window_size} samples")
#             except ValueError:
#                 print("Invalid window. Use window<number>, e.g., window200")
#         else:
#             print("Unknown command. Try speed<number> or window<number>")

#     # ----- Playback -----
#     def step(self):
#         if self.paused:
#             return
#         if self.i >= len(self.DT):
#             self.timer.stop()
#             return

#         start = max(0, self.i - self.window_size + 1)
#         idx = np.arange(start, self.i + 1) - start

#         # YPR
#         self.curve_yaw.setData(idx, self.yaw[start:self.i + 1])
#         self.curve_pitch.setData(idx, self.pitch[start:self.i + 1])
#         self.curve_roll.setData(idx, self.roll[start:self.i + 1])

#         # Accel
#         self.curve_ax.setData(idx, self.ax[start:self.i + 1])
#         self.curve_ay.setData(idx, self.ay[start:self.i + 1])
#         self.curve_az.setData(idx, self.az[start:self.i + 1])

#         # Quaternion components (qw shifted by -1)
#         self.curve_qw.setData(idx, (self.qw[start:self.i + 1] - 1.0))
#         self.curve_qx.setData(idx, self.qx[start:self.i + 1])
#         self.curve_qy.setData(idx, self.qy[start:self.i + 1])
#         self.curve_qz.setData(idx, self.qz[start:self.i + 1])

#         # 3D arrow
#         vec = self.orientation_vectors[self.i]
#         self.arrow.setData(pos=np.array([[0, 0, 0], vec], dtype=float))

#         self.i += 1
#         self.schedule_next_tick()


# def main():
#     filename = r"D:\Projects\data.csv"
#     fixed_file = r"D:\Projects\data_fixed.csv"
#     window_size = 50
#     playback_speed = 1.0

#     app = QApplication(sys.argv)
#     win = Oscilloscope3DApp(filename, fixed_file, window_size=window_size, playback_speed=playback_speed)
#     win.resize(1400, 850)
#     win.show()
#     sys.exit(app.exec_())


# if __name__ == "__main__":
#     main()


