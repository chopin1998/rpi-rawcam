"""Live controls advertised by the monochrome IMX585 backend."""
from PySide6.QtWidgets import (QComboBox, QDialog, QFormLayout, QHBoxLayout,
                               QScrollArea, QWidget, QLabel, QPushButton, QSpinBox, QVBoxLayout)

LABELS = {
    "readout_mode": "Sensor readout", "data_lanes": "CSI-2 data lanes", "sync_mode": "Sync role code",
    "digital_clamp": "Digital black clamp",
    "pattern_width": "Pattern width code", "hdr_gain_adder": "HDR gain adder code",
    "hdr_blend": "HDR blend code", "hdr_low": "HDR lower threshold", "hdr_high": "HDR upper threshold",
    "ccmp_knee1": "CCMP first knee", "ccmp_knee2": "CCMP second knee",
    "ccmp_slope1": "CCMP first slope code", "ccmp_slope2": "CCMP second slope code",
    "exposure_lines": "Exposure (lines)", "gain_code": "Gain code (0.3 dB)",
    "hcg": "Conversion gain", "black_level": "Black level (4 DN/code at RAW12)",
    "hflip": "Horizontal flip", "vflip": "Vertical flip", "vblank": "Vertical blanking (lines)",
    "hblank": "Horizontal blanking (pixels)", "test_pattern": "Test pattern",
    "line_us": "Line period (µs)", "pixel_rate_hz": "Pixel rate (Hz)",
    "link_frequency_hz": "Link frequency (Hz)", "orientation": "Orientation code",
    "rotation_deg": "Mount rotation (°)",
}

class SensorDialog(QDialog):
    def __init__(self, worker, parent=None):
        super().__init__(parent)
        self.setWindowTitle("IMX585 sensor controls")
        self.worker = worker
        layout = QVBoxLayout(self)
        body = QWidget()
        self.form = QFormLayout(body)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(body)
        layout.addWidget(scroll)
        self.resize(530, 650)
        self.note = QLabel("Reading sensor controls…")
        self.note.setWordWrap(True)
        layout.addWidget(self.note)
        self.refresh = QPushButton("Read from sensor")
        self.refresh.clicked.connect(self.read_controls)
        layout.addWidget(self.refresh)
        worker.sensor_received.connect(self.render)
        worker.error_occurred.connect(self.on_error)
        self.read_controls()

    def read_controls(self):
        self.worker.enqueue({"cmd": "get_sensor_controls"})

    def write(self, name, value):
        self.worker.enqueue({"cmd": "set_sensor_control", "name": name, "value": value})

    def on_error(self, message):
        self.note.setText(message)

    def render(self, state):
        while self.form.rowCount():
            self.form.removeRow(0)
        for key, label in LABELS.items():
            if key not in state:
                continue
            entry = state[key]
            if not isinstance(entry, dict) or not entry["writable"]:
                self.form.addRow(label, QLabel(str(entry["value"] if isinstance(entry, dict) else entry)))
                continue
            options = entry.get("options") or {
                "digital_clamp": ["Mode default", "Off", "On"],
                "hdr_gain_adder": ["0 dB", "+6 dB", "+12 dB", "+18 dB", "+24 dB", "+29.1 dB"],
                "pattern_width": ["80 pixels", "160 pixels", "320 pixels", "640 pixels"],
                "hcg": ["LCG", "HCG"], "hflip": ["Off", "On"], "vflip": ["Off", "On"],
            }.get(key)
            if options:
                editor = QComboBox()
                for i, option in enumerate(options, entry["min"]):
                    editor.addItem(option, i)
                editor.setCurrentIndex(editor.findData(entry["value"]))
                read = editor.currentData
            else:
                editor = QSpinBox()
                editor.setRange(entry["min"], entry["max"])
                editor.setSingleStep(max(1, entry["step"]))
                editor.setValue(entry["value"])
                read = editor.value
            row = QHBoxLayout()
            row.addWidget(editor)
            apply = QPushButton("Apply")
            apply.clicked.connect(lambda _=False, name=key, get=read: self.write(name, get()))
            row.addWidget(apply)
            self.form.addRow(label, row)
        self.note.setText("Use linear SDR for fluorescence. Both ClearHDR modes are experimental. CCMP changes the DN response. "
                          "Blanking changes frame timing. Select Disabled to leave the test pattern.")
