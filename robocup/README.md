# RoboCup

Modules and scripts for RoboCup competition.

## Main Files

### Detection and Vision
- `detecciones.py` - Main detection system
- `cam_oak.py` - OAK camera control
- `hazmat.py` - Hazardous materials detection (online)
- `hazmat_offline.py` - Hazardous materials detection (offline)
- `motion.py` - Motion detection

### AI Models
- `codigo.pt` - Main PyTorch model
- `yolov5s.pt` - YOLOv5 model
- `modelo.blob` - Compiled model for OAK
- `este.blob` - Additional model
- `oficial.blob` - Official model

### Utilities
- `concentric.py` - Concentric patterns
- `sonido.py` - Audio control
- `server.py` - Communication server
- `setup_yolov5.py` - YOLOv5 setup

### Scripts
- `secondscreen.sh` - Second screen configuration

## Dependencies

Install dependencies from:
```bash
pip install -r requirements.txt
```

## Setup

1. Make sure OAK cameras are connected
2. Configure necessary models
3. Run detection scripts as needed

## Usage

To run the main detection system:
```bash
python detecciones.py
```

For hazardous materials detection:
```bash
python hazmat.py  # Online mode
python hazmat_offline.py  # Offline mode
```
