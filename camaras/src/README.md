# Cameras - Source Code

Main source code for the multi-camera RTSP visualization system.

## Files

### Main Files
- `robust_ffmpeg_viewer.py` - Main robust viewer with rotation persistence
- `detecciones.py` - Object detection system
- `deteccionesdos.py` - Alternative detection system
- `deteccionestres.py` - Third detection system
- `qr_reader.py` - QR code reader
- `qr.py` - QR utilities
- `spinning.py` - Rotation and animation effects

### Audio/Microphone
- `mic.py` - Microphone control
- `mic_text.py` - Audio to text transcription

### AI Models
- `codigo.pt` - Main PyTorch model
- `yolov8n1.pt` - YOLOv8 nano model

## Architecture

The system is designed with:
- **Ultra-low latency** using optimized FFmpeg
- **Rotation persistence** per individual camera
- **Automatic reconnection** for robust connections
- **Scalability** for any number of cameras

## Usage

Files in this folder are imported by `main_robust.py` in the parent directory.

For more details, see the main README at `../README.md`.
