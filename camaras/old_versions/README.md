# Old Versions

Previous versions and reference files of the camera system.

## Content

### Previous Implementations
- `main.py` - Original simple version
- `main_ffmpeg.py` - First implementation with FFmpeg
- `main_ffplay.py` - Implementation using ffplay
- `main_shared.py` - Version with shared memory
- `main_simple.py` - Simplified version

### Scripts
- `run.sh` - Original execution script
- `run_ffmpeg.sh` - Script for FFmpeg version
- `setup.py` - Initial setup

### Testing
- `test_keyboard.py` - Keyboard tests
- `test_rotation_persistence.py` - Rotation persistence tests

### Configuration
- `example_camera_rotations.json` - Example rotation configuration

## History

These versions represent the system evolution:

1. **v1 (main_simple.py)** - Basic implementation with OpenCV
2. **v2 (main_ffmpeg.py)** - Migration to FFmpeg for better performance
3. **v3 (main_shared.py)** - Implementation with shared memory
4. **v4 (main_robust.py)** - Current version with all features

## Usage

These files are maintained as reference and for testing. Not recommended for production use.

For the current version, use `../main_robust.py`.

## Contents

### Main Files
- `main.py` - Original main implementation
- `main_ffmpeg.py` - FFmpeg-based implementation  
- `main_ffplay.py` - FFplay-based implementation
- `main_shared.py` - Shared stream implementation
- `main_simple.py` - Simple implementation
- `setup.py` - Old setup script

### Scripts
- `run.sh` - Original run script
- `run_ffmpeg.sh` - FFmpeg run script
- `scripts/` - Directory containing various helper scripts
  - `cam.sh` - Camera script
  - `run_cameras.sh` - Camera run script
  - `run_ffplay_direct.sh` - Direct FFplay script

### Source Files (src/)
- `camaras.py` - Original camera implementation
- `camaras_advanced.py` - Advanced camera features
- `ffmpeg_camera.py` - FFmpeg camera class
- `ffplay_camera.py` - FFplay camera class
- `robust_ffmpeg_viewer.py.backup` - Backup of robust viewer
- `shared_stream_viewer.py` - Shared stream viewer
- `simple_ffmpeg_viewer.py` - Simple FFmpeg viewer
- `timeout_reader.py` - Timeout reading utilities

### Test Files
- `test_keyboard.py` - Keyboard input testing
- `test_rotation_persistence.py` - Rotation persistence testing
- `example_camera_rotations.json` - Example rotation configuration

## Current Active Implementation

The current active implementation is:
- `../main_robust.py` - Main entry point
- `../src/robust_ffmpeg_viewer.py` - Robust viewer with rotation persistence

## Purpose

These files are kept for:
- Reference and comparison
- Understanding the evolution of the system
- Potential feature extraction for future improvements
- Backup in case rollback is needed

## Usage

These files are **not** meant to be used directly. They are archived versions. Use the main robust implementation instead.
