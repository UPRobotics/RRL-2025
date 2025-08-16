#!/usr/bin/env python3
import sys
import queue
import time
import numpy as np
from scipy.ndimage import zoom
from PyQt5.QtWidgets import QApplication, QLabel, QMainWindow, QVBoxLayout, QWidget, QHBoxLayout
from PyQt5.QtGui import QImage, QPixmap, QPainter, QPen, QFont, QColor
from PyQt5.QtCore import Qt, QTimer, QPoint
import matplotlib.cm as cm
import rospy
from std_msgs.msg import Float32MultiArray

class ClickableLabel(QLabel):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.parent_window = parent
        
    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton and self.parent_window:
            self.parent_window.handle_click(event.pos())
        super().mousePressEvent(event)

class ThermalDisplayWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("MLX90640 Thermal Image Display - Click to measure temperature, Press 'R' to clear points")
        self.data_queue = queue.Queue()
        
        # Create main widget and layout
        main_widget = QWidget()
        main_layout = QVBoxLayout()
        
        # Image display with click functionality
        self.image_label = ClickableLabel(self)
        self.image_label.setAlignment(Qt.AlignCenter)
        main_layout.addWidget(self.image_label)
        
        # Temperature info display
        self.temp_info_label = QLabel()
        self.temp_info_label.setAlignment(Qt.AlignCenter)
        self.temp_info_label.setStyleSheet("QLabel { background-color: black; color: white; font-size: 14px; padding: 10px; }")
        main_layout.addWidget(self.temp_info_label)
        
        main_widget.setLayout(main_layout)
        self.setCentralWidget(main_widget)
        
        # Display parameters
        self.display_width, self.display_height = 640, 480  # Larger display size
        self.sensor_width, self.sensor_height = 32, 24  # MLX90640 resolution
        
        # Click points storage
        self.click_points = []  # List of (display_x, display_y, sensor_x, sensor_y) tuples
        self.current_data = None  # Store current thermal data
        
        # Initialize with dummy data
        dummy_data = np.random.uniform(20, 30, (self.sensor_height, self.sensor_width))
        self.current_data = dummy_data.flatten()
        self.update_image(self.current_data)
        
        # Set window size
        self.resize(self.display_width + 100, self.display_height + 180)
        
        # Enable focus to receive key events
        self.setFocusPolicy(Qt.StrongFocus)
        
        # Timer for updating the display
        self.timer = QTimer()
        self.timer.timeout.connect(self.update_callback)
        self.timer.start(100)  # 10 Hz update rate
        
        # ROS subscriber
        self.subscriber = rospy.Subscriber('/thermal_data', Float32MultiArray, self.listener_callback, queue_size=5)

    def listener_callback(self, msg):
        try:
            if len(msg.data) != 768:
                rospy.logwarn(f"Invalid data length: {len(msg.data)}, expected 768")
                return
            
            temp_data = np.array(msg.data, dtype=np.float32)
            rospy.loginfo(f"Received thermal data: min={temp_data.min():.2f}°C, max={temp_data.max():.2f}°C")
            
            # Store current data for click handling
            self.current_data = temp_data
            
            self.data_queue.put(temp_data)
        except Exception as e:
            rospy.logerr(f"Callback error: {e}")

    def interpolate_image(self, data):
        try:
            start_time = time.time()
            # Reshape data to 24x32 array (MLX90640 format)
            data_array = data.reshape(self.sensor_height, self.sensor_width)
            
            # Calculate zoom factors for scaling up to display size
            zoom_factors = (self.display_height / self.sensor_height, self.display_width / self.sensor_width)
            
            # Interpolate using bicubic interpolation for smoother display
            interpolated = zoom(data_array, zoom_factors, order=3)
            
            interp_time = (time.time() - start_time) * 1000
            return interpolated, interp_time
        except Exception as e:
            rospy.logerr(f"Interpolation error: {e}")
            return None, 0

    def update_image(self, data):
        try:
            start_time = time.time()
            
            # Interpolate data for display
            interpolated, interp_time = self.interpolate_image(data)
            if interpolated is None:
                return
            
            # Get original sensor data for finding min/max positions
            data_array = data.reshape(self.sensor_height, self.sensor_width)
            
            # Normalize data for colormap (with better contrast)
            min_val = interpolated.min()
            max_val = interpolated.max()
            
            if abs(max_val - min_val) < 1e-6:
                norm_data = np.zeros_like(interpolated)
            else:
                norm_data = (interpolated - min_val) / (max_val - min_val)
            
            # Apply colormap (inferno gives good thermal contrast)
            colormap = cm.inferno
            colored_data = (colormap(norm_data) * 255).astype(np.uint8)
            
            # Create QImage
            qimage = QImage(colored_data, self.display_width, self.display_height, QImage.Format_RGBA8888)
            
            # Find min/max positions in original sensor data
            min_idx = data_array.argmin()
            max_idx = data_array.argmax()
            min_y, min_x = divmod(min_idx, self.sensor_width)
            max_y, max_x = divmod(max_idx, self.sensor_width)
            
            # Scale positions to display coordinates
            min_x_disp = int((min_x / (self.sensor_width - 1)) * (self.display_width - 1))
            min_y_disp = int((min_y / (self.sensor_height - 1)) * (self.display_height - 1))
            max_x_disp = int((max_x / (self.sensor_width - 1)) * (self.display_width - 1))
            max_y_disp = int((max_y / (self.sensor_height - 1)) * (self.display_height - 1))
            
            # Draw markers on the image
            painter = QPainter(qimage)
            painter.setRenderHint(QPainter.Antialiasing)
            
            # Draw maximum temperature point (red circle)
            pen = QPen(Qt.red, 3)
            painter.setPen(pen)
            painter.drawEllipse(max_x_disp - 8, max_y_disp - 8, 16, 16)
            
            # Draw minimum temperature point (blue circle)
            pen.setColor(Qt.cyan)
            painter.setPen(pen)
            painter.drawEllipse(min_x_disp - 8, min_y_disp - 8, 16, 16)
            
            # Draw clicked temperature measurement points (green circles with labels)
            pen.setColor(Qt.green)
            pen.setWidth(2)
            painter.setPen(pen)
            painter.setFont(QFont('Arial', 10, QFont.Bold))
            
            for i, (click_x, click_y, sensor_x, sensor_y) in enumerate(self.click_points):
                # Get CURRENT temperature at this sensor pixel
                current_temp = data_array[sensor_y, sensor_x]
                
                # Draw circle
                painter.drawEllipse(click_x - 6, click_y - 6, 12, 12)
                
                # Draw temperature label with background
                label_text = f"{current_temp:.1f}°C"
                label_x = click_x + 10
                label_y = click_y - 5
                
                # Draw text background
                text_rect = painter.fontMetrics().boundingRect(label_text)
                text_rect.moveTopLeft(QPoint(label_x, label_y - text_rect.height()))
                painter.fillRect(text_rect.adjusted(-2, -1, 2, 1), QColor(0, 0, 0, 180))
                
                # Draw text
                painter.setPen(QPen(Qt.white, 1))
                painter.drawText(label_x, label_y, label_text)
                painter.setPen(QPen(Qt.green, 2))
            
            painter.end()
            
            # Update image display
            self.image_label.setPixmap(QPixmap.fromImage(qimage))
            
            # Update temperature info display
            click_info = ""
            if self.click_points:
                click_info = f" | Click Points: {len(self.click_points)} measured"
            
            temp_info = (
                f"Temperature Range: {data_array.min():.2f}°C to {data_array.max():.2f}°C | "
                f"MIN: {data_array[min_y, min_x]:.2f}°C at pixel ({min_x},{min_y}) | "
                f"MAX: {data_array[max_y, max_x]:.2f}°C at pixel ({max_x},{max_y}){click_info}"
            )
            self.temp_info_label.setText(temp_info)
            
            render_time = (time.time() - start_time) * 1000
            rospy.loginfo(
                f"Display updated - Range: {data_array.min():.2f}°C to {data_array.max():.2f}°C, "
                f"Render time: {render_time:.1f}ms"
            )
            
        except Exception as e:
            rospy.logerr(f"Image update error: {e}")

    def update_callback(self):
        try:
            # Get the most recent data from the queue
            data = None
            while not self.data_queue.empty():
                data = self.data_queue.get()
            
            # Update display if we have new data
            if data is not None:
                self.current_data = data  # Store for click handling
                self.update_image(data)
        except Exception as e:
            rospy.logerr(f"Update callback error: {e}")

    def handle_click(self, pos):
        """Handle mouse click on the thermal image"""
        try:
            if self.current_data is None:
                return
                
            # Convert click position to sensor coordinates
            x_ratio = pos.x() / self.display_width
            y_ratio = pos.y() / self.display_height
            
            # Clamp to valid range
            x_ratio = max(0, min(1, x_ratio))
            y_ratio = max(0, min(1, y_ratio))
            
            # Convert to sensor pixel coordinates
            sensor_x = int(x_ratio * (self.sensor_width - 1))
            sensor_y = int(y_ratio * (self.sensor_height - 1))
            
            # Get current temperature at that pixel for logging
            data_array = self.current_data.reshape(self.sensor_height, self.sensor_width)
            current_temperature = data_array[sensor_y, sensor_x]
            
            # Store click point (without temperature - will be updated each frame)
            click_point = (pos.x(), pos.y(), sensor_x, sensor_y)
            self.click_points.append(click_point)
            
            rospy.loginfo(f"Added measurement point at pixel ({sensor_x},{sensor_y}): current temp {current_temperature:.2f}°C")
            
            # Force update display
            self.update_image(self.current_data)
            
        except Exception as e:
            rospy.logerr(f"Click handling error: {e}")
    
    def keyPressEvent(self, event):
        """Handle key press events"""
        try:
            if event.key() == Qt.Key_R:
                # Clear all click points
                self.click_points = []
                rospy.loginfo("Cleared all temperature measurement points")
                # Force update display
                if self.current_data is not None:
                    self.update_image(self.current_data)
            else:
                super().keyPressEvent(event)
        except Exception as e:
            rospy.logerr(f"Key press handling error: {e}")

def main():
    app = QApplication(sys.argv)
    
    # Initialize ROS node
    rospy.init_node('thermal_display_node', anonymous=True)
    rospy.loginfo("Starting thermal display application...")
    
    # Create and show the window
    window = ThermalDisplayWindow()
    window.show()
    
    try:
        # Start the Qt application - ROS callbacks will work automatically
        app.exec_()
    except KeyboardInterrupt:
        rospy.loginfo("Application interrupted by user")
    finally:
        rospy.signal_shutdown("Application closing")

if __name__ == '__main__':
    main()