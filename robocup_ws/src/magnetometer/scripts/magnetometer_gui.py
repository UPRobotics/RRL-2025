#!/usr/bin/env python3
"""
GUI para visualizar datos del magnetómetro en tiempo real
Muestra la potencia magnética detectada por el sensor
"""

import rospy
import tkinter as tk
from tkinter import ttk
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
import numpy as np
from collections import deque
import threading
import time

# Importar mensaje personalizado (se resuelve después de compilar)
try:
    from magnetometer.msg import MagnetometerData
except ImportError:
    # Mensaje temporal para desarrollo
    class MagnetometerData:
        def __init__(self):
            self.x = 0.0
            self.y = 0.0
            self.z = 0.0
            self.magnitude = 0.0
            self.unit = "uT"

class MagnetometerGUI:
    def __init__(self):
        # Inicializar nodo ROS
        rospy.init_node('magnetometer_gui', anonymous=True)
        
        # Variables de datos
        self.current_data = {
            'x': 0.0,
            'y': 0.0,
            'z': 0.0,
            'magnitude': 0.0,
            'unit': 'uT'
        }
        
        # Historial para gráficas (últimos 100 puntos)
        self.history_size = 100
        self.magnitude_history = deque(maxlen=self.history_size)
        self.time_history = deque(maxlen=self.history_size)
        
        # Inicializar GUI
        self.setup_gui()
        
        # Subscriber ROS
        self.subscriber = rospy.Subscriber('magnetometer_data', MagnetometerData, self.magnetometer_callback)
        
        # Timer para actualizar GUI
        self.update_timer()
        
    def setup_gui(self):
        """Configura la interfaz gráfica"""
        self.root = tk.Tk()
        self.root.title("Monitor de Magnetómetro - RoboCup")
        self.root.geometry("800x600")
        self.root.configure(bg='#2c3e50')
        
        # Estilo
        style = ttk.Style()
        style.theme_use('clam')
        
        # Frame principal
        main_frame = ttk.Frame(self.root)
        main_frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)
        
        # Título
        title_label = tk.Label(main_frame, text="Monitor de Magnetómetro", 
                              font=('Arial', 20, 'bold'), 
                              bg='#2c3e50', fg='#ecf0f1')
        title_label.pack(pady=10)
        
        # Frame para datos actuales
        data_frame = ttk.LabelFrame(main_frame, text="Datos Actuales", padding=10)
        data_frame.pack(fill=tk.X, pady=5)
        
        # Variables para mostrar datos
        self.x_var = tk.StringVar(value="X: 0.0")
        self.y_var = tk.StringVar(value="Y: 0.0")
        self.z_var = tk.StringVar(value="Z: 0.0")
        self.mag_var = tk.StringVar(value="Magnitud: 0.0 uT")
        
        # Labels para datos
        data_labels_frame = ttk.Frame(data_frame)
        data_labels_frame.pack(fill=tk.X)
        
        ttk.Label(data_labels_frame, textvariable=self.x_var, font=('Arial', 12)).pack(side=tk.LEFT, padx=20)
        ttk.Label(data_labels_frame, textvariable=self.y_var, font=('Arial', 12)).pack(side=tk.LEFT, padx=20)
        ttk.Label(data_labels_frame, textvariable=self.z_var, font=('Arial', 12)).pack(side=tk.LEFT, padx=20)
        
        # Magnitud destacada
        mag_frame = ttk.Frame(data_frame)
        mag_frame.pack(fill=tk.X, pady=10)
        
        ttk.Label(mag_frame, text="Potencia Magnética:", font=('Arial', 14, 'bold')).pack()
        self.mag_label = tk.Label(mag_frame, textvariable=self.mag_var, 
                                 font=('Arial', 18, 'bold'), 
                                 bg='#3498db', fg='white', relief=tk.RAISED, padx=20, pady=10)
        self.mag_label.pack(pady=5)
        
        # Indicador visual de intensidad
        intensity_frame = ttk.LabelFrame(main_frame, text="Indicador de Intensidad", padding=10)
        intensity_frame.pack(fill=tk.X, pady=5)
        
        self.intensity_canvas = tk.Canvas(intensity_frame, height=30, bg='white')
        self.intensity_canvas.pack(fill=tk.X, pady=5)
        
        # Frame para gráfica
        graph_frame = ttk.LabelFrame(main_frame, text="Gráfica en Tiempo Real", padding=10)
        graph_frame.pack(fill=tk.BOTH, expand=True, pady=5)
        
        # Crear figura de matplotlib
        self.fig = Figure(figsize=(8, 4), dpi=100, facecolor='white')
        self.ax = self.fig.add_subplot(111)
        self.ax.set_title('Potencia Magnética vs Tiempo')
        self.ax.set_xlabel('Tiempo (s)')
        self.ax.set_ylabel('Magnitud (uT)')
        self.ax.grid(True, alpha=0.3)
        
        # Canvas para la gráfica
        self.canvas = FigureCanvasTkAgg(self.fig, graph_frame)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        
        # Estado de conexión
        status_frame = ttk.Frame(main_frame)
        status_frame.pack(fill=tk.X, pady=5)
        
        self.status_var = tk.StringVar(value="Estado: Esperando datos...")
        self.status_label = ttk.Label(status_frame, textvariable=self.status_var)
        self.status_label.pack()
        
    def magnetometer_callback(self, msg):
        """Callback para recibir datos del magnetómetro"""
        self.current_data = {
            'x': msg.x,
            'y': msg.y,
            'z': msg.z,
            'magnitude': msg.magnitude,
            'unit': msg.unit
        }
        
        # Agregar al historial
        current_time = time.time()
        self.magnitude_history.append(msg.magnitude)
        self.time_history.append(current_time)
        
    def update_intensity_indicator(self, magnitude):
        """Actualiza el indicador visual de intensidad"""
        self.intensity_canvas.delete("all")
        width = self.intensity_canvas.winfo_width()
        height = self.intensity_canvas.winfo_height()
        
        if width > 1:  # Asegurar que el canvas esté inicializado
            # Normalizar magnitud (0-100 uT como rango típico)
            normalized = min(magnitude / 100.0, 1.0)
            bar_width = int(width * normalized)
            
            # Color basado en intensidad
            if magnitude < 20:
                color = '#2ecc71'  # Verde
            elif magnitude < 50:
                color = '#f39c12'  # Naranja
            else:
                color = '#e74c3c'  # Rojo
            
            # Dibujar barra
            self.intensity_canvas.create_rectangle(0, 0, bar_width, height, fill=color, outline="")
            
            # Texto con valor
            text_x = width // 2
            text_y = height // 2
            self.intensity_canvas.create_text(text_x, text_y, text=f"{magnitude:.1f}", 
                                            fill='black', font=('Arial', 10, 'bold'))
    
    def update_graph(self):
        """Actualiza la gráfica en tiempo real"""
        if len(self.magnitude_history) > 1:
            self.ax.clear()
            
            # Convertir tiempos a relativos (segundos desde el primer punto)
            if self.time_history:
                start_time = self.time_history[0]
                relative_times = [t - start_time for t in self.time_history]
                
                self.ax.plot(relative_times, list(self.magnitude_history), 'b-', linewidth=2)
                self.ax.set_title('Potencia Magnética vs Tiempo')
                self.ax.set_xlabel('Tiempo (s)')
                self.ax.set_ylabel('Magnitud (uT)')
                self.ax.grid(True, alpha=0.3)
                
                # Establecer límites dinámicos
                if self.magnitude_history:
                    mag_values = list(self.magnitude_history)
                    min_mag = min(mag_values)
                    max_mag = max(mag_values)
                    margin = (max_mag - min_mag) * 0.1 if max_mag != min_mag else 1
                    self.ax.set_ylim(min_mag - margin, max_mag + margin)
            
            self.canvas.draw()
    
    def update_gui(self):
        """Actualiza todos los elementos de la GUI"""
        # Actualizar etiquetas de datos
        self.x_var.set(f"X: {self.current_data['x']:.1f}")
        self.y_var.set(f"Y: {self.current_data['y']:.1f}")
        self.z_var.set(f"Z: {self.current_data['z']:.1f}")
        self.mag_var.set(f"{self.current_data['magnitude']:.2f} {self.current_data['unit']}")
        
        # Actualizar color de fondo de magnitud según intensidad
        magnitude = self.current_data['magnitude']
        if magnitude < 20:
            bg_color = '#2ecc71'  # Verde
        elif magnitude < 50:
            bg_color = '#f39c12'  # Naranja
        else:
            bg_color = '#e74c3c'  # Rojo
        
        self.mag_label.configure(bg=bg_color)
        
        # Actualizar indicador de intensidad
        self.update_intensity_indicator(magnitude)
        
        # Actualizar gráfica
        self.update_graph()
        
        # Actualizar estado
        if self.magnitude_history:
            self.status_var.set("Estado: Recibiendo datos correctamente")
        else:
            self.status_var.set("Estado: Esperando datos...")
    
    def update_timer(self):
        """Timer para actualizar la GUI periódicamente"""
        self.update_gui()
        self.root.after(100, self.update_timer)  # Actualizar cada 100ms
    
    def run(self):
        """Ejecuta la GUI"""
        try:
            self.root.mainloop()
        except KeyboardInterrupt:
            rospy.loginfo("GUI cerrada por el usuario")
        finally:
            rospy.signal_shutdown("GUI cerrada")

if __name__ == '__main__':
    try:
        gui = MagnetometerGUI()
        gui.run()
    except rospy.ROSInterruptException:
        pass
